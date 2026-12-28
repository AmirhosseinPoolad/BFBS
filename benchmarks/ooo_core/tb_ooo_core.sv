// Self-checking testbench for ooo_core.
//
// Reference: a sequential RV32IM + machine-mode instruction set model (iss_*), stepped once for
// every instruction the core commits. Checked at each commit: pc, destination register and value;
// at each trap: that the model traps too, for the same cause; whenever the ROB is empty: the trap
// CSRs and minstret; every store on the data port: address, data and byte enables in program order;
// device reads: the core must perform each exactly once (the device returns a new value per read);
// at the end of each program: all registers, all of memory, the output list.
//
// Part 1 runs the 15 directed programs of programs.hex, whose expected outputs were computed
// outside of any RISC-V model, with ideal memories, then program 14 with a fixed 20-cycle and
// with a slow random data latency, and programs 4..14 with random memory timing.
// Part 2 runs random programs (generated below, run-time length bounded) with random memory
// latency and backpressure, random interrupts, exceptions, and resets in the middle of a run.
// Coverage counters at the end must all be nonzero.
`timescale 1ns/1ps
module tb_ooo_core;
    parameter int DIRECTED = 4;                 // passes over the directed programs: ideal memory, fixed 20-cycle data
                                                // latency, slow random data latency, random timing
    parameter int NRAND = 10;                   // random programs
    parameter int SEED = 0;                     // selects another random sequence
    localparam int MW = 4096;                   // memory words
    localparam [31:0] DEV = 32'h8000_0000;      // +0 read counter, +4 output, +8 interrupt lines, +c exit

    logic         clk = 0, rst = 1;
    logic         iq_v, iq_r, ir_v, dq_v, dq_r, dq_we, dr_v;
    logic [31:0]  iq_a, dq_a, dq_d, dr_d;
    logic [127:0] ir_d;
    logic [3:0]   dq_be;
    logic [2:0]   irq = 0;                      // {external, timer, software}
    logic [2:0]   rcnt;
    always #5 clk = ~clk;

    ooo_core dut (
        .clk(clk), .rst(rst), .imem_req_valid(iq_v), .imem_req_ready(iq_r), .imem_req_addr(iq_a),
        .imem_resp_valid(ir_v), .imem_resp_data(ir_d),
        .dmem_req_valid(dq_v), .dmem_req_ready(dq_r), .dmem_req_we(dq_we), .dmem_req_addr(dq_a),
        .dmem_req_wdata(dq_d), .dmem_req_be(dq_be), .dmem_resp_valid(dr_v), .dmem_resp_data(dr_d),
        .irq_software(irq[0]), .irq_timer(irq[1]), .irq_external(irq[2]), .retire_cnt(rcnt));

    integer errors = 0, cyc = 0;
    integer prog = -1;
    reg [8*10-1:0] phase = "";
    task fail(input [8*40-1:0] what, input [31:0] got, input [31:0] exp);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR %0s prog %0d cyc %0d: %0s got %h expected %h, last instruction %h at %h", phase, prog, cyc, what, got, exp, s_ir, s_pc);
            $fflush;
            if (errors >= 20) begin $display("FAIL: too many errors"); $finish; end
        end
    endtask

    // =====================================================================================
    // memories and device
    // =====================================================================================
    reg [31:0] mem  [0:MW-1];                   // memory seen by the core
    reg [31:0] mmem [0:MW-1];                   // memory of the model
    reg [31:0] img  [0:MW-1];
    integer    mode = 0;                        // 0 ideal, 1 random, 2 slow data memory, 3 slow instruction memory, 4 ideal but data latency 20
    integer    irq_rate = 0;
    reg [127:0] iqd [0:63];
    integer     iqt [0:63];
    integer     iqh = 0, iqn = 0;
    reg [31:0]  dqd [0:63];
    integer     dqt [0:63];
    integer     dqh = 0, dqn = 0;
    integer     dev_rd = 0, dut_exit = 0, dut_out = 0;
    function [31:0] dev_val(input integer n); dev_val = (n * 32'h9E3779B1) ^ 32'h1234_5678; endfunction

    // expected stores, pushed by the model
    reg [31:0] sqa [0:255], sqd [0:255];
    reg [3:0]  sqb [0:255];
    integer    sqh = 0, sqt = 0;
    // directed programs: expected output list
    reg [31:0] prom [0:15*8192-1];
    integer    exp_n = 0, exp_base = 0;

    integer lat, b;
    reg [31:0] mk, wtmp;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        // instruction side
        ir_v <= 0; ir_d <= {4{32'hx}};
        if (rst) begin iqh = 0; iqn = 0; end
        else begin
            if (iq_v && iq_r) begin
                if (iq_a[3:0] != 0) fail("imem alignment", iq_a, 0);
                for (b = 0; b < 4; b = b + 1) iqd[(iqh + iqn) % 64][32*b +: 32] = mem[(iq_a[31:2] + b) % MW];
                lat = (mode == 0 || mode == 4) ? 0 : (mode == 3) ? 5 + $urandom % 20 : ($urandom % 4 == 0) ? $urandom % 12 : 0;
                iqt[(iqh + iqn) % 64] = cyc + lat; iqn = iqn + 1;
                if (iqn > 16) fail("imem requests outstanding", iqn, 16);
            end
            if (iqn > 0 && cyc >= iqt[iqh]) begin ir_v <= 1; ir_d <= iqd[iqh]; iqh = (iqh + 1) % 64; iqn = iqn - 1; end
        end
        iq_r <= (mode == 0) || (mode == 4) || ($urandom % 4 != 0);
        // data side
        dr_v <= 0; dr_d <= 32'hx;
        if (rst) begin dqh = 0; dqn = 0; end
        else begin
            if (dq_v && dq_r) begin
                if (^{dq_a, dq_we, dq_be} === 1'bx) fail("dmem request unknown", dq_a, 0);
                if (dq_a[1:0] != 0 || (!dq_a[31] && dq_a[30:2] >= MW && dq_we)) fail("dmem address", dq_a, 0);
                mk = {{8{dq_be[3]}}, {8{dq_be[2]}}, {8{dq_be[1]}}, {8{dq_be[0]}}};
                if (dq_we) begin
                    if (sqh == sqt) fail("store without commit", dq_a, 0);
                    else begin
                        if (dq_a !== sqa[sqh]) fail("store address", dq_a, sqa[sqh]);
                        if (dq_be !== sqb[sqh]) fail("store byte enables", dq_be, sqb[sqh]);
                        if ((dq_d & mk) !== sqd[sqh]) fail("store data", dq_d & mk, sqd[sqh]);
                        sqh = (sqh + 1) % 256;
                    end
                    if (!dq_a[31]) mem[dq_a[31:2] % MW] = (mem[dq_a[31:2] % MW] & ~mk) | (dq_d & mk);
                    else case (dq_a[3:0])
                        4'h4: begin
                            if (exp_n > 0 && (dut_out >= exp_n || dq_d !== prom[exp_base + dut_out]))
                                fail("program output", dq_d, dut_out < exp_n ? prom[exp_base + dut_out] : 32'hx);
                            dut_out = dut_out + 1;
                        end
                        4'h8: irq <= dq_d[2:0];
                        4'hc: dut_exit = 1;
                        default: ;
                    endcase
                end else begin
                    if (dq_a == DEV) begin wtmp = dev_val(dev_rd); dev_rd = dev_rd + 1; end
                    else if (dq_a == DEV + 8) wtmp = irq;
                    else if (dq_a[31]) wtmp = 0;
                    else wtmp = mem[dq_a[31:2] % MW];
                    dqd[(dqh + dqn) % 64] = wtmp;
                    lat = (mode == 0) ? 0 : (mode == 4) ? 19 : (mode == 2) ? 10 + $urandom % 20 : ($urandom % 3 == 0) ? $urandom % 15 : 0;
                    dqt[(dqh + dqn) % 64] = cyc + lat; dqn = dqn + 1;
                    if (dqn > 8) fail("dmem reads outstanding", dqn, 8);
                end
            end
            if (dqn > 0 && cyc >= dqt[dqh]) begin dr_v <= 1; dr_d <= dqd[dqh]; dqh = (dqh + 1) % 64; dqn = dqn - 1; end
            if (irq_rate != 0 && $urandom % irq_rate == 0) irq <= irq | (3'd1 << ($urandom % 3));
        end
        dq_r <= (mode == 0) || (mode == 4) || (mode == 2 ? $urandom % 2 == 0 : $urandom % 4 != 0);
    end
    // a data request must stay stable until accepted
    reg [68:0] pq; reg pqv = 0;
    always @(posedge clk) begin
        if (!rst && pqv && (!dq_v || {dq_we, dq_a, dq_be, dq_d} !== pq)) fail("dmem request changed", dq_a, pq[67:36]);
        pqv <= !rst && dq_v && !dq_r; pq <= {dq_we, dq_a, dq_be, dq_d};
    end

    // =====================================================================================
    // instruction set model
    // =====================================================================================
    reg [31:0] x [0:31];
    reg [31:0] m_pc, m_tvec, m_epc, m_cause, m_tval, m_scr;
    reg        m_mie, m_mpie;
    reg [31:0] m_ie;
    reg [63:0] m_inst;
    integer    m_dev, m_out, m_exit;
    integer    cause_cov [0:15], irq_cov [0:15];
    // result of the last step
    reg [31:0] s_ir = 0, s_pc = 0;
    reg        s_trap; reg [31:0] s_cause, s_tval, s_wd; reg s_wr; reg [4:0] s_rd;

    task iss_reset;
        begin
            m_pc = 0; m_tvec = 0; m_epc = 0; m_cause = 0; m_tval = 0; m_scr = 0; m_mie = 0; m_mpie = 0; m_ie = 0; m_inst = 0;
            m_dev = 0; m_out = 0; m_exit = 0; sqh = 0; sqt = 0;
        end
    endtask

    task iss_enter(input [31:0] cause, input [31:0] tval);  // trap entry
        begin
            m_epc = m_pc; m_cause = cause; m_tval = tval; m_mpie = m_mie; m_mie = 0;
            m_pc = {m_tvec[31:2], 2'b00};
            if (cause[31] && m_tvec[0]) m_pc = m_pc + 4 * cause[3:0];
        end
    endtask

    // hint: value the core wrote, used only for reads of mcycle/cycle and mip, which the model cannot know
    task iss_step(input [31:0] hint);
        reg [31:0] ir, a, c, r, ea, old, nv, npc, si, bi, ji, ii, w, sh;
        reg [63:0] pr; reg [6:0] op, f7; reg [2:0] f3; reg bad, wr; reg [4:0] rd, r1, r2; reg [11:0] cn; integer size, k; reg signed [31:0] sa, sc;
        begin
            ir = mmem[m_pc[31:2] % MW]; s_ir = ir; s_pc = m_pc;
            op = ir[6:0]; f7 = ir[31:25]; f3 = ir[14:12]; rd = ir[11:7]; r1 = ir[19:15]; r2 = ir[24:20]; cn = ir[31:20];
            ii = {{20{ir[31]}}, ir[31:20]}; si = {{20{ir[31]}}, ir[31:25], ir[11:7]};
            bi = {{19{ir[31]}}, ir[31], ir[7], ir[30:25], ir[11:8], 1'b0};
            ji = {{11{ir[31]}}, ir[31], ir[19:12], ir[20], ir[30:21], 1'b0};
            a = x[r1]; c = x[r2]; npc = m_pc + 4; r = 0; wr = 0; bad = 0; s_trap = 0; s_cause = 0; s_tval = 0;
            if (op == 7'h37) begin r = {ir[31:12], 12'h0}; wr = 1; end
            else if (op == 7'h17) begin r = m_pc + {ir[31:12], 12'h0}; wr = 1; end
            else if (op == 7'h6f) begin r = npc; wr = 1; npc = m_pc + ji; end
            else if (op == 7'h67 && f3 == 0) begin r = npc; wr = 1; npc = (a + ii) & ~32'd1; end
            else if (op == 7'h63) begin
                case (f3)
                    0: if (a == c) npc = m_pc + bi;
                    1: if (a != c) npc = m_pc + bi;
                    4: if ($signed(a) < $signed(c)) npc = m_pc + bi;
                    5: if ($signed(a) >= $signed(c)) npc = m_pc + bi;
                    6: if (a < c) npc = m_pc + bi;
                    7: if (a >= c) npc = m_pc + bi;
                    default: bad = 1;
                endcase
            end else if (op == 7'h03 && f3 != 3 && f3 != 6 && f3 != 7) begin
                ea = a + ii; size = 1 << f3[1:0]; wr = 1;
                if (ea % size != 0) begin s_trap = 1; s_cause = 4; s_tval = ea; end
                else begin
                    if (ea[31]) begin
                        w = 0;
                        if (ea[31:2] == DEV >> 2) begin w = dev_val(m_dev); m_dev = m_dev + 1; end
                        else if (ea[31:2] == (DEV + 8) >> 2) w = hint;  // interrupt lines change asynchronously
                    end else w = mmem[ea[31:2] % MW];
                    r = w >> (8 * ea[1:0]);
                    if (size == 1) r = f3[2] ? r & 32'hff : {{24{r[7]}}, r[7:0]};
                    if (size == 2) r = f3[2] ? r & 32'hffff : {{16{r[15]}}, r[15:0]};
                end
            end else if (op == 7'h23 && f3 < 3) begin
                ea = a + si; size = 1 << f3;
                if (ea % size != 0) begin s_trap = 1; s_cause = 6; s_tval = ea; end
                else begin
                    old = (size == 4) ? 32'hffffffff : (size == 2) ? 32'hffff : 32'hff;
                    old = old << (8 * ea[1:0]); w = c << (8 * ea[1:0]);
                    sqa[sqt] = {ea[31:2], 2'b00}; sqd[sqt] = w & old; sqb[sqt] = {old[24], old[16], old[8], old[0]};
                    sqt = (sqt + 1) % 256;
                    if (!ea[31]) mmem[ea[31:2] % MW] = (mmem[ea[31:2] % MW] & ~old) | (w & old);
                    else if (ea == DEV + 4) m_out = m_out + 1;
                    else if (ea == DEV + 12) m_exit = 1;
                end
            end else if (op == 7'h13 || op == 7'h33) begin
                wr = 1; if (op == 7'h13) c = ii;
                sh = c & 31;
                if (op == 7'h33 && f7 == 1) begin
                    case (f3)
                        0: r = a * c;
                        1: begin pr = {{32{a[31]}}, a} * {{32{c[31]}}, c}; r = pr[63:32]; end
                        2: begin pr = {{32{a[31]}}, a} * {32'd0, c}; r = pr[63:32]; end
                        3: begin pr = {32'd0, a} * {32'd0, c}; r = pr[63:32]; end
                        4: begin sa = a; sc = c; if (c == 0) r = 32'hffffffff; else if (a == 32'h80000000 && c == 32'hffffffff) r = a; else begin sa = sa / sc; r = sa; end end
                        5: r = (c == 0) ? 32'hffffffff : a / c;
                        6: begin sa = a; sc = c; if (c == 0) r = a; else if (a == 32'h80000000 && c == 32'hffffffff) r = 0; else begin sa = sa % sc; r = sa; end end
                        7: r = (c == 0) ? a : a % c;
                    endcase
                end else begin
                    // funct7 is an opcode extension except for the non-shift immediates
                    if (op == 7'h33 || f3 == 1 || f3 == 5)
                        if (!(f7 == 0 || (f7 == 7'h20 && (f3 == 5 || (f3 == 0 && op == 7'h33))))) bad = 1;
                    case (f3)
                        0: r = (op == 7'h33 && f7[5]) ? a - c : a + c;
                        1: r = a << sh;
                        2: r = ($signed(a) < $signed(c)) ? 1 : 0;
                        3: r = (a < c) ? 1 : 0;
                        4: r = a ^ c;
                        5: begin r = a >> sh; if (f7[5] && a[31]) for (k = 0; k < sh; k = k + 1) r[31-k] = 1'b1; end
                        6: r = a | c;
                        7: r = a & c;
                    endcase
                end
            end else if (op == 7'h0f && f3 < 2) begin end
            else if (ir == 32'h00000073) begin s_trap = 1; s_cause = 11; end
            else if (ir == 32'h00100073) begin s_trap = 1; s_cause = 3; end
            else if (ir == 32'h10500073) begin end
            else if (ir == 32'h30200073) begin npc = m_epc; m_mie = m_mpie; m_mpie = 1; end
            else if (op == 7'h73 && f3 != 0 && f3 != 4) begin
                wr = 1; k = 1;                  // k: writable by address
                case (cn)
                    12'h300: old = 32'h1800 | (m_mpie << 7) | (m_mie << 3);
                    12'h301: old = 32'h40001100;
                    12'h304: old = m_ie;
                    12'h305: old = m_tvec;
                    12'h310: old = 0;
                    12'h340: old = m_scr;
                    12'h341: old = m_epc;
                    12'h342: old = m_cause;
                    12'h343: old = m_tval;
                    12'h344, 12'hb00, 12'hb80: old = hint;
                    12'hc00, 12'hc80: begin old = hint; k = 0; end
                    12'hb02: old = m_inst[31:0];
                    12'hb82: old = m_inst[63:32];
                    12'hc02: begin old = m_inst[31:0]; k = 0; end
                    12'hc82: begin old = m_inst[63:32]; k = 0; end
                    12'hf11, 12'hf12, 12'hf13, 12'hf14, 12'hf15: begin old = 0; k = 0; end
                    default: bad = 1;
                endcase
                nv = f3[2] ? {27'd0, r1} : a;
                if (f3[1:0] == 2) nv = old | nv;
                if (f3[1:0] == 3) nv = old & ~nv;
                if (f3[1:0] == 1 || r1 != 0) begin
                    if (k == 0) bad = 1;
                    if (!bad) case (cn)
                        12'h300: begin m_mie = nv[3]; m_mpie = nv[7]; end
                        12'h304: m_ie = nv & 32'h888;
                        12'h305: m_tvec = nv & ~32'd2;
                        12'h340: m_scr = nv;
                        12'h341: m_epc = nv & ~32'd3;
                        12'h342: m_cause = nv & 32'h8000000f;
                        12'h343: m_tval = nv;
                        12'hb02: m_inst = {m_inst[63:32], nv} - 1;      // the write is what the next instruction sees
                        12'hb82: m_inst = {nv, m_inst[31:0]} - 1;
                        default: ;
                    endcase
                end
                r = old;
            end else bad = 1;
            if (bad) begin s_trap = 1; s_cause = 2; s_tval = 0; end
            if (!s_trap && npc[1]) begin s_trap = 1; s_cause = 0; s_tval = npc; end
            s_wr = wr && !s_trap && rd != 0; s_rd = rd; s_wd = r;
            if (s_trap) begin iss_enter(s_cause, s_tval); cause_cov[s_cause] = cause_cov[s_cause] + 1; end
            else begin
                if (s_wr) x[rd] = r;
                m_pc = npc; m_inst = m_inst + 1;
            end
        end
    endtask

    // =====================================================================================
    // lockstep checks, on the settled values before each active edge
    // =====================================================================================
    integer k, idle = 0, irq_wait = 0, ncommit = 0;
    reg [31:0] dval; reg [2:0] ipq = 0, en; reg [3:0] ec;
    integer c_mis = 0, c_ok = 0, c_ret = 0, c_fwd = 0, c_merge = 0, c_c4 = 0, c_robf = 0, c_sqf = 0, c_lqf = 0, c_ckf = 0, c_rsf = 0, c_dead = 0, c_divk = 0,
            c_irqsp = 0, c_mdq = 0, c_dred = 0, c_drop = 0, c_oooi = 0, c_iss5 = 0, c_excm = 0, c_spri = 0, c_reset = 0, c_io = 0;
    always @(negedge clk) if (!rst && !dut.init) begin
        // architectural CSRs, when no instruction is in flight
        if (dut.rob_empty) begin
            if ({dut.u_csr.mie, dut.u_csr.mpie} !== {m_mie, m_mpie}) fail("mstatus", {dut.u_csr.mpie, dut.u_csr.mie}, {m_mpie, m_mie});
            if (dut.u_csr.mepc !== m_epc[31:2]) fail("mepc", {dut.u_csr.mepc, 2'b00}, m_epc);
            if ({dut.u_csr.mc_irq, 27'd0, dut.u_csr.mc_code} !== m_cause) fail("mcause", {dut.u_csr.mc_irq, 27'd0, dut.u_csr.mc_code}, m_cause);
            if (dut.u_csr.mtval !== m_tval) fail("mtval", dut.u_csr.mtval, m_tval);
            if (dut.u_csr.mscratch !== m_scr) fail("mscratch", dut.u_csr.mscratch, m_scr);
            if (dut.u_csr.minstret !== m_inst) fail("minstret", dut.u_csr.minstret[31:0], m_inst[31:0]);
            if ({dut.u_csr.tvec, 1'b0, dut.u_csr.tvm} !== m_tvec) fail("mtvec", dut.u_csr.tvec, m_tvec);
        end
        en = {m_ie[11], m_ie[7], m_ie[3]} & ipq;
        if (rcnt !== dut.ncm + ((dut.mret_v || dut.fencei_v) ? 1 : 0)) fail("retire_cnt", rcnt, dut.ncm);
        // committed instructions
        for (k = 0; k < 4; k = k + 1) if (dut.cm_v[k] !== 1'b0) begin
            if (dut.cm_v[k] === 1'bx) fail("commit unknown", 0, 0);
            if ({dut.cm_pc[k], 2'b00} !== m_pc) fail("commit pc", {dut.cm_pc[k], 2'b00}, m_pc);
            dval = dut.u_prf.regs[dut.cm_prd[k]];
            iss_step(dval);
            if (s_trap) fail("missing trap", 0, s_cause);
            else if (dut.cm_wr[k] !== s_wr) fail("register write flag", dut.cm_wr[k], s_wr);
            else if (s_wr) begin
                if (dut.cm_rd[k] !== s_rd) fail("destination", dut.cm_rd[k], s_rd);
                if (dval !== s_wd) fail("result", dval, s_wd);
            end
            ncommit = ncommit + 1;
        end
        if (dut.cm_v === 4'hf) c_c4 = c_c4 + 1;
        if (dut.flush !== 1'b0) begin
            if (dut.irq_v) begin                // interrupt before m_pc: highest-priority enabled one
                ec = en[2] ? 11 : en[0] ? 3 : 7;
                if (!m_mie || en == 0) fail("interrupt not enabled", dut.irq_cause, en);
                if (dut.irq_cause !== ec) fail("interrupt cause", dut.irq_cause, ec);
                if ({dut.rpc0, 2'b00} !== m_pc) fail("interrupt pc", {dut.rpc0, 2'b00}, m_pc);
                iss_enter({1'b1, 27'd0, dut.irq_cause}, 0); irq_cov[ec] = irq_cov[ec] + 1;
            end else begin
                if ({dut.h0.pc, 2'b00} !== m_pc) fail("trap pc", {dut.h0.pc, 2'b00}, m_pc);
                iss_step(0); ncommit = ncommit + 1;
                if (dut.trap_v !== s_trap) fail("trap", dut.trap_v, s_trap);
                else if (s_trap && dut.h0.cause !== s_cause[3:0]) fail("trap cause", dut.h0.cause, s_cause);
            end
        end
        // liveness
        idle = (dut.ncm != 0 || dut.flush) ? 0 : idle + 1;
        if (idle > 3000) begin fail("no progress", 0, 0); idle = 0; $display("FAIL: hang"); $finish; end
        irq_wait = (m_mie && en != 0) ? irq_wait + 1 : 0;
        if (irq_wait > 3000) begin fail("interrupt ignored", 0, en); irq_wait = 0; end
        // coverage
        if (dut.res_v && dut.res_mis) c_mis = c_mis + 1;
        if (dut.res_v && !dut.res_mis) begin c_ok = c_ok + 1; if (dut.res_bi.typ == 2'd3) c_ret = c_ret + 1; end
        if (dut.res_v && dut.res_exc) c_excm = c_excm + 1;
        if (dut.u_lsu.ld_fwd) c_fwd = c_fwd + 1;
        if (dut.u_lsu.ld_go && dut.u_lsu.fm != 0) c_merge = c_merge + 1;
        if (dut.u_lsu.s_deq && dut.u_lsu.ld_req) c_spri = c_spri + 1;
        if (dut.u_lsu.ld_go && dut.u_lsu.l1ad[31]) c_io = c_io + 1;
        if (dut.rob_cnt > 60) c_robf = c_robf + 1;
        if (dut.sq_cnt == 16) c_sqf = c_sqf + 1;
        if (dut.lq_cnt == 16) c_lqf = c_lqf + 1;
        if (!dut.tag_av) c_ckf = c_ckf + 1;
        if (dut.fr1 != 5'h1f) c_rsf = c_rsf + 1;
        if (dr_v && dut.u_lsu.mdead[dut.u_lsu.mq_head[2:0]]) c_dead = c_dead + 1;
        if (dut.u_md.dv && (dut.flush || dut.u_md.d_kill && dut.res_v)) c_divk = c_divk + 1;
        if (dut.u_md.dv && dut.u_md.cnt == 0 && dut.u_md.v2) c_mdq = c_mdq + 1;
        if (dut.dr_go) c_dred = c_dred + 1;
        if (ir_v && dut.u_fetch.drop != 0) c_drop = c_drop + 1;
        if (dut.iv == 5'h1f) c_iss5 = c_iss5 + 1;
        ipq = irq;
    end else ipq = irq;

    // =====================================================================================
    // random program generator
    // =====================================================================================
    // x0..x15 random data, x16 return address of leaf calls (via x1 too), x26 data pointer alias,
    // x27 data pointer, x28 device base, x29 loop counter, x30/x31 trap handler temporaries.
    // Control flow is forward only, except counted loops on x29.
    integer gp;
    function [31:0] r_i(input [6:0] op, input [2:0] f3, input [4:0] rd, input [4:0] rs, input [31:0] im); r_i = {im[11:0], rs, f3, rd, op}; endfunction
    function [31:0] r_s(input [2:0] f3, input [4:0] rs1, input [4:0] rs2, input [31:0] im); r_s = {im[11:5], rs2, rs1, f3, im[4:0], 7'h23}; endfunction
    function [31:0] r_b(input [2:0] f3, input [4:0] rs1, input [4:0] rs2, input [31:0] im); r_b = {im[12], im[10:5], rs2, rs1, f3, im[4:1], im[11], 7'h63}; endfunction
    function [31:0] r_j(input [4:0] rd, input [31:0] im); r_j = {im[20], im[10:1], im[11], im[19:12], rd, 7'h6f}; endfunction
    function [4:0] rr(input integer dummy); rr = $urandom % 16; endfunction
    task put(input [31:0] w); begin img[gp] = w; gp = gp + 1; end endtask
    task put_li(input [4:0] rd, input [31:0] v);
        reg [31:0] hi;
        begin hi = v + 32'h800; put({hi[31:12], rd, 7'h37}); put(r_i(7'h13, 0, rd, rd, v)); end
    endtask
    reg [31:0] corner [0:7];
    integer exc_on, mem_heavy, md_heavy;

    task put_mem;
        reg [2:0] f; reg [4:0] bs; integer of, st;
        begin
            st = $urandom % 2; bs = ($urandom % 3 == 0) ? 26 : 27;
            f = $urandom % 3; if (!st && f < 2 && $urandom % 2) f = f + 4;
            of = $urandom % ($urandom % 4 == 0 ? 256 : 24);
            if (!(exc_on && $urandom % 40 == 0)) of = of & ~((1 << f[1:0]) - 1);
            if (st) put(r_s(f, bs, rr(0), of)); else put(r_i(7'h03, f, rr(0), bs, of));
        end
    endtask

    task put_op;                                // one straight-line operation
        integer t; reg [2:0] f; reg [6:0] f7;
        begin
            t = $urandom % 100; f = $urandom;
            if (mem_heavy && t < 50) put_mem;
            else if (md_heavy && t < 40) put({7'd1, rr(0), rr(0), f, rr(0), 7'h33});
            else if (t < 60) begin f7 = (f == 0 || f == 5) && $urandom % 2 ? 7'h20 : 0; put({f7, rr(0), rr(0), f, rr(0), 7'h33}); end
            else if (t < 78) begin
                if (f == 1) put({7'd0, 5'($urandom), rr(0), f, rr(0), 7'h13});
                else if (f == 5) put({1'b0, 1'($urandom), 5'd0, 5'($urandom), rr(0), f, rr(0), 7'h13});
                else put(r_i(7'h13, f, rr(0), rr(0), $urandom));
            end
            else if (t < 82) put({20'($urandom), rr(0), 1'($urandom) ? 7'h37 : 7'h17});
            else if (t < 90) put_mem;
            else if (t < 94) put({7'd1, rr(0), rr(0), f, rr(0), 7'h33});
            else if (t < 95) put(r_i(7'h03, 2, rr(0), 28, 0));                  // device read with side effect
            else if (t < 96) put(r_s(2, 28, rr(0), 4));                         // output port
            else if (t < 97) put(r_i(7'h03, 5, rr(0), 28, ($urandom % 2) * 2)); // sub-word device read
            else if (exc_on) put_odd;
            else put(32'h13);
        end
    endtask

    task put_odd;                               // system instructions and exceptions
        integer t; reg [11:0] cn;
        begin
            t = $urandom % 16;
            case (t)
                0: put(32'h73);
                1: put(32'h100073);
                2: put(32'h0ff0000f);
                3: put(32'h100f);
                4: put(32'h10500073);
                5: put($urandom & 32'hffffff80 | 7'h5b);                        // custom opcode: illegal
                6: put({12'h300, 5'd8, 3'd6 + 3'($urandom % 2), rr(0), 7'h73}); // MIE on/off
                7: put({12'h300, 5'd8, 3'd6, rr(0), 7'h73});
                8: put(r_j(rr(0), 6));                                          // misaligned jump
                9: put(r_b($urandom % 2, rr(0), rr(0), 10));                    // misaligned branch, if taken
                10: begin put(r_i(7'h67, 0, 1, 0, 14)); end                     // JALR to a misaligned absolute address
                default: begin
                    case ($urandom % 13)
                        0, 1, 2: cn = 12'h340;
                        3: cn = 12'h343; 4: cn = 12'h342; 5: cn = 12'hb00; 6: cn = 12'hb02; 7: cn = 12'h344;
                        8: cn = 12'hc02; 9: cn = 12'h301; 10: cn = 12'h7c0; 11: cn = 12'h341; 12: cn = 12'hb82;
                    endcase
                    // any of the six CSR forms
                    put({cn, rr(0), 3'(1 + $urandom % 3 + 4 * ($urandom % 2)), rr(0), 7'h73});
                end
            endcase
        end
    endtask

    integer leaf [0:3];
    task gen_random(input integer vect);
        integer i, j, n, blk, t, patch, top, save;
        begin
            for (i = 0; i < MW; i = i + 1) img[i] = $urandom;
            corner[0] = 0; corner[1] = 1; corner[2] = 32'hffffffff; corner[3] = 32'h80000000; corner[4] = 32'h7fffffff; corner[5] = 32'h00008080; corner[6] = 32'd4; corner[7] = 32'hffff0000;
            // trap vector table (words 64..79) and handler (from word 80)
            gp = 0; put(r_j(0, 4 * 160));
            gp = 64; for (i = 0; i < 16; i = i + 1) put(r_j(0, 4 * (80 - 64 - i)));
            gp = 80;
            put(r_s(2, 0, 30, 240)); put(r_s(2, 0, 31, 244));                 // save x30, x31
            put({12'h342, 5'd0, 3'd2, 5'd30, 7'h73});                           // x30 = mcause
            put(r_b(4, 30, 0, 36));                                             // interrupt?
            put({12'h341, 5'd0, 3'd2, 5'd31, 7'h73}); put(r_i(7'h13, 0, 31, 31, 4)); put({12'h341, 5'd31, 3'd1, 5'd0, 7'h73}); // mepc += 4
            put({12'h343, 5'd0, 3'd2, 5'd31, 7'h73}); put(r_s(2, 28, 31, 4)); put(r_s(2, 28, 30, 4));      // output mtval, mcause
            put(r_j(0, 4 * 11)); put(32'h13);
            // interrupt: drop all lines (cause 11 -> 4, 7 -> 2, 3 -> 1 is not needed: clear everything)
            put(r_s(2, 28, 30, 4)); put(r_s(2, 28, 0, 8)); put(32'h0ff0000f);
            for (i = 0; i < 6; i = i + 1) put(32'h13);
            put(r_i(7'h03, 2, 30, 0, 240)); put(r_i(7'h03, 2, 31, 0, 244)); put(32'h30200073);
            // four leaf functions, return through x1 or x5
            for (j = 0; j < 4; j = j + 1) begin
                gp = 112 + 12 * j; leaf[j] = gp;
                for (i = $urandom % 8; i >= 0; i = i - 1) put({7'd0, rr(0), 5'(2 + $urandom % 3), 3'($urandom % 2 ? 4 : 0), 5'(6 + $urandom % 10), 7'h33});
                put(r_i(7'h67, 0, 0, 1, 0));
            end
            // start-up code
            gp = 160;
            put_li(28, DEV); put_li(27, 32'h2000 + ($urandom % 8) * 4); put(r_i(7'h13, 0, 26, 27, 4 * ($urandom % 4)));
            put_li(30, 256 + vect); put({12'h305, 5'd30, 3'd1, 5'd0, 7'h73});
            for (i = 1; i < 26; i = i + 1) put_li(i, $urandom % 2 ? corner[$urandom % 8] : $urandom);
            put_li(29, 0); put_li(31, 0);
            put_li(30, 32'h888); put({12'h304, 5'd30, 3'd1, 5'd0, 7'h73}); put({12'h300, 5'd8, 3'd6, 5'd0, 7'h73});
            // body
            for (blk = 0; blk < 25; blk = blk + 1) begin
                t = $urandom % 10; n = 1 + $urandom % 12;
                if (t < 3) begin                                                // counted loop with a forward branch inside
                    put(r_i(7'h13, 0, 29, 0, 2 + $urandom % 14)); top = gp;
                    for (i = 0; i < n; i = i + 1) put_op;
                    patch = gp; put(0); j = $urandom % 5;
                    for (i = 0; i < j; i = i + 1) put_op;
                    img[patch] = r_b($urandom % 2 ? 4 + $urandom % 4 : $urandom % 2, rr(0), rr(0), 4 * (gp - patch));
                    put_op;
                    put(r_i(7'h13, 0, 29, 29, -1)); put(r_b(1, 29, 0, 4 * (top - gp)));
                end else if (t < 7) begin                                       // forward branch or jump
                    for (i = 0; i < n; i = i + 1) put_op;
                    patch = gp; put(0); j = $urandom % 9;
                    for (i = 0; i < j; i = i + 1) put_op;
                    img[patch] = $urandom % 4 ? r_b($urandom % 2 ? 4 + $urandom % 4 : $urandom % 2, rr(0), rr(0), 4 * (gp - patch)) : r_j(rr(0), 4 * (gp - patch));
                end else if (t < 9) begin                                       // leaf call, direct or through a register
                    put_op; j = $urandom % 4;
                    if ($urandom % 2) put(r_j(1, 4 * (leaf[j] - gp)));
                    else begin put_li(16, 4 * leaf[j]); put(r_i(7'h67, 0, 1, 16, 0)); end
                end else begin                                                  // burst: fills the queues behind a slow divide
                    put({7'd1, rr(0), rr(0), 3'd4, 5'd15, 7'h33});
                    save = mem_heavy; mem_heavy = 1;
                    if ($urandom % 2) for (i = 0; i < 24; i = i + 1) put($urandom % 2 ? r_s(2, 27, rr(0), 4 * ($urandom % 4)) : r_i(7'h13, 0, rr(0), rr(0), i));
                    else for (i = 0; i < 12; i = i + 1) begin put(r_b(1, 15, 15, 4 * (12 - i) * 2)); put_op; end
                    mem_heavy = save;
                end
            end
            put(r_s(2, 28, 0, 12)); put(r_j(0, 0));
            if (gp > 2000) fail("generated program too long", gp, 2000);
        end
    endtask

    // =====================================================================================
    // sequencing
    // =====================================================================================
    integer i, t0, n0;
    task start_prog;                            // reset, load both memories, release
        begin
            @(negedge clk); rst = 1; irq = 0;
            repeat (3) @(negedge clk);
            for (i = 0; i < MW; i = i + 1) begin mem[i] = img[i]; mmem[i] = img[i]; end
            for (i = 1; i < 32; i = i + 1) x[i] = 32'hx;
            x[0] = 0;
            iss_reset; dev_rd = 0; dut_exit = 0; dut_out = 0; idle = 0; irq_wait = 0; irq = 0;
            rst = 0;
        end
    endtask
    task finish_prog(input integer limit);      // run to the exit store, compare the final state
        begin
            t0 = cyc; n0 = ncommit;
            while (!dut_exit && cyc - t0 < limit) @(negedge clk);
            if (!dut_exit) fail("program did not finish", cyc - t0, limit);
            irq_rate = 0;
            repeat (60) @(negedge clk);
            @(posedge clk); #1;
            if (!m_exit) fail("model did not reach the exit", 0, 1);
            if (sqh != sqt) fail("stores missing", sqh, sqt);
            if (dev_rd != m_dev) fail("device reads", dev_rd, m_dev);
            if (dut_out != m_out) fail("output count", dut_out, m_out);
            if (exp_n > 0 && dut_out != exp_n) fail("outputs missing", dut_out, exp_n);
            for (i = 0; i < MW; i = i + 1) if (mem[i] !== mmem[i]) fail("memory", mem[i], mmem[i]);
            for (i = 1; i < 32; i = i + 1) if (dut.u_prf.regs[dut.arat[i]] !== x[i]) fail("final register", dut.u_prf.regs[dut.arat[i]], x[i]);
        end
    endtask

    integer pass_n, r;
    initial begin
        for (i = 0; i < 16; i = i + 1) begin cause_cov[i] = 0; irq_cov[i] = 0; end
        $readmemh("programs.hex", prom);
        x[0] = 0; m_pc = 0;
        repeat (SEED) r = $urandom;
        phase = "directed";
        for (pass_n = 0; pass_n < DIRECTED; pass_n = pass_n + 1)
            // the operand tables (0..3) mostly exercise the execution units: once is enough. Long data latency: 14
            // only, where the response of a squashed load finds its physical register in use again.
            for (prog = (pass_n == 0) ? 0 : (pass_n < 3) ? 14 : 4; prog < 15; prog = prog + 1) begin
                for (i = 0; i < MW; i = i + 1) img[i] = (prom[8192 * prog + i] === 32'hx) ? 32'd0 : prom[8192 * prog + i];
                exp_n = prom[8192 * prog + 4096]; exp_base = 8192 * prog + 4097;
                mode = (pass_n == 0) ? 0 : (pass_n == 1) ? 4 : (pass_n == 2) ? 2 : 1; irq_rate = 0;
                start_prog; finish_prog(400000);
                $display("directed %0d mode %0d: %0d outputs, %0d instructions, %0d cycles", prog, mode, dut_out, ncommit - n0, cyc - t0 - 1024);
                $fflush;
                // four-wide loop of independent operations must sustain more than two instructions per cycle
                if (prog == 13 && mode == 0 && (ncommit - n0) < 2 * (cyc - t0 - 1024 - 200)) fail("throughput", ncommit - n0, cyc - t0);
            end
        phase = "random"; exp_n = 0;
        for (prog = 0; prog < NRAND; prog = prog + 1) begin
            exc_on = (prog % 4 != 0); mem_heavy = (prog % 3 == 1); md_heavy = (prog % 5 == 2); mode = prog % 4;
            irq_rate = (prog % 2) ? 40 + $urandom % 400 : 0;
            gen_random(prog % 8 < 4);
            r = irq_rate;
            if (prog % 6 == 5) begin            // reset in the middle of the run, then rerun from scratch
                start_prog;
                repeat (1100 + $urandom % 1500) @(negedge clk);
                c_reset = c_reset + 1;
            end
            start_prog; irq_rate = r;
            finish_prog(200000);
            if (prog % 10 == 9) begin $display("%0d random programs, %0d commits, %0d cycles", prog + 1, ncommit, cyc); $fflush; end
        end
        $display("commits %0d cycles %0d; 4-wide commits %0d, 5-way issues %0d", ncommit, cyc, c_c4, c_iss5);
        $display("branches ok %0d mispredicted %0d, returns predicted %0d, decode redirects %0d, stale fetches %0d", c_ok, c_mis, c_ret, c_dred, c_drop);
        $display("loads forwarded %0d merged %0d device %0d squashed in flight %0d; store priority %0d", c_fwd, c_merge, c_io, c_dead, c_spri);
        $display("full: rob %0d sq %0d lq %0d checkpoints %0d rs %0d; divides killed %0d delayed %0d", c_robf, c_sqf, c_lqf, c_ckf, c_rsf, c_divk, c_mdq);
        $display("exceptions: 0:%0d (resolved %0d) 2:%0d 3:%0d 4:%0d 6:%0d 11:%0d interrupts 3:%0d 7:%0d 11:%0d, mid-run resets %0d",
                 cause_cov[0], c_excm, cause_cov[2], cause_cov[3], cause_cov[4], cause_cov[6], cause_cov[11], irq_cov[3], irq_cov[7], irq_cov[11], c_reset);
        if (c_c4 == 0 || c_iss5 == 0 || c_mis == 0 || c_ret == 0 || c_dred == 0 || c_drop == 0 || c_fwd == 0 || c_merge == 0 || c_io == 0 || c_dead == 0 ||
            c_spri == 0 || c_robf == 0 || c_sqf == 0 || c_lqf == 0 || c_ckf == 0 || c_rsf == 0 || c_divk == 0 || c_mdq == 0 || c_excm == 0 || c_reset == 0 ||
            cause_cov[0] == 0 || cause_cov[2] == 0 || cause_cov[3] == 0 || cause_cov[4] == 0 || cause_cov[6] == 0 || cause_cov[11] == 0 ||
            irq_cov[3] == 0 || irq_cov[7] == 0 || irq_cov[11] == 0) begin
            if (DIRECTED == 4) errors = errors + 1;     // a partial run is not expected to cover everything
            $display("coverage hole");
        end
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
