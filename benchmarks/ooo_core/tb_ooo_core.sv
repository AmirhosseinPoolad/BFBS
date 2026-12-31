// Self-checking testbench for ooo_core.
//
// References
//   program level  a sequential RV32IM + machine-mode instruction set model (iss_*), stepped once for every
//                  instruction the core commits: pc, destination, value; traps with cause, mepc, mtval; the CSRs
//                  whenever the ROB is empty; every store on the data port; device reads exactly once; at the end
//                  registers, memory and output list. The outputs of the directed programs were computed in Python
//                  without any RISC-V model (gen_programs.py).
//   control        a model of what is in flight, in program order, that is rolled back by walking backwards and
//                  knows no checkpoints. In every clock: queue pointers, map tables, branch masks and readiness in
//                  every place, oldest-first issue, operands, number of instructions dispatched, which load goes
//                  next, bytes forwarded, squashed loads, block trimming, predictor training and repair.
//   fetch          fetch_ref: BTB, gshare, return stack and fetch queue; request address and block information.
//   units          fetch stage, reservation station, multiplier/divider, CSR file, decoder, ALU and register file
//                  each run alone at their default size, with models and random sequences of their own (unit_*).
// These checks read internal signals of the core by name.
//
// Order: directed programs with ideal memories (without programs 1 and 6 to 9, which run only with FULL = 1);
// programs 14 and 17 again with a data latency of 20 clocks; resets of one
// clock in the middle of random programs, each register of the reset lists compared; random programs with random
// latency, backpressure, interrupts and exceptions; the units; the core with two other values of RESET_PC.
// Last, behind all of these and with random sequences of its own: two programs aimed at rare coincidences (section "last
// part"), the fetch stage across every address boundary, and a program in which every branch mask is moved, held or squashed in the
// clock in which one of its branches resolves (section "hand-over part").
// Except for the first start, one more start and the RESET_PC runs, the bench moves the start-up counter of the
// core from 0 to 1008 after a reset, so that the predictor tables keep old contents (parameter CLEAR = 1: never).
// What must have been covered is listed in the task report. FULL = 1 is the extended run: all
// directed programs with ideal memories and again with random memory timing, 60 instead of 5 random programs, each
// two and a half times as long, and 200 resets.
`timescale 1ns/1ps
module tb_ooo_core;
    parameter int FULL = 0;                     // 1: extended run, see meta.json
    parameter int NRAND = FULL ? 60 : 5;       // random programs
    parameter int SEED = 0;                     // selects another random sequence
    parameter int CLEAR = 0;                    // 1: let the core clear its tables after every reset (1024 clocks each time)
    localparam int NP = 18;                     // directed programs
    localparam int PW = 4096;                   // words of program memory; it repeats over the whole address space
    localparam int MW = 4096 + 18 * 256;        // words of data memory, see mi()
    localparam [31:0] DEV = 32'h8000_0000;      // +0 read counter, +4 output, +8 interrupt lines, +c exit

    logic         clk = 0, rst = 1;
    logic         iq_v, iq_r, ir_v, dq_v, dq_r, dq_we, dr_v;
    logic [31:0]  iq_a, dq_a, dq_d, dr_d;
    logic [127:0] ir_d;
    logic [3:0]   dq_be;
    logic [2:0]   irq = 0;                      // {external, timer, software}
    logic [2:0]   rcnt;
    always #5 if (run) clk = ~clk;       // stands still while the unit parts run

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
            if (errors <= 10) $display("ERROR %0s prog %0d cyc %0d: %0s got %h expected %h, last instruction %h at %h", phase, prog, cyc, what, got, exp, s_ir, s_pc);
            $fflush;
            if (errors >= 10) begin $display("FAIL: too many errors"); $finish; end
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
    // Data memory: 16 KB from address 0; for each of the address bits 14 to 30, 1 KB at the addresses that have
    // only this one of them set, and 1 KB where all of them are set. Speculative loads may go elsewhere.
    function integer mi(input [31:0] a);
        integer q;
        begin
            mi = -1;
            if (a[30:14] == 0) mi = a[13:2];
            else if (&a[30:14]) mi = 4096 + 17 * 256 + a[9:2];
            else if ((a[30:14] & (a[30:14] - 1)) == 0) for (q = 0; q < 17; q = q + 1) if (a[14 + q]) mi = 4096 + 256 * q + a[9:2];
        end
    endfunction
    integer    sd_m = 11, sd_i = 22, sd_g = 33;     // random sequences: memory timing, interrupts, programs
    function [31:0] UM(input integer dummy); UM = $urandom(sd_m); endfunction
    function [31:0] UI(input integer dummy); UI = $urandom(sd_i); endfunction
    function [31:0] UG(input integer dummy); UG = $urandom(sd_g); endfunction
    reg [2:0]  irqrd [0:63]; integer irh = 0, irt = 0;  // interrupt lines as read by the core
    function [31:0] dev_val(input integer n); dev_val = (n * 32'h9E3779B1) ^ 32'h1234_5678; endfunction

    // expected stores, pushed by the model
    reg [31:0] sqa [0:255], sqd [0:255];
    reg [3:0]  sqb [0:255];
    integer    sqh = 0, sqt = 0;
    // directed programs: expected output list
    reg [31:0] prom [0:NP*8192-1];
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
                for (b = 0; b < 4; b = b + 1) iqd[(iqh + iqn) % 64][32*b +: 32] = mem[(iq_a[31:2] + b) % PW];
                lat = (mode == 0 || mode == 4) ? 0 : (mode == 3) ? 5 + UM(0) % 20 : (UM(0) % 4 == 0) ? UM(0) % 12 : 0;
                iqt[(iqh + iqn) % 64] = cyc + lat; iqn = iqn + 1;
                if (iqn > 15) fail("imem requests outstanding", iqn, 15);
            end
            if (iqn > 0 && cyc >= iqt[iqh]) begin ir_v <= 1; ir_d <= iqd[iqh]; iqh = (iqh + 1) % 64; iqn = iqn - 1; end
        end
        iq_r <= (mode == 0) || (mode == 4) || (UM(0) % 4 != 0);
        // data side
        dr_v <= 0; dr_d <= 32'hx;
        if (rst) begin dqh = 0; dqn = 0; irh = 0; irt = 0; end
        else begin
            if (dq_v && dq_r) begin
                if (^{dq_a, dq_we, dq_be} === 1'bx) fail("dmem request unknown", dq_a, 0);
                if (dq_a[1:0] != 0 || (!dq_a[31] && mi(dq_a) < 0 && dq_we)) fail("dmem address", dq_a, 0);
                mk = {{8{dq_be[3]}}, {8{dq_be[2]}}, {8{dq_be[1]}}, {8{dq_be[0]}}};
                if (dq_we) begin
                    if (sqh == sqt) fail("store without commit", dq_a, 0);
                    else begin
                        if (dq_a !== sqa[sqh]) fail("store address", dq_a, sqa[sqh]);
                        if (dq_be !== sqb[sqh]) fail("store byte enables", dq_be, sqb[sqh]);
                        if ((dq_d & mk) !== sqd[sqh]) fail("store data", dq_d & mk, sqd[sqh]);
                        sqh = (sqh + 1) % 256;
                    end
                    if (!dq_a[31]) mem[mi(dq_a)] = (mem[mi(dq_a)] & ~mk) | (dq_d & mk);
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
                    else if (dq_a == DEV + 8) begin wtmp = irq; irqrd[irt % 64] = irq; irt = irt + 1; end
                    else if (dq_a[31]) wtmp = 0;
                    else wtmp = (mi(dq_a) < 0) ? ~dq_a : mem[mi(dq_a)];
                    dqd[(dqh + dqn) % 64] = wtmp;
                    lat = (mode == 0) ? 0 : (mode == 4) ? 19 : (mode == 2) ? 10 + UM(0) % 20 : (UM(0) % 3 == 0) ? UM(0) % 15 : 0;
                    dqt[(dqh + dqn) % 64] = cyc + lat; dqn = dqn + 1;
                    if (dqn > 8) fail("dmem reads outstanding", dqn, 8);
                end
            end
            if (dqn > 0 && cyc >= dqt[dqh]) begin dr_v <= 1; dr_d <= dqd[dqh]; dqh = (dqh + 1) % 64; dqn = dqn - 1; end
            if (irq_rate != 0 && UI(0) % irq_rate == 0) irq <= (UI(0) % 4 == 0) ? 0 : irq | (3'd1 << (UI(0) % 3));    // raised, or withdrawn
        end
        dq_r <= (mode == 0) || (mode == 4) || (mode == 2 ? UM(0) % 2 == 0 : UM(0) % 4 != 0);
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

    // cycle counter, and what it and the interrupt lines were when the last CSR instruction executed
    reg [63:0] m_cyc = 0, h_cyc = 0; reg [2:0] h_mip = 0; reg [1:0] cw = 0; reg [31:0] cwv, cwo, cws;
    task iss_reset;
        begin
            m_pc = 0; m_tvec = 0; m_epc = 0; m_cause = 0; m_tval = 0; m_scr = 0; m_mie = 0; m_mpie = 0; m_ie = 0; m_inst = 0;
            m_dev = 0; m_out = 0; m_exit = 0; sqh = 0; sqt = 0; m_cyc = 0; cw = 0;
            model_reset;
        end
    endtask

    task iss_enter(input [31:0] cause, input [31:0] tval);  // trap entry
        begin
            m_epc = m_pc; m_cause = cause; m_tval = tval; m_mpie = m_mie; m_mie = 0;
            m_pc = {m_tvec[31:2], 2'b00};
            if (cause[31] && m_tvec[0]) m_pc = m_pc + 4 * cause[3:0];
        end
    endtask

    task iss_step;
        reg [31:0] ir, a, c, r, ea, old, nv, npc, si, bi, ji, ii, w, sh;
        reg [63:0] pr; reg [6:0] op, f7; reg [2:0] f3; reg bad, wr; reg [4:0] rd, r1, r2; reg [11:0] cn; integer size, k; reg signed [31:0] sa, sc;
        begin
            ir = mmem[m_pc[31:2] % PW]; s_ir = ir; s_pc = m_pc;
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
                        else if (ea[31:2] == (DEV + 8) >> 2) begin w = irqrd[irh % 64]; irh = irh + 1; end
                    end else if (mi(ea) < 0) begin w = 0; fail("program reads outside of memory", ea, 0); end else w = mmem[mi(ea)];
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
                    if (!ea[31]) begin if (mi(ea) < 0) fail("program writes outside of memory", ea, 0); else mmem[mi(ea)] = (mmem[mi(ea)] & ~old) | (w & old); end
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
                    12'h344: old = {20'd0, h_mip[2], 3'd0, h_mip[1], 3'd0, h_mip[0], 3'd0};
                    12'hb00: old = h_cyc[31:0];
                    12'hb80: old = h_cyc[63:32];
                    12'hc00: begin old = h_cyc[31:0]; k = 0; end
                    12'hc80: begin old = h_cyc[63:32]; k = 0; end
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
    reg bv = 0, bt, bk; reg [29:0] bp;              // branch in the execute stage: expected outcome
    integer k, idle = 0, irq_wait = 0, ncommit = 0;
    reg [31:0] dval; reg [2:0] ipq = 0, en; reg [3:0] ec;
    reg [60:0] uub; reg [31:0] xa0, xb0, bi0;
    integer c_mis = 0, c_ok = 0, c_ret = 0, c_fwd = 0, c_merge = 0, c_c4 = 0, c_robf = 0, c_sqf = 0, c_lqf = 0, c_ckf = 0, c_rsf = 0, c_dead = 0, c_divk = 0,
            c_mdq = 0, c_dred = 0, c_drop = 0, c_oooi = 0, c_iss5 = 0, c_excm = 0, c_spri = 0, c_reset = 0, c_io = 0;
    always @(negedge clk) if (!rst && !dut.init) begin
        if (dut.u_csr.mcycle !== m_cyc) fail("mcycle", dut.u_csr.mcycle[31:0], m_cyc[31:0]);
        if (dut.irq_pend !== (dut.u_csr.mie && (dut.u_csr.ie & ipq) != 0)) fail("interrupt pending", dut.irq_pend, ipq);
        cw = 0;
        if (dut.x_csr) begin
            h_cyc = m_cyc; h_mip = ipq; uub = dut.xuv[0];
            cws = uub[56] ? uub[37:33] : dut.xa[0]; cwo = uub[28] ? m_cyc[63:32] : m_cyc[31:0];
            cwv = (uub[55:54] == 1) ? cws : (uub[55:54] == 2) ? cwo | cws : cwo & ~cws;
            if (uub[38] && uub[32:21] == 12'hb00) cw = 1; if (uub[38] && uub[32:21] == 12'hb80) cw = 2;
        end
        // outcome of the branch that executed in the last clock
        if (bv && dut.res_v && bk) begin
            if (dut.res_tk !== bt || dut.res_pc !== bp) fail("branch outcome", {dut.res_pc, 1'b0, dut.res_tk}, {bp, 1'b0, bt});
            if (dut.res_mis !== (!dut.res_exc && (bt !== c_tk[dut.res_tag] || (bt && bp !== c_m[dut.res_tag][84:55])))) fail("mispredicted", dut.res_mis, !dut.res_mis);
        end
        uub = dut.xuv[0]; bv = dut.xv[0] && uub[60:58] == 2;
        if (bv) begin
            xa0 = dut.xa[0]; xb0 = dut.xb[0]; bt = 1; bi0 = uub[52:21]; bk = ^{xa0, xb0} !== 1'bx;    // on a wrong path a register may never have been written
            case (uub[57:54]) 0: bt = xa0 == xb0; 1: bt = xa0 != xb0; 4: bt = $signed(xa0) < $signed(xb0); 5: bt = $signed(xa0) >= $signed(xb0); 6: bt = xa0 < xb0; 7: bt = xa0 >= xb0; 8: bi0 = xa0 + bi0; default: ; endcase
            bp = bt ? bi0[31:2] : c_pc[uub[6:4]] + 30'd1;
        end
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
            iss_step;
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
                iss_step; ncommit = ncommit + 1;
                if (dut.trap_v !== s_trap) fail("trap", dut.trap_v, s_trap);
                else if (s_trap && dut.h0.cause !== s_cause[3:0]) fail("trap cause", dut.h0.cause, s_cause);
            end
        end
        // liveness
        idle = (dut.ncm != 0 || dut.flush) ? 0 : idle + 1;
        if (idle > 1000) begin fail("no progress", 0, 0); idle = 0; $display("FAIL: hang"); $finish; end
        irq_wait = (m_mie && en != 0) ? irq_wait + 1 : 0;
        if (irq_wait > 1000) begin fail("interrupt ignored", 0, en); irq_wait = 0; end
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
    end
    always @(posedge clk) begin                 // mcycle counts from the first clock after a reset
        ipq <= rst ? 0 : irq;
        m_cyc = rst ? 0 : m_cyc + 1; if (!rst && cw == 1) m_cyc[31:0] = cwv; if (!rst && cw == 2) m_cyc[63:32] = cwv;
    end

    // =====================================================================================
    // Control checks: a model of what is in flight, kept in program order and rolled back by
    // walking backwards, without checkpoints. Compared with the core in every clock.
    // =====================================================================================
    // by ROB index
    reg [4:0]  f_rd [0:63]; reg f_wr [0:63], f_ld [0:63], f_st [0:63], f_br [0:63]; reg [63:0] f_done, win; reg [6:0] f_prd [0:63], f_old [0:63]; reg [29:0] f_pc [0:63];
    reg [2:0]  f_tag [0:63], f_fu [0:63]; reg [3:0] f_q [0:63], f_op [0:63]; reg [5:0] f_rob [0:63];
    integer    mh, mt;                          // head and tail, counted without wrapping
    integer    lh, lt, qh, qt, qc;              // load queue; store queue: oldest, next, first not committed
    reg [6:0]  fl [0:63]; integer fh, ft;       // free list
    reg [31:0][6:0] m_rat, m_arat;
    reg [95:0] avail;                           // result produced, or produced in time for the next issue
    reg [7:0]  tags; reg [5:0] tagrob [0:7];
    reg        serial; integer rot;
    // load queue and store queue by slot
    reg [5:0]  l_rob [0:15]; integer l_sq [0:15]; reg l_known [0:15], l_sent [0:15]; reg [31:0] l_ad [0:15]; reg [2:0] l_f3 [0:15];
    reg        s_known [0:15]; reg [31:0] s_ad [0:15], s_dt [0:15]; reg [3:0] s_be [0:15];
    reg        p1v; reg [3:0] p1;               // load in the search stage
    reg [5:0]  w_rob [0:7]; reg w_dead [0:7]; reg [3:0] w_fm [0:7], w_lq [0:7]; reg [31:0] w_fd [0:7]; integer wh, wt;     // loads waiting for memory
    reg        xw; reg [5:0] xw_rob; reg [31:0] xw_d;       // load result expected in this clock
    // operands read in the previous clock
    reg [4:0]  o_v; reg [4:0][6:0] o_1, o_2; reg [4:0] o_i; reg [4:0][31:0] o_imm;
    // instruction block in front of rename
    reg [118:0] b_m; reg b_tk;
    reg [118:0] c_m [0:7]; reg [29:0] c_pc [0:7]; reg c_tk [0:7], c_own [0:7]; reg [1:0] c_ty [0:7]; // branch information by checkpoint

    // packed views of the reservation stations and per-slot masks (generate scopes need constant indices)
    wire [59:0] rs_v, rs_r1, rs_r2; wire [59:0][60:0] rs_u; wire [59:0][6:0] rs_p1, rs_p2; wire [59:0][7:0] rs_m; wire [15:0][7:0] sq_m;
    genvar gp1;
    generate
        for (gp1 = 0; gp1 < 5; gp1 = gp1 + 1) begin : v_rs
            assign rs_v[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.v; assign rs_r1[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.r1; assign rs_r2[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.r2;
            assign rs_u[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.eu; assign rs_p1[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.ep1; assign rs_p2[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.ep2; assign rs_m[12 * gp1 +: 12] = dut.g_pipe[gp1].u_rs.em;
        end
        for (gp1 = 0; gp1 < 16; gp1 = gp1 + 1) begin : v_sq assign sq_m[gp1] = dut.u_lsu.g_sq[gp1].m; end
    endgenerate

    task model_reset;
        integer q;
        begin
            f_bad = 0; m_div = 0; m_rrem = 0; moved = 1; mh = 0; mt = 0; lh = 0; lt = 0; qh = 0; qt = 0; qc = 0; fh = 0; ft = 64; tags = 0; serial = 0; rot = 0; avail = ~96'd0; p1v = 0; wh = 0; wt = 0; xw = 0; o_v = 0;
            for (q = 0; q < 64; q = q + 1) fl[q] = 32 + q;
            for (q = 0; q < 32; q = q + 1) begin m_rat[q] = q; m_arat[q] = q; end
        end
    endtask

    function integer age(input [5:0] r); age = (r - mh) & 63; endfunction
    reg [7:0] expm [0:63]; reg moved = 1; reg [5:0] hd; integer cnt;
    task chk_mask(input [8*24-1:0] w, input [5:0] r, input [7:0] m, input integer slot);
        begin
            if (win[r] !== 1 || m !== expm[r]) fail(w, m, expm[r]);
            if (roh != 0) begin                 // coverage per place: squashed, spared, branch confirmed
                if (!rmis) begin if ((m & roh) != 0) cv_clr[slot] = 1; end else if ((m & roh) != 0) cv_kill[slot] = 1; else if (m != 0) cv_keep[slot] = 1;
                cv_tag = cv_tag | m;
            end
        end
    endtask

    integer e, g, n, a0, best, bslot, free2 [0:4], used [0:4], nr, nw, nl, ns, st, cand, z; reg stp, ok, kill1; reg [64:0] dd; reg [60:0] uu; reg [31:0] ea, xx; reg [3:0] fb, xb4; reg [31:0] fdx; reg rmis; reg [7:0] roh, one;
    reg [2:0] cls; reg sj; reg [3:0] ac; reg [6:0] np; reg [1:0] sc; reg elig; reg [31:0] il; reg jalq, jr, redirx; reg [29:0] jt; reg [3:0] dv4; reg [1:0] ty; reg [5:0] rr6; reg [31:0] near1; reg xgo, xms;
    // coverage
    reg [118:0] cv_kill = 0, cv_keep = 0, cv_clr = 0; reg [7:0] cv_tag = 0, cv_rest = 0; reg [479:0] cv_near = 0; reg [15:0] cv_fw = 0, cv_yng = 0, cv_two = 0, cv_lqs = 0; reg [95:0] cv_dev = 0;
    reg [4:0] cv_cm = 0, cv_rn = 0; reg [4:0] cv_rsf = 0; reg [23:0] cv_dep = 0; reg [3:0] cv_st = 0; reg cv_rob64 = 0, cv_mq8 = 0; reg [7:0] cv_why = 0; reg [29:0] cv_pcn = 0;
    reg [3:0] cv_sqw = 0;
    always @(negedge clk) if (!rst && !dut.init) begin
        rmis = dut.res_v & dut.res_mis; roh = dut.res_v ? 8'd1 << dut.res_tag : 0;
        // ---- state against the model ----
        if (dut.rob_head !== 7'(mh) || dut.rob_tail !== 7'(mt)) fail("ROB pointers", {dut.rob_head, 9'd0, dut.rob_tail}, {7'(mh), 9'd0, 7'(mt)});
        if (dut.fl_head !== 7'(fh) || dut.fl_tail !== 7'(ft)) fail("free list pointers", {dut.fl_head, 9'd0, dut.fl_tail}, {7'(fh), 9'd0, 7'(ft)});
        if (dut.lq_head !== 5'(lh) || dut.lq_tail !== 5'(lt)) fail("load queue pointers", {dut.lq_head, 9'd0, dut.lq_tail}, {5'(lh), 9'd0, 5'(lt)});
        if (dut.sq_head !== 5'(qh) || dut.sq_tail !== 5'(qt) || dut.u_lsu.sq_cptr !== 5'(qc)) fail("store queue pointers", {dut.sq_head, 9'd0, dut.sq_tail}, {5'(qh), 9'd0, 5'(qt)});
        if (dut.rat !== m_rat) fail("map table", 0, 0);
        if (dut.arat !== m_arat) fail("committed map table", 0, 0);
        if (dut.bmask !== tags) fail("checkpoints in use", dut.bmask, tags);
        if (moved) begin                        // unresolved branches older than each instruction, by ROB index
            one = 0;
            for (e = mh; e < mt; e = e + 1) begin
                rr6 = e; expm[rr6] = one;
                if (f_br[rr6]) if (tags[f_tag[rr6]] && tagrob[f_tag[rr6]] == rr6) one[f_tag[rr6]] = 1;
            end
        end
        cnt = mt - mh; win = (cnt == 64) ? ~64'd0 : (64'd1 << cnt) - 1; hd = mh; win = (win << hd) | (win >> (7'd64 - hd));   // occupied places
        if (((dut.rdone ^ f_done) & win) !== 0) fail("done flags", dut.rdone, f_done);
        for (g = 0; g < 8; g = g + 1) if (tags[g]) chk_mask("checkpoint mask", tagrob[g], dut.bt_mask[g], g);
        // ---- reservation stations: owner, mask, readiness of both operands; the oldest ready entry issues ----
        for (g = 0; g < 5; g = g + 1) begin
            best = 64; bslot = 0; n = 0;
            if (rs_v[12 * g +: 12] !== 0) for (z = 12 * g; z < 12 * g + 12; z = z + 1) if (rs_v[z]) begin
                n = n + 1; uu = rs_u[z]; rr6 = uu[12:7];
                if (roh != 0) chk_mask("station mask", rr6, rs_m[z], 8 + z); else if (!win[rr6] || rs_m[z] !== expm[rr6]) fail("station mask", rs_m[z], expm[rr6]);
                elig = avail[rs_p1[z]]; ok = avail[rs_p2[z]];
                if (rs_r1[z] !== elig || rs_r2[z] !== ok) fail("operands ready", {rs_r1[z], rs_r2[z]}, {elig, ok});
                if (elig && ok && !(g == 3 && uu[56] && dut.hold_div)) begin rr6 = rr6 - hd; if (rr6 < best) begin best = rr6; bslot = z - 12 * g; end end
            end
            free2[g] = 12 - n; used[g] = 0; if (n == 12) cv_rsf[g] = 1;
            uu = rs_u[12 * g + bslot];
            if (dut.iv[g] !== (best < 64)) fail("issue", dut.iv[g], g);
            else if (best < 64 && (dut.iu[g] !== uu || dut.ip1[g] !== rs_p1[12 * g + bslot] || dut.ip2[g] !== rs_p2[12 * g + bslot] || dut.im[g] !== rs_m[12 * g + bslot])) fail("issued entry", dut.iu[g], uu[31:0]);
            uu = dut.ruv[g]; if (dut.rv[g]) chk_mask("read stage mask", uu[12:7], dut.rmk[g], 68 + g);
            uu = dut.xuv[g]; if (dut.xv[g]) chk_mask("execute stage mask", uu[12:7], dut.xm[g], 73 + g);
            // operands of the execute stage: by now the producer has written the register file
            if (dut.xv[g]) begin
                if (dut.xa[g] !== dut.u_prf.regs[o_1[g]]) fail("operand 1", dut.xa[g], dut.u_prf.regs[o_1[g]]);
                if (dut.xb[g] !== (o_i[g] ? o_imm[g] : dut.u_prf.regs[o_2[g]])) fail("operand 2", dut.xb[g], g);
            end
            uu = dut.ruv[g]; o_1[g] = dut.rp1[g]; o_2[g] = dut.rp2[g]; o_i[g] = uu[53]; o_imm[g] = uu[52:21];
        end
        // ---- decode: which instructions of the block are kept, and what is repaired ----
        if (dut.pk_v) begin
            b_m = dut.pk_m; dv4 = 0; sj = 0; redirx = 0; jr = 0; jt = 0; sc = 0; ty = 1; b_tk = b_m[88];
            for (e = b_m[90:89]; e < 4; e = e + 1) if (!sj) begin
                il = dut.pk_inst[32 * e +: 32]; dd = dut.dd[e]; dv4[e] = 1;
                xx = {b_m[118:91], 2'(e), 2'b00} + {{12{il[31]}}, il[19:12], il[20], il[30:21], 1'b0};
                if (il[6:0] == 7'h6f && !xx[1]) begin
                    sj = 1; sc = e; b_tk = 0;
                    if (!(b_m[88] && b_m[86:85] == e && b_m[84:55] == xx[31:2])) begin redirx = 1; jr = 1; jt = xx[31:2]; ty = (il[11:7] == 1 || il[11:7] == 5) ? 2 : 1; end
                end else if (b_m[88] && b_m[86:85] == e) begin
                    sj = 1; if (dd[64:62] != 2) begin redirx = 1; b_tk = 0; jt = {b_m[118:91], 2'(e)} + 30'd1; end
                end
            end
            if (dut.dval !== dv4) fail("block trimming", dut.dval, dv4);
            if (dut.pk_deq !== (((dut.rrem & ~dut.acc) == 0) && !dut.flush && !rmis)) fail("block taken", dut.pk_deq, !dut.pk_deq);
        end else begin redirx = 0; if (dut.pk_deq !== 0) fail("block taken", 1, 0); end
        // ---- what the fetch stage is told ----
        if (dut.u_fetch.flush !== dut.flush || dut.u_fetch.redir !== (rmis || (redirx && dut.pk_deq))) fail("redirect", dut.u_fetch.redir, !dut.u_fetch.redir);
        if (rmis && !dut.flush) begin
            g = dut.res_tag; b_c = c_m[g]; one = dut.res_tk;
            if (dut.u_fetch.redir_ghr !== (c_ty[g] == 0 ? {b_c[53:45], dut.res_tk} : b_c[54:45])) fail("history repair", dut.u_fetch.redir_ghr, b_c[54:45]);
            if ({dut.u_fetch.redir_rptr, dut.u_fetch.redir_rtop} !== b_c[32:0]) fail("return stack repair", dut.u_fetch.redir_rtop, b_c[29:0]);
            if (dut.u_fetch.redir_typ !== c_ty[g] || dut.u_fetch.redir_link !== c_pc[g] + 30'd1) fail("return stack push", dut.u_fetch.redir_link, c_pc[g] + 1);
        end else if (redirx && dut.pk_deq) begin
            if (dut.u_fetch.redir_pc !== jt) fail("decode redirect", {dut.u_fetch.redir_pc, 2'b00}, {jt, 2'b00});
            if (dut.u_fetch.redir_ghr !== ((b_m[87] && !b_m[88]) ? {b_m[53:45], 1'b0} : b_m[54:45])) fail("history repair", dut.u_fetch.redir_ghr, b_m[54:45]);
            if ({dut.u_fetch.redir_rptr, dut.u_fetch.redir_rtop} !== b_m[32:0]) fail("return stack repair", dut.u_fetch.redir_rtop, b_m[29:0]);
            if (dut.u_fetch.redir_typ !== ty || (jr && dut.u_fetch.redir_link !== {b_m[118:91], sc} + 30'd1)) fail("return stack push", dut.u_fetch.redir_link, {b_m[118:91], sc} + 30'd1);
        end
        if (dut.res_v) begin                    // training
            g = dut.res_tag; b_c = c_m[g];
            if (dut.res_rob !== tagrob[g] || dut.res_bi.typ !== c_ty[g]) fail("resolved branch", {dut.res_rob, 6'd0, dut.res_bi.typ}, {tagrob[g], 6'd0, c_ty[g]});
            if (dut.u_fetch.btb_we !== (rmis && dut.res_tk) && !(redirx && jr && dut.pk_deq)) fail("BTB write", dut.u_fetch.btb_we, rmis);
            if (rmis && dut.res_tk && {dut.u_fetch.btb_pc, dut.u_fetch.btb_typ, dut.u_fetch.btb_tgt} !== {c_pc[g], c_ty[g], dut.res_pc}) fail("BTB entry", dut.u_fetch.btb_pc, c_pc[g]);
            one = c_own[g] ? b_c[34:33] : 1; one = dut.res_tk ? (one == 3 ? 3 : one + 1) : (one == 0 ? 0 : one - 1);
            if (dut.u_fetch.pht_we !== (!dut.res_exc && c_ty[g] == 0 && (dut.res_tk || c_own[g]))) fail("history write", dut.u_fetch.pht_we, !dut.u_fetch.pht_we);
            if (dut.u_fetch.pht_we && {dut.u_fetch.pht_wa, dut.u_fetch.pht_wd} !== {b_c[44:35], one[1:0]}) fail("history entry", {dut.u_fetch.pht_wa, dut.u_fetch.pht_wd}, {b_c[44:35], one[1:0]});
            if (rmis) cv_rest[g] = 1;
        end else if (dut.u_fetch.pht_we) fail("history write", 1, 0);
        if (!rmis && dut.u_fetch.btb_we !== (redirx && jr && dut.pk_deq)) fail("BTB write", dut.u_fetch.btb_we, 0);
        if (!rmis && dut.u_fetch.btb_we && {dut.u_fetch.btb_pc, dut.u_fetch.btb_typ, dut.u_fetch.btb_tgt} !== {b_m[118:91], sc, ty, jt}) fail("BTB entry", dut.u_fetch.btb_pc, {b_m[118:91], sc});
        // ---- the oldest misaligned jump that has executed, for mtval ----
        if (f_bad != 0) begin
            z = -1; for (e = mt - 1; e >= mh; e = e - 1) if (f_bad[e % 64]) z = e % 64;
            if (dut.bx_v !== (z >= 0) || (z >= 0 && dut.bx_tgt !== f_btgt[z])) fail("misaligned target", dut.bx_tgt, z < 0 ? 0 : f_btgt[z]);
        end
        // ---- load/store unit ----
        for (e = lh; e < lt; e = e + 1) chk_mask("load mask", l_rob[e % 16], dut.u_lsu.lm[e % 16], 78 + e % 16);
        for (e = qh; e < qt; e = e + 1) begin
            if (dut.u_lsu.scm[e % 16] !== (e < qc)) fail("store committed", dut.u_lsu.scm, e);
            if (e >= qc) chk_mask("store mask", s_rob[e % 16], sq_m[e % 16], 94 + e % 16);
        end
        l16 = 0; for (e = lh; e < lt; e = e + 1) l16[e % 16] = 1;
        q16 = 0; for (e = qh; e < qt; e = e + 1) q16[e % 16] = 1;
        if (dut.u_lsu.lv !== l16 || dut.u_lsu.sv !== q16) fail("queue flags", {dut.u_lsu.lv, dut.u_lsu.sv}, {l16, q16});
        if (lt - lh == 16) cv_lqs[lh % 16] = 1;
        z = qt; for (e = qt - 1; e >= qh; e = e - 1) if (!s_known[e % 16]) z = e;               // first store without an address
        best = -1;
        for (e = lt - 1; e >= lh; e = e - 1) begin
            g = e % 16; elig = l_known[g] && !l_sent[g] && l_sq[g] <= z && (!l_ad[g][31] || (l_sq[g] == qh && l_rob[g] == 6'(mh)));
            if (elig) best = g;
            // device load kept back only because it is not the oldest: distance in one bit of the ROB index
            rr6 = l_rob[g] ^ 6'(mh);
            if (l_known[g] && !l_sent[g] && l_ad[g][31] && l_sq[g] <= qh && !dut.irq_pend) for (a0 = 0; a0 < 6; a0 = a0 + 1) if (rr6 == 6'd1 << a0) cv_dev[6 * g + a0] = 1;
        end
        if (dut.u_lsu.pick_v !== (best >= 0) || (best >= 0 && dut.u_lsu.pick !== best)) fail("load chosen", {dut.u_lsu.pick_v, dut.u_lsu.pick}, best);
        if (dut.u_lsu.l1v !== p1v) fail("load in the search stage", dut.u_lsu.l1v, p1v);
        kill1 = 0; fb = 0; fdx = 0; xb4 = 0;
        if (p1v) begin
            chk_mask("search stage mask", l_rob[p1], dut.u_lsu.l1m, 110);
            kill1 = dut.flush || (rmis && age(l_rob[p1]) > age(dut.res_rob));
            ea = l_ad[p1]; xb4 = (l_f3[p1][1:0] == 0) ? 4'd1 << ea[1:0] : (l_f3[p1][1:0] == 1) ? 4'd3 << ea[1:0] : 4'd15;
            n = 0; st = -1; ns = 0;
            for (e = qt - 1; e >= qh; e = e - 1) if (s_known[e % 16] && (s_be[e % 16] & xb4) != 0) begin
                g = e % 16; near1 = s_ad[g] ^ ea; near1[1:0] = 0;
                if (e >= l_sq[p1]) begin if (near1 == 0) begin ns = ns + 1; cand = g; end end
                else if (near1 == 0) begin
                    n = n + 1; st = g;
                    for (a0 = 0; a0 < 4; a0 = a0 + 1) if (xb4[a0] && s_be[g][a0] && !fb[a0]) begin fb[a0] = 1; fdx[8 * a0 +: 8] = s_dt[g][8 * a0 +: 8]; end
                end
            end
            for (e = l_sq[p1] - 1; e >= qh; e = e - 1) if (s_known[e % 16] && (s_be[e % 16] & xb4 & ~fb) != 0) begin
                g = e % 16; near1 = s_ad[g] ^ ea; near1[1:0] = 0;
                if (near1 != 0 && (near1 & (near1 - 1)) == 0) for (a0 = 2; a0 < 32; a0 = a0 + 1) if (near1[a0]) cv_near[30 * g + a0 - 2] = 1;
            end
            if (n == 1) cv_fw[st] = 1; if (ns > 0) cv_yng[cand] = 1; if (n > 1) cv_two[st] = 1;
            if (dut.u_lsu.fm !== fb) fail("bytes forwarded", dut.u_lsu.fm, fb);
            for (a0 = 0; a0 < 4; a0 = a0 + 1) if (fb[a0] && dut.u_lsu.fd[8 * a0 +: 8] !== fdx[8 * a0 +: 8]) fail("forwarded data", dut.u_lsu.fd, fdx);
        end
        // one of the two may use a free request register: loads first, unless 12 or more stores are queued
        ok = p1v && !kill1 && fb != xb4 && wt - wh < 8; sj = qh < qc; stp = !dq_v || dq_r;
        if (dut.u_lsu.ld_go !== (stp && ok && !(sj && qt - qh >= 12))) fail("load request", dut.u_lsu.ld_go, !dut.u_lsu.ld_go);
        if (dut.u_lsu.s_deq !== (stp && sj && !(ok && qt - qh < 12))) fail("store request", dut.u_lsu.s_deq, !dut.u_lsu.s_deq);
        if (dut.u_lsu.ld_fwd !== (p1v && !kill1 && fb == xb4 && !dr_v)) fail("load forwarded", dut.u_lsu.ld_fwd, !dut.u_lsu.ld_fwd);
        if (dut.drained !== (qh == qt && !dq_v)) fail("stores drained", dut.drained, qt - qh);
        if (wt - wh == 8) cv_mq8 = 1;
        for (e = wh; e < wt; e = e + 1) begin
            if (dut.u_lsu.mdead[e % 8] !== w_dead[e % 8]) fail("squashed load", dut.u_lsu.mdead, e % 8);
            if (!w_dead[e % 8]) chk_mask("waiting load mask", w_rob[e % 8], dut.u_lsu.mm[e % 8], 111 + e % 8);
        end
        if (dut.l_v !== xw) fail("load result valid", dut.l_v, xw);
        if (xw && (dut.dn_i[5] !== xw_rob || dut.pwa[4] !== f_prd[xw_rob] || dut.l_wr !== f_wr[xw_rob])) fail("load result owner", dut.dn_i[5], xw_rob);
        if (xw && f_wr[xw_rob] && dut.pwd[4] !== xw_d) fail("load result", dut.pwd[4], xw_d);
        // ---- dispatch: exactly as many instructions as the resources allow ----
        stp = dut.flush | rmis | dut.irq_pend | (serial && mt != mh); ac = 0; nr = 0; nw = 0; nl = 0; ns = 0;
        n = (dut.rrem != 0) ? 1 : 0;
        for (e = 0; e < 4; e = e + 1) if (dut.rrem[e] && !stp) begin
            dd = dut.rdec[e]; cls = dd[64:62]; ok = 1; g = -1;
            case (cls)
                0: ;
                1: begin for (a0 = 2; a0 >= 0; a0 = a0 - 1) if (used[(rot + a0) % 3] < 2 && used[(rot + a0) % 3] < free2[(rot + a0) % 3]) g = (rot + a0) % 3; if (g < 0) begin ok = 0; cv_why[0] = 1; end end
                default: begin g = (cls == 4) ? 3 : (cls == 5) ? 4 : 0; if (!(used[g] < 2 && used[g] < free2[g])) begin ok = 0; cv_why[1] = 1; end end
            endcase
            if (mt - mh + nr >= 64) begin ok = 0; cv_why[2] = 1; end
            if (cls == 5 && !dd[61] && lt - lh + nl >= 16) begin ok = 0; cv_why[3] = 1; end
            if (cls == 5 && dd[61] && qt - qh + ns >= 16) begin ok = 0; cv_why[4] = 1; end
            if (cls == 2 && tags == 8'hff) begin ok = 0; cv_why[5] = 1; end
            if (dd[8] && (mt != mh || nr != 0)) begin ok = 0; cv_why[6] = 1; end
            if (dd[7] && (qh != qt || dq_v)) begin ok = 0; cv_why[7] = 1; end
            if (!ok) stp = 1;
            else begin
                ac[e] = 1; rr6 = mt + nr;
                if (g >= 0) begin
                    if (used[g] == 0 ? !(dut.en0[g] && dut.sl0[g] == e) : !(dut.en1[g] && dut.sl1[g] == e)) fail("station chosen", {dut.en1, dut.en0}, g);
                    used[g] = used[g] + 1; if (cls == 1) rot = (rot + 1) % 3;
                    uu = dut.su[e];
                    if (uu !== {dd[64:62], dd[61:58], dd[41], dd[40:9], dd[42], dd[42] ? fl[(fh + nw) % 64] : 7'd0, rr6, uu[6:4], uu[3:0]}) fail("dispatched operation", uu, e);
                    if (dut.sp1[e] !== m_rat[dd[57:53]] || dut.sp2[e] !== m_rat[dd[52:48]]) fail("source registers", {dut.sp1[e], 9'd0, dut.sp2[e]}, {m_rat[dd[57:53]], 9'd0, m_rat[dd[52:48]]});
                end
                f_pc[rr6] = {b_r[118:91], 2'(e)}; f_rd[rr6] = dd[47:43]; f_wr[rr6] = dd[42]; f_fu[rr6] = cls; f_op[rr6] = dd[61:58]; f_ld[rr6] = cls == 5 && !dd[61]; f_st[rr6] = cls == 5 && dd[61]; f_br[rr6] = cls == 2;
                f_old[rr6] = m_rat[dd[47:43]]; f_prd[rr6] = 0; f_done[rr6] = 0; f_bad[rr6] = 0; n_new[nr] = rr6;
                // readiness of the sources at dispatch is checked in the station one clock later
                for (z = 0; z < nr; z = z + 1) if (f_wr[n_new[z]]) begin
                    if (f_rd[n_new[z]] == dd[57:53] && dd[57:53] != 0) cv_dep[4 * z + e] = 1;
                    if (f_rd[n_new[z]] == dd[52:48] && dd[52:48] != 0) cv_dep[12 + 4 * z + e] = 1;
                end
                if (dd[42]) begin
                    np = fl[(fh + nw) % 64]; f_prd[rr6] = np; m_rat[dd[47:43]] = np; nw = nw + 1; renamed[nr] = np;
                    if (dut.snw[e] !== 1 || dut.spn[e] !== np) fail("new register", dut.spn[e], np);
                end else begin renamed[nr] = 0; if (dut.snw[e] !== 0) fail("new register", 1, 0); end
                if (f_ld[rr6]) begin g = (lt + nl) % 16; l_rob[g] = rr6; l_sq[g] = qt + ns; l_known[g] = 0; l_sent[g] = 0; f_q[rr6] = g; nl = nl + 1; end
                if (f_st[rr6]) begin g = (qt + ns) % 16; s_known[g] = 0; s_rob[g] = rr6; f_q[rr6] = g; ns = ns + 1; end
                if (cls == 5) begin uu = dut.su[e]; if (uu[3:0] !== f_q[rr6]) fail("queue slot", uu[3:0], f_q[rr6]); end
                if (cls == 2) begin
                    g = 0; while (tags[g]) g = g + 1;                                           // lowest free checkpoint
                    f_tag[rr6] = g; uu = dut.su[e]; if (uu[6:4] !== g) fail("checkpoint", uu[6:4], g);
                    c_m[g] = b_r; c_pc[g] = f_pc[rr6]; c_tk[g] = b_rtk && b_r[86:85] == e; c_own[g] = b_r[87] && b_r[86:85] == e;
                    c_ty[g] = !dd[61] ? 0 : (dd[47:43] == 1 || dd[47:43] == 5) ? 2 : (dd[47:43] == 0 && (dd[57:53] == 1 || dd[57:53] == 5)) ? 3 : 1;
                end
                nr = nr + 1; if (cls == 2 || dd[8]) stp = 1;
            end
        end
        if (dut.acc !== ac) fail("instructions dispatched", dut.acc, ac);
        if (n == 1 && !dut.flush && !rmis) cv_rn[nr] = 1;
        // ---- completion ports ----
        f_done_n = 0;
        if (dut.dn_v !== 0) for (e = 0; e < 7; e = e + 1) if (dut.dn_v[e]) begin
            rr6 = dut.dn_i[e];
            if (age(rr6) >= mt - mh || f_done[rr6]) fail("completion of nothing", e, rr6);
            f_done_n[e] = 1; f_done_i[e] = rr6;
        end
        // =================================================================================
        // the same clock, applied to the model
        // =================================================================================
        // one divide at a time, from its issue to its result
        if (dut.hold_div !== m_div) fail("divide in progress", dut.hold_div, m_div);
        if (m_div && (dut.flush || (rmis && age(m_drob) > age(dut.res_rob)) || (dut.dn_v[4] && dut.dn_i[4] == m_drob))) m_div = 0;
        uu = dut.iu[3]; if (dut.iv[3] && uu[56]) begin m_drob = uu[12:7]; m_div = !dut.flush && !(rmis && age(m_drob) > age(dut.res_rob)); end
        // which instructions of the block are left
        if (dut.rrem !== m_rrem) fail("instructions left", dut.rrem, m_rrem);
        if (dut.flush || rmis) m_rrem = 0; else if ((m_rrem & ~ac) == 0) m_rrem = dut.pk_v ? dv4 : 0; else m_rrem = m_rrem & ~ac;
        moved = dut.flush | dut.res_v | (nr != 0);
        // =================================================================================
        // results that dependents may count on: ALU pipes at issue, the others when written
        for (g = 0; g < 3; g = g + 1) if (dut.iv[g]) begin uu = dut.iu[g]; if (f_wr[uu[12:7]]) avail[f_prd[uu[12:7]]] = 1; end
        for (g = 4; g < 6; g = g + 1) if (dut.dn_v[g] && f_wr[dut.dn_i[g]] && age(dut.dn_i[g]) < mt - mh) avail[f_prd[dut.dn_i[g]]] = 1;
        for (e = 0; e < 7; e = e + 1) if (f_done_n[e]) f_done[f_done_i[e]] = 1;
        uu = dut.xuv[0];
        if (dut.xv[0] && uu[60:58] == 2 && !dut.flush && !(rmis && age(uu[12:7]) > age(dut.res_rob))) begin
            ea = (uu[57:54] == 8) ? dut.xa[0] + uu[52:21] : uu[52:21]; ea[0] = 0;
            case (uu[57:54]) 0: ok = dut.xa[0] == dut.xb[0]; 1: ok = dut.xa[0] != dut.xb[0]; 4: ok = $signed(dut.xa[0]) < $signed(dut.xb[0]); 5: ok = $signed(dut.xa[0]) >= $signed(dut.xb[0]);
                6: ok = dut.xa[0] < dut.xb[0]; 7: ok = dut.xa[0] >= dut.xb[0]; default: ok = 1; endcase
            if (ok && ea[1]) begin f_bad[uu[12:7]] = 1; f_btgt[uu[12:7]] = ea; end
        end
        // commit
        n = 0; ns = 0; for (e = 0; e < 4; e = e + 1) if (dut.cm_v[e]) begin
            rr6 = mh + n; n = n + 1;
            if (n > mt - mh) fail("commit of nothing", e, 0);
            if (dut.cm_pc[e] !== f_pc[rr6] || dut.cm_wr[e] !== f_wr[rr6] || (f_wr[rr6] && {dut.cm_rd[e], dut.cm_prd[e]} !== {f_rd[rr6], f_prd[rr6]})) fail("committed instruction", {dut.cm_pc[e], 2'b00}, {f_pc[rr6], 2'b00});
            if (f_wr[rr6]) begin m_arat[f_rd[rr6]] = f_prd[rr6]; fl[ft % 64] = f_old[rr6]; ft = ft + 1; end
            if (f_ld[rr6]) lh = lh + 1; if (f_st[rr6]) qc = qc + 1;
        end
        cv_cm[n] = 1;
        // address stage
        uu = dut.xuv[4]; rr6 = uu[12:7]; ea = dut.xa[4] + uu[52:21];
        xgo = dut.xv[4] && !dut.flush && !(rmis && age(rr6) > age(dut.res_rob));
        xms = (uu[55:54] == 1 && ea[0]) || (uu[55:54] == 2 && ea[1:0] != 0);
        if (dut.dn_v[6] !== (xgo && (uu[57] || xms))) fail("address stage done", dut.dn_v[6], xgo);
        if (xgo) begin
            g = f_q[rr6]; xx = dut.xb[4];
            if (uu[57]) begin
                s_known[g] = 1; s_ad[g] = ea; s_be[g] = uu[55:54] == 0 ? 4'd1 << ea[1:0] : uu[55:54] == 1 ? 4'd3 << ea[1:0] : 4'd15; 
                s_dt[g] = uu[55:54] == 0 ? {4{xx[7:0]}} : uu[55:54] == 1 ? {xx[15:0], xx[15:0]} : dut.xb[4];   // on every lane; a misaligned store traps later

            end else begin l_ad[g] = ea; l_f3[g] = uu[56:54]; if (!xms) l_known[g] = 1; end
        end
        // load results: from memory, or complete from the store queue
        xw = 0;
        if (dr_v) begin
            g = wh % 8; wh = wh + 1;
            if (wh > wt) fail("response without a request", 0, 0);
            if (!w_dead[g] && !dut.flush && !(rmis && age(w_rob[g]) > age(dut.res_rob))) begin
                xw = 1; xw_rob = w_rob[g]; e = w_lq[g];
                for (a0 = 0; a0 < 4; a0 = a0 + 1) xx[8 * a0 +: 8] = w_fm[g][a0] ? w_fd[g][8 * a0 +: 8] : dr_d[8 * a0 +: 8];
                xw_d = ext(xx, l_f3[e], l_ad[e][1:0]);
            end
        end
        if (dut.u_lsu.ld_fwd) begin xw = 1; xw_rob = l_rob[p1]; xw_d = ext(fdx, l_f3[p1], l_ad[p1][1:0]); end
        if (dut.u_lsu.ld_go) begin
            g = wt % 8; w_rob[g] = l_rob[p1]; w_dead[g] = 0; w_fm[g] = fb; w_fd[g] = fdx; w_lq[g] = p1; wt = wt + 1;
            rq_la = {l_ad[p1][31:2], 2'b00};
        end
        for (e = wh; e < wt; e = e + 1) if (dut.flush || (rmis && age(w_rob[e % 8]) > age(dut.res_rob))) w_dead[e % 8] = 1;
        if (dut.u_lsu.s_deq) qh = qh + 1;
        if (!p1v || kill1 || dut.u_lsu.ld_go || dut.u_lsu.ld_fwd) begin
            p1v = 0;
            if (best >= 0) begin l_sent[best] = 1; p1 = best; p1v = !dut.flush && !(rmis && age(l_rob[best]) > age(dut.res_rob)); end
        end
        if (dut.res_v) tags[dut.res_tag] = 0;
        mh = mh + n;
        if (dut.flush) begin
            f_bad = 0; mh = 0; mt = 0; lt = lh; qt = qc; fh = ft - 64; m_rat = m_arat; tags = 0; serial = 0; avail = ~96'd0;
        end else if (rmis) begin                // roll back, youngest first
            while (mt > mh && ((mt - 1) & 63) != dut.res_rob) begin
                mt = mt - 1; rr6 = mt; f_bad[rr6] = 0;
                if (f_wr[rr6]) begin m_rat[f_rd[rr6]] = f_old[rr6]; fh = fh - 1; end
                if (f_ld[rr6]) lt = lt - 1; if (f_st[rr6]) qt = qt - 1; if (f_br[rr6]) tags[f_tag[rr6]] = 0;
            end
        end else begin
            if (nr != 0) serial = 0; else if (mt == mh) serial = 0;
            for (e = 0; e < nr; e = e + 1) begin
                rr6 = n_new[e]; if (f_wr[rr6]) avail[f_prd[rr6]] = 0;
                if (f_br[rr6]) begin tags[f_tag[rr6]] = 1; tagrob[f_tag[rr6]] = rr6; end
                if (f_fu[rr6] == 0) f_done[rr6] = 1;
            end
            for (e = 0; e < 4; e = e + 1) if (ac[e]) begin dd = dut.rdec[e]; if (dd[8]) serial = 1; end
            mt = mt + nr; fh = fh + nw; lt = lt + nl; for (e = 0; e < nr; e = e + 1) if (f_st[n_new[e]]) qt = qt + 1;
        end
        if (mt - mh == 64) cv_rob64 = 1;
        if (((dut.rrem & ~dut.acc) == 0)) begin b_r = dut.pk_m; b_rtk = b_tk; end
    end
    reg [63:0] f_bad = 0; reg [31:0] f_btgt [0:63]; reg [15:0] l16, q16; reg m_div = 0; reg [5:0] m_drob; reg [3:0] m_rrem = 0;
    reg [118:0] b_c, b_r; reg b_rtk; reg [6:0] renamed [0:3]; reg [5:0] n_new [0:3], s_rob [0:15]; reg [6:0] f_done_n; reg [6:0][5:0] f_done_i; reg [31:0] rq_la;
    function [31:0] ext(input [31:0] w, input [2:0] f, input [1:0] lo);
        begin
            ext = w >> (8 * lo);
            case (f) 0: ext = ext[7] ? ext | 32'hffffff00 : ext & 32'hff; 1: ext = ext[15] ? ext | 32'hffff0000 : ext & 32'hffff; 4: ext = ext & 32'hff; 5: ext = ext & 32'hffff; default: ; endcase
        end
    endfunction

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
    function [4:0] rr(input integer dummy); begin rr = UG(0) % 16; if (rr == 5) rr = 17; end endfunction     // x5 is a second return address
    task put(input [31:0] w); begin img[gp] = w; gp = gp + 1; end endtask
    task put_li(input [4:0] rd, input [31:0] v);
        reg [31:0] hi;
        begin hi = v + 32'h800; put({hi[31:12], rd, 7'h37}); put(r_i(7'h13, 0, rd, rd, v)); end
    endtask
    reg [31:0] corner [0:7];
    integer exc_on, mem_heavy, md_heavy, ctr_heavy = 0;

    task put_mem;
        reg [2:0] f; reg [4:0] bs; integer of, st;
        begin
            st = UG(0) % 2; bs = (UG(0) % 3 == 0) ? 26 : 27;
            f = UG(0) % 3; if (!st && f < 2 && UG(0) % 2) f = f + 4;
            of = UG(0) % (UG(0) % 4 == 0 ? 256 : 24);
            if (!(exc_on && UG(0) % 40 == 0)) of = of & ~((1 << f[1:0]) - 1);
            if (st) put(r_s(f, bs, rr(0), of)); else put(r_i(7'h03, f, rr(0), bs, of));
        end
    endtask

    task put_op;                                // one straight-line operation
        integer t; reg [2:0] f; reg [6:0] f7;
        begin
            t = UG(0) % 100; f = UG(0);
            if (ctr_heavy && t < 6) put({UG(0) % 2 ? 12'hb02 : 12'hb82, rr(0), 3'd1, rr(0), 7'h73});    // counter writes, for the resets
            else if (mem_heavy && t < 50) put_mem;
            else if (md_heavy && t < 40) put({7'd1, rr(0), rr(0), f, rr(0), 7'h33});
            else if (t < 60) begin f7 = (f == 0 || f == 5) && UG(0) % 2 ? 7'h20 : 0; put({f7, rr(0), rr(0), f, rr(0), 7'h33}); end
            else if (t < 78) begin
                if (f == 1) put({7'd0, 5'(UG(0)), rr(0), f, rr(0), 7'h13});
                else if (f == 5) put({1'b0, 1'(UG(0)), 5'd0, 5'(UG(0)), rr(0), f, rr(0), 7'h13});
                else put(r_i(7'h13, f, rr(0), rr(0), UG(0)));
            end
            else if (t < 82) put({20'(UG(0)), rr(0), 1'(UG(0)) ? 7'h37 : 7'h17});
            else if (t < 90) put_mem;
            else if (t < 94) put({7'd1, rr(0), rr(0), f, rr(0), 7'h33});
            else if (t < 95) put(r_i(7'h03, 2, rr(0), 28, 0));                  // device read with side effect
            else if (t < 96) put(r_s(2, 28, rr(0), 4));                         // output port
            else if (t < 97) put(r_i(7'h03, 5, rr(0), 28, (UG(0) % 2) * 2)); // sub-word device read
            else if (exc_on) put_odd;
            else put(32'h13);
        end
    endtask

    task put_odd;                               // system instructions and exceptions
        integer t; reg [11:0] cn;
        begin
            t = UG(0) % 16;
            case (t)
                0: put(32'h73);
                1: put(32'h100073);
                2: put(32'h0ff0000f);
                3: put(32'h100f);
                4: put(32'h10500073);
                5: put(UG(0) & 32'hffffff80 | 7'h5b);                        // custom opcode: illegal
                6: put({12'h300, 5'd8, 3'd6 + 3'(UG(0) % 2), rr(0), 7'h73}); // MIE on/off
                7: put({12'h300, 5'd8, 3'd6, rr(0), 7'h73});
                8: put(r_j(rr(0), 6));                                          // misaligned jump
                9: put(r_b(UG(0) % 2, rr(0), rr(0), 10));                    // misaligned branch, if taken
                10: begin put(r_i(7'h67, 0, 1, 0, 14)); end                     // JALR to a misaligned absolute address
                default: begin
                    case (UG(0) % 13)
                        0, 1, 2: cn = 12'h340;
                        3: cn = 12'h343; 4: cn = 12'h342; 5: cn = 12'hb00; 6: cn = 12'hb02; 7: cn = 12'h344;
                        8: cn = 12'hc02; 9: cn = 12'h301; 10: cn = 12'h7c0; 11: cn = 12'h341; 12: cn = 12'hb82;
                    endcase
                    // any of the six CSR forms
                    put({cn, rr(0), 3'(1 + UG(0) % 3 + 4 * (UG(0) % 2)), rr(0), 7'h73});
                end
            endcase
        end
    endtask

    integer leaf [0:3], near_b = 0;
    task gen_random(input integer vect);
        integer i, j, n, blk, t, patch, top, save; reg [31:0] hi, dptr; reg [4:0] r1, r2;
        begin
            for (i = 0; i < MW; i = i + 1) img[i] = UG(0); near_b = UG(0) % 29;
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
                for (i = UG(0) % 8; i >= 0; i = i - 1) put({7'd0, rr(0), 5'(2 + UG(0) % 3), 3'(UG(0) % 2 ? 4 : 0), 5'(6 + UG(0) % 10), 7'h33});
                put(r_i(7'h67, 0, 0, j[0] ? 5 : 1, 0));
            end
            // start-up code
            gp = 160;
            put_li(28, DEV); dptr = 32'h3000 + (UG(0) % 8) * 4; put_li(27, dptr); put(r_i(7'h13, 0, 26, 27, 4 * (UG(0) % 4)));
            put_li(30, 256 + vect); put({12'h305, 5'd30, 3'd1, 5'd0, 7'h73});
            for (i = 1; i < 26; i = i + 1) put_li(i, UG(0) % 2 ? corner[UG(0) % 8] : UG(0));
            put_li(29, 0); put_li(31, 0);
            put_li(30, 32'h888); put({12'h304, 5'd30, 3'd1, 5'd0, 7'h73}); put({12'h300, 5'd8, 3'd6, 5'd0, 7'h73});
            if (ctr_heavy) begin                                            // for the resets: every kind of state soon after the start
                put({12'h340, 5'd27, 3'd1, 5'd0, 7'h73}); put({12'h343, 5'd27, 3'd1, 5'd0, 7'h73}); put({12'h342, 5'd29, 3'd2, 5'd0, 7'h73});
                for (j = 0; j < 4; j = j + 1) begin
                    put({7'd1, rr(0), rr(0), 3'd4, 5'd15, 7'h33});
                    for (i = 0; i < (j == 2 ? 70 : j == 3 ? 40 : 20); i = i + 1) case (j)
                        0: put(r_i(7'h03, 2, rr(0), 27, 4 * i)); 1: put(r_s(2, 27, rr(0), 4 * i)); 2: put(r_i(7'h13, 0, 5'(6 + i % 8), 0, i)); default: put(r_i(7'h13, 0, 5'(6 + i % 8), 15, i));
                    endcase
                    put({j[0] ? 12'hb02 : 12'hb82, rr(0), 3'd1, rr(0), 7'h73}); put(r_j(1, 4 * (leaf[0] - gp)));
                end
            end
            // body
            for (blk = 0; blk < NBLK; blk = blk + 1) begin
                t = UG(0) % 10; n = 1 + UG(0) % 12;
                if (t < 3) begin                                                // counted loop with a forward branch inside
                    put(r_i(7'h13, 0, 29, 0, 2 + UG(0) % 14)); top = gp;
                    for (i = 0; i < n; i = i + 1) put_op;
                    patch = gp; put(0); j = UG(0) % 5;
                    for (i = 0; i < j; i = i + 1) put_op;
                    img[patch] = r_b(UG(0) % 2 ? 4 + UG(0) % 4 : UG(0) % 2, rr(0), rr(0), 4 * (gp - patch));
                    put_op;
                    put(r_i(7'h13, 0, 29, 29, -1)); put(r_b(1, 29, 0, 4 * (top - gp)));
                end else if (t < 7) begin                                       // forward branch or jump
                    for (i = 0; i < n; i = i + 1) put_op;
                    patch = gp; put(0); j = UG(0) % 9;
                    for (i = 0; i < j; i = i + 1) put_op;
                    img[patch] = UG(0) % 4 ? r_b(UG(0) % 2 ? 4 + UG(0) % 4 : UG(0) % 2, rr(0), rr(0), 4 * (gp - patch)) : r_j(rr(0), 4 * (gp - patch));
                end else if (t < 8) begin                                       // leaf call, direct or through a register
                    put_op; j = UG(0) % 4;
                    if (UG(0) % 2) begin                                           // JALR to the next instruction: any pair of link and address registers
                        case (UG(0) % 3) 0: r1 = 16; 1: r1 = 1; default: r1 = 5; endcase
                        case (UG(0) % 4) 0: r2 = 0; 1: r2 = 17; 2: r2 = 1; default: r2 = 5; endcase
                        hi = 4 * gp + 12; put({hi[31:12] + 20'(hi[11]), r1, 7'h37}); put(r_i(7'h13, 0, r1, r1, hi)); put(r_i(7'h67, 0, r2, r1, 0));
                    end
                    // through x1 or x5; the program repeats every 16 KB, so any upper address bits lead to the same code
                    if (UG(0) % 3 == 0) put(r_j(j[0] ? 5 : 1, 4 * (leaf[j] - gp)));
                    else begin
                        case (UG(0) % 4) 0: hi = 0; 1: hi = UG(0); default: hi = 32'd1 << (14 + UG(0) % 18); endcase
                        put_li(16, (hi & 32'hffffc000) + 4 * leaf[j]); put(r_i(7'h67, 0, j[0] ? 5 : 1, 16, 0));
                    end
                end else if (UG(0) % 4 != 0) begin                                 // the other pointer: one address bit away, then stores and loads through both
                    near_b = (near_b + 1) % 29; if (near_b == 11) near_b = 12;     // bit 13 would be the program
                    put_li(26, dptr ^ (32'd4 << near_b));
                    for (i = 0; i < n; i = i + 1) put_mem;
                end else begin                                                  // burst: fills the queues behind a slow divide
                    put({7'd1, rr(0), rr(0), 3'd4, 5'd15, 7'h33});
                    save = mem_heavy; mem_heavy = 1;
                    if (UG(0) % 2) for (i = 0; i < 4; i = i + 1) begin             // a slow branch, memory operations, a fast branch
                        put(r_b(1, 15, 15, 8)); for (j = 0; j < 4; j = j + 1) put_mem;
                        put(r_b(UG(0) % 2, rr(0), rr(0), 8)); put_mem;
                    end
                    else if (UG(0) % 3 == 0) for (i = 0; i < 20; i = i + 1) put(r_i(7'h03, 2, rr(0), 27, 4 * (UG(0) % 8)));
                    else if (UG(0) % 2) for (i = 0; i < 24; i = i + 1) put(UG(0) % 2 ? r_s(2, 27, rr(0), 4 * (UG(0) % 4)) : r_i(7'h13, 0, rr(0), rr(0), i));
                    else for (i = 0; i < 12; i = i + 1) begin put(r_b(1, 15, 15, 4 * (12 - i) * 2)); put_op; end
                    mem_heavy = save;
                end
            end
            put(r_s(2, 28, 0, 12)); put(r_j(0, 0));
            if (gp > 2000) fail("generated program too long", gp, 2000);
        end
    endtask

    // =====================================================================================
    // resets: every register of the reset lists is compared one clock after the reset
    // =====================================================================================
    localparam int NR = 70;
    // what each register would hold after the next edge without the reset differs from its reset value
    function [NR-1:0] away(input integer dummy);
        reg [60:0] u3, u0;
        begin
            u3 = dut.xuv[3]; u0 = dut.xuv[0];
            away = {&dut.u_lsu.sv, &dut.u_lsu.lv, dut.rob_cnt == 64,
                    dut.icnt != 0, dut.bx_v, dut.x_br & ~dut.x_kill, dut.ser_q & ~dut.rob_empty, dut.rr != 0, dut.fl_tail != 64, dut.fl_head != 0, dut.rob_tail != 0, dut.rob_head != 0, dut.arat[1] != 1, dut.rat[1] != 1,
                    dut.u_csr.we && (dut.x0u.imm[11:0] == 12'hb02 || dut.x0u.imm[11:0] == 12'hb82), dut.u_csr.minstret != 0, dut.u_csr.mcycle != 0, dut.u_csr.mc_code != 0, dut.u_csr.mc_irq, dut.u_csr.mtval != 0, dut.u_csr.mscratch != 0,
                    dut.u_csr.mepc != 0, dut.u_csr.tvm, dut.u_csr.tvec != 0, irq != 0, dut.u_csr.ie != 0, dut.u_csr.mpie & ~dut.flush, dut.u_csr.mie & ~dut.flush,
                    dut.u_lsu.rs_ok | dut.u_lsu.ld_fwd, dut.u_lsu.mq_tail != 0, dut.u_lsu.mq_head != 0, dut.u_lsu.ld_go | dut.u_lsu.s_deq, dut.u_lsu.pick_en & ~dut.flush,
                    dut.u_lsu.sq_cptr != 0, dut.sq_tail != 0, dut.sq_head != 0, dut.lq_tail != 0, dut.lq_head != 0, dut.nst != 0, dut.nld != 0,
                    dut.u_md.dv & ~dut.u_md.d_done, dut.u_md.v1 & ~dut.flush, dut.u_md.x_go & ~u3[56], dut.rv & {5{~dut.flush & ~(dut.res_v & dut.res_mis)}}, dut.iv & {5{~dut.flush & ~(dut.res_v & dut.res_mis)}}, (&dut.fr1) == 0,
                    |dut.bmask, |dut.busy[31:1], dut.rrem != 0 && dut.acc == 0 && !dut.flush, dut.u_fetch.drop > 1, dut.u_fetch.outs > 1, dut.u_fetch.qde != 0, dut.u_fetch.qfl != 0, dut.u_fetch.qal != 0,
                    dut.u_fetch.ras[7:1] != 0, dut.u_fetch.rptr != 0, dut.u_fetch.ghr != 0, dut.u_fetch.pc != 0, dut.res_v, dut.nrob != 0, dut.u_md.x_go & u3[56], |dut.pwe};
        end
    endfunction
    function integer bits(input [NR-1:0] v); integer q; begin bits = 0; for (q = 0; q < NR; q = q + 1) if (v[q]) bits = bits + 1; end endfunction
    task chk_reset;
        integer q;
        begin
            if (dut.icnt !== 0 || dut.u_fetch.pc !== 0 || dut.u_fetch.ghr !== 0 || dut.u_fetch.rptr !== 0 || dut.u_fetch.ras !== 0) fail("reset: fetch", dut.u_fetch.pc, 0);
            if ({dut.u_fetch.qal, dut.u_fetch.qfl, dut.u_fetch.qde, dut.u_fetch.outs, dut.u_fetch.drop} !== 0) fail("reset: fetch queue", {dut.u_fetch.qal, dut.u_fetch.qfl, dut.u_fetch.qde, dut.u_fetch.outs, dut.u_fetch.drop}, 0);
            if (dut.rrem !== 0 || dut.busy !== 0 || dut.bmask !== 0 || dut.ser_q !== 0 || dut.rr !== 0) fail("reset: rename", {dut.rrem, dut.bmask, dut.ser_q, dut.rr}, 0);
            if ({dut.rob_head, dut.rob_tail, dut.fl_head} !== 0 || dut.fl_tail !== 64) fail("reset: pointers", {dut.rob_head, dut.rob_tail, dut.fl_head, dut.fl_tail}, 64);
            for (q = 0; q < 32; q = q + 1) if (dut.rat[q] !== q || dut.arat[q] !== q) fail("reset: map tables", {dut.rat[q], 9'd0, dut.arat[q]}, q);
            if (rs_v !== 0 || dut.rv !== 0 || dut.xv !== 0 || dut.res_v !== 0 || dut.bx_v !== 0) fail("reset: issue", {dut.rv, dut.xv, dut.res_v, dut.bx_v}, 0);
            if ({dut.u_md.v1, dut.u_md.v2, dut.u_md.dv} !== 0) fail("reset: multiply/divide", {dut.u_md.v1, dut.u_md.v2, dut.u_md.dv}, 0);
            if ({dut.u_lsu.lv, dut.u_lsu.sv} !== 0 || {dut.lq_head, dut.lq_tail, dut.sq_head, dut.sq_tail, dut.u_lsu.sq_cptr} !== 0) fail("reset: load/store queues", {dut.u_lsu.lv, dut.u_lsu.sv}, 0);
            if ({dut.u_lsu.l1v, dq_v, dut.u_lsu.mq_head, dut.u_lsu.mq_tail, dut.l_v} !== 0) fail("reset: memory requests", {dut.u_lsu.l1v, dq_v, dut.u_lsu.mq_head, dut.u_lsu.mq_tail, dut.l_v}, 0);
            if ({dut.u_csr.mie, dut.u_csr.mpie, dut.u_csr.ie, dut.u_csr.ip, dut.u_csr.tvec, dut.u_csr.tvm, dut.u_csr.mepc, dut.u_csr.mscratch, dut.u_csr.mtval, dut.u_csr.mc_irq, dut.u_csr.mc_code,
                 dut.u_csr.mcycle, dut.u_csr.minstret, dut.u_csr.ihold} !== 0) fail("reset: CSRs", dut.u_csr.mscratch, 0);
        end
    endtask

    // =====================================================================================
    // last part: two programs aimed at rare coincidences, behind everything else (parameter PARTS, bit 4)
    // =====================================================================================
    reg aim = 0; reg [7:0] a_oh, a_grpw = 0; reg a_mis, a_ok; integer ai, aj, ak; reg [29:0] a_d; reg [15:0] a_lv, a_sv; reg [7:0] a_m;
    reg [127:0] av_lq = 0, av_sq = 0; reg [63:0] av_mq = 0; reg [7:0] av_l1 = 0, av_l1c = 0, av_grp = 0, av_mqf = 0, av_bx = 0; reg [39:0] av_wk = 0; reg [15:0] av_mg = 0; reg [29:0] av_jal = 0, av_jalr = 0;
    always @(negedge clk) if (aim && !rst && !dut.init) begin
        a_oh = dut.res_v ? 8'd1 << dut.res_tag : 0; a_mis = dut.res_v & dut.res_mis & ~dut.flush; a_ok = dut.res_v & ~dut.res_mis & ~dut.flush;
        a_lv = dut.u_lsu.lv; a_sv = dut.u_lsu.sv & ~dut.u_lsu.scm;
        // squashed by checkpoint t: every place of the load queue, the store queue and the waiting loads, and the search stage
        if (a_mis) for (ai = 0; ai < 16; ai = ai + 1) for (aj = 0; aj < 8; aj = aj + 1) if (a_oh[aj]) begin
            a_m = dut.u_lsu.lm[ai]; if (a_lv[ai] && a_m[aj]) av_lq[8 * ai + aj] = 1;
            a_m = sq_m[ai]; if (a_sv[ai] && a_m[aj]) av_sq[8 * ai + aj] = 1;
            a_m = dut.u_lsu.mm[ai % 8]; if (ai < 8 && ((ai - wh) & 7) < wt - wh && !dut.u_lsu.mdead[ai % 8] && a_m[aj]) av_mq[8 * ai + aj] = 1;
        end
        if (a_mis && dut.u_lsu.l1v) av_l1 = av_l1 | (dut.u_lsu.l1m & a_oh);
        // branch confirmed while a load that depends on it is held in the search stage
        if (a_ok && dut.u_lsu.l1v && !dut.u_lsu.l1free) av_l1c = av_l1c | (dut.u_lsu.l1m & a_oh);
        if (dut.u_lsu.ld_go && dut.u_lsu.l1f3 == 2) av_mg[dut.u_lsu.fm] = 1;                // word merged from store queue and memory
        // waiting loads squashed by a trap
        if (dut.flush) for (ai = 0; ai < 8; ai = ai + 1) if (((ai - wh) & 7) < wt - wh && !dut.u_lsu.mdead[ai]) av_mqf[ai] = 1;
        // branch confirmed while a younger misaligned jump waits to trap
        if (a_ok && dut.bx_v) av_bx = av_bx | (dut.bx_m & a_oh);
        // map restored from a checkpoint whose own group had renamed registers
        if (a_mis) av_grp = av_grp | (a_grpw & a_oh);
        if (dut.ckpt) a_grpw[dut.btag] = dut.snw != 0;
        // operand produced by port k in the clock in which the instruction in place i is dispatched
        for (ai = 0; ai < 4; ai = ai + 1) if (dut.acc[ai]) for (ak = 0; ak < 5; ak = ak + 1) if (dut.wk_v[ak]) begin
            if (dut.wk_t[ak] == dut.sp1[ai] && dut.busy[dut.sp1[ai]]) av_wk[10 * ai + ak] = 1;
            if (dut.wk_t[ak] == dut.sp2[ai] && dut.busy[dut.sp2[ai]]) av_wk[10 * ai + 5 + ak] = 1;
        end
        // predicted and real target differ in one bit: JAL, found by decode; JALR, found by the branch unit
        if (dut.dr_go && dut.dr_jal && dut.pk_m[88] && dut.pk_m[86:85] == dut.djs) begin a_d = dut.pk_m[84:55] ^ dut.dr_pc; if ((a_d & (a_d - 1)) == 0) av_jal = av_jal | a_d; end
        if (a_mis && dut.res_tk && dut.res_bi.ptk && dut.res_bi.typ == 2) begin a_d = dut.res_bi.ptgt ^ dut.res_pc; if ((a_d & (a_d - 1)) == 0) av_jalr = av_jalr | a_d; end
    end
    // branch mask kept with the target of the oldest misaligned jump
    always @(negedge clk) begin #1; if (aim && !rst && !dut.init && dut.bx_v === 1'b1 && dut.bx_m !== expm[dut.bx_rob]) fail("misaligned target mask", dut.bx_m, expm[dut.bx_rob]); end

    localparam int AT = 2944, AS = 2052;        // words: common target of the jumps under test (and its 12 one-bit neighbours); the 30 jumps
    task put_align; while (gp % 4 != 0) put(32'h13); endtask
    task put_mul(input [4:0] rd, a, b); put({7'd1, b, a, 3'd0, rd, 7'h33}); endtask
    task put_wait; put({12'h340, 5'd0, 3'd2, 5'd13, 7'h73}); endtask         // CSR read: waits until everything older has left the ROB
    task aim_start;
        integer q;
        begin
            for (q = 0; q < MW; q = q + 1) img[q] = UG(0);
            gp = 0; put(r_j(0, 4 * 1024));
            gp = 64; put({12'h341, 5'd0, 3'd2, 5'd30, 7'h73}); put(r_i(7'h13, 0, 30, 30, 4)); put({12'h341, 5'd30, 3'd1, 5'd0, 7'h73}); put(32'h30200073);  // handler: continue behind the trap
            gp = 1024; put_li(28, DEV); put_li(27, 32'h3000); put_li(30, 256); put({12'h305, 5'd30, 3'd1, 5'd0, 7'h73});
            for (q = 1; q < 26; q = q + 1) put_li(q, UG(0) | 1);
        end
    endtask
    task aim_end; begin put(r_s(2, 28, 0, 12)); put(r_j(0, 0)); if (gp > AS) fail("aimed program too long", gp, AS); end endtask
    task aim_pass(input integer how);           // how 0: as they are, 1: put the JALRs in place, 2: the JALs; then run through all 30
        integer q;
        begin
            if (how != 0) begin
                for (q = 0; q < 30; q = q + 1) begin
                    if (how == 2) put(r_i(7'h03, 2, 19, 27, 256 + 4 * q));
                    put(r_s(2, 20, how == 2 ? 19 : 22, 16 * q));
                end
                put(32'h100f);
            end
            put_li(21, 4 * (gp + 3)); put(r_j(0, 4 * (AS - gp)));
        end
    endtask
    reg kind [0:89];
    function [4:0] src(input integer q);        // a register that is produced in the clock in which block q is dispatched
        begin
            src = 14 + (4 * q + 7 - UG(0) % 4) % 8;                                             // ALU operation of the block before
            if (q >= 5 && UG(0) % 2) if (kind[q - 5]) src = 1 + (q - 5) % 12;
            if (q >= 8 && UG(0) % 2) if (!kind[q - 8]) src = 1 + (q - 8) % 12;
        end
    endfunction
    task gen_aim0;                              // ideal memory: wake-up at dispatch, link registers, stale predicted targets
        integer q, e0; reg [4:0] s1, s2;
        begin
            aim_start;
            // JALR to the next instruction, all pairs of address and link register
            for (q = 0; q < 12; q = q + 1) begin
                s1 = (q % 3 == 0) ? 16 : (q % 3 == 1) ? 1 : 5; s2 = (q / 3 == 0) ? 0 : (q / 3 == 1) ? 17 : (q / 3 == 2) ? 1 : 5;
                put_li(s1, 4 * gp + 12); put(r_i(7'h67, 0, s2, s1, 0));
            end
            // a load of a word, bytes of which are still in the store queue: every set of bytes
            for (q = 1; q < 15; q = q + 1) begin
                put_mul(13, 13, 24);                            // keeps the stores from leaving first
                for (e0 = 0; e0 < 4; e0 = e0 + 1) if (q[e0]) put(r_s(0, 27, 5'(1 + (q + 3 * e0) % 12), 4 * q + e0));
                put(r_i(7'h03, 2, 14, 27, 4 * q));
            end
            // each block: one multiply or load in turn, and three ALU operations that read what earlier blocks produce
            put_align; put_wait; put_align;
            for (q = 0; q < 90; q = q + 1) begin
                kind[q] = UG(0);                                // 1: multiply, result 5 clocks after dispatch; 0: load, 8 clocks
                for (e0 = 0; e0 < 4; e0 = e0 + 1)
                    if (e0 == q % 4) begin if (kind[q]) put_mul(1 + q % 12, 24, 25); else put(r_i(7'h03, 2, 1 + q % 12, 27, 4 * (UG(0) % 16))); end
                    else begin s1 = src(q); s2 = src(q); put({7'd0, s2, s1, 3'd4, 5'(14 + (4 * q + e0) % 8), 7'h33}); end
            end
            // 30 jumps, each in a block of its own; the predictor keeps the target of what stood there before
            put_li(20, 4 * AS + 12); put_li(22, r_i(7'h67, 0, 1, 16, 0));
            while ((gp / 4) % 64 != 25) put(32'h13);    // the jumps between the passes must not share a BTB entry with the 30
            aim_pass(0); aim_pass(1); aim_pass(2);
            aim_end;
            for (q = 0; q < 30; q = q + 1) begin
                gp = AS + 4 * q; put(32'h13); put_li(16, (4 * AT) ^ (32'd4 << q)); put(r_j(1, 4 * (AT - gp)));
                img[3072 + 64 + q] = img[gp - 1];
                if (q < 12) img[AT ^ (1 << q)] = r_i(7'h67, 0, 0, 1, 0);        // return; the program repeats every 16 KB: higher bits lead to the same word
            end
            img[AT] = r_i(7'h67, 0, 0, 1, 0); img[AS + 120] = r_i(7'h67, 0, 0, 21, 0);
        end
    endtask
    task gen_aim1;                              // data latency 20: squash and confirm by every checkpoint in every place
        integer q, t, v;
        begin
            aim_start;
            for (t = 0; t < 8; t = t + 1) for (v = 0; v < 2; v = v + 1) begin
                // t branches wait for a divide; the next one, with renames in its group, is mispredicted before them
                put_wait; put({7'd1, 5'd25, 5'd24, 3'd4, 5'd15, 7'h33}); put_li(14, 1); for (q = 0; q < 5; q = q + 1) put_mul(14, 14, 24);
                for (q = 0; q < t; q = q + 1) put(r_b(1, 15, 15, 8));
                put_align; put(r_i(7'h13, 0, 6, 7, t)); put(r_i(7'h13, 0, 7, 6, v)); put(r_b(0, 14, 14, 4 * 17));
                for (q = 0; q < 16; q = q + 1) put(v ? r_s(2, 27, 5'(1 + q % 12), 4 * q) : r_i(7'h03, 2, 5'(1 + q % 12), 27, 4 * q));
                put(r_i(7'h13, 0, 8, 6, 1));
            end
            // eight loads wait for memory when the trap in front of them is taken
            put_wait; put_li(14, 1); for (q = 0; q < 4; q = q + 1) put_mul(14, 14, 24);
            put(32'h73); for (q = 0; q < 8; q = q + 1) put(r_i(7'h03, 2, 5'(1 + q), 27, 4 * q));
            // eight branches confirmed while the ninth load is held in the search stage
            for (v = 1; v < 5; v = v + 1) begin
                put_wait; put_li(14, 1); for (q = 0; q < v; q = q + 1) put_mul(14, 14, 24);
                for (q = 0; q < 8; q = q + 1) put(r_i(7'h03, 2, 5'(1 + q), 27, 4 * q));
                for (q = 0; q < 8; q = q + 1) put(r_b(1, 14, 14, 8));
                put(r_i(7'h03, 2, 9, 27, 32)); put(r_i(7'h03, 2, 10, 27, 36));
            end
            // seven branches confirmed while a younger misaligned jump waits to trap: checkpoints 0 to 6, then 1 to 7
            for (v = 0; v < 2; v = v + 1) begin
                put_wait; put_li(12, 1); put_li(14, 1); put_mul(12, 12, 24); put_mul(12, 12, 24); for (q = 0; q < 6; q = q + 1) put_mul(14, 14, 24);
                if (v) put(r_b(1, 12, 12, 8));                  // confirmed first, its checkpoint is free for the jump
                for (q = 0; q < 7; q = q + 1) put(r_b(1, 14, 14, 8));
                put(r_j(0, 6)); put(32'h13);
            end
            aim_end;
        end
    endtask
    task run_aim;
        begin
            run = 1; aim = 1; phase = "aimed"; exp_n = 0; sd_m = 44 + 1000 * SEED; sd_i = 55 + 1000 * SEED; sd_g = 66 + 1000 * SEED;
            for (prog = 0; prog < 2; prog = prog + 1) begin
                if (prog == 0) gen_aim0; else gen_aim1;
                mode = prog ? 4 : 0; start_prog(0); finish_prog(20000);
                $display("aimed %0d mode %0d: %0d instructions, %0d cycles", prog, mode, ncommit - n0, cyc - t0);
            end
            run = 0; aim = 0;
            $display("aimed: squashed by checkpoint and place: loads %0d of 128, stores %0d of 128, waiting loads %0d of 64, search stage %b, map with renames in the group %b", $countones(av_lq), $countones(av_sq), $countones(av_mq), av_l1, av_grp);
            $display("aimed: confirmed with a load held %b, with a misaligned jump waiting %b; waiting loads dropped by a trap %b; woken at dispatch by place and port %h; one-bit target differences JAL %h JALR %h; bytes merged %h", av_l1c, av_bx, av_mqf, av_wk, av_jal, av_jalr, av_mg);
            if (!(&av_lq & &av_sq & &av_mq & &av_l1 & &av_grp & &av_l1c & &av_bx & &av_mqf & &av_wk & &av_jal & &av_jalr & &av_mg[14:0])) begin errors = errors + 1; $display("ERROR coverage: aimed programs"); end
        end
    endtask

    // =====================================================================================
    // hand-over part, behind the aimed programs: a branch is confirmed, or squashes, in the clock in which something that depends
    // on it moves to its next stage and takes its branch mask along (parameter PARTS, bit 5)
    // =====================================================================================
    reg hz = 0; reg [7:0] h_oh, h_t; reg h_c, h_k; integer hi, hp; reg [60:0] h_u;
    reg [4:0][7:0] hc_i = 0, hk_i = 0, hc_r = 0, hk_r = 0;                          // issue to read, read to execute, by pipe
    reg [7:0] hc_d = 0, hk_d = 0, hk_m = 0, hk_1 = 0, hk_v = 0, hk_a = 0, hk_b = 0; // execute to divider; squashed: divide, multiply in execute, in its second stage, divide under way, store in the address stage, branch
    reg [7:0] hc_x = 0, hk_x = 0, hc_p = 0, hk_p = 0, hk_s = 0;                     // misaligned jump recorded, recorded one squashed; load chosen; response arrives
    reg [7:0][7:0] hc_w = 0, hc_t = 0, hk_t = 0;                                    // search stage to waiting loads, by place; mask of a new checkpoint; checkpoint squashed
    always @(negedge clk) if (hz && !rst && !dut.init && dut.res_v && !dut.flush) begin
        h_oh = 8'd1 << dut.res_tag; h_c = !dut.res_mis; h_k = dut.res_mis;
        for (hi = 0; hi < 5; hi = hi + 1) begin
            h_t = dut.im[hi] & h_oh;  if (dut.iv[hi]) begin if (h_c) hc_i[hi] = hc_i[hi] | h_t; else hk_i[hi] = hk_i[hi] | h_t; end
            h_t = dut.rmk[hi] & h_oh; if (dut.rv[hi]) begin if (h_c) hc_r[hi] = hc_r[hi] | h_t; else hk_r[hi] = hk_r[hi] | h_t; end
        end
        h_t = dut.xm[3] & h_oh; h_u = dut.xuv[3];
        if (dut.xv[3]) begin if (h_c && h_u[56]) hc_d = hc_d | h_t; if (h_k && h_u[56]) hk_d = hk_d | h_t; if (h_k && !h_u[56]) hk_m = hk_m | h_t; end
        if (h_k && dut.u_md.v1) hk_1 = hk_1 | (dut.u_md.m1 & h_oh);
        if (h_k && dut.u_md.dv) hk_v = hk_v | (dut.u_md.dm & h_oh);
        h_u = dut.xuv[4]; if (h_k && dut.xv[4] && h_u[57]) hk_a = hk_a | (dut.xm[4] & h_oh);
        h_t = dut.xm[0] & h_oh; if (dut.x_br) begin if (h_k) hk_b = hk_b | h_t; if (h_c && dut.b_exc) hc_x = hc_x | h_t; end
        if (h_k && dut.bx_v) hk_x = hk_x | (dut.bx_m & h_oh);
        h_t = dut.u_lsu.pm & h_oh; if (dut.u_lsu.pick_en) begin if (h_c) hc_p = hc_p | h_t; else hk_p = hk_p | h_t; end
        if (h_c && dut.u_lsu.ld_go) hc_w[dut.u_lsu.mq_tail[2:0]] = hc_w[dut.u_lsu.mq_tail[2:0]] | (dut.u_lsu.l1m & h_oh);
        if (h_k && dr_v && !dut.u_lsu.mdead[dut.u_lsu.mq_head[2:0]]) hk_s = hk_s | (dut.u_lsu.mhm & h_oh);
        if (h_c && dut.ckpt) hc_t[dut.btag] = hc_t[dut.btag] | (dut.bmask & h_oh);
        if (h_k) for (hi = 0; hi < 8; hi = hi + 1) if (dut.bmask[hi]) hk_t[hi] = hk_t[hi] | (dut.bt_mask[hi] & h_oh);
    end
    reg [7:0] hc_l = 0, hc_s = 0; reg [4:0][7:0] hc_e = 0;                          // dispatched into the load queue, the store queue, each station
    reg [127:0] hh_l = 0, hh_s = 0; reg [63:0] hh_w = 0, hh_t = 0; reg [7:0] hh_d = 0;  // masks held: loads, stores, waiting loads, checkpoints, divide
    always @(negedge clk) if (hz && !rst && !dut.init && dut.res_v && !dut.res_mis && !dut.flush) begin
        h_t = dut.bmask & (8'd1 << dut.res_tag);
        if (dut.nld != 0) hc_l = hc_l | h_t; if (dut.nst != 0) hc_s = hc_s | h_t;
        for (hp = 0; hp < 5; hp = hp + 1) if (dut.en0[hp]) hc_e[hp] = hc_e[hp] | h_t;
        for (hp = 0; hp < 16; hp = hp + 1) begin
            h_t = dut.u_lsu.lm[hp]; if (dut.u_lsu.lv[hp] && h_t[dut.res_tag]) hh_l[8 * hp + dut.res_tag] = 1;
            h_t = sq_m[hp];         if (dut.u_lsu.sv[hp] && h_t[dut.res_tag]) hh_s[8 * hp + dut.res_tag] = 1;
        end
        for (hp = 0; hp < 8; hp = hp + 1) begin
            h_t = dut.u_lsu.mm[hp]; if (((hp - wh) & 7) < wt - wh && !dut.u_lsu.mdead[hp] && h_t[dut.res_tag]) hh_w[8 * hp + dut.res_tag] = 1;
            h_t = dut.bt_mask[hp];  if (dut.bmask[hp] && h_t[dut.res_tag]) hh_t[8 * hp + dut.res_tag] = 1;
        end
        if (dut.u_md.dv) hh_d = hh_d | (dut.u_md.dm & (8'd1 << dut.res_tag));
    end
    // the mask that the divider keeps
    always @(negedge clk) begin #1; if (hz && !rst && !dut.init && dut.u_md.dv === 1'b1 && (win[dut.u_md.drob] !== 1 || dut.u_md.dm !== expm[dut.u_md.drob])) fail("divider mask", dut.u_md.dm, expm[dut.u_md.drob]); end
    localparam [63:0] OFFD = 64'h7fbfdfeff7fbfdfe;  // all pairs of two different checkpoints

    // One burst: eight branches (checkpoints 0 to 7) wait for c0 to c7, which are produced one per clock in the order
    // t, t+1, t-1, t+2, t-2, t+3, t-3, t+4 of the checkpoints, so that they are confirmed one per clock; in the eight bursts every checkpoint
    // follows every other one once. Loads, multiplies and ALU operations behind them move on in the same clocks. Eight more branches take the
    // checkpoints as they become free, each in the clock in which the next one is confirmed. The first of them is mispredicted: it squashes
    // the seven others, one of them a misaligned jump that has executed, and what follows them in every stage.
    localparam [23:0] ZZ = 24'o45362710;             // 0, 1, -1, 2, -2, 3, -3, 4, first in the lowest digit
    task put_burst(input integer t, input integer v);       // v 1: with a divide in the first group, and one that is squashed as it executes
        integer q, k, at;
        begin
            put_wait; put({7'd1, 5'd12, 5'd27, 3'd4, 5'd14, 7'h33});                           // divide: everything below is dispatched before it ends
            put_mul(23, 14, 12); put_mul(24, 14, 12); for (k = 0; k < 8; k = k + 1) put_mul(5'(15 + k), 14, 12);
            for (q = 0; q < 8; q = q + 1) for (k = 0; k < 8; k = k + 1) if (3'(t + ZZ[3 * k +: 3]) == q) put(r_b(1, 5'(15 + k), 5'(15 + k), 8));
            for (q = 0; q < 9; q = q + 1) put(v ? r_s(2, 23, 5'(1 + q % 8), 4 * q) : r_i(7'h03, 2, 5'(1 + q % 8), 23, 4 * q));
            if (v) for (q = 0; q < 6; q = q + 1) put({7'd0, 5'd19, 5'd19, 3'd4, 5'(1 + q), 7'h33});
            if (v) put({7'd1, 5'd12, 5'd27, 3'd4, 5'd25, 7'h33}); else begin put_mul(25, 22, 12); put_mul(25, 25, 12); end
            if (v) while (gp % 4 != 3) put(32'h13);
            at = gp; put(0); if (!v) put(r_j(0, 6));
            for (q = 0; q < 6 + v; q = q + 1) begin
                if (v) begin put(r_i(7'h03, 2, 5'(1 + q), 27, 4 * q)); put(r_s(2, 27, 5'(1 + q), 32 + 4 * q)); if (q == 0) put_mul(10, 24, 12); else put({7'd0, 5'd24, 5'd24, 3'd4, 5'd11, 7'h33}); end
                put(r_b(1, 25, 25, 8));
            end
            if (v) put_mul(10, 25, 12);
            put({7'd1, 5'd12, 5'd27, 3'd4, 5'd9, 7'h33});
            if (!v) for (q = 0; q < 10; q = q + 1) begin
                put(q == 5 ? r_s(2, 27, 5'd24, 60) : r_i(7'h03, 2, 5'(1 + q % 8), 27, 4 * q)); put_mul(10, 24, 12); for (k = 0; k < 2; k = k + 1) put({7'd0, 5'd25, 5'd25, 3'd4, 5'd11, 7'h33});
            end
            img[at] = r_b(0, 25, 25, 4 * (gp - at));
        end
    endtask
    task run_haz;
        integer q;
        begin
            run = 1; aim = 1; hz = 1; phase = "hand-over"; exp_n = 0; sd_m = 77 + 1000 * SEED; sd_i = 88 + 1000 * SEED; sd_g = 99 + 1000 * SEED; prog = 0; mode = 0;
            aim_start; put_li(12, 1);
            for (q = 0; q < 16; q = q + 1) put_burst(q % 8, q / 8);
            put(r_s(2, 28, 0, 12)); put(r_j(0, 0)); if (gp > 3000) fail("hand-over program too long", gp, 3000);
            start_prog(1); finish_prog(20000);                                   // with cleared predictor tables, on which the clocks depend
            $display("hand-over %0d: %0d instructions, %0d cycles", prog, ncommit - n0, cyc - t0);
            $display("moved as a branch was confirmed, by checkpoint: issue %h read %h divide %h misaligned jump %h load chosen %h, to the waiting loads %0d of 64, new checkpoint %0d of 56, dispatched %h %h %h", hc_i, hc_r, hc_d, hc_x, hc_p, $countones(hc_w), $countones(hc_t), hc_e, hc_l, hc_s);
            $display("squashed as it moved, by checkpoint: issue %h read %h divide %h multiply %h %h dividing %h store %h branch %h misaligned jump %h load chosen %h response %h, checkpoints %0d of 56", hk_i, hk_r, hk_d, hk_m, hk_1, hk_v, hk_a, hk_b, hk_x, hk_p, hk_s, $countones(hk_t));
            $display("confirmed as it was held: loads %0d of 128, stores %0d of 128, waiting loads %0d of 64, checkpoints %0d of 56, divide %h", $countones(hh_l), $countones(hh_s), $countones(hh_w), $countones(hh_t), hh_d);
            if (!(&hc_i & &hc_r & &hc_d & &hc_x & &hc_p & &hc_w & (hc_t == OFFD) & &hc_e & &hc_l & &hc_s)) begin errors = errors + 1; $display("ERROR coverage: moved as a branch was confirmed"); end
            if (!(&hk_i & &hk_r & &hk_d & &hk_m & &hk_1 & &hk_v & &hk_a & &hk_b & &hk_x & &hk_p & &hk_s & (hk_t == OFFD))) begin errors = errors + 1; $display("ERROR coverage: squashed as it moved"); end
            if (!(&hh_l & &hh_s & &hh_w & (hh_t == OFFD) & &hh_d)) begin errors = errors + 1; $display("ERROR coverage: confirmed as it was held"); end
            run = 0; aim = 0; hz = 0;
        end
    endtask

    // =====================================================================================
    // sequencing
    // =====================================================================================
    integer i, t0, n0; reg first = 1, full;
    task load_mem; for (i = 0; i < MW; i = i + 1) begin mem[i] = img[i]; mmem[i] = img[i]; end endtask
    task start_prog(input integer clr);         // reset for one clock, load both memories, release; clr: with the full clearing of the tables
        begin
            rst = 1; irq_rate = 0; @(negedge clk);          // called at a falling edge; the interrupt lines stay as they are
            if (dut.icnt === 11'd0) chk_reset; else fail("reset: start-up counter", dut.icnt, 0);
            load_mem;
            for (i = 1; i < 32; i = i + 1) x[i] = dut.u_prf.regs[i];    // not cleared by a reset; the map table starts with register i for xi
            x[0] = 0;
            iss_reset; dev_rd = 0; dut_exit = 0; dut_out = 0; idle = 0; irq_wait = 0; irq = 0;
            rst = 0;
            // the free list needs 16 clocks; the tables keep their contents, which may be anything
            full = clr || CLEAR || first; first = 0;            // the first start is always a complete one
            if (!full) dut.icnt = 11'd1008;
            t0 = cyc; while (dut.init) @(negedge clk);
            if (cyc - t0 != (full ? 1024 : 16)) fail("start-up time", cyc - t0, 1024);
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
            @(negedge clk);
        end
    endtask

    // reference of the fetch stage, attached to the core
    fetch_ref fr (.clk(clk), .rst(rst), .init(dut.init), .init_a(dut.icnt[9:0]), .flush(dut.u_fetch.flush), .flush_pc(dut.u_fetch.flush_pc), .redir(dut.u_fetch.redir), .redir_pc(dut.u_fetch.redir_pc),
        .redir_ghr(dut.u_fetch.redir_ghr), .redir_rptr(dut.u_fetch.redir_rptr), .redir_rtop(dut.u_fetch.redir_rtop), .redir_typ(dut.u_fetch.redir_typ), .redir_link(dut.u_fetch.redir_link),
        .btb_we(dut.u_fetch.btb_we), .btb_pc(dut.u_fetch.btb_pc), .btb_typ(dut.u_fetch.btb_typ), .btb_tgt(dut.u_fetch.btb_tgt), .pht_we(dut.u_fetch.pht_we), .pht_wa(dut.u_fetch.pht_wa), .pht_wd(dut.u_fetch.pht_wd),
        .req_v(iq_v), .req_r(iq_r), .req_a(iq_a), .resp_v(ir_v), .resp_d(ir_d), .pk_v(dut.pk_v), .pk_i(dut.pk_inst), .pk_m(dut.pk_m), .pk_deq(dut.pk_deq));

    reg [4:0] ugo = 0; wire [4:0] udn; integer ue [0:4]; wire [31:0] uw0, uw1, uw2, uw3, uw4;
    unit_fetch u_fe (ugo[0], udn[0], uw0); unit_rs u_st (ugo[1], udn[1], uw1); unit_md u_mu (ugo[2], udn[2], uw2); unit_csr u_cs (ugo[3], udn[3], uw3); unit_comb u_co (ugo[4], udn[4], uw4);
    reg pgo = 0; wire [1:0] pdn; wire [31:0] pe0, pe1;
    unit_pc #(.PC(32'hA5C3_5A58)) u_p0 (pgo, pdn[0], pe0); unit_pc #(.PC(32'h5A3C_A5A4)) u_p1 (pgo, pdn[1], pe1);

    reg cgo = 0; wire cdn; wire [31:0] ce; unit_carry u_ca (cgo, cdn, ce); integer fe0 = 0, fe1;      // aimed part
    integer pass_n, r, tries, want; reg [NR-1:0] seen = 0, now; reg [31:0] bz = 0;
    parameter int NBLK = FULL ? 25 : 10; parameter int PARTS = 63;    // 1 units, 2 directed programs, 4 resets, 8 random programs, 16 aimed programs, 32 hand-over
    initial begin
        for (i = 0; i < 16; i = i + 1) begin cause_cov[i] = 0; irq_cov[i] = 0; end
        $readmemh("programs.hex", prom);
        x[0] = 0; m_pc = 0; sd_m = 11 + 1000 * SEED; sd_i = 22 + 1000 * SEED; sd_g = 33 + 1000 * SEED; model_reset;
        run = 1;
        phase = "directed";
        if (PARTS & 2) for (pass_n = 0; pass_n < (FULL ? 4 : 2); pass_n = pass_n + 1)
            // pass 0: ideal memory. pass 1: fixed data latency of 20 clocks, where the response of a squashed load finds its
            // physical register in use again. Extended run only: programs 1 and 6 to 9; slow random and random timing.
            for (prog = 0; prog < NP; prog = prog + 1) if ((pass_n == 0 && (FULL || (prog != 1 && (prog < 6 || prog > 9)))) || pass_n == 3 || prog == 14 || prog == 17) begin
                for (i = 0; i < MW; i = i + 1) img[i] = 0;
                for (i = 0; i < 4096; i = i + 1) img[i] = (prom[8192 * prog + i] === 32'hx) ? 32'd0 : prom[8192 * prog + i];
                exp_n = prom[8192 * prog + 4096]; exp_base = 8192 * prog + 4097;
                mode = (pass_n == 0) ? 0 : (pass_n == 1) ? 4 : (pass_n == 2) ? 2 : 1;
                start_prog(0); finish_prog(100000);
                $display("directed %0d mode %0d: %0d outputs, %0d instructions, %0d cycles", prog, mode, dut_out, ncommit - n0, cyc - t0);
                $fflush;
                // four-wide loop of independent operations must sustain more than two instructions per cycle
                if (prog == 13 && mode == 0 && (ncommit - n0) < 2 * (cyc - t0 - 200)) fail("throughput", ncommit - n0, cyc - t0);
            end
        phase = "resets"; exp_n = 0;
        if (PARTS & 4) begin                    // wait until a register not covered yet has something to lose, then reset
            for (tries = 0; tries < (FULL ? 200 : 12) || (tries < 60 && !(&seen)); tries = tries + 1) begin
                if (tries % 3 == 0) begin exc_on = 1; mem_heavy = tries % 2; md_heavy = !mem_heavy; mode = (tries / 3) % 3; ctr_heavy = 1; gen_random(1); ctr_heavy = 0; end
                start_prog(0); irq_rate = 150; now = 0;
                repeat (tries < 10 ? UG(0) % 400 : 0) @(negedge clk);
                // the first ones wait for several new events in one clock
                want = (tries < 5) ? 6 : (tries < 10) ? 4 : (tries < 16) ? 3 : (tries < 20) ? 2 : 1;
                for (r = 0; r < (want > 1 ? 300 : 800) && !dut_exit && bits(now & ~seen) < want; r = r + 1) begin @(negedge clk); now = away(0); end
                seen = seen | now; bz = bz | dut.busy[31:0]; c_reset = c_reset + 1;
            end
            start_prog(0); @(negedge clk); rst = 1; @(negedge clk);
            rst = 0; repeat (5) @(negedge clk); start_prog(1);               // reset while the tables are being cleared, then a complete start
            $display("resets %0d, registers with something to lose %h", c_reset, seen);
        end
        phase = "random"; prog = 0;
        if (PARTS & 8) for (prog = 0; prog < NRAND; prog = prog + 1) begin
            exc_on = (prog % 4 != 0); mem_heavy = (prog % 3 == 1); md_heavy = (prog % 5 == 2); mode = prog % 4;
            gen_random(prog % 8 < 4);
            start_prog(0); irq_rate = (prog % 2) ? 40 + UG(0) % 400 : 0;
            finish_prog(100000);
            if (prog % 10 == 9) begin $display("%0d random programs, %0d commits, %0d cycles", prog + 1, ncommit, cyc); $fflush; end
        end
        run = 0; phase = "end";
        if (PARTS & 1) begin
            ugo = 31; pgo = 1; wait (&udn && &pdn); #1;
            errors = errors + uw0 + uw1 + uw2 + uw3 + uw4 + pe0 + pe1;
        end
        for (i = 0; i < 64; i = i + 1) if (dut.u_fetch.btb[i] !== {fr.tv[i], fr.ta[i][29:8], fr.ta[i][1:0], fr.tk[i], fr.tt[i]}) fail("BTB contents", i, 0);
        for (i = 0; i < 1024; i = i + 1) if (dut.u_fetch.pht[i] !== fr.hist[i]) fail("history contents", i, 0);
        errors = errors + fr.errs; fe0 = fr.errs;
        report;
        if (PARTS & 16) begin
            cgo = 1; wait (cdn); errors = errors + ce;
            run_aim; errors = errors + fr.errs - fe0;
        end
        if (PARTS & 32) begin fe1 = fr.errs; run_haz; errors = errors + fr.errs - fe1; end
        if (errors == 0) $display("PASS"); else $display("FAIL %0d errors", errors);
        $finish;
    end
    task report;
        begin
        $display("commits %0d cycles %0d; 4-wide commits %0d, 5-way issues %0d", ncommit, cyc, c_c4, c_iss5);
        $display("branches ok %0d mispredicted %0d, returns predicted %0d, decode redirects %0d, stale fetches %0d", c_ok, c_mis, c_ret, c_dred, c_drop);
        $display("loads forwarded %0d merged %0d device %0d squashed in flight %0d; store priority %0d", c_fwd, c_merge, c_io, c_dead, c_spri);
        $display("full: rob %0d sq %0d lq %0d checkpoints %0d rs %0d; divides killed %0d delayed %0d", c_robf, c_sqf, c_lqf, c_ckf, c_rsf, c_divk, c_mdq);
        $display("exceptions: 0:%0d (resolved %0d) 2:%0d 3:%0d 4:%0d 6:%0d 11:%0d interrupts 3:%0d 7:%0d 11:%0d, mid-run resets %0d",
                 cause_cov[0], c_excm, cause_cov[2], cause_cov[3], cause_cov[4], cause_cov[6], cause_cov[11], irq_cov[3], irq_cov[7], irq_cov[11], c_reset);
        $display("squashed by place %h", cv_kill); $display("spared by place   %h", cv_keep); $display("confirmed by place %h", cv_clr);
        $display("checkpoints used %b restored %b; store queue places: address neighbours %0d of 480, one match %h, younger match %h, several matches %h", cv_tag, cv_rest, $countones(cv_near), cv_fw, cv_yng, cv_two);
        $display("load queue full by place %h, device loads one ROB index bit away %h, ROB full %b, memory queue full %b, stations full %b", cv_lqs, cv_dev, cv_rob64, cv_mq8, cv_rsf);
        $display("commits per clock %b, renames per clock %b, dependences in a group %b, reasons to stop %b, busy at a reset %h", cv_cm, cv_rn, cv_dep, cv_why, bz);
        need(c_c4, "four commits"); need(c_iss5, "five issues"); need(c_mis, "mispredict"); need(c_ret, "return predicted"); need(c_dred, "decode redirect"); need(c_drop, "stale fetch");
        need(c_fwd, "load forwarded"); need(c_merge, "load merged"); need(c_io, "device load"); need(c_dead, "load squashed in flight"); need(c_spri, "store priority");
        need(c_sqf, "store queue full"); need(c_lqf, "load queue full"); need(c_ckf, "checkpoints full"); need(c_divk, "divide squashed"); need(c_mdq, "divide result held back"); need(c_excm, "misaligned jump");
        need(cause_cov[0], "cause 0"); need(cause_cov[2], "cause 2"); need(cause_cov[3], "cause 3"); need(cause_cov[4], "cause 4"); need(cause_cov[6], "cause 6"); need(cause_cov[11], "cause 11");
        need(irq_cov[3], "software interrupt"); need(irq_cov[7], "timer interrupt"); need(irq_cov[11], "external interrupt");
        need(&cv_kill, "squashed in every place"); need(&cv_clr, "confirmed in every place"); need(&cv_tag & &cv_rest, "every checkpoint restored"); need(&cv_near, "store address neighbours");
        need(&cv_fw & &cv_yng & &cv_two, "forwarding from every place"); need(&cv_dev, "device load neighbours"); need(cv_rob64 & cv_mq8 & &cv_rsf, "ROB, memory queue, stations full");
        need(&cv_cm & &cv_rn & &cv_why, "commit and rename counts"); need(cv_dep == 24'b100011001110100011001110, "dependences in a group"); need(&seen, "every register changed by a reset");
        end
    endtask
    task need(input integer v, input [8*34-1:0] w);    // a run of all parts must have covered this
        if ((PARTS & 15) == 15 && v == 0) begin errors = errors + 1; $display("ERROR coverage: %0s", w); end
    endtask
    reg run = 0;
endmodule

// -----------------------------------------------------------------------------------------
// The whole core with another RESET_PC: full start-up time, then two instructions that store the pc
// -----------------------------------------------------------------------------------------
module unit_pc #(parameter [31:0] PC = 0) (input go, output reg done, output integer errs);
    reg clk = 0, rst = 1, rv = 0; wire qv, dv, we; wire [31:0] qa, da, dd; reg acc, st = 0; reg [31:0] at; reg [127:0] rd = 0; integer c;
    ooo_core #(.RESET_PC(PC)) dut (.clk(clk), .rst(rst), .imem_req_valid(qv), .imem_req_ready(1'b1), .imem_req_addr(qa), .imem_resp_valid(rv), .imem_resp_data(rd),
        .dmem_req_valid(dv), .dmem_req_ready(1'b1), .dmem_req_we(we), .dmem_req_addr(da), .dmem_req_wdata(dd),
        .dmem_req_be(), .dmem_resp_valid(1'b0), .dmem_resp_data(32'd0), .irq_software(1'b0), .irq_timer(1'b0), .irq_external(1'b0), .retire_cnt());
    initial begin
        done = 0; errs = 0; wait (go);
        for (c = 0; c < 1060; c = c + 1) begin
            #4 acc = qv && !rst; at = qa; if (qv && !rst && c < 1025) begin errs = errs + 1; if (errs < 3) $display("ERROR start: request in clock %0d", c); end
            if (c == 1025 && (!qv || qa !== {PC[31:4], 4'd0})) begin errs = errs + 1; $display("ERROR start: first request %b %h, expected %h", qv, qa, PC); end
            if (dv && !st) begin st = 1; if (!we || dd !== PC) begin errs = errs + 1; $display("ERROR start: pc %h, expected %h", dd, PC); end end
            #1 clk = 1; #1 rst = 0; rv = acc;
            // first block: AUIPC x1..x4, 0 by place; afterwards stores of the register that the first instruction wrote
            rd = (at == {PC[31:4], 4'd0}) ? {32'h00000217, 32'h00000197, 32'h00000117, 32'h00000097} : {4{32'h10002023 | (32'd1 + PC[3:2]) << 20}};
            #4 clk = 0;
        end
        if (!st) begin errs = errs + 1; $display("ERROR start: nothing stored"); end
        done = 1;
    end
endmodule

// =========================================================================================
// Unit parts: the modules of the core at their default size, each alone with a model of its own,
// its own clock and its own random sequence ($urandom with a seed variable per part).
// =========================================================================================

// -----------------------------------------------------------------------------------------
// Reference of the fetch stage: BTB, gshare, return stack, fetch queue. Attached to the core and
// to a fetch stage that runs alone. Compared in every clock: request valid and address, queue head.
// -----------------------------------------------------------------------------------------
module fetch_ref #(parameter [31:0] RESET_PC = 0) (
    input clk, rst, init, input [9:0] init_a,
    input flush, input [29:0] flush_pc, input redir, input [29:0] redir_pc, input [9:0] redir_ghr, input [2:0] redir_rptr,
    input [29:0] redir_rtop, input [1:0] redir_typ, input [29:0] redir_link,
    input btb_we, input [29:0] btb_pc, input [1:0] btb_typ, input [29:0] btb_tgt, input pht_we, input [9:0] pht_wa, input [1:0] pht_wd,
    input req_v, req_r, input [31:0] req_a, input resp_v, input [127:0] resp_d,
    input pk_v, input [127:0] pk_i, input [118:0] pk_m, input pk_deq
);
    // one entry per block address modulo 64: branch address, kind (0 conditional, 1 jump, 2 call, 3 return), target
    reg         tv [0:63]; reg [29:0] ta [0:63], tt [0:63]; reg [1:0] tk [0:63];
    reg [1:0]   hist [0:1023];
    reg [29:0]  pc, stk [0:7];
    reg [9:0]   ghr;
    integer     sp;
    // what the tables gave for pc
    reg         ev; reg [29:0] ea, et; reg [1:0] ek, ec; reg [9:0] ei;
    // queue of requested blocks, oldest first: metadata, and the instructions once they are there
    reg [118:0] qm [0:7]; reg [127:0] qi [0:7];
    integer     qo = 0, nq, nf, stale, flying, i, errs, n_full, n_lim, n_hit, n_tagmiss, n_slotmiss, n_ret, n_call, n_blk;
    reg [29:0]  tagmiss;
    reg         hit, tkn, acc; reg [29:0] tgt, npc; reg [9:0] ng; reg [29:0] df;
    initial begin errs = 0; n_full = 0; n_lim = 0; n_hit = 0; n_tagmiss = 0; n_slotmiss = 0; n_ret = 0; n_call = 0; n_blk = 0; tagmiss = 0; nq = 0; nf = 0; stale = 0; flying = 0; sp = 0; end
    task bad(input [8*24-1:0] w, input [127:0] g, e);
        begin errs = errs + 1; if (errs <= 5) $display("ERROR fetch %m: %0s got %h expected %h at %0t", w, g, e, $time); end
    endtask
    task look;                                  // prediction for pc
        begin
            hit = ev && ea[29:2] == pc[29:2] && ea[1:0] >= pc[1:0];
            tkn = hit && (ek != 0 || ec >= 2);
            tgt = (ek == 3) ? stk[sp] : et;
        end
    endtask
    always @(negedge clk) if (!rst) begin
        look;
        if (req_v !== (!init && nq < 8 && flying < 15)) bad("request valid", req_v, !req_v);
        if (req_v && req_a !== {pc[29:2], 4'd0}) bad("request address", req_a, {pc[29:2], 4'd0});
        if (pk_v !== (nf > 0)) bad("queue valid", pk_v, nf > 0);
        if (nf > 0) begin
            if (pk_i !== qi[qo]) bad("instructions", pk_i, qi[qo]);
            if (pk_m !== qm[qo]) bad("block information", pk_m, qm[qo]);
        end
        if (nq == 8) n_full = n_full + 1;
        if (flying == 15) n_lim = n_lim + 1;
        if (hit) n_hit = n_hit + 1;
        if (ev && ea[29:2] == pc[29:2] && ea[1:0] < pc[1:0]) n_slotmiss = n_slotmiss + 1;
        df = ea ^ pc; df[1:0] = 0;
        if (ev && ea[1:0] >= pc[1:0] && df != 0 && (df & (df - 1)) == 0) tagmiss = tagmiss | df;
    end
    always @(posedge clk) begin
        look; acc = req_v & req_r & ~rst;
        if (flush) npc = flush_pc; else if (redir) npc = redir_pc; else if (!acc) npc = pc; else if (tkn) npc = tgt; else npc = {pc[29:2] + 28'd1, 2'd0};
        ng = ghr;
        if (!flush) begin if (redir) ng = redir_ghr; else if (acc && hit && ek == 0) ng = {ghr[8:0], tkn}; end
        // queue
        if (resp_v && !rst) begin
            if (stale > 0) stale = stale - 1; else begin qi[(qo + nf) % 8] = resp_d; nf = nf + 1; end
            flying = flying - 1;
        end
        if (acc) begin
            qm[(qo + nq) % 8] = {pc, tkn, hit && ek == 0, ea[1:0], tgt, ghr, ei, ec, 3'(sp), stk[sp]}; nq = nq + 1; flying = flying + 1; n_blk = n_blk + 1;
        end
        if (pk_deq) begin qo = (qo + 1) % 8; nq = nq - 1; nf = nf - 1; end
        if (flush || redir) begin nq = 0; nf = 0; stale = flying; end
        // return stack
        if (!flush && redir) begin
            sp = redir_rptr; stk[sp] = redir_rtop;
            if (redir_typ == 2) begin sp = (sp + 1) % 8; stk[sp] = redir_link; end
            if (redir_typ == 3) sp = (sp + 7) % 8;
        end else if (!flush && acc && tkn) begin
            if (ek == 2) begin sp = (sp + 1) % 8; stk[sp] = ea[1:0] + {pc[29:2], 2'd0} + 1; n_call = n_call + 1; end
            if (ek == 3) begin sp = (sp + 7) % 8; n_ret = n_ret + 1; end
        end
        // tables: read for the next pc, then written
        ev = tv[npc[7:2]]; ea = ta[npc[7:2]]; et = tt[npc[7:2]]; ek = tk[npc[7:2]]; ei = npc[11:2] ^ ng; ec = hist[ei];
        if (init) begin tv[init_a[5:0]] = 0; ta[init_a[5:0]] = 0; tt[init_a[5:0]] = 0; tk[init_a[5:0]] = 0; hist[init_a] = 1; end
        else begin
            if (btb_we) begin tv[btb_pc[7:2]] = 1; ta[btb_pc[7:2]] = btb_pc; tt[btb_pc[7:2]] = btb_tgt; tk[btb_pc[7:2]] = btb_typ; end
            if (pht_we) hist[pht_wa] = pht_wd;
        end
        // an empty entry reads as address 0 of its line; only the slot is visible, in the block information
        pc = npc; ghr = ng;
        if (rst) begin pc = RESET_PC[31:2]; ghr = 0; sp = 0; for (i = 0; i < 8; i = i + 1) stk[i] = 0; nq = 0; nf = 0; stale = 0; flying = 0; end
    end
endmodule

module unit_fetch (input go, output reg done, output integer errs);
    parameter int N = 12000;
    reg clk = 0, rst = 1, flush = 0, redir = 0, btb_we = 0, pht_we = 0, rr = 0, rv = 0; wire pk_v, qv; reg deq = 0;
    reg [10:0] ic = 0; wire init = !ic[10];
    reg [29:0] fpc, rpc, rtop, link, bpc, btg, base; reg [9:0] rg, wa; reg [2:0] rp; reg [1:0] rt, bt, wd; reg [127:0] rd = 0;
    wire [31:0] qa; wire [127:0] pki; wire [118:0] pkm;
    integer sd = 1001, c, i, wt = 0, m; reg [15:0] due; integer nfly = 0;
    function [31:0] U(input integer dummy); U = $urandom(sd); endfunction
    // addresses: a random base, or the base with one bit changed
    function [29:0] A(input integer dummy);
        begin A = base; if (U(0) % 2) A = A ^ (30'd1 << (U(0) % 30)); if (U(0) % 4 == 0) A[1:0] = U(0); end
    endfunction
    ooo_fetch #(.RESET_PC(32'hC3A5_5A3C)) dut (.clk(clk), .rst(rst), .init(init), .init_a(ic[9:0]), .flush(flush), .flush_pc(fpc), .redir(redir), .redir_pc(rpc), .redir_ghr(rg),
        .redir_rptr(rp), .redir_rtop(rtop), .redir_typ(rt), .redir_link(link), .btb_we(btb_we), .btb_pc(bpc), .btb_typ(bt), .btb_tgt(btg), .pht_we(pht_we), .pht_wa(wa),
        .pht_wd(wd), .imem_req_valid(qv), .imem_req_ready(rr), .imem_req_addr(qa), .imem_resp_valid(rv), .imem_resp_data(rd), .pk_v(pk_v), .pk_inst(pki), .pk_meta(pkm), .pk_deq(deq));
    fetch_ref #(.RESET_PC(32'hC3A5_5A3C)) r (.clk(clk), .rst(rst), .init(init), .init_a(ic[9:0]), .flush(flush), .flush_pc(fpc), .redir(redir), .redir_pc(rpc), .redir_ghr(rg),
        .redir_rptr(rp), .redir_rtop(rtop), .redir_typ(rt), .redir_link(link), .btb_we(btb_we), .btb_pc(bpc), .btb_typ(bt), .btb_tgt(btg), .pht_we(pht_we), .pht_wa(wa),
        .pht_wd(wd), .req_v(qv), .req_r(rr), .req_a(qa), .resp_v(rv), .resp_d(rd), .pk_v(pk_v), .pk_i(pki), .pk_m(pkm), .pk_deq(deq));
    integer rstmiss; reg [118:0] seen;
    initial begin
        done = 0; errs = 0; seen = 0; wait (go);
        repeat (2) begin #5 clk = 1; #5 clk = 0; end
        for (c = 0; c < N; c = c + 1) begin
            // drive in the low half
            #1;
            rst = (c > 1100) && (U(0) % 400 == 0); m = (c / 512) % 4;   // memory: 0 fast, 1 slow, 2 very slow, 3 random
            if (c % 64 == 0) base = U(0);
            flush = (U(0) % 40 == 0); fpc = A(0); redir = (U(0) % ((c / 2048) % 2 ? 40 : 9) == 0); rpc = A(0); rg = U(0); rp = U(0); rtop = U(0); rt = U(0); link = U(0);
            btb_we = (U(0) % 3 == 0); bpc = A(0); bt = U(0); btg = (U(0) % 4) ? A(0) : U(0); pht_we = (U(0) % 2 == 0); wa = (U(0) % 2) ? r.ei : U(0); wd = U(0);
            // sometimes train just the entry that is being read next
            if (U(0) % 4 == 0) bpc = r.pc + 4 * (U(0) % 3);
            rr = (U(0) % 4 != 0);
            rv = 0; if (r.flying > 0 && !rst && (m == 0 || (m == 1 && U(0) % 6 == 0) || (m == 2 && U(0) % 50 == 0) || (m == 3 && U(0) % 2))) rv = 1;
            rd = {U(0), U(0), U(0), U(0)};
            #1 deq = pk_v && !rst && (U(0) % ((c / 1024) % 2 ? 6 : 2) == 0);
            #3 clk = 1; #1; if (rst) ic = 1000; else if (init) ic = ic + 1;    // the first pass clears all 1024 entries, later ones the last 24
            #1;
            if (rst) seen = seen;
            #3 clk = 0;
        end
        // the tables themselves
        for (i = 0; i < 64; i = i + 1) if (dut.btb[i] !== {r.tv[i], r.ta[i][29:8], r.ta[i][1:0], r.tk[i], r.tt[i]}) begin errs = errs + 1; if (errs < 4) $display("ERROR fetch unit: BTB entry %0d", i); end
        for (i = 0; i < 1024; i = i + 1) if (dut.pht[i] !== r.hist[i]) begin errs = errs + 1; if (errs < 4) $display("ERROR fetch unit: history counter %0d", i); end
        errs = errs + r.errs;
        $display("unit fetch: %0d blocks, queue full %0d, request limit %0d, hits %0d, calls %0d, returns %0d, branch before the start %0d, one-bit neighbours %h", r.n_blk, r.n_full, r.n_lim, r.n_hit, r.n_call, r.n_ret, r.n_slotmiss, r.tagmiss);
        if (r.n_full == 0 || r.n_lim == 0 || r.n_call < 50 || r.n_ret < 50 || r.n_slotmiss == 0 || r.tagmiss !== 30'h3fffff00) begin errs = errs + 1; $display("ERROR fetch unit: coverage"); end
        done = 1;
    end
endmodule

// -----------------------------------------------------------------------------------------
// Reservation station. The model is a list in order of age, it knows nothing of slots.
// -----------------------------------------------------------------------------------------
module unit_rs (input go, output reg done, output integer errs);
    parameter int N = 11000;
    reg clk = 0, rst = 1, flush = 0, mis = 0, hold = 0; reg [7:0] oh = 0, em; reg [1:0] ev = 0, r1, r2; reg [1:0][60:0] eu; reg [1:0][6:0] p1, p2; reg [4:0] wv = 0; reg [4:0][6:0] wt;
    wire fr1, fr2, iv, iwk; wire [60:0] iu; wire [6:0] ip1, ip2; wire [7:0] im;
    ooo_rs dut (.clk(clk), .rst(rst), .flush(flush), .res_oh(oh), .res_mis(mis), .enq_v(ev), .enq_u(eu), .enq_p1(p1), .enq_p2(p2), .enq_r1(r1), .enq_r2(r2), .enq_mask(em), .wk_v(wv), .wk_t(wt),
        .hold_div(hold), .fr1(fr1), .fr2(fr2), .iss_v(iv), .iss_wk(iwk), .iss_u(iu), .iss_p1(ip1), .iss_p2(ip2), .iss_mask(im));
    integer n = 0, sd = 2002, c, i, j, k, b, w, holes;
    reg [60:0] qu [0:15]; reg [6:0] q1 [0:15], q2 [0:15]; reg [7:0] qm [0:15]; reg qa [0:15], qb [0:15]; reg keep;
    reg [6:0] T, d, ep; reg hitk;
    reg [839:0] near; reg [143:0] beat; reg [95:0] kc, kn; reg [95:0] clr, clrk;    // coverage per slot
    wire [95:0] emf = dut.em;
    integer n_full = 0, n_rstv = 0, n_rfl = 0; reg cdone;
    function [31:0] U(input integer dummy); U = $urandom(sd); endfunction
    function [6:0] TT(input integer dummy); begin TT = T; if (U(0) % 4) TT = TT ^ (7'd1 << (U(0) % 7)); end endfunction
    task bad(input [8*24-1:0] s, input [63:0] g, e); begin errs = errs + 1; if (errs <= 5) $display("ERROR reservation station: %0s got %h expected %h, clock %0d", s, g, e, c); end endtask
    initial begin
        done = 0; errs = 0; near = 0; beat = 0; kc = 0; kn = 0; clr = 0; clrk = 0; T = 5; wait (go);
        #5 clk = 1; #5 clk = 0;
        for (c = 0; c < N; c = c + 1) begin
            if (U(0) % 8 == 0) T = U(0);
            rst = (U(0) % 300 == 0); flush = (U(0) % 300 == 0);
            oh = (U(0) % 3 == 0) ? 8'd1 << (U(0) % 8) : 0; mis = (oh != 0) && U(0) % 3 == 0; hold = (c / 256) % 2 ? U(0) % 8 != 0 : U(0) % 4 == 0;
            // aim at what is still open: confirm the branch of a waiting entry, or squash with a tag that came back
            if (!(&clrk)) for (i = 0; i < 12; i = i + 1) if (dut.v[i] && clrk[8 * i +: 8] != 8'hff) for (b = 0; b < 8; b = b + 1) if (!clrk[8 * i + b] && U(0) % 4 == 0 && (emf[8 * i + b] || (clr[8 * i + b] && dut.em[i] != 0))) begin
                oh = 8'd1 << b; mis = !emf[8 * i + b];
            end
            if (!(&kc)) for (i = 0; i < 12; i = i + 1) if (dut.v[i] && dut.em[i] != 0 && (dut.em[i] & (dut.em[i] - 1)) == 0 && (kc[8 * i +: 8] & dut.em[i]) == 0 && U(0) % 4 == 0) begin oh = dut.em[i]; mis = 1; end
            em = U(0) & U(0) & ~oh; if (U(0) % 2 == 0) em = (8'd1 << (U(0) % 8)) & ~oh;
            ev = 0; if (n < 12 && U(0) % 8 < ((c / 128) % 2 ? 7 : 3)) ev = (n < 11 && U(0) % 2) ? 3 : 1;
            for (i = 0; i < 2; i = i + 1) begin eu[i] = {U(0), U(0)}; p1[i] = TT(0); p2[i] = TT(0); r1[i] = U(0); r2[i] = U(0); end
            wv = U(0) & U(0); if ((c / 128) % 4 == 1) wv = wv & U(0); if ((c / 128) % 4 == 3) wv = (U(0) % 4) ? 0 : 5'd1 << (U(0) % 5); for (i = 0; i < 5; i = i + 1) wt[i] = TT(0);
            #1;
            if (fr1 !== (n < 12)) bad("room for one", fr1, n < 12);
            if (fr2 !== (n < 11)) bad("room for two", fr2, n < 11);
            if (n == 12) n_full = n_full + 1;
            w = -1; for (i = n - 1; i >= 0; i = i - 1) if (qa[i] && qb[i] && !(qu[i][56] && hold)) w = i;
            if (iv !== (w >= 0)) bad("issue", iv, w >= 0);
            if (iwk !== (w >= 0 && qu[w][20])) bad("issue writes", iwk, !iwk);
            if (w >= 0 && {iu, ip1, ip2, im} !== {qu[w], q1[w], q2[w], qm[w]}) bad("issued entry", iu, qu[w]);
            // coverage, by slot, until it is complete
            cdone = &near && &(beat | 144'h801002004008010020040080100200400801) && &kc && &kn && &clrk && n_rstv != 0 && n_rfl != 0;
            if (!cdone) for (i = 0; i < 12; i = i + 1) if (dut.v[i]) begin
                if (rst && !flush) n_rstv = n_rstv + 1;
                if (flush && !rst) n_rfl = n_rfl + 1;
                if (wv != 0 && near[70 * i +: 70] != {70{1'b1}}) for (j = 0; j < 2; j = j + 1) if (!(j ? dut.r2[i] : dut.r1[i]) && near[70 * i + 35 * j +: 35] != {35{1'b1}}) begin
                    ep = j ? dut.ep2[i] : dut.ep1[i]; hitk = 0; for (k = 0; k < 5; k = k + 1) if (wv[k] && wt[k] == ep) hitk = 1;
                    if (!hitk) for (k = 0; k < 5; k = k + 1) if (wv[k]) begin
                        d = wt[k] ^ ep;
                        if ((d & (d - 1)) == 0) for (b = 0; b < 7; b = b + 1) if (d[b]) near[70 * i + 35 * j + 7 * k + b] = 1;
                    end
                end
                if (iv && dut.gnt[i] && beat[12 * i +: 12] != ~(12'd1 << i)) for (j = 0; j < 12; j = j + 1) if (j != i && dut.req[j]) beat[12 * i + j] = 1;
                if (oh != 0) for (b = 0; b < 8; b = b + 1) if (oh[b] && !dut.gnt[i] && !rst && !flush) begin
                    if (mis && dut.em[i] == 8'd1 << b) kc[8 * i + b] = 1;       // killed by exactly this tag
                    if (mis && dut.em[i] != 0 && !emf[8 * i + b]) begin kn[8 * i + b] = 1; if (clr[8 * i + b]) clrk[8 * i + b] = 1; end
                    if (!mis && emf[8 * i + b]) clr[8 * i + b] = 1;               // branch confirmed: the tag may come back
                end
            end
            if (!cdone) for (i = 0; i < 12; i = i + 1) if (dut.we0[i] || dut.we1[i]) clr[8 * i +: 8] = 0;
            #4 clk = 1;
            // model: wake, leave, clear, enter
            for (k = 0; k < 5; k = k + 1) if (wv[k]) for (i = 0; i < n; i = i + 1) begin if (wt[k] == q1[i]) qa[i] = 1; if (wt[k] == q2[i]) qb[i] = 1; end
            j = 0;
            for (i = 0; i < n; i = i + 1) begin
                keep = !(i == w || (mis && (qm[i] & oh) != 0) || rst || flush);
                if (keep) begin qu[j] = qu[i]; q1[j] = q1[i]; q2[j] = q2[i]; qa[j] = qa[i]; qb[j] = qb[i]; qm[j] = qm[i] & ~oh; j = j + 1; end
            end
            n = j;
            if (!rst && !flush) for (i = 0; i < 2; i = i + 1) if (ev[i]) begin qu[n] = eu[i]; q1[n] = p1[i]; q2[n] = p2[i]; qa[n] = r1[i]; qb[n] = r2[i]; qm[n] = em; n = n + 1; end
            #5 clk = 0;
        end
        for (i = 0; i < 12; i = i + 1) beat[13 * i] = 1;
        $display("unit reservation station: full %0d; per slot: tag neighbours %0d of 840, older-than pairs %0d of 132, killed by one tag %0d, kept %0d, tag reused %0d of 96", n_full, $countones(near), $countones(beat) - 12, $countones(kc), $countones(kn), $countones(clrk));
        if (!(&near) || !(&beat) || !(&kc) || !(&kn) || !(&clrk) || n_full == 0 || n_rstv == 0 || n_rfl == 0) begin errs = errs + 1; $display("ERROR reservation station: coverage"); end
        done = 1;
    end
endmodule

// -----------------------------------------------------------------------------------------
// Multiplier and divider: result, clock of the result, squashing
// -----------------------------------------------------------------------------------------
module unit_md (input go, output reg done, output integer errs);
    parameter int N = 23000;
    reg clk = 0, rst = 1, flush = 0, mis = 0, xv = 0; reg [7:0] oh = 0, xm; reg [31:0] a, b; reg [60:0] xu;
    wire busy, wv, ww; wire [6:0] wp; wire [5:0] wr; wire [31:0] wd;
    ooo_muldiv dut (.clk(clk), .rst(rst), .flush(flush), .res_oh(oh), .res_mis(mis), .x_v(xv), .x_u(xu), .x_a(a), .x_b(b), .x_mask(xm), .div_busy(busy), .wb_v(wv), .wb_wr(ww), .wb_prd(wp), .wb_rob(wr), .wb_d(wd));
    integer sd = 3003, c, k; reg [2:0] f;
    // multiplies one and two clocks old, and the divide with its remaining clocks
    reg v1 = 0, v2 = 0, dv = 0; reg [31:0] r1, r2, rd; reg [13:0] t1, t2, td; reg [7:0] m1, m2, md; integer left = 0;
    integer n_res [0:7]; integer n_wait = 0, n_kd = 0, n_km = 0, n_rst = 0; reg [7:0] kd, kdn, km1, km2, kx, cl; reg kill, exv; reg [31:0] er; reg [13:0] et;
    function [31:0] U(input integer dummy); U = $urandom(sd); endfunction
    function [31:0] V(input integer dummy);     // operand: random, small, one bit, one bit missing, corner
        case (U(0) % 8) 0, 1, 2: V = U(0); 3: V = U(0) % 16; 4: V = 32'd1 << (U(0) % 32); 5: V = ~(32'd1 << (U(0) % 32)); 6: V = (U(0) % 2) ? 32'h80000000 : 32'hffffffff; default: V = U(0) >> (U(0) % 32); endcase
    endfunction
    function [31:0] F(input [2:0] o, input [31:0] x, y);
        reg signed [63:0] p; reg signed [63:0] sx, sy; reg [63:0] ux, uy;
        begin
            sx = $signed(x); sy = $signed(y); ux = x; uy = y;
            case (o)
                0: F = ux * uy;
                1: begin p = sx * sy; F = p[63:32]; end
                2: begin p = sx * $signed(uy); F = p[63:32]; end
                3: begin ux = ux * uy; F = ux[63:32]; end
                4: if (y == 0) F = 32'hffffffff; else begin p = sx / sy; F = p[31:0]; end
                5: F = (y == 0) ? 32'hffffffff : x / y;
                6: if (y == 0) F = x; else begin p = sx % sy; F = p[31:0]; end
                default: F = (y == 0) ? x : x % y;
            endcase
        end
    endfunction
    task bad(input [8*24-1:0] s, input [63:0] g, e); begin errs = errs + 1; if (errs <= 5) $display("ERROR multiply/divide: %0s got %h expected %h, clock %0d", s, g, e, c); end endtask
    initial begin
        done = 0; errs = 0; for (k = 0; k < 8; k = k + 1) n_res[k] = 0; kd = 0; kdn = 0; km1 = 0; km2 = 0; kx = 0; cl = 0; wait (go);
        #5 clk = 1; #5 clk = 0;
        for (c = 0; c < N; c = c + 1) begin
            rst = (U(0) % 300 == 0); flush = (U(0) % 200 == 0); oh = (U(0) % 6 == 0) ? 8'd1 << (U(0) % 8) : 0; mis = (oh != 0) && U(0) % 8 == 0;
            f = U(0); xv = (U(0) % 4 != 0); if (dv && f[2]) f[2] = 0;           // one divide at a time
            if (left <= 2 && dv) xv = (U(0) % 2 == 0);
            a = V(0); b = (U(0) % 8 == 0) ? a : (U(0) % 12 == 0) ? 0 : V(0); xm = U(0) & U(0) & U(0); if (U(0) % 2 == 0) xm = 8'd1 << (U(0) % 8);
            xu = {U(0), U(0)}; xu[57] = 0; xu[56:54] = f;
            #1;
            if (busy !== dv) bad("busy", busy, dv);
            kill = 0; exv = 0; er = 0; et = 0;
            if (v2) begin exv = 1; er = r2; et = t2; kill = flush || (mis && (m2 & oh) != 0); end
            else if (dv && left == 0) begin exv = 1; er = rd; et = td; kill = flush || (mis && (md & oh) != 0); if (!kill) n_res[4] = n_res[4] + 1; end
            if (dv && left == 0 && v2) n_wait = n_wait + 1;
            // a result squashed in this very clock may or may not be shown; it reaches a register nobody owns
            if (!kill) begin
                if (wv !== exv) bad("result valid", wv, exv);
                if (exv && {ww, wp, wr} !== et) bad("result owner", {ww, wp, wr}, et);
                if (exv && wd !== er) bad("result", wd, er);
            end
            for (k = 0; k < 8; k = k + 1) if (oh[k] && mis && !flush && !rst) begin
                if (dv && left > 0 && md == 8'd1 << k) kd[k] = 1;
                if (dv && left > 0 && md != 0 && !md[k]) kdn[k] = 1;
                if (v1 && m1 == 8'd1 << k) km1[k] = 1;
                if (xv && xm == 8'd1 << k) kx[k] = 1;
            end
            if (rst && dv && v1 && !flush) n_rst = n_rst + 1;
            #4 clk = 1;
            if (dv && ((left == 0 && !v2) || flush || rst || (mis && (md & oh) != 0))) dv = 0;
            if (dv && left > 0) left = left - 1;
            md = md & ~oh;
            v2 = v1 && !flush && !rst && !(mis && (m1 & oh) != 0); r2 = r1; t2 = t1; m2 = m1 & ~oh;
            v1 = 0;
            if (xv && !rst && !flush && !(mis && (xm & oh) != 0)) begin
                if (f[2]) begin dv = 1; left = 32; rd = F(f, a, b); td = {xu[20], xu[19:13], xu[12:7]}; md = xm & ~oh; end
                else begin v1 = 1; r1 = F(f, a, b); t1 = {xu[20], xu[19:13], xu[12:7]}; m1 = xm & ~oh; end
                n_res[f] = n_res[f] + 1;
            end
            #5 clk = 0;
        end
        $display("unit multiply/divide: started %0d %0d %0d %0d %0d %0d %0d %0d, divide result held back %0d", n_res[0], n_res[1], n_res[2], n_res[3], n_res[4], n_res[5], n_res[6], n_res[7], n_wait);
        if (!(&kd) || !(&kdn) || !(&km1) || !(&kx) || n_wait == 0 || n_rst == 0) begin errs = errs + 1; $display("ERROR multiply/divide: coverage %h %h %h %h %0d", kd, kdn, km1, kx, n_rst); end
        done = 1;
    end
endmodule

// -----------------------------------------------------------------------------------------
// CSR file: every address, every operation, counters, trap entry and return, interrupts
// -----------------------------------------------------------------------------------------
module unit_csr (input go, output reg done, output integer errs);
    parameter int N = 20000;
    reg clk = 0, rst = 1, xv = 0, wen = 0, tv = 0, tirq = 0, mret = 0; reg [1:0] op = 1; reg [11:0] ad = 0; reg [31:0] src = 0, tval = 0; reg [3:0] tc = 0; reg [29:0] tpc = 0; reg [2:0] irq = 0, ret = 0;
    wire [31:0] rd; wire ill, ip; wire [29:0] vec, epc; wire [3:0] ic;
    ooo_csr dut (.clk(clk), .rst(rst), .x_v(xv), .x_op(op), .x_wen(wen), .x_addr(ad), .x_src(src), .x_rdata(rd), .x_ill(ill), .trap_v(tv), .trap_irq(tirq), .trap_cause(tc), .trap_pc(tpc), .trap_val(tval),
        .mret_v(mret), .trap_vec(vec), .epc(epc), .irq_software(irq[0]), .irq_timer(irq[1]), .irq_external(irq[2]), .irq_pend(ip), .irq_cause(ic), .retire(ret));
    integer sd = 4004, c, k; reg [11:0] list [0:26];
    // state as the manual describes it
    reg mie, mpie; reg [31:0] ie, tvec, scr, mepc, cause, mtval, pend; reg [63:0] cy, ins; reg skip;
    reg [31:0] old, nv, act; reg kn, ro; reg [2:0] irqd;
    integer n_ill = 0, n_wr = 0, n_tr = 0; reg [63:0] ccy, cin; reg [13:0] nz = 0; reg pair = 0; reg [11:0] ad_q = 0;
    function [31:0] U(input integer dummy); U = $urandom(sd); endfunction
    task bad(input [8*24-1:0] s, input [31:0] g, e); begin errs = errs + 1; if (errs <= 5) $display("ERROR CSR unit: %0s got %h expected %h, address %h, clock %0d", s, g, e, ad, c); end endtask
    task read(input [11:0] n);                  // old value, existing, read-only
        begin
            kn = 1; ro = (n >= 12'hc00); old = 0;
            case (n)
                12'h300: old = 32'h1800 + 128 * mpie + 8 * mie; 12'h301: old = 32'h40001100; 12'h304: old = ie; 12'h305: old = tvec; 12'h310: old = 0;
                12'h340: old = scr; 12'h341: old = mepc; 12'h342: old = cause; 12'h343: old = mtval; 12'h344: old = pend;
                12'hb00, 12'hc00: old = cy[31:0]; 12'hb80, 12'hc80: old = cy[63:32]; 12'hb02, 12'hc02: old = ins[31:0]; 12'hb82, 12'hc82: old = ins[63:32];
                12'hf11, 12'hf12, 12'hf13, 12'hf14, 12'hf15: old = 0; default: kn = 0;
            endcase
        end
    endtask
    task clear; begin mie = 0; mpie = 0; ie = 0; tvec = 0; scr = 0; mepc = 0; cause = 0; mtval = 0; pend = 0; cy = 0; ins = 0; skip = 0; end endtask
    initial begin
        list[0] = 12'h300; list[1] = 12'h301; list[2] = 12'h304; list[3] = 12'h305; list[4] = 12'h310; list[5] = 12'h340; list[6] = 12'h341; list[7] = 12'h342; list[8] = 12'h343; list[9] = 12'h344;
        list[10] = 12'hb00; list[11] = 12'hb80; list[12] = 12'hb02; list[13] = 12'hb82; list[14] = 12'hc00; list[15] = 12'hc80; list[16] = 12'hc02; list[17] = 12'hc82; list[18] = 12'hf11;
        list[19] = 12'hf12; list[20] = 12'hf13; list[21] = 12'hf14; list[22] = 12'hf15; list[23] = 12'h300; list[24] = 12'h304; list[25] = 12'hb00; list[26] = 12'hb02;
        done = 0; errs = 0; ccy = 0; cin = 0; wait (go);
        #5 clk = 1; clear; #5 clk = 0;
        for (c = 0; c < N; c = c + 1) begin
            rst = (U(0) % 500 == 0); irq = U(0) & U(0); if ((c / 64) % 2) irq = 3'd1 << (U(0) % 4);
            xv = 0; tv = 0; mret = 0; ret = 0; tirq = U(0); tc = U(0); tpc = U(0); tval = U(0); op = 1 + U(0) % 3; wen = U(0); src = U(0); ad = c;
            if (c >= 4096) begin                // the first 4096 clocks read every address
                ad = list[U(0) % 27]; if (pair) ad = ad_q & ~12'h080; else if (U(0) % 8 == 0) ad = ad ^ (12'd1 << (U(0) % 12));
                case (U(0) % 8) 0: src = 32'd1 << (U(0) % 32); 1: src = ~(32'd1 << (U(0) % 32)); 2, 3, 4: begin src = (32'd2 << (U(0) % 32)) - 1; op = 1; wen = 1; end default: ; endcase
                if (pair) begin src = 32'hffffffff; op = 1; wen = 1; end    // both halves of a counter in turn: long carries
                // an instruction executes alone; retirement, trap and return come from others
                case (U(0) % 8) 0, 1, 2: xv = 1; 3: tv = 1; 4: mret = 1; 5: ; default: ret = 1 + U(0) % 4; endcase
                if (pair) begin xv = 1; tv = 0; mret = 0; ret = 0; end
                pair = xv && wen && !pair && (ad == 12'hb80 || ad == 12'hb82); ad_q = ad;
            end
            #1;
            read(ad);
            if (rd !== old && kn) bad("read", rd, old);
            if (ill !== (!kn || (ro && wen))) bad("illegal", ill, !ill);
            act = pend & ie;
            if (ip !== (mie && act != 0)) bad("interrupt pending", ip, !ip);
            if (act != 0 && ic !== (act[11] ? 11 : act[3] ? 3 : 7)) bad("interrupt cause", ic, act);
            if (epc !== mepc[31:2]) bad("mepc", {epc, 2'b00}, mepc);
            if (vec !== 30'(tvec[31:2] + ((tvec[0] && tirq) ? tc : 0))) bad("vector", {vec, 2'b00}, tvec);
            if (!kn && xv) n_ill = n_ill + 1;
            if (rst) nz = nz | {mie, mpie, ie != 0, pend != 0, tvec[31:2] != 0, tvec[0], scr != 0, mepc != 0, cause[31], cause[3:0] != 0, mtval != 0, cy[63:32] != 0, ins != 0, skip};   // away from the reset value
            irqd = irq;
            #4 clk = 1;
            pend = {20'd0, irqd[2], 3'd0, irqd[1], 3'd0, irqd[0], 3'd0};
            nv = (op == 1) ? src : (op == 2) ? old | src : old & ~src;
            ccy = ccy | (cy ^ (cy + 1)); cy = cy + 1;
            if (ret != 0) begin if (!skip) begin cin = cin | (ins ^ (ins + ret)); ins = ins + ret; end skip = 0; end
            if (xv && wen && kn && !ro) begin
                n_wr = n_wr + 1;
                case (ad)
                    12'h300: begin mie = nv[3]; mpie = nv[7]; end
                    12'h304: ie = nv & 32'h888; 12'h305: tvec = nv & ~32'd2; 12'h340: scr = nv; 12'h341: mepc = nv & ~32'd3; 12'h342: cause = nv & 32'h8000000f; 12'h343: mtval = nv;
                    12'hb00: cy[31:0] = nv; 12'hb80: cy[63:32] = nv; 12'hb02: begin ins[31:0] = nv; skip = 1; end 12'hb82: begin ins[63:32] = nv; skip = 1; end
                    default: ;
                endcase
            end
            if (tv) begin mepc = {tpc, 2'b00}; cause = {tirq, 27'd0, tc}; mtval = tval; mpie = mie; mie = 0; n_tr = n_tr + 1; end
            if (mret) begin mie = mpie; mpie = 1; end
            if (rst) clear;
            #5 clk = 0;
        end
        $display("unit CSR: %0d writes, %0d illegal, %0d traps, registers changed by a reset %b, counter bits toggled %h %h", n_wr, n_ill, n_tr, nz, ccy, cin);
        if (n_ill == 0 || !(&nz) || !(&ccy) || !(&cin)) begin errs = errs + 1; $display("ERROR CSR unit: coverage"); end
        done = 1;
    end
endmodule

// -----------------------------------------------------------------------------------------
// Decoder, ALU, register file
// -----------------------------------------------------------------------------------------
module unit_comb (input go, output reg done, output integer errs);
    parameter int N = 12000;
    integer sd = 5005, c, i, k, t; reg [31:0] ir, m [0:47], v [0:47]; reg [29:0] pc; wire [64:0] d; wire jal, cf; wire [29:0] tgt;
    ooo_decode dec (.ins(ir), .pc(pc), .d(d), .jal(jal), .cf(cf), .tgt(tgt));
    reg [3:0] aop; reg [31:0] a, b, y; wire [31:0] ay;
    ooo_alu alu (.op(aop), .a(a), .b(b), .y(ay));
    reg clk = 0; reg [4:0] we = 0; reg [4:0][6:0] wa; reg [4:0][31:0] wd; reg [9:0][6:0] ra; wire [9:0][31:0] rd; reg [31:0] mr [0:95];
    ooo_prf prf (.clk(clk), .we(we), .wa(wa), .wd(wd), .ra(ra), .rd(rd));
    function [31:0] U(input integer dummy); U = $urandom(sd); endfunction
    task bad(input [8*24-1:0] s, input [63:0] g, e); begin errs = errs + 1; if (errs <= 5) $display("ERROR decoder/ALU/registers: %0s got %h expected %h, instruction %h", s, g, e, ir); end endtask
    // expected decoder outputs
    reg [2:0] fu; reg [3:0] op, cs; reg [4:0] r1, r2, rr; reg wr, isel, ser, fen, exc, ej, ec, u1, u2; reg [1:0] sys; reg [31:0] imm, p; integer hit [0:47]; integer n_ill = 0;
    wire [31:0] im_i = $signed(ir) >>> 20, im_s = (ir[31] ? 32'hfffff000 : 0) + {ir[31:25], ir[11:7]};
    wire [31:0] im_b = (ir[31] ? 32'hfffff000 : 0) + {ir[7], ir[30:25], ir[11:8], 1'b0}, im_j = (ir[31] ? 32'hfff00000 : 0) + {ir[19:12], ir[20], ir[30:21], 1'b0};
    task decode;
        begin
            // mask and value of every instruction of the ISA manual that the core has
            t = -1; for (i = 0; i < 48; i = i + 1) if ((ir & m[i]) == v[i]) t = i;
            p = {pc, 2'b00}; fu = 0; op = 0; cs = 2; r1 = 0; r2 = 0; rr = 0; wr = 0; isel = 0; ser = 0; fen = 0; exc = 0; ej = 0; ec = 0; sys = 0; imm = 0; u1 = 0; u2 = 0;
            if (t < 0) exc = 1;
            else case (t)
                0: begin fu = 1; isel = 1; imm = ir & 32'hfffff000; wr = 1; end
                1: begin fu = 1; isel = 1; imm = p + (ir & 32'hfffff000); wr = 1; end
                2: if (im_j[1]) begin fu = 2; op = 9; imm = p + im_j; ec = 1; cs = 0; end else begin fu = 1; isel = 1; imm = p + 4; wr = 1; ej = 1; end
                3: begin fu = 2; op = 8; u1 = 1; isel = 1; imm = im_i; wr = 1; ec = 1; cs = 0; end
                4, 5, 6, 7, 8, 9: begin fu = 2; op = ir[14:12]; u1 = 1; u2 = 1; imm = p + im_b; ec = 1; cs = 0; end
                10, 11, 12, 13, 14: begin fu = 5; op = ir[14:12]; u1 = 1; isel = 1; imm = im_i; wr = 1; cs = 4; end
                15, 16, 17: begin fu = 5; op = 8 + ir[14:12]; u1 = 1; u2 = 1; imm = im_s; cs = 6; end
                18, 19, 20, 21, 22, 23, 24, 25, 26: begin fu = 1; op = ir[14:12] + (t == 26 ? 8 : 0); u1 = 1; isel = 1; imm = im_i; wr = 1; end
                27, 28, 29, 30, 31, 32, 33, 34, 35, 36: begin fu = 1; op = ir[14:12] + (t >= 35 ? 8 : 0); u1 = 1; u2 = 1; wr = 1; end
                37, 38: begin ser = 1; fen = 1; if (t == 38) sys = 2; end
                39: begin exc = 1; cs = 11; end
                40: begin exc = 1; cs = 3; end
                41: sys = 1;
                42: ;
                43, 44, 45: begin fu = 3; op = ir[14:12]; u1 = !ir[14]; wr = 1; ser = 1; imm = {14'd0, t == 43 || ir[19:15] != 0, ir[19:15], ir[31:20]}; end
                default: begin fu = 4; op = ir[14:12]; u1 = 1; u2 = 1; wr = 1; end
            endcase
            if (ir[11:7] == 0) wr = 0;
            if (u1) r1 = ir[19:15]; if (u2) r2 = ir[24:20];
            #1;
            if (d[64:62] !== fu) bad("unit", d[64:62], fu);
            if (fu != 0 && d[61:58] !== op) bad("operation", d[61:58], op);
            if ({d[57:53], d[52:48]} !== {r1, r2}) bad("sources", {d[57:53], d[52:48]}, {r1, r2});
            if (d[42] !== wr || (wr && d[47:43] !== ir[11:7])) bad("destination", d[47:42], {ir[11:7], wr});
            // instructions without an execution unit do not use the immediate, nor do register-register forms
            if (fu != 0 && fu != 4 && !(t >= 27 && t <= 36) && d[40:9] !== imm) bad("immediate", d[40:9], imm);
            if ((fu == 1 || fu == 4 || op == 8 && fu == 2) && d[41] !== isel) bad("operand select", d[41], isel);
            if (d[8:4] !== {ser, fen, sys, exc}) bad("serial/system/trap", d[8:4], {ser, fen, sys, exc});
            if ((exc || fu == 2 || fu == 3 || fu == 5) && d[3:0] !== cs) bad("cause", d[3:0], cs);
            if (jal !== ej || cf !== ec) bad("control flow", {jal, cf}, {ej, ec});
            if (ej && tgt !== (p + im_j) >> 2) bad("target", tgt, (p + im_j) >> 2);
            if (t < 0) n_ill = n_ill + 1; else hit[t] = hit[t] + 1;
        end
    endtask
    task def(input integer n, input [31:0] mm, vv); begin m[n] = mm; v[n] = vv; end endtask
    initial begin
        done = 0; errs = 0;
        def(0, 32'h7f, 32'h37); def(1, 32'h7f, 32'h17); def(2, 32'h7f, 32'h6f); def(3, 32'h707f, 32'h67);
        def(4, 32'h707f, 32'h63); def(5, 32'h707f, 32'h1063); def(6, 32'h707f, 32'h4063); def(7, 32'h707f, 32'h5063); def(8, 32'h707f, 32'h6063); def(9, 32'h707f, 32'h7063);
        def(10, 32'h707f, 32'h03); def(11, 32'h707f, 32'h1003); def(12, 32'h707f, 32'h2003); def(13, 32'h707f, 32'h4003); def(14, 32'h707f, 32'h5003);
        def(15, 32'h707f, 32'h23); def(16, 32'h707f, 32'h1023); def(17, 32'h707f, 32'h2023);
        def(18, 32'h707f, 32'h13); def(19, 32'h707f, 32'h2013); def(20, 32'h707f, 32'h3013); def(21, 32'h707f, 32'h4013); def(22, 32'h707f, 32'h6013); def(23, 32'h707f, 32'h7013);
        def(24, 32'hfe00707f, 32'h1013); def(25, 32'hfe00707f, 32'h5013); def(26, 32'hfe00707f, 32'h40005013);
        for (i = 0; i < 8; i = i + 1) def(27 + i, 32'hfe00707f, 32'h33 | i << 12);
        def(35, 32'hfe00707f, 32'h40000033); def(36, 32'hfe00707f, 32'h40005033);
        def(37, 32'h707f, 32'h0f); def(38, 32'h707f, 32'h100f); def(39, 32'hffffffff, 32'h73); def(40, 32'hffffffff, 32'h100073); def(41, 32'hffffffff, 32'h30200073); def(42, 32'hffffffff, 32'h10500073);
        def(43, 32'h307f, 32'h1073); def(44, 32'h307f, 32'h2073); def(45, 32'h307f, 32'h3073); def(46, 32'hfe00407f, 32'h02000033); def(47, 32'hfe00407f, 32'h02004033);
        for (i = 0; i < 48; i = i + 1) hit[i] = 0;
        wait (go);
        for (c = 0; c < N; c = c + 1) begin     // decoder: a legal instruction, mostly with one bit changed; pure random; fixed forms with every bit changed
            i = U(0) % 48; ir = v[i] | (U(0) & ~m[i]); pc = U(0); if (U(0) % 2) ir = ir ^ (32'd1 << (U(0) % 32)); if (U(0) % 8 == 0) ir = U(0);
            if (U(0) % 16 == 0) ir[11:7] = 0; if (U(0) % 8 == 0) ir[19:15] = 0;
            if (c < 128) ir = v[39 + c / 32] ^ (32'd1 << (c % 32)); if (c >= 128 && c < 132) ir = v[39 + c - 128];
            #1 decode;
        end
        for (i = 0; i < 48; i = i + 1) if (hit[i] == 0) begin errs = errs + 1; $display("ERROR decoder: instruction %0d never seen", i); end
        for (c = 0; c < N; c = c + 1) begin
            a = U(0); b = U(0); aop = U(0);
            case (U(0) % 8) 0: a = 32'd1 << (U(0) % 32); 1: a = ~(32'd1 << (U(0) % 32)); 2: a = 32'h80000000; default: ; endcase
            case (U(0) % 8) 0: b = 32'd1 << (U(0) % 32); 1: b = a; 2: b = a ^ (32'd1 << (U(0) % 32)); 3: b = a + 1; 4: b = ~a; default: ; endcase
            if (aop[3] && aop[2:0] != 0 && aop[2:0] != 5) aop[3] = 0;           // other alternate forms do not decode
            case (aop[2:0])
                0: y = aop[3] ? a + ~b + 1 : a + b; 1: y = a << b[4:0]; 2: y = $signed(a) < $signed(b); 3: y = a < b; 4: y = a ^ b;
                5: begin y = a; for (k = 0; k < b[4:0]; k = k + 1) y = {aop[3] & a[31], y[31:1]}; end
                6: y = a | b; default: y = a & b;
            endcase
            #1 if (ay !== y) bad("ALU", ay, y);
        end
        for (i = 0; i < 96; i = i + 1) begin wa = {5{7'(i)}}; wd = {5{U(0)}}; mr[i] = (i == 0) ? 0 : wd[0]; we = 1 << (i % 5); #1 clk = 1; #1 clk = 0; end
        for (c = 0; c < 8000; c = c + 1) begin
            i = U(0) % 64; we = U(0); for (k = 0; k < 5; k = k + 1) begin wa[k] = (i + 19 * k) % 96; wd[k] = U(0); end
            for (k = 0; k < 10; k = k + 1) ra[k] = (U(0) % 8 == 0) ? 0 : U(0) % 96;
            #1; for (k = 0; k < 10; k = k + 1) if (rd[k] !== mr[ra[k]]) bad("register read", rd[k], mr[ra[k]]);
            clk = 1; for (k = 0; k < 5; k = k + 1) if (we[k] && wa[k] != 0) mr[wa[k]] = wd[k];
            #1 clk = 0;
        end
        $display("unit decoder/ALU/registers: %0d illegal instruction words, every instruction seen", n_ill);
        done = 1;
    end
endmodule

// -----------------------------------------------------------------------------------------
// Fetch stage alone: straight on across every power of two of the address
// -----------------------------------------------------------------------------------------
module unit_carry (input go, output reg done, output integer errs);
    reg clk = 0, rst = 1, redir = 0, rv = 0; reg [29:0] rpc = 0; reg [10:0] ic = 0; wire init = !ic[10]; wire qv, pk_v; wire [31:0] qa; wire [127:0] pki; wire [118:0] pkm; reg [127:0] rd = 0;
    ooo_fetch dut (.clk(clk), .rst(rst), .init(init), .init_a(ic[9:0]), .flush(1'b0), .flush_pc(30'd0), .redir(redir), .redir_pc(rpc), .redir_ghr(10'd0),
        .redir_rptr(3'd0), .redir_rtop(30'd0), .redir_typ(2'd0), .redir_link(30'd0), .btb_we(1'b0), .btb_pc(30'd0), .btb_typ(2'd0), .btb_tgt(30'd0), .pht_we(1'b0), .pht_wa(10'd0),
        .pht_wd(2'd0), .imem_req_valid(qv), .imem_req_ready(1'b1), .imem_req_addr(qa), .imem_resp_valid(rv), .imem_resp_data(rd), .pk_v(pk_v), .pk_inst(pki), .pk_meta(pkm), .pk_deq(pk_v));
    integer c, k, n; reg [31:0] want;
    initial begin
        done = 0; errs = 0; n = 0; wait (go);
        for (c = 0; c < 1026; c = c + 1) begin #5 clk = 1; #1 if (!rst && init) ic = ic + 1; rst = 0; #4 clk = 0; end
        for (k = 4; k <= 32; k = k + 1) begin
            want = (33'd1 << k) - 16; redir = 1; rpc = want[31:2] + k % 4;
            for (c = 0; c < 4; c = c + 1) begin
                #1; if (c > 0) begin if (!qv || qa !== want) begin errs = errs + 1; if (errs < 4) $display("ERROR fetch across a boundary: request %b got %h expected %h", qv, qa, want); end want = want + 16; n = n + 1; end
                #4 clk = 1; #1 rv = !rst && c >= 0 && qvq; redir = 0; #4 clk = 0;
            end
        end
        $display("unit fetch across boundaries: %0d requests", n); done = 1;
    end
    reg qvq = 0; always @(posedge clk) qvq <= qv;   // one response per request, one clock later
endmodule
