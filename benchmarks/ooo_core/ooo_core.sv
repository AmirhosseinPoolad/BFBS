// ooo_core: 4-wide out-of-order RV32IM processor core with precise traps.
//
// ISA: RV32I + M + Zicsr + Zifencei, machine mode only. Traps: illegal instruction, ECALL, EBREAK,
// misaligned load/store/jump target, software/timer/external interrupts (direct or vectored mtvec).
// CSRs: mstatus(MIE,MPIE; MPP reads 11) misa mie mip mtvec mscratch mepc mcause mtval mcycle[h]
// minstret[h] cycle[h] instret[h] mstatush and the read-only ID registers; any other CSR address
// (including time) is an illegal instruction. WFI is a NOP. mtval is 0 for illegal instructions.
// This is a subset of the privileged architecture (no PMP, no counters control, no debug).
//
// Pipeline
//   fetch    one aligned 16-byte block per cycle; 64-entry BTB (one branch per block), 1024-entry
//            gshare, 8-entry return stack; 8-entry fetch queue; any instruction memory latency
//   decode   4 instructions; redirects fetch for JALs the BTB did not know
//   rename   up to 4 per cycle, in order, into a 64-entry ROB; 96 physical registers; at most one
//            conditional branch/JALR per cycle, each taking one of 8 checkpoints (map table copy,
//            free list and queue pointers), so a mispredict recovers as soon as it is resolved
//   issue    5 reservation stations of 12 entries, oldest ready first, one issue per cycle each:
//            0 ALU+branch+CSR, 1 ALU, 2 ALU, 3 multiply/divide, 4 address generation
//   execute  register read, then 1-cycle ALU with bypass (dependent ALU ops run back to back),
//            3-cycle multiply, 34-cycle radix-2 divide
//   memory   16-entry load and store queues. Loads issue out of order once all older store
//            addresses are known; bytes found in the store queue are forwarded and merged with the
//            memory word. Stores leave in program order after commit.
//   commit   up to 4 per cycle, in order
// CSR instructions and fences execute alone (the ROB is drained first).
//
// Memories: predictor tables are synchronous-read RAMs. Fetch queue, ROB payload, free list,
// branch information and pending-load queue are small one-write one-read arrays with asynchronous
// read (distributed RAM). Everything that is searched or squashed associatively, and the physical
// register file (10 read, 5 write ports), is made of flip-flops.
//
// Interfaces (single clock, synchronous active-high reset)
//   imem: request when imem_req_valid & imem_req_ready; imem_req_addr is 16-byte aligned. A request
//         that has not been accepted may change or be withdrawn after a redirect. One response of 4
//         instructions per accepted request, in order, any latency >= 1, no backpressure. At most 15
//         requests are outstanding.
//   dmem: request when dmem_req_valid & dmem_req_ready, held stable until accepted. Word address
//         with byte enables. Requests take effect in the order accepted. Only reads are answered:
//         in order, any latency >= 1, no backpressure; at most 8 reads are outstanding.
//         Addresses below 2^31 are ordinary memory and may be read speculatively. Addresses with
//         bit 31 set are device space: each load is performed exactly once, non-speculatively and
//         after all older stores have been accepted.
//   irq_*: level-sensitive interrupt lines, seen in mip.
//   retire_cnt: number of instructions committed in this cycle.
// After reset the core spends 1024 cycles clearing the predictor tables and filling the free list,
// then fetches from RESET_PC (bits 1:0 are ignored). Integer registers are undefined after reset.
// One clock of reset is enough. It also ends all memory transactions: responses to requests accepted
// before it must not arrive afterwards.

package ooo_pkg;
    localparam int RS_N = 12;           // entries per reservation station
    localparam int NPIPE = 5;           // issue pipes (one reservation station each)
    localparam int NPREG = 96;          // physical registers = 32 + 64 (ROB size)

    localparam logic [2:0] FU_NONE = 3'd0, FU_ALU = 3'd1, FU_BR = 3'd2, FU_CSR = 3'd3, FU_MD = 3'd4, FU_MEM = 3'd5;
    localparam logic [1:0] SYS_NONE = 2'd0, SYS_MRET = 2'd1, SYS_FENCEI = 2'd2;
    localparam logic [1:0] BT_COND = 2'd0, BT_JUMP = 2'd1, BT_CALL = 2'd2, BT_RET = 2'd3;
    localparam logic [3:0] BR_JALR = 4'b1000, BR_JALMIS = 4'b1001;   // FU_BR ops besides {0, funct3}

    // decoded instruction
    typedef struct packed {
        logic [2:0]  fu;
        logic [3:0]  op;       // ALU {alt, funct3}; MEM {store, funct3}; MD, CSR funct3; BR see above
        logic [4:0]  rs1, rs2, rd;     // rs1/rs2 are 0 when not read
        logic        wr;       // writes rd (rd != 0)
        logic        isel;     // second operand is imm
        logic [31:0] imm;      // immediate, pc-relative result, or branch target
        logic        ser;      // dispatch alone, with an empty ROB
        logic        fen;      // also wait for the store queue to drain
        logic [1:0]  sys;      // handled at commit
        logic        exc;      // decode-time exception
        logic [3:0]  cause;    // exception cause this instruction raises, if it raises one
    } dec_t;
    localparam int DEC_W = $bits(dec_t);

    // reservation station payload
    typedef struct packed {
        logic [2:0]  fu;
        logic [3:0]  op;
        logic        isel;
        logic [31:0] imm;
        logic        wr;
        logic [6:0]  prd;
        logic [5:0]  rob;
        logic [2:0]  btag;
        logic [3:0]  lsq;
    } rsu_t;
    localparam int RSU_W = $bits(rsu_t);

    // prediction metadata of one fetch block
    typedef struct packed {
        logic [29:0] pc;       // first instruction wanted in the block (word address)
        logic        tk;       // predicted taken at slot
        logic        cnd;      // BTB knows a conditional branch at slot
        logic [1:0]  slot;
        logic [29:0] tgt;
        logic [9:0]  ghr;      // history before this block
        logic [9:0]  idx;      // pattern table index
        logic [1:0]  ctr;
        logic [2:0]  rptr;     // return stack before this block
        logic [29:0] rtop;
    } fmeta_t;
    localparam int FM_W = $bits(fmeta_t);

    // per-checkpoint branch information
    typedef struct packed {
        logic [29:0] pc;
        logic        ptk;
        logic [29:0] ptgt;
        logic        own;      // ctr belongs to this branch
        logic [1:0]  typ;
        logic [9:0]  ghr;
        logic [9:0]  idx;
        logic [1:0]  ctr;
        logic [2:0]  rptr;
        logic [29:0] rtop;
        logic [6:0]  flh;      // free list head, load/store queue tails after this instruction
        logic [4:0]  lqt;
        logic [4:0]  sqt;
    } binfo_t;
    localparam int BI_W = $bits(binfo_t);

    // reorder buffer payload
    typedef struct packed {
        logic [29:0] pc;
        logic [4:0]  rd;
        logic        wr;
        logic [6:0]  prd;
        logic [6:0]  pold;
        logic        ld;
        logic        st;
        logic [1:0]  sys;
        logic [3:0]  cause;
    } rob_t;
    localparam int ROB_W = $bits(rob_t);
endpackage

// ---------------------------------------------------------------------------------------------
// Fetch: next-pc prediction, instruction requests, fetch queue
// ---------------------------------------------------------------------------------------------
module ooo_fetch import ooo_pkg::*; #(parameter logic [31:0] RESET_PC = 32'h0) (
    input  logic         clk, rst,
    input  logic         init,                  // table clear in progress
    input  logic [9:0]   init_a,
    // redirects: flush (trap/return) has priority over redir (branch repair)
    input  logic         flush,
    input  logic [29:0]  flush_pc,
    input  logic         redir,
    input  logic [29:0]  redir_pc,
    input  logic [9:0]   redir_ghr,
    input  logic [2:0]   redir_rptr,
    input  logic [29:0]  redir_rtop,
    input  logic [1:0]   redir_typ,             // call pushes redir_link, return pops
    input  logic [29:0]  redir_link,
    // predictor training
    input  logic         btb_we,
    input  logic [29:0]  btb_pc,
    input  logic [1:0]   btb_typ,
    input  logic [29:0]  btb_tgt,
    input  logic         pht_we,
    input  logic [9:0]   pht_wa,
    input  logic [1:0]   pht_wd,
    // instruction memory
    output logic         imem_req_valid,
    input  logic         imem_req_ready,
    output logic [31:0]  imem_req_addr,
    input  logic         imem_resp_valid,
    input  logic [127:0] imem_resp_data,
    // fetch queue head
    output logic         pk_v,
    output logic [127:0] pk_inst,
    output fmeta_t       pk_meta,
    input  logic         pk_deq
);
    logic [29:0] pc, npc;
    logic [9:0]  ghr, ghr_n, idx_q;
    logic        acc, full, any;

    // BTB: {valid, tag, slot, type, target}, read with the next pc so that the entry is
    // available together with pc
    logic [56:0] btb [0:63];
    logic [56:0] btb_q;
    logic [1:0]  pht [0:1023];
    logic [1:0]  pht_q;
    wire  [9:0]  idx_n = npc[11:2] ^ ghr_n;
    wire  [5:0]  btb_wa = init ? init_a[5:0] : btb_pc[7:2];
    wire  [56:0] btb_wd = init ? 57'd0 : {1'b1, btb_pc[29:8], btb_pc[1:0], btb_typ, btb_tgt};
    always_ff @(posedge clk) begin
        btb_q <= btb[npc[7:2]];
        if (init | btb_we) btb[btb_wa] <= btb_wd;
    end
    always_ff @(posedge clk) begin
        pht_q <= pht[idx_n];
        if (init | pht_we) pht[init ? init_a : pht_wa] <= init ? 2'b01 : pht_wd;
        idx_q <= idx_n;
    end

    // return address stack
    logic [7:0][29:0] ras;
    logic [2:0]       rptr;
    wire  [29:0]      rtop = ras[rptr];

    wire         q_hit  = btb_q[56] & (btb_q[55:34] == pc[29:8]) & (btb_q[33:32] >= pc[1:0]);
    wire  [1:0]  q_slot = btb_q[33:32];
    wire  [1:0]  q_typ  = btb_q[31:30];
    wire         q_cnd  = q_hit & (q_typ == BT_COND);
    wire         q_tk   = q_hit & ((q_typ != BT_COND) | pht_q[1]);
    wire  [29:0] q_tgt  = (q_typ == BT_RET) ? rtop : btb_q[29:0];

    assign any = flush | redir;
    always_comb begin
        if (flush)      npc = flush_pc;
        else if (redir) npc = redir_pc;
        else if (!acc)  npc = pc;
        else if (q_tk)  npc = q_tgt;
        else            npc = {pc[29:2] + 28'd1, 2'b00};
        if (flush)            ghr_n = ghr;
        else if (redir)       ghr_n = redir_ghr;
        else if (acc & q_cnd) ghr_n = {ghr[8:0], pht_q[1]};
        else                  ghr_n = ghr;
    end

    wire [2:0] rptr_p1 = rptr + 3'd1, redir_p1 = redir_rptr + 3'd1;
    always_ff @(posedge clk) begin
        if (rst) begin
            pc <= RESET_PC[31:2]; ghr <= '0; rptr <= '0; ras <= '0;
        end else begin
            pc <= npc; ghr <= ghr_n;
            if (flush) begin end
            else if (redir) begin
                ras[redir_rptr] <= redir_rtop;
                rptr <= redir_rptr;
                if (redir_typ == BT_CALL) begin ras[redir_p1] <= redir_link; rptr <= redir_p1; end
                if (redir_typ == BT_RET) rptr <= redir_rptr - 3'd1;
            end else if (acc & q_tk) begin
                if (q_typ == BT_CALL) begin ras[rptr_p1] <= {pc[29:2], q_slot} + 30'd1; rptr <= rptr_p1; end
                if (q_typ == BT_RET) rptr <= rptr - 3'd1;
            end
        end
    end

    // fetch queue: an entry is allocated with its request and filled by the response
    logic [127:0]    fq_inst [0:7];
    logic [FM_W-1:0] fq_meta [0:7];
    logic [3:0]      qal, qfl, qde;             // allocate, fill, dequeue pointers
    logic [3:0]      outs, drop;                // requests in flight, and how many of them are stale
    wire  [3:0]      qcnt = qal - qde;
    wire             fill = imem_resp_valid & (drop == 4'd0);
    wire  [3:0]      outs_n = outs + {3'd0, acc} - {3'd0, imem_resp_valid};
    assign full = qcnt[3];
    assign imem_req_valid = ~init & ~full & (outs != 4'd15);
    assign imem_req_addr  = {pc[29:2], 4'b0000};
    assign acc = imem_req_valid & imem_req_ready;

    fmeta_t mt;
    always_comb begin
        mt.pc = pc; mt.tk = q_tk; mt.cnd = q_cnd; mt.slot = q_slot; mt.tgt = q_tgt;
        mt.ghr = ghr; mt.idx = idx_q; mt.ctr = pht_q; mt.rptr = rptr; mt.rtop = rtop;
    end
    always_ff @(posedge clk) begin
        if (acc)  fq_meta[qal[2:0]] <= mt;
        if (fill) fq_inst[qfl[2:0]] <= imem_resp_data;
        if (rst) begin
            qal <= '0; qfl <= '0; qde <= '0; outs <= '0; drop <= '0;
        end else begin
            outs <= outs_n;
            if (any) begin
                qal <= '0; qfl <= '0; qde <= '0; drop <= outs_n;
            end else begin
                if (acc)    qal <= qal + 4'd1;
                if (fill)   qfl <= qfl + 4'd1;
                if (pk_deq) qde <= qde + 4'd1;
                if (imem_resp_valid & (drop != 4'd0)) drop <= drop - 4'd1;
            end
        end
    end
    assign pk_v    = (qfl != qde);
    assign pk_inst = fq_inst[qde[2:0]];
    assign pk_meta = fq_meta[qde[2:0]];
endmodule

// ---------------------------------------------------------------------------------------------
// Decoder for one instruction (combinational)
// ---------------------------------------------------------------------------------------------
module ooo_decode import ooo_pkg::*; (
    input  logic [31:0] ins,
    input  logic [29:0] pc,
    output dec_t        d,
    output logic        jal,       // JAL with an aligned target (resolved here)
    output logic        cf,        // resolved by the branch unit
    output logic [29:0] tgt        // JAL target
);
    wire [2:0]  f3 = ins[14:12];
    wire [6:0]  f7 = ins[31:25];
    wire [4:0]  rd = ins[11:7], rs1 = ins[19:15], rs2 = ins[24:20];
    wire [31:0] imm_i = {{20{ins[31]}}, ins[31:20]};
    wire [31:0] imm_s = {{20{ins[31]}}, ins[31:25], ins[11:7]};
    wire [31:0] imm_b = {{20{ins[31]}}, ins[7], ins[30:25], ins[11:8], 1'b0};
    wire [31:0] imm_u = {ins[31:12], 12'd0};
    wire [31:0] imm_j = {{12{ins[31]}}, ins[19:12], ins[20], ins[30:21], 1'b0};
    logic [31:0] off, rel;
    assign off = (ins[6:0] == 7'b1100011) ? imm_b : (ins[6:0] == 7'b1101111) ? imm_j : imm_u;
    assign rel = {pc, 2'b00} + off;             // branch/JAL target or AUIPC result
    assign tgt = rel[31:2];
    wire [29:0] pc_p1 = pc + 30'd1;

    logic ill;
    always_comb begin
        d = '0; jal = 1'b0; cf = 1'b0; ill = 1'b0;
        d.rd = rd;
        case (ins[6:0])
        7'b0110111: begin d.fu = FU_ALU; d.isel = 1'b1; d.imm = imm_u; d.wr = 1'b1; end          // LUI
        7'b0010111: begin d.fu = FU_ALU; d.isel = 1'b1; d.imm = rel; d.wr = 1'b1; end            // AUIPC
        7'b1101111: begin                                                                        // JAL
            d.isel = 1'b1;
            if (rel[1]) begin d.fu = FU_BR; d.op = BR_JALMIS; d.imm = rel; cf = 1'b1; end
            else begin d.fu = FU_ALU; d.imm = {pc_p1, 2'b00}; d.wr = 1'b1; jal = 1'b1; end
        end
        7'b1100111: begin                                                                        // JALR
            d.fu = FU_BR; d.op = BR_JALR; d.rs1 = rs1; d.isel = 1'b1; d.imm = imm_i; d.wr = 1'b1; cf = 1'b1;
            ill = (f3 != 3'd0);
        end
        7'b1100011: begin                                                                        // branches
            d.fu = FU_BR; d.op = {1'b0, f3}; d.rs1 = rs1; d.rs2 = rs2; d.imm = rel; cf = 1'b1;
            ill = (f3[2:1] == 2'b01);
        end
        7'b0000011: begin                                                                        // loads
            d.fu = FU_MEM; d.op = {1'b0, f3}; d.rs1 = rs1; d.isel = 1'b1; d.imm = imm_i; d.wr = 1'b1; d.cause = 4'd4;
            ill = (f3 == 3'd3) | (f3[2:1] == 2'b11);
        end
        7'b0100011: begin                                                                        // stores
            d.fu = FU_MEM; d.op = {1'b1, f3}; d.rs1 = rs1; d.rs2 = rs2; d.imm = imm_s; d.cause = 4'd6;
            ill = f3[2] | (f3 == 3'd3);
        end
        7'b0010011: begin                                                                        // OP-IMM
            d.fu = FU_ALU; d.op = {1'b0, f3}; d.rs1 = rs1; d.isel = 1'b1; d.imm = imm_i; d.wr = 1'b1;
            if (f3 == 3'd1) ill = (f7 != 7'd0);
            if (f3 == 3'd5) begin ill = ((f7 & 7'h5f) != 7'd0); d.op = {f7[5], f3}; end
        end
        7'b0110011: begin                                                                        // OP
            d.rs1 = rs1; d.rs2 = rs2; d.wr = 1'b1;
            if (f7 == 7'd1) begin d.fu = FU_MD; d.op = {1'b0, f3}; end
            else begin
                d.fu = FU_ALU; d.op = {f7[5], f3};
                ill = !((f7 == 7'd0) | ((f7 == 7'h20) & ((f3 == 3'd0) | (f3 == 3'd5))));
            end
        end
        7'b0001111: begin                                                                        // FENCE, FENCE.I
            d.ser = 1'b1; d.fen = 1'b1;
            if (f3 == 3'd1) d.sys = SYS_FENCEI;
            ill = (f3[2:1] != 2'b00);
        end
        7'b1110011: begin                                                                        // SYSTEM
            if (f3 == 3'd0) begin
                case (ins[31:7])
                25'h0000000: begin d.exc = 1'b1; d.cause = 4'd11; end                            // ECALL
                25'h0002000: begin d.exc = 1'b1; d.cause = 4'd3; end                             // EBREAK
                25'h0604000: d.sys = SYS_MRET;
                25'h020a000: ;                                                                   // WFI
                default: ill = 1'b1;
                endcase
            end else begin
                // imm = {write enable, zimm, csr address}
                d.fu = FU_CSR; d.op = {1'b0, f3}; d.rs1 = f3[2] ? 5'd0 : rs1; d.wr = 1'b1; d.ser = 1'b1; d.cause = 4'd2;
                d.imm = {14'd0, (f3[1:0] == 2'd1) | (rs1 != 5'd0), rs1, ins[31:20]};
                ill = (f3 == 3'd4);
            end
        end
        default: ill = 1'b1;
        endcase
        if (rd == 5'd0) d.wr = 1'b0;
        if (ill) begin
            d = '0; d.exc = 1'b1; d.cause = 4'd2; cf = 1'b0;
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Reservation station: 2 enqueues and 1 issue per cycle, oldest ready entry first
// ---------------------------------------------------------------------------------------------
module ooo_rs import ooo_pkg::*; #(parameter int N = RS_N) (
    input  logic                  clk, rst, flush,
    input  logic [7:0]            res_oh,       // branch resolved this cycle (one-hot checkpoint)
    input  logic                  res_mis,      // ... and it was mispredicted
    input  logic [1:0]            enq_v,        // port 0 is older; port 1 only together with port 0
    input  logic [1:0][RSU_W-1:0] enq_u,
    input  logic [1:0][6:0]       enq_p1, enq_p2,
    input  logic [1:0]            enq_r1, enq_r2,
    input  logic [7:0]            enq_mask,
    input  logic [4:0]            wk_v,
    input  logic [4:0][6:0]       wk_t,
    input  logic                  hold_div,     // do not issue divides
    output logic                  fr1, fr2,     // at least one / two free entries
    output logic                  iss_v,
    output logic                  iss_wk,       // issued entry writes a register
    output rsu_t                  iss_u,
    output logic [6:0]            iss_p1, iss_p2,
    output logic [7:0]            iss_mask
);
    logic [N-1:0] v, r1, r2, isdiv, req, gnt, we0, we1;
    logic [N-1:0][RSU_W-1:0] eu;
    logic [N-1:0][6:0] ep1, ep2;
    logic [N-1:0][7:0] em;
    rsu_t e0, e1;
    assign e0 = enq_u[0];
    assign e1 = enq_u[1];

    // two lowest free entries
    always_comb begin
        we0 = '0; we1 = '0; fr1 = 1'b0; fr2 = 1'b0;
        for (int i = 0; i < N; i++)
            if (!v[i]) begin
                if (!fr1)      begin fr1 = 1'b1; we0[i] = enq_v[0]; end
                else if (!fr2) begin fr2 = 1'b1; we1[i] = enq_v[1]; end
            end
    end

    for (genvar i = 0; i < N; i++) begin : g_e
        logic w1, w2;                           // operand produced this cycle
        always_ff @(posedge clk) begin
            w1 = (wk_v[0] && wk_t[0] == ep1[i]) || (wk_v[1] && wk_t[1] == ep1[i]) || (wk_v[2] && wk_t[2] == ep1[i]) ||
                 (wk_v[3] && wk_t[3] == ep1[i]) || (wk_v[4] && wk_t[4] == ep1[i]);
            w2 = (wk_v[0] && wk_t[0] == ep2[i]) || (wk_v[1] && wk_t[1] == ep2[i]) || (wk_v[2] && wk_t[2] == ep2[i]) ||
                 (wk_v[3] && wk_t[3] == ep2[i]) || (wk_v[4] && wk_t[4] == ep2[i]);
            if (we0[i] | we1[i]) begin
                eu[i]    <= we0[i] ? enq_u[0]  : enq_u[1];
                isdiv[i] <= we0[i] ? e0.op[2]  : e1.op[2];
                ep1[i]   <= we0[i] ? enq_p1[0] : enq_p1[1];
                ep2[i]   <= we0[i] ? enq_p2[0] : enq_p2[1];
                r1[i]    <= we0[i] ? enq_r1[0] : enq_r1[1];
                r2[i]    <= we0[i] ? enq_r2[0] : enq_r2[1];
                em[i]    <= enq_mask;
            end else begin
                r1[i] <= r1[i] | w1;
                r2[i] <= r2[i] | w2;
                em[i] <= em[i] & ~res_oh;
            end
            if (rst | flush)          v[i] <= 1'b0;
            else if (we0[i] | we1[i]) v[i] <= 1'b1;
            else if (gnt[i] | (res_mis & (|(em[i] & res_oh)))) v[i] <= 1'b0;
        end
    end
    assign req = v & r1 & r2 & ~(isdiv & {N{hold_div}});

    // age matrix: for i < j, older[i*N+j] = entry i is older than entry j
    logic [N*N-1:0] older;
    for (genvar i = 0; i < N; i++) begin : g_a
        for (genvar j = i + 1; j < N; j++) begin : g_b
            always_ff @(posedge clk) begin
                if (we1[i])      older[i*N+j] <= 1'b0;
                else if (we1[j]) older[i*N+j] <= 1'b1;
                else if (we0[i]) older[i*N+j] <= 1'b0;
                else if (we0[j]) older[i*N+j] <= 1'b1;
            end
        end
    end
    logic [N-1:0][N-1:0] elder;                 // elder[i]: entries older than i
    logic [N-1:0]        brow;
    always_comb begin
        elder = '0; brow = '0;
        for (int i = 0; i < N; i++) begin
            brow = '0;
            for (int j = 0; j < N; j++)
                if (j < i) brow[j] = older[j*N+i];
                else if (j > i) brow[j] = ~older[i*N+j];
            elder[i] = brow;
        end
    end
    always_comb begin
        gnt = '0;
        for (int i = 0; i < N; i++) gnt[i] = req[i] & ~(|(req & elder[i]));
    end

    logic [RSU_W-1:0] su;
    always_comb begin
        su = '0; iss_p1 = '0; iss_p2 = '0; iss_mask = '0;
        for (int i = 0; i < N; i++) begin
            su       |= eu[i]  & {RSU_W{gnt[i]}};
            iss_p1   |= ep1[i] & {7{gnt[i]}};
            iss_p2   |= ep2[i] & {7{gnt[i]}};
            iss_mask |= em[i]  & {8{gnt[i]}};
        end
    end
    assign iss_u  = su;
    assign iss_v  = |gnt;
    assign iss_wk = iss_v & iss_u.wr;
endmodule

// ---------------------------------------------------------------------------------------------
// Physical register file: 10 read ports, 5 write ports, register 0 reads as zero
// ---------------------------------------------------------------------------------------------
module ooo_prf import ooo_pkg::*; (
    input  logic             clk,
    input  logic [4:0]       we,
    input  logic [4:0][6:0]  wa,
    input  logic [4:0][31:0] wd,
    input  logic [9:0][6:0]  ra,
    output logic [9:0][31:0] rd
);
    logic [NPREG-1:0][31:0] regs;
    always_ff @(posedge clk) begin
        for (int k = 0; k < 5; k++)             // at most one port writes a given register
            if (we[k]) regs[wa[k]] <= wd[k];
        regs[0] <= 32'd0;
    end
    for (genvar k = 0; k < 10; k++) begin : g_p
        assign rd[k] = regs[ra[k]];
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Integer ALU (combinational): op = {alternate, funct3}
// ---------------------------------------------------------------------------------------------
module ooo_alu (
    input  logic [3:0]  op,
    input  logic [31:0] a, b,
    output logic [31:0] y
);
    wire        sub = (op == 4'b1000) | (op[2:1] == 2'b01);
    wire [32:0] s   = {1'b0, a} + {1'b0, sub ? ~b : b} + {32'd0, sub};
    wire        ltu = ~s[32];
    wire        lt  = (a[31] != b[31]) ? a[31] : ltu;
    wire signed [32:0] sr = $signed({op[3] & a[31], a}) >>> b[4:0];
    always_comb
        case (op[2:0])
        3'd0: y = s[31:0];
        3'd1: y = a << b[4:0];
        3'd2: y = {31'd0, lt};
        3'd3: y = {31'd0, ltu};
        3'd4: y = a ^ b;
        3'd5: y = sr[31:0];
        3'd6: y = a | b;
        default: y = a & b;
        endcase
endmodule

// ---------------------------------------------------------------------------------------------
// Multiplier (3-cycle pipeline) and divider (radix-2 restoring) sharing one result port.
// A finished divide waits while multiplies use the port.
// ---------------------------------------------------------------------------------------------
module ooo_muldiv import ooo_pkg::*; (
    input  logic        clk, rst, flush,
    input  logic [7:0]  res_oh,
    input  logic        res_mis,
    input  logic        x_v,
    input  rsu_t        x_u,
    input  logic [31:0] x_a, x_b,
    input  logic [7:0]  x_mask,
    output logic        div_busy,
    output logic        wb_v,
    output logic        wb_wr,
    output logic [6:0]  wb_prd,
    output logic [5:0]  wb_rob,
    output logic [31:0] wb_d
);
    wire [2:0] f3 = x_u.op[2:0];
    // multiply
    wire a_s = (f3 != 3'd3);                    // MUL MULH MULHSU: signed a
    wire b_s = (f3[1] == 1'b0);                 // MUL MULH: signed b
    logic signed [32:0] ma, mb;
    assign ma = {a_s & x_a[31], x_a};
    assign mb = {b_s & x_b[31], x_b};
    logic signed [65:0] p1;
    logic [31:0] p2;
    logic        v1, v2, hi1, wr1, wr2;
    logic [6:0]  prd1, prd2;
    logic [5:0]  rob1, rob2;
    logic [7:0]  m1, m2;
    wire x_go = x_v & ~flush & ~(res_mis & (|(x_mask & res_oh)));
    always_ff @(posedge clk) begin
        p1 <= ma * mb;
        hi1 <= (f3 != 3'd0); wr1 <= x_u.wr; prd1 <= x_u.prd; rob1 <= x_u.rob; m1 <= x_mask & ~res_oh;
        p2 <= hi1 ? p1[63:32] : p1[31:0];
        wr2 <= wr1; prd2 <= prd1; rob2 <= rob1; m2 <= m1 & ~res_oh;
        v1 <= ~rst & x_go & ~x_u.op[2];
        v2 <= ~rst & ~flush & v1 & ~(res_mis & (|(m1 & res_oh)));
    end

    // divide
    logic        dv;
    logic [5:0]  cnt;                           // iterations left
    logic [31:0] rem, quo, dvs;
    logic        negq, negr, isrem, dwr;
    logic [6:0]  dprd;
    logic [5:0]  drob;
    logic [7:0]  dm;
    wire         sgn  = ~f3[0];
    wire [32:0]  trial = {rem, quo[31]} - {1'b0, dvs};
    wire         d_kill = res_mis & (|(dm & res_oh));
    wire         d_done = dv & (cnt == 6'd0) & ~v2;
    always_ff @(posedge clk) begin
        if (rst | flush)          dv <= 1'b0;
        else if (x_go & x_u.op[2]) dv <= 1'b1;
        else if (d_kill | d_done) dv <= 1'b0;
        if (x_go & x_u.op[2]) begin
            cnt <= 6'd32; rem <= 32'd0;
            quo <= (sgn & x_a[31]) ? -x_a : x_a;
            dvs <= (sgn & x_b[31]) ? -x_b : x_b;
            negq <= sgn & (x_a[31] ^ x_b[31]) & (x_b != 32'd0);
            negr <= sgn & x_a[31];
            isrem <= f3[1]; dwr <= x_u.wr; dprd <= x_u.prd; drob <= x_u.rob;
            dm <= x_mask & ~res_oh;
        end else begin
            dm <= dm & ~res_oh;
            if (cnt != 6'd0) begin
                cnt <= cnt - 6'd1;
                rem <= trial[32] ? {rem[30:0], quo[31]} : trial[31:0];
                quo <= {quo[30:0], ~trial[32]};
            end
        end
    end
    assign div_busy = dv;

    wire [31:0] dsel = isrem ? rem : quo;
    wire        dneg = isrem ? negr : negq;
    assign wb_v   = v2 | (d_done & ~d_kill);
    assign wb_wr  = v2 ? wr2 : dwr;
    assign wb_prd = v2 ? prd2 : dprd;
    assign wb_rob = v2 ? rob2 : drob;
    assign wb_d   = v2 ? p2 : (dneg ? -dsel : dsel);
endmodule

// ---------------------------------------------------------------------------------------------
// Load/store unit: address stage, load queue, store queue with forwarding, data memory port
// ---------------------------------------------------------------------------------------------
module ooo_lsu import ooo_pkg::*; (
    input  logic            clk, rst, flush,
    input  logic [7:0]      res_oh,
    input  logic            res_mis,
    input  logic [4:0]      res_lqt, res_sqt,   // queue tails to restore on a mispredict
    // dispatch: queue slots are taken in program order
    input  logic [1:0]      ld_n, st_n,
    input  logic [1:0][6:0] ld_prd,
    input  logic [1:0]      ld_wr,
    input  logic [1:0][5:0] ld_rob,
    input  logic [1:0][4:0] ld_sqp,             // store queue tail seen by the load
    input  logic [7:0]      d_mask,
    output logic [4:0]      lq_head, lq_tail, sq_head, sq_tail,
    output logic            drained,            // no store waiting anywhere
    // address stage
    input  logic            x_v,
    input  rsu_t            x_u,
    input  logic [31:0]     x_a, x_b,
    input  logic [7:0]      x_mask,
    output logic            ag_done,            // store finished, or misaligned access
    output logic            ag_exc,
    output logic [5:0]      ag_rob,
    // commit
    input  logic [2:0]      cm_ld, cm_st,
    input  logic [5:0]      rob_head,
    output logic [31:0]     lq_head_addr, sq_cm_addr,   // for mtval
    // load result
    output logic            wb_v,
    output logic            wb_wr,
    output logic [6:0]      wb_prd,
    output logic [5:0]      wb_rob,
    output logic [31:0]     wb_d,
    // data memory
    output logic            dmem_req_valid,
    input  logic            dmem_req_ready,
    output logic            dmem_req_we,
    output logic [31:0]     dmem_req_addr,
    output logic [31:0]     dmem_req_wdata,
    output logic [3:0]      dmem_req_be,
    input  logic            dmem_resp_valid,
    input  logic [31:0]     dmem_resp_data
);
    // ---- address stage ----
    wire [31:0] xad  = x_a + x_u.imm;
    wire [1:0]  xsz  = x_u.op[1:0];
    wire        xst  = x_u.op[3];
    wire        xmis = (xsz == 2'd1 & xad[0]) | (xsz == 2'd2 & (xad[1:0] != 2'd0));
    wire [3:0]  xbe  = (xsz == 2'd0) ? (4'b0001 << xad[1:0]) : (xsz == 2'd1) ? (4'b0011 << xad[1:0]) : 4'b1111;
    wire [31:0] xwd  = (xsz == 2'd0) ? {4{x_b[7:0]}} : (xsz == 2'd1) ? {2{x_b[15:0]}} : x_b;
    wire        xgo  = x_v & ~flush & ~(res_mis & (|(x_mask & res_oh)));
    assign ag_done = xgo & (xst | xmis);
    assign ag_exc  = xmis;
    assign ag_rob  = x_u.rob;

    logic [4:0] sq_cptr;                        // first uncommitted store
    wire  [4:0] sq_cnt = sq_tail - sq_head;

    // ---- load queue ----
    logic [15:0]       lv, laok, lsent, lelig;
    logic [15:0][31:0] laddr;
    logic [15:0][2:0]  lf3;
    logic [15:0][6:0]  lprd;
    logic [15:0]       lwr;
    logic [15:0][5:0]  lrob;
    logic [15:0][4:0]  lsqp;
    logic [15:0][7:0]  lm;
    logic [4:0]        unk;                     // stores older than the first unknown address
    logic              pick_en, pick_v;
    logic [3:0]        pick;
    wire  [3:0]        lt0 = lq_tail[3:0], lt1 = lq_tail[3:0] + 4'd1;
    for (genvar i = 0; i < 16; i++) begin : g_lq
        wire d0 = (ld_n != 2'd0) & (lt0 == 4'(i));
        wire d1 = ld_n[1] & (lt1 == 4'(i));
        wire ax = xgo & ~xst & (x_u.lsq == 4'(i));
        wire kl = res_mis & (|(lm[i] & res_oh));
        // released by commit when the head pointer passes the entry
        wire [3:0] pos = 4'(i) - lq_head[3:0];
        wire rel = {1'b0, pos} < {2'b00, cm_ld};
        always_ff @(posedge clk) begin
            if (rst | flush)  lv[i] <= 1'b0;
            else if (d0 | d1) lv[i] <= 1'b1;
            else if (kl | rel) lv[i] <= 1'b0;
            if (d0 | d1) begin
                lprd[i] <= d0 ? ld_prd[0] : ld_prd[1];
                lwr[i]  <= d0 ? ld_wr[0]  : ld_wr[1];
                lrob[i] <= d0 ? ld_rob[0] : ld_rob[1];
                lsqp[i] <= d0 ? ld_sqp[0] : ld_sqp[1];
                lm[i]   <= d_mask;
            end else lm[i] <= lm[i] & ~res_oh;
            if (d0 | d1) laok[i] <= 1'b0; else if (ax & ~xmis) laok[i] <= 1'b1;
            if (ax) begin laddr[i] <= xad; lf3[i] <= x_u.op[2:0]; end
            if (d0 | d1) lsent[i] <= 1'b0; else if (pick_en & (pick == 4'(i))) lsent[i] <= 1'b1;
        end
    end
    // a load may go once every older store has its address; device loads wait until they are the
    // oldest instruction and all older stores have left
    logic [4:0]  nold;                          // older stores still queued (0..16)
    logic [31:0] lad;
    always_comb begin
        lelig = '0; nold = '0; lad = '0;
        for (int i = 0; i < 16; i++) begin
            nold = lsqp[i] - sq_head;
            lad  = laddr[i];
            lelig[i] = lv[i] & laok[i] & ~lsent[i] & (nold <= unk) & (~lad[31] | ((nold == 5'd0) & (lrob[i] == rob_head)));
        end
    end
    // oldest eligible load: from the head up, then the wrapped part
    always_comb begin
        pick_v = 1'b0; pick = 4'd0;
        for (int i = 15; i >= 0; i--) if (lelig[i] && 4'(i) <  lq_head[3:0]) begin pick_v = 1'b1; pick = 4'(i); end
        for (int i = 15; i >= 0; i--) if (lelig[i] && 4'(i) >= lq_head[3:0]) begin pick_v = 1'b1; pick = 4'(i); end
    end
    assign lq_head_addr = laddr[lq_head[3:0]];

    // ---- store queue ----
    logic [15:0]       sv, saok, scm;
    logic [15:0][31:0] saddr, sdata;
    logic [15:0][3:0]  sbe;
    logic              s_deq;
    wire  [3:0]        st0 = sq_tail[3:0], st1 = sq_tail[3:0] + 4'd1;
    for (genvar i = 0; i < 16; i++) begin : g_sq
        logic [7:0] m;
        wire d0 = (st_n != 2'd0) & (st0 == 4'(i));
        wire d1 = st_n[1] & (st1 == 4'(i));
        wire ax = xgo & xst & (x_u.lsq == 4'(i));
        wire kl = res_mis & (|(m & res_oh));
        wire [3:0] pos = 4'(i) - sq_cptr[3:0];
        wire cm = {1'b0, pos} < {2'b00, cm_st};
        always_ff @(posedge clk) begin
            if (rst)          sv[i] <= 1'b0;
            else if (d0 | d1) sv[i] <= 1'b1;
            else if ((flush & ~scm[i]) | kl | (s_deq & (sq_head[3:0] == 4'(i)))) sv[i] <= 1'b0;
            if (d0 | d1) begin saok[i] <= 1'b0; scm[i] <= 1'b0; m <= d_mask; end
            else begin
                m <= m & ~res_oh;
                if (ax) saok[i] <= 1'b1;
                if (cm) scm[i] <= 1'b1;
            end
            if (ax) begin saddr[i] <= xad; sdata[i] <= xwd; sbe[i] <= xbe; end
        end
    end
    assign sq_cm_addr = saddr[sq_cptr[3:0]];
    always_comb begin
        unk = 5'd16;
        for (int i = 15; i >= 0; i--) if (sv[i] && !saok[i] && 4'(i) <  sq_head[3:0]) unk = {1'b0, 4'(i) - sq_head[3:0]};
        for (int i = 15; i >= 0; i--) if (sv[i] && !saok[i] && 4'(i) >= sq_head[3:0]) unk = {1'b0, 4'(i) - sq_head[3:0]};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            lq_head <= '0; lq_tail <= '0; sq_head <= '0; sq_tail <= '0; sq_cptr <= '0;
        end else begin
            lq_head <= lq_head + {2'b00, cm_ld};
            sq_cptr <= sq_cptr + {2'b00, cm_st};
            if (s_deq) sq_head <= sq_head + 5'd1;
            if (flush)        begin lq_tail <= lq_head; sq_tail <= sq_cptr; end
            else if (res_mis) begin lq_tail <= res_lqt; sq_tail <= res_sqt; end
            else              begin lq_tail <= lq_tail + {3'd0, ld_n}; sq_tail <= sq_tail + {3'd0, st_n}; end
        end
    end

    // ---- load stage 1: search the store queue, then request memory or finish ----
    logic        l1v, l1wr;
    logic [31:0] l1ad;
    logic [2:0]  l1f3;
    logic [6:0]  l1prd;
    logic [5:0]  l1rob;
    logic [4:0]  l1sqp;
    logic [7:0]  l1m;
    wire         l1kill = flush | (res_mis & (|(l1m & res_oh)));
    wire  [3:0]  l1be = (l1f3[1:0] == 2'd0) ? (4'b0001 << l1ad[1:0]) : (l1f3[1:0] == 2'd1) ? (4'b0011 << l1ad[1:0]) : 4'b1111;
    wire  [4:0]  l1n  = l1sqp - sq_head;        // number of older stores still queued
    logic [3:0]  fm;                            // bytes supplied by the store queue
    logic [31:0] fd;
    logic [31:0] sad, sdt;
    logic [3:0]  spos, sbb;
    // walk the queue from its head: the youngest matching store wins for each byte
    logic [3:0]  sj;
    always_comb begin
        fm = '0; fd = '0; sad = '0; sdt = '0; spos = '0; sbb = '0; sj = '0;
        for (int w = 0; w < 2; w++)             // entries from the head up, then the wrapped part
            for (int i = 0; i < 16; i++) begin
                sj = 4'(i); spos = sj - sq_head[3:0];
                sad = saddr[i]; sdt = sdata[i]; sbb = sbe[i] & l1be;
                if ((sj < sq_head[3:0]) == (w == 1) && {1'b0, spos} < l1n && sad[31:2] == l1ad[31:2])
                    for (int b = 0; b < 4; b++)
                        if (sbb[b]) begin fm[b] = 1'b1; fd[8*b +: 8] = sdt[8*b +: 8]; end
            end
    end

    logic       rq_v;                           // request register towards memory
    wire        rq_free = ~rq_v | dmem_req_ready;
    logic [3:0] mq_head, mq_tail;
    wire  [3:0] mq_cnt  = mq_tail - mq_head;
    wire        l1need  = (fm != l1be);         // some byte must come from memory
    wire        ld_req  = l1v & ~l1kill & l1need & ~mq_cnt[3];
    wire        st_req  = sv[sq_head[3:0]] & scm[sq_head[3:0]];
    wire        st_pri  = (sq_cnt >= 5'd12);    // stores go first when the queue fills up
    wire        ld_go   = rq_free & ld_req & ~(st_req & st_pri);
    assign      s_deq   = rq_free & st_req & ~(ld_req & ~st_pri);
    wire        ld_fwd  = l1v & ~l1kill & ~l1need & ~dmem_resp_valid;
    wire        l1free  = ~l1v | l1kill | ld_go | ld_fwd;
    assign pick_en = pick_v & l1free;

    logic [7:0] pm;
    assign pm = lm[pick];
    always_ff @(posedge clk) begin
        if (rst | flush) l1v <= 1'b0;
        else if (l1free) l1v <= pick_v & ~(res_mis & (|(pm & res_oh)));
        if (l1free) begin
            l1ad <= laddr[pick]; l1f3 <= lf3[pick]; l1prd <= lprd[pick]; l1wr <= lwr[pick];
            l1rob <= lrob[pick]; l1sqp <= lsqp[pick]; l1m <= pm & ~res_oh;
        end else l1m <= l1m & ~res_oh;
    end

    wire [31:0] s_had = saddr[sq_head[3:0]];
    always_ff @(posedge clk) begin
        if (rst) rq_v <= 1'b0;
        else if (rq_free) rq_v <= ld_go | s_deq;
        if (rq_free) begin
            dmem_req_we    <= s_deq;
            dmem_req_addr  <= s_deq ? {s_had[31:2], 2'b00} : {l1ad[31:2], 2'b00};
            dmem_req_wdata <= sdata[sq_head[3:0]];
            dmem_req_be    <= s_deq ? sbe[sq_head[3:0]] : l1be;
        end
    end
    assign dmem_req_valid = rq_v;
    assign drained = (sq_head == sq_tail) & ~rq_v;

    // ---- loads waiting for memory, in request order ----
    typedef struct packed {
        logic        wr;
        logic [6:0]  prd;
        logic [5:0]  rob;
        logic [2:0]  f3;
        logic [1:0]  lo;
        logic [3:0]  fm;
        logic [31:0] fd;
    } mq_t;
    localparam int MQ_W = $bits(mq_t);
    mq_t mq_in, mh, wsel;
    always_comb begin
        mq_in.wr = l1wr; mq_in.prd = l1prd; mq_in.rob = l1rob; mq_in.f3 = l1f3; mq_in.lo = l1ad[1:0];
        mq_in.fm = fm; mq_in.fd = fd;
    end
    logic [MQ_W-1:0] mq [0:7];
    logic [7:0]      mdead;                     // squashed: drop the response
    logic [7:0][7:0] mm;
    for (genvar i = 0; i < 8; i++) begin : g_mq
        wire ps = ld_go & (mq_tail[2:0] == 3'(i));
        always_ff @(posedge clk) begin
            if (ps) begin mm[i] <= l1m & ~res_oh; mdead[i] <= 1'b0; end
            else begin
                mm[i] <= mm[i] & ~res_oh;
                if (flush | (res_mis & (|(mm[i] & res_oh)))) mdead[i] <= 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (ld_go) mq[mq_tail[2:0]] <= mq_in;
        if (rst) begin mq_head <= '0; mq_tail <= '0; end
        else begin
            if (ld_go) mq_tail <= mq_tail + 4'd1;
            if (dmem_resp_valid) mq_head <= mq_head + 4'd1;
        end
    end
    assign mh = mq[mq_head[2:0]];
    logic [7:0] mhm;
    assign mhm = mm[mq_head[2:0]];
    wire rs_ok = dmem_resp_valid & ~mdead[mq_head[2:0]] & ~flush & ~(res_mis & (|(mhm & res_oh)));

    // ---- merge, align, extend, write back ----
    logic [31:0] wd, wl;
    logic [31:0] ext;
    assign wsel = dmem_resp_valid ? mh : mq_in;
    for (genvar b = 0; b < 4; b++) begin : g_mrg
        assign wd[8*b +: 8] = wsel.fm[b] ? wsel.fd[8*b +: 8] : dmem_resp_data[8*b +: 8];
    end
    always_comb begin
        wl = wd >> {wsel.lo, 3'b000};
        case (wsel.f3)
        3'd0: ext = {{24{wl[7]}}, wl[7:0]};
        3'd1: ext = {{16{wl[15]}}, wl[15:0]};
        3'd4: ext = {24'd0, wl[7:0]};
        3'd5: ext = {16'd0, wl[15:0]};
        default: ext = wl;
        endcase
    end
    always_ff @(posedge clk) begin
        wb_v <= ~rst & (rs_ok | ld_fwd);
        wb_wr <= wsel.wr; wb_prd <= wsel.prd; wb_rob <= wsel.rob; wb_d <= ext;
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Machine-mode CSRs, counters, trap state
// ---------------------------------------------------------------------------------------------
module ooo_csr (
    input  logic        clk, rst,
    // CSR instruction (executes alone, never speculative)
    input  logic        x_v,
    input  logic [1:0]  x_op,                   // 1 write, 2 set, 3 clear
    input  logic        x_wen,
    input  logic [11:0] x_addr,
    input  logic [31:0] x_src,
    output logic [31:0] x_rdata,
    output logic        x_ill,
    // trap entry and return
    input  logic        trap_v,
    input  logic        trap_irq,
    input  logic [3:0]  trap_cause,
    input  logic [29:0] trap_pc,
    input  logic [31:0] trap_val,
    input  logic        mret_v,
    output logic [29:0] trap_vec,
    output logic [29:0] epc,
    // interrupts and counters
    input  logic        irq_software, irq_timer, irq_external,
    output logic        irq_pend,
    output logic [3:0]  irq_cause,
    input  logic [2:0]  retire
);
    logic        mie, mpie, tvm;
    logic [2:0]  ie, ip;                        // {external, timer, software}
    logic [29:0] tvec, mepc;
    logic [31:0] mscratch, mtval;
    logic        mc_irq;
    logic [3:0]  mc_code;
    logic [63:0] mcycle, minstret;
    logic        ihold;                         // an explicit minstret write replaces that instruction's count

    logic        known;
    logic [31:0] wv;
    always_comb begin
        known = 1'b1; x_rdata = 32'd0;
        case (x_addr)
        12'h300: x_rdata = {19'd0, 2'b11, 3'd0, mpie, 3'd0, mie, 3'd0};
        12'h301: x_rdata = 32'h40001100;        // misa: RV32IM
        12'h304: x_rdata = {20'd0, ie[2], 3'd0, ie[1], 3'd0, ie[0], 3'd0};
        12'h305: x_rdata = {tvec, 1'b0, tvm};
        12'h340: x_rdata = mscratch;
        12'h341: x_rdata = {mepc, 2'b00};
        12'h342: x_rdata = {mc_irq, 27'd0, mc_code};
        12'h343: x_rdata = mtval;
        12'h344: x_rdata = {20'd0, ip[2], 3'd0, ip[1], 3'd0, ip[0], 3'd0};
        12'hb00, 12'hc00: x_rdata = mcycle[31:0];
        12'hb80, 12'hc80: x_rdata = mcycle[63:32];
        12'hb02, 12'hc02: x_rdata = minstret[31:0];
        12'hb82, 12'hc82: x_rdata = minstret[63:32];
        12'h310, 12'hf11, 12'hf12, 12'hf13, 12'hf14, 12'hf15: x_rdata = 32'd0;
        default: known = 1'b0;
        endcase
        case (x_op)
        2'd2: wv = x_rdata | x_src;
        2'd3: wv = x_rdata & ~x_src;
        default: wv = x_src;
        endcase
    end
    assign x_ill = ~known | (x_wen & (x_addr[11:10] == 2'b11));
    wire we = x_v & x_wen & ~x_ill;

    always_ff @(posedge clk) begin
        ip <= {irq_external, irq_timer, irq_software};
        if (rst) begin
            mie <= 1'b0; mpie <= 1'b0; ie <= '0; ip <= '0; tvec <= '0; tvm <= 1'b0; mepc <= '0;
            mscratch <= '0; mtval <= '0; mc_irq <= 1'b0; mc_code <= '0;
            mcycle <= '0; minstret <= '0; ihold <= 1'b0;
        end else begin
            mcycle <= mcycle + 64'd1;
            if (retire != 3'd0) begin
                ihold <= 1'b0;
                if (!ihold) minstret <= minstret + {61'd0, retire};
            end
            if (we)
                case (x_addr)
                12'h300: begin mie <= wv[3]; mpie <= wv[7]; end
                12'h304: ie <= {wv[11], wv[7], wv[3]};
                12'h305: begin tvec <= wv[31:2]; tvm <= wv[0]; end
                12'h340: mscratch <= wv;
                12'h341: mepc <= wv[31:2];
                12'h342: begin mc_irq <= wv[31]; mc_code <= wv[3:0]; end
                12'h343: mtval <= wv;
                12'hb00: mcycle[31:0] <= wv;
                12'hb80: mcycle[63:32] <= wv;
                12'hb02: begin minstret[31:0] <= wv; ihold <= 1'b1; end
                12'hb82: begin minstret[63:32] <= wv; ihold <= 1'b1; end
                default: ;
                endcase
            if (trap_v) begin
                mepc <= trap_pc; mc_irq <= trap_irq; mc_code <= trap_cause; mtval <= trap_val;
                mpie <= mie; mie <= 1'b0;
            end else if (mret_v) begin
                mie <= mpie; mpie <= 1'b1;
            end
        end
    end
    wire [2:0] act = ie & ip;
    assign irq_pend  = mie & (|act);
    assign irq_cause = act[2] ? 4'd11 : act[0] ? 4'd3 : 4'd7;
    assign trap_vec  = tvec + ((tvm & trap_irq) ? {26'd0, trap_cause} : 30'd0);
    assign epc = mepc;
endmodule

// ---------------------------------------------------------------------------------------------
// Core
// ---------------------------------------------------------------------------------------------
module ooo_core import ooo_pkg::*; #(
    parameter logic [31:0] RESET_PC = 32'h0000_0000
) (
    input  logic         clk,
    input  logic         rst,
    output logic         imem_req_valid,
    input  logic         imem_req_ready,
    output logic [31:0]  imem_req_addr,
    input  logic         imem_resp_valid,
    input  logic [127:0] imem_resp_data,
    output logic         dmem_req_valid,
    input  logic         dmem_req_ready,
    output logic         dmem_req_we,
    output logic [31:0]  dmem_req_addr,
    output logic [31:0]  dmem_req_wdata,
    output logic [3:0]   dmem_req_be,
    input  logic         dmem_resp_valid,
    input  logic [31:0]  dmem_resp_data,
    input  logic         irq_software,
    input  logic         irq_timer,
    input  logic         irq_external,
    output logic [2:0]   retire_cnt
);
    // ---- table initialization after reset ----
    logic [10:0] icnt;
    wire         init = ~icnt[10];
    always_ff @(posedge clk) if (rst) icnt <= '0; else if (init) icnt <= icnt + 11'd1;

    // ---- pipeline-wide control ----
    logic        flush;                         // trap, trap return, FENCE.I or interrupt at commit
    logic [29:0] flush_pc;
    logic        res_v, res_mis, res_exc, res_tk;       // branch resolved in the previous cycle
    logic [2:0]  res_tag;
    logic [5:0]  res_rob;
    logic [29:0] res_pc;
    binfo_t      res_bi;
    wire  [7:0]  res_oh = res_v ? (8'd1 << res_tag) : 8'd0;

    // =========================================================================================
    // Fetch and decode
    // =========================================================================================
    logic         pk_v, pk_deq;
    logic [127:0] pk_inst;
    fmeta_t       pk_m;
    logic         dredir, dr_go;                // redirect from decode
    logic [29:0]  dr_pc, dr_link, dr_tgt_pc;
    logic [1:0]   dr_typ;
    logic         dr_jal;

    wire         res_cnd = (res_bi.typ == BT_COND);
    wire  [29:0] res_link = res_bi.pc + 30'd1;
    wire  [1:0]  ctr_b = res_bi.own ? res_bi.ctr : 2'b01;
    wire  [1:0]  ctr_n = res_tk ? ((ctr_b == 2'b11) ? 2'b11 : ctr_b + 2'd1) : ((ctr_b == 2'b00) ? 2'b00 : ctr_b - 2'd1);
    wire         rbtb = res_v & res_mis & res_tk;

    ooo_fetch #(.RESET_PC(RESET_PC)) u_fetch (
        .clk, .rst, .init, .init_a(icnt[9:0]), .flush, .flush_pc,
        .redir((res_v & res_mis) | dr_go),
        .redir_pc((res_v & res_mis) ? res_pc : dr_pc),
        .redir_ghr((res_v & res_mis) ? (res_cnd ? {res_bi.ghr[8:0], res_tk} : res_bi.ghr)
                                     : ((pk_m.cnd & ~pk_m.tk) ? {pk_m.ghr[8:0], 1'b0} : pk_m.ghr)),
        .redir_rptr((res_v & res_mis) ? res_bi.rptr : pk_m.rptr),
        .redir_rtop((res_v & res_mis) ? res_bi.rtop : pk_m.rtop),
        .redir_typ((res_v & res_mis) ? res_bi.typ : dr_typ),
        .redir_link((res_v & res_mis) ? res_link : dr_link),
        .btb_we(rbtb | (dr_go & dr_jal)),
        .btb_pc(rbtb ? res_bi.pc : dr_tgt_pc),
        .btb_typ(rbtb ? res_bi.typ : dr_typ),
        .btb_tgt(rbtb ? res_pc : dr_pc),
        .pht_we(res_v & ~res_exc & res_cnd & (res_tk | res_bi.own)), .pht_wa(res_bi.idx), .pht_wd(ctr_n),
        .imem_req_valid, .imem_req_ready, .imem_req_addr, .imem_resp_valid, .imem_resp_data,
        .pk_v, .pk_inst, .pk_meta(pk_m), .pk_deq);

    logic [3:0][DEC_W-1:0] dd;
    logic [3:0]            djal, dcf, dval;
    logic [3:0][29:0]      dtgt;
    for (genvar i = 0; i < 4; i++) begin : g_dec
        dec_t d;
        ooo_decode u_dec (.ins(pk_inst[32*i +: 32]), .pc({pk_m.pc[29:2], 2'(i)}), .d(d),
                          .jal(djal[i]), .cf(dcf[i]), .tgt(dtgt[i]));
        assign dd[i] = d;
    end
    // trim the block to the instructions on the predicted path; fix predictions decode can disprove
    dec_t        djd;
    logic        dstop, dptk;
    logic [1:0]  djs;
    always_comb begin
        dval = '0; dstop = 1'b0; dredir = 1'b0; dr_pc = pk_m.tgt; dr_jal = 1'b0; djs = 2'd0; dptk = pk_m.tk;
        for (int i = 0; i < 4; i++)
            if (2'(i) >= pk_m.pc[1:0] && !dstop) begin
                dval[i] = 1'b1;
                if (djal[i]) begin
                    dstop = 1'b1; djs = 2'(i); dptk = 1'b0;
                    if (!(pk_m.tk && pk_m.slot == 2'(i) && pk_m.tgt == dtgt[i])) begin
                        dredir = 1'b1; dr_jal = 1'b1; dr_pc = dtgt[i];
                    end
                end else if (pk_m.tk && pk_m.slot == 2'(i)) begin
                    dstop = 1'b1;
                    if (!dcf[i]) begin          // stale entry: not a branch
                        dredir = 1'b1; dptk = 1'b0; dr_pc = {pk_m.pc[29:2], 2'(i)} + 30'd1;
                    end
                end
            end
        djd = dd[djs];
        dr_tgt_pc = {pk_m.pc[29:2], djs};
        dr_link = dr_tgt_pc + 30'd1;
        dr_typ = (dr_jal && (djd.rd == 5'd1 || djd.rd == 5'd5)) ? BT_CALL : BT_JUMP;
    end

    // rename register: one decoded block, consumed from the front
    logic [3:0][DEC_W-1:0] rdec;
    logic [3:0]            rrem, acc;           // slots left; slots renamed this cycle
    fmeta_t                rm;
    wire                   rnext = ((rrem & ~acc) == 4'd0);
    assign pk_deq = pk_v & rnext & ~flush & ~(res_v & res_mis);
    assign dr_go  = pk_deq & dredir;
    always_ff @(posedge clk) begin
        if (rst | flush | (res_v & res_mis)) rrem <= '0;
        else if (rnext) rrem <= pk_v ? dval : 4'd0;
        else rrem <= rrem & ~acc;
        if (rnext) begin rdec <= dd; rm <= pk_m; rm.tk <= dptk; end
    end

    // =========================================================================================
    // Rename and dispatch
    // =========================================================================================
    logic [31:0][6:0] rat, arat, map;           // speculative and committed map tables
    logic [NPREG-1:0] busy;                     // result not yet produced
    logic [6:0]       rob_head, rob_tail;
    wire  [6:0]       rob_cnt = rob_tail - rob_head;
    wire              rob_empty = (rob_cnt == 7'd0);
    logic [6:0]       fl_head, fl_tail;
    wire  [6:0]       fl_cnt = fl_tail - fl_head;
    logic [3:0][6:0]  fl_rd;
    logic [7:0]       bmask;                    // checkpoints in use
    logic [7:0][7:0]  bt_mask;
    logic [4:0]       lq_head, lq_tail, sq_head, sq_tail;
    wire  [4:0]       lq_cnt = lq_tail - lq_head, sq_cnt = sq_tail - sq_head;
    logic             drained, irq_pend, ser_q;
    logic [NPIPE-1:0] fr1, fr2;
    logic [NPIPE-1:0] en0, en1;                 // enqueue ports used, and by which slot
    logic [NPIPE-1:0][1:0] sl0, sl1;
    logic [4:0]       wk_v;
    logic [4:0][6:0]  wk_t;
    logic [1:0]       rr, rrn;                  // ALU steering

    logic [3:0][RSU_W-1:0] su;
    logic [3:0][6:0]  sp1, sp2, spn;
    logic [3:0]       snw, sr1, sr2;
    logic [2:0]       nrob, npr;
    logic [1:0]       nld, nst;
    logic             stop, ok, rs_ok, ckpt, nser;
    logic [2:0]       btag, trs;
    logic             tag_av;
    logic [3:0][ROB_W-1:0] rw;
    logic [3:0]       rw_done, rw_exc;
    logic [1:0][6:0]  ld_prd;
    logic [1:0]       ld_wr;
    logic [1:0][5:0]  ld_rob;
    logic [1:0][4:0]  ld_sqp;
    logic [1:0]       c0, c1, c2;
    logic             isld, isst;
    dec_t   u;
    rsu_t   ru;
    rob_t   rp;
    binfo_t bi;
    logic [6:0] pnew;

    always_comb begin
        tag_av = 1'b0; btag = 3'd0;
        for (int i = 7; i >= 0; i--) if (!bmask[i]) begin tag_av = 1'b1; btag = 3'(i); end
    end

    always_comb begin
        map = rat; acc = '0; nrob = '0; npr = '0; nld = '0; nst = '0; ckpt = 1'b0; nser = 1'b0;
        en0 = '0; en1 = '0; sl0 = '0; sl1 = '0; rrn = rr; su = '0; sp1 = '0; sp2 = '0; spn = '0; snw = '0;
        rw = '0; rw_done = '0; rw_exc = '0; ld_prd = '0; ld_wr = '0; ld_rob = '0; ld_sqp = '0;
        bi = '0; u = '0; ru = '0; rp = '0; ok = 1'b0; rs_ok = 1'b0; trs = '0; pnew = '0;
        c0 = '0; c1 = '0; c2 = '0; isld = 1'b0; isst = 1'b0;
        stop = init | flush | (res_v & res_mis) | irq_pend | (ser_q & ~rob_empty);
        for (int i = 0; i < 4; i++) begin
            u = rdec[i];
            isld = (u.fu == FU_MEM) & ~u.op[3];
            isst = (u.fu == FU_MEM) & u.op[3];
            pnew = u.wr ? fl_rd[npr[1:0]] : 7'd0;
            sp1[i] = map[u.rs1];
            sp2[i] = map[u.rs2];
            // choose a reservation station; ALU operations rotate over the three ALU pipes
            c0 = rrn;
            c1 = (c0 == 2'd2) ? 2'd0 : c0 + 2'd1;
            c2 = (c1 == 2'd2) ? 2'd0 : c1 + 2'd1;
            case (u.fu)
            FU_ALU: trs = (en0[c0] ? (fr2[c0] & ~en1[c0]) : fr1[c0]) ? {1'b0, c0} :
                          (en0[c1] ? (fr2[c1] & ~en1[c1]) : fr1[c1]) ? {1'b0, c1} : {1'b0, c2};
            FU_MD:   trs = 3'd3;
            FU_MEM:  trs = 3'd4;
            default: trs = 3'd0;
            endcase
            rs_ok = (u.fu == FU_NONE) | (en0[trs] ? (fr2[trs] & ~en1[trs]) : fr1[trs]);
            ok = rs_ok & (({4'd0, nrob} + rob_cnt) < 7'd64) & (~u.wr | ({4'd0, npr} < fl_cnt)) &
                 (~isld | (({3'd0, nld} + lq_cnt) < 5'd16)) & (~isst | (({3'd0, nst} + sq_cnt) < 5'd16)) &
                 ((u.fu != FU_BR) | tag_av) &
                 (~u.ser | (rob_empty & (nrob == 3'd0) & (~u.fen | drained)));
            if (rrem[i] & ~stop) begin
                if (!ok) stop = 1'b1;
                else begin
                    acc[i] = 1'b1;
                    ru.fu = u.fu; ru.op = u.op; ru.isel = u.isel; ru.imm = u.imm; ru.wr = u.wr; ru.prd = pnew;
                    ru.rob = rob_tail[5:0] + {3'd0, nrob}; ru.btag = btag;
                    ru.lsq = isst ? sq_tail[3:0] + {2'd0, nst} : lq_tail[3:0] + {2'd0, nld};
                    su[i] = ru;
                    rp.pc = {rm.pc[29:2], 2'(i)}; rp.rd = u.rd; rp.wr = u.wr; rp.prd = pnew; rp.pold = map[u.rd];
                    rp.ld = isld; rp.st = isst; rp.sys = u.sys; rp.cause = u.cause;
                    rw[nrob[1:0]] = rp;
                    rw_done[nrob[1:0]] = (u.fu == FU_NONE);
                    rw_exc[nrob[1:0]] = u.exc;
                    if (u.fu != FU_NONE) begin
                        if (!en0[trs]) begin en0[trs] = 1'b1; sl0[trs] = 2'(i); end
                        else begin en1[trs] = 1'b1; sl1[trs] = 2'(i); end
                    end
                    if (u.fu == FU_ALU) rrn = c1;
                    if (u.wr) begin
                        map[u.rd] = pnew; snw[i] = 1'b1; spn[i] = pnew; npr = npr + 3'd1;
                    end
                    if (isld) begin
                        ld_prd[nld[0]] = pnew; ld_wr[nld[0]] = u.wr; ld_rob[nld[0]] = ru.rob;
                        ld_sqp[nld[0]] = sq_tail + {3'd0, nst};
                        nld = nld + 2'd1;
                    end
                    if (isst) nst = nst + 2'd1;
                    nrob = nrob + 3'd1;
                    if (u.fu == FU_BR) begin
                        ckpt = 1'b1; stop = 1'b1;
                        bi.pc = rp.pc; bi.ptk = rm.tk & (rm.slot == 2'(i)); bi.ptgt = rm.tgt;
                        bi.own = rm.cnd & (rm.slot == 2'(i));
                        bi.typ = ~u.op[3] ? BT_COND : (u.rd == 5'd1 || u.rd == 5'd5) ? BT_CALL :
                                 (u.rd == 5'd0 && (u.rs1 == 5'd1 || u.rs1 == 5'd5)) ? BT_RET : BT_JUMP;
                        bi.ghr = rm.ghr; bi.idx = rm.idx; bi.ctr = rm.ctr; bi.rptr = rm.rptr; bi.rtop = rm.rtop;
                        bi.flh = fl_head + {4'd0, npr}; bi.lqt = lq_tail + {3'd0, nld}; bi.sqt = sq_tail + {3'd0, nst};
                    end
                    if (u.ser) begin nser = 1'b1; stop = 1'b1; end
                end
            end
        end
    end

    // source ready at dispatch: produced already or woken this cycle, and not renamed by an
    // older instruction of the same group
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            sr1[i] = ~busy[sp1[i]];
            sr2[i] = ~busy[sp2[i]];
            for (int k = 0; k < 5; k++) begin
                if (wk_v[k] && wk_t[k] == sp1[i]) sr1[i] = 1'b1;
                if (wk_v[k] && wk_t[k] == sp2[i]) sr2[i] = 1'b1;
            end
            for (int k = 0; k < 4; k++) begin
                if (k < i && snw[k] && spn[k] == sp1[i]) sr1[i] = 1'b0;
                if (k < i && snw[k] && spn[k] == sp2[i]) sr2[i] = 1'b0;
            end
        end
    end
    logic [NPREG-1:0] bset, bclr;
    always_comb begin
        bset = '0; bclr = '0;
        for (int k = 0; k < 4; k++) if (snw[k])  bset |= NPREG'(1) << spn[k];
        for (int k = 0; k < 5; k++) if (wk_v[k]) bclr |= NPREG'(1) << wk_t[k];
    end
    always_ff @(posedge clk)
        if (rst | flush) busy <= '0;
        else busy <= bset | (busy & ~bclr);

    // checkpoints
    logic [7:0][223:0] bt_rat;
    logic [BI_W-1:0]   bt_info [0:7];
    wire  [7:0]        dmask = bmask & ~res_oh;     // branches the dispatched group depends on
    always_ff @(posedge clk) begin
        if (ckpt) bt_info[btag] <= bi;
        if (ckpt) bt_rat[btag] <= map;
    end
    for (genvar i = 0; i < 8; i++) begin : g_bt
        always_ff @(posedge clk) begin
            if (ckpt && btag == 3'(i)) bt_mask[i] <= dmask;
            else bt_mask[i] <= bt_mask[i] & ~res_oh;
            if (rst | flush) bmask[i] <= 1'b0;
            else if (ckpt && btag == 3'(i)) bmask[i] <= 1'b1;
            else if (res_oh[i] | (res_mis & (|(bt_mask[i] & res_oh)))) bmask[i] <= 1'b0;
        end
    end

    // =========================================================================================
    // Commit
    // =========================================================================================
    logic [63:0]           rdone, rexc;
    logic [3:0][ROB_W-1:0] hq;
    logic [3:0]            cm_v;                // committed this cycle
    logic [3:0][29:0]      cm_pc;
    logic [3:0][4:0]       cm_rd;
    logic [3:0]            cm_wr;
    logic [3:0][6:0]       cm_prd;
    logic [3:0][6:0]       pu;                  // physical registers returned to the free list
    logic [2:0]            npu, ncm, cm_ld, cm_st;
    logic                  cgo, sp_v, trap_v, mret_v, fencei_v, irq_v;
    logic [3:0]            irq_cause;
    logic [29:0]           trap_vec, epc, rpc0;
    logic [31:0]           trap_val, lq_head_addr, sq_cm_addr, bx_tgt;
    logic [31:0][6:0]      arat_n;
    logic [5:0]            ci;
    rob_t                  h, h0;
    always_comb begin
        cgo = 1'b1; cm_v = '0; cm_pc = '0; cm_rd = '0; cm_wr = '0; cm_prd = '0; pu = '0;
        npu = '0; ncm = '0; cm_ld = '0; cm_st = '0; arat_n = arat; h = '0; ci = '0;
        for (int k = 0; k < 4; k++) begin
            h = hq[k];
            ci = rob_head[5:0] + 6'(k);
            if (!(7'(k) < rob_cnt && rdone[ci] && !rexc[ci] && h.sys == SYS_NONE)) cgo = 1'b0;
            cm_pc[k] = h.pc; cm_rd[k] = h.rd; cm_wr[k] = h.wr; cm_prd[k] = h.prd;
            if (cgo) begin
                cm_v[k] = 1'b1; ncm = ncm + 3'd1;
                if (h.ld) cm_ld = cm_ld + 3'd1;
                if (h.st) cm_st = cm_st + 3'd1;
                if (h.wr) begin arat_n[h.rd] = h.prd; pu[npu[1:0]] = h.pold; npu = npu + 3'd1; end
            end
        end
    end
    // the oldest instruction traps or needs a pipeline flush
    assign h0 = hq[0];
    assign sp_v     = ~rob_empty & rdone[rob_head[5:0]] & (rexc[rob_head[5:0]] | (h0.sys != SYS_NONE));
    assign mret_v   = sp_v & ~rexc[rob_head[5:0]] & (h0.sys == SYS_MRET);
    assign fencei_v = sp_v & ~rexc[rob_head[5:0]] & (h0.sys == SYS_FENCEI);
    // interrupts are taken between instructions, with an empty ROB, before the next one to rename
    assign irq_v    = irq_pend & rob_empty & (rrem != 4'd0);
    assign trap_v   = (sp_v & rexc[rob_head[5:0]]) | irq_v;
    assign flush    = sp_v | irq_v;
    assign rpc0     = {rm.pc[29:2], rrem[0] ? 2'd0 : rrem[1] ? 2'd1 : rrem[2] ? 2'd2 : 2'd3};
    assign flush_pc = trap_v ? trap_vec : mret_v ? epc : h0.pc + 30'd1;
    always_comb begin
        trap_val = 32'd0;
        if (!irq_v)
            case (h0.cause)
            4'd0: trap_val = bx_tgt;
            4'd4: trap_val = lq_head_addr;
            4'd6: trap_val = sq_cm_addr;
            default: ;
            endcase
    end
    assign retire_cnt = ncm + {2'd0, mret_v | fencei_v};

    // ROB payload: 4 banks, one write and one read each, because a group is contiguous
    for (genvar b = 0; b < 4; b++) begin : g_rob
        logic [ROB_W-1:0] mem [0:15];
        wire  [1:0] wk = 2'(b) - rob_tail[1:0];     // which instruction of the group lands here
        wire  [5:0] wi = rob_tail[5:0] + {4'd0, wk};
        wire  [1:0] rk = 2'(b) - rob_head[1:0];
        wire  [5:0] ri = rob_head[5:0] + {4'd0, rk};
        always_ff @(posedge clk) if ({1'b0, wk} < nrob) mem[wi[5:2]] <= rw[wk];
        logic [ROB_W-1:0] q;
        assign q = mem[ri[5:2]];
    end
    logic [3:0][ROB_W-1:0] rq;
    assign rq = {g_rob[3].q, g_rob[2].q, g_rob[1].q, g_rob[0].q};
    for (genvar k = 0; k < 4; k++) begin : g_hq
        wire [1:0] b = rob_head[1:0] + 2'(k);
        assign hq[k] = rq[b];
    end

    // completion ports: ALU pipes 0-2, branch, multiply/divide, load result, address stage
    logic [6:0]      dn_v, dn_e;
    logic [6:0][5:0] dn_i;
    logic [63:0] aset, adone, aexc, dset, eset;
    logic [5:0]  ai;
    always_comb begin
        aset = '0; adone = '0; aexc = '0; dset = '0; eset = '0; ai = '0;
        for (int k = 0; k < 4; k++) begin           // newly allocated entries
            ai = rob_tail[5:0] + 6'(k);
            if (3'(k) < nrob) begin
                aset |= 64'd1 << ai;
                adone |= {63'd0, rw_done[k]} << ai;
                aexc |= {63'd0, rw_exc[k]} << ai;
            end
        end
        for (int k = 0; k < 7; k++)
            if (dn_v[k]) begin
                dset |= 64'd1 << dn_i[k];
                eset |= {63'd0, dn_e[k]} << dn_i[k];
            end
    end
    always_ff @(posedge clk) begin
        rdone <= (rdone & ~aset) | adone | (dset & ~aset);
        rexc  <= (rexc & ~aset & ~dset) | aexc | (eset & ~aset);
    end

    // free list: a circular queue of 64 register numbers in 4 banks. Entries handed out stay in
    // place until their instruction commits, so squashing only moves the head pointer back.
    for (genvar b = 0; b < 4; b++) begin : g_fl
        logic [6:0] mem [0:15];
        wire  [1:0] wk = 2'(b) - fl_tail[1:0];
        wire  [5:0] wi = fl_tail[5:0] + {4'd0, wk};
        wire  [1:0] rk = 2'(b) - fl_head[1:0];
        wire  [5:0] ri = fl_head[5:0] + {4'd0, rk};
        always_ff @(posedge clk)
            if (init) mem[icnt[3:0]] <= 7'd32 + {1'b0, icnt[3:0], 2'(b)};
            else if ({1'b0, wk} < npu) mem[wi[5:2]] <= pu[wk];
        logic [6:0] q;
        assign q = mem[ri[5:2]];
    end
    logic [3:0][6:0] flq;
    assign flq = {g_fl[3].q, g_fl[2].q, g_fl[1].q, g_fl[0].q};
    for (genvar k = 0; k < 4; k++) begin : g_flr
        wire [1:0] b = fl_head[1:0] + 2'(k);
        assign fl_rd[k] = flq[b];
    end

    wire [223:0] ckr = bt_rat[res_tag];
    for (genvar r = 0; r < 32; r++) begin : g_map
        always_ff @(posedge clk) begin
            if (rst) begin rat[r] <= 7'(r); arat[r] <= 7'(r); end
            else begin
                arat[r] <= arat_n[r];
                if (flush)                rat[r] <= arat[r];
                else if (res_v & res_mis) rat[r] <= ckr[7*r +: 7];
                else                      rat[r] <= map[r];
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            rob_head <= '0; rob_tail <= '0; fl_head <= '0; fl_tail <= 7'd64; rr <= '0; ser_q <= 1'b0;
        end else begin
            rr <= rrn;
            fl_tail <= fl_tail + {4'd0, npu};
            if (flush) begin
                rob_head <= '0; rob_tail <= '0; fl_head <= {~fl_tail[6], fl_tail[5:0]}; ser_q <= 1'b0;
            end else begin
                rob_head <= rob_head + {4'd0, ncm};
                if (res_v & res_mis) begin
                    // tail right after the branch; its index is less than 64 ahead of the head
                    rob_tail <= rob_head + {1'b0, res_rob - rob_head[5:0]} + 7'd1;
                    fl_head  <= res_bi.flh;
                end else begin
                    rob_tail <= rob_tail + {4'd0, nrob};
                    fl_head  <= fl_head + {4'd0, npr};
                end
                if (nrob != 3'd0) ser_q <= nser; else if (rob_empty) ser_q <= 1'b0;
            end
        end
    end

    // =========================================================================================
    // Issue, register read, execute
    // =========================================================================================
    logic [NPIPE-1:0]            iv, iwk, rv, xv;
    logic [NPIPE-1:0][RSU_W-1:0] iu, ruv, xuv;
    logic [NPIPE-1:0][6:0]       ip1, ip2, rp1, rp2;
    logic [NPIPE-1:0][7:0]       im, rmk, xm;
    logic [NPIPE-1:0][31:0]      xa, xb;
    logic [9:0][6:0]             pra;
    logic [9:0][31:0]            prd;
    logic [4:0]                  pwe;
    logic [4:0][6:0]             pwa;
    logic [4:0][31:0]            pwd;
    logic                        div_busy, hold_div;
    rsu_t                        ru3, xu3;
    assign ru3 = ruv[3];
    assign xu3 = xuv[3];
    // one divide at a time: also count divides on their way to the divider
    assign hold_div = div_busy | (rv[3] & ru3.op[2]) | (xv[3] & xu3.op[2]);

    for (genvar p = 0; p < NPIPE; p++) begin : g_pipe
        rsu_t iuo, ruo;
        wire  hold = (p == 3) & hold_div;
        ooo_rs u_rs (
            .clk, .rst, .flush, .res_oh, .res_mis(res_v & res_mis),
            .enq_v({en1[p], en0[p]}), .enq_u({su[sl1[p]], su[sl0[p]]}),
            .enq_p1({sp1[sl1[p]], sp1[sl0[p]]}), .enq_p2({sp2[sl1[p]], sp2[sl0[p]]}),
            .enq_r1({sr1[sl1[p]], sr1[sl0[p]]}), .enq_r2({sr2[sl1[p]], sr2[sl0[p]]}),
            .enq_mask(dmask), .wk_v, .wk_t, .hold_div(hold),
            .fr1(fr1[p]), .fr2(fr2[p]), .iss_v(iv[p]), .iss_wk(iwk[p]), .iss_u(iuo),
            .iss_p1(ip1[p]), .iss_p2(ip2[p]), .iss_mask(im[p]));
        assign iu[p] = iuo;
        assign ruo = ruv[p];
        assign pra[2*p]   = rp1[p];
        assign pra[2*p+1] = rp2[p];
        logic [31:0] a, b;
        always_comb begin
            a = prd[2*p]; b = prd[2*p+1];
            for (int k = 0; k < 3; k++) begin       // results of the ALU pipes this cycle
                if (pwe[k] && pwa[k] == rp1[p]) a = pwd[k];
                if (pwe[k] && pwa[k] == rp2[p]) b = pwd[k];
            end
            if (ruo.isel) b = ruo.imm;
        end
        always_ff @(posedge clk) begin
            rv[p] <= ~rst & ~flush & iv[p] & ~(res_v & res_mis & (|(im[p] & res_oh)));
            xv[p] <= ~rst & ~flush & rv[p] & ~(res_v & res_mis & (|(rmk[p] & res_oh)));
            ruv[p] <= iu[p]; rp1[p] <= ip1[p]; rp2[p] <= ip2[p]; rmk[p] <= im[p] & ~res_oh;
            xuv[p] <= ruv[p]; xa[p] <= a; xb[p] <= b; xm[p] <= rmk[p] & ~res_oh;
        end
    end

    ooo_prf u_prf (.clk, .we(pwe), .wa(pwa), .wd(pwd), .ra(pra), .rd(prd));

    // ---- ALU pipes; pipe 0 also executes branches and CSR instructions ----
    logic [31:0] csr_rd, link;
    logic        csr_ill;
    rsu_t        x0u, x4u;
    assign x0u = xuv[0];
    assign x4u = xuv[4];
    for (genvar p = 0; p < 3; p++) begin : g_alu
        rsu_t        xu;
        logic [31:0] y;
        assign xu = xuv[p];
        ooo_alu u_alu (.op(xu.op), .a(xa[p]), .b(xb[p]), .y(y));
        assign pwe[p] = xv[p] & xu.wr;
        assign pwa[p] = xu.prd;
        if (p == 0) begin : g_y0
            assign pwd[p] = (xu.fu == FU_BR) ? link : (xu.fu == FU_CSR) ? csr_rd : y;
            assign dn_v[p] = xv[p] & (xu.fu != FU_BR);
            assign dn_e[p] = (xu.fu == FU_CSR) & csr_ill;
        end else begin : g_y
            assign pwd[p] = y;
            assign dn_v[p] = xv[p];
            assign dn_e[p] = 1'b0;
        end
        assign dn_i[p] = xu.rob;
        assign wk_v[p] = iwk[p];                // wake dependents at issue
        rsu_t iuo;
        assign iuo = iu[p];
        assign wk_t[p] = iuo.prd;
    end

    // branch unit: compare with the prediction, act on the result in the next cycle
    binfo_t      xbi;
    assign xbi = bt_info[x0u.btag];
    wire         x_br  = xv[0] & (x0u.fu == FU_BR);
    wire         b_eq  = (xa[0] == xb[0]);
    wire         b_ltu = (xa[0] < xb[0]);
    wire         b_lt  = (xa[0][31] != xb[0][31]) ? xa[0][31] : b_ltu;
    wire         b_tk  = x0u.op[3] | (x0u.op[0] ^ (~x0u.op[2] ? b_eq : x0u.op[1] ? b_ltu : b_lt));
    wire  [31:0] b_ind = xa[0] + x0u.imm;
    wire  [31:0] b_tgt = (x0u.op == BR_JALR) ? {b_ind[31:1], 1'b0} : x0u.imm;
    wire         b_exc = b_tk & b_tgt[1];
    wire  [29:0] b_p1  = xbi.pc + 30'd1;
    assign link = {b_p1, 2'b00};
    wire         x_kill = flush | (res_v & res_mis & (|(xm[0] & res_oh)));
    always_ff @(posedge clk) begin
        res_v   <= ~rst & x_br & ~x_kill;
        res_tag <= x0u.btag; res_rob <= x0u.rob; res_bi <= xbi; res_tk <= b_tk; res_exc <= b_exc;
        res_mis <= ~b_exc & ((b_tk != xbi.ptk) | (b_tk & (b_tgt[31:2] != xbi.ptgt)));
        res_pc  <= b_tk ? b_tgt[31:2] : b_p1;
    end
    assign dn_v[3] = res_v;
    assign dn_e[3] = res_exc;
    assign dn_i[3] = res_rob;

    // target of the oldest misaligned jump or branch, for mtval
    logic       bx_v;
    logic [5:0] bx_rob;
    logic [7:0] bx_m;
    wire  [5:0] age_new = x0u.rob - rob_head[5:0], age_old = bx_rob - rob_head[5:0];
    wire        bx_kill = res_v & res_mis & (|(bx_m & res_oh));
    always_ff @(posedge clk) begin
        if (rst | flush) bx_v <= 1'b0;
        else if (x_br & ~x_kill & b_exc & (~bx_v | bx_kill | (age_new < age_old))) begin
            bx_v <= 1'b1; bx_rob <= x0u.rob; bx_tgt <= b_tgt; bx_m <= xm[0] & ~res_oh;
        end else begin
            if (bx_kill) bx_v <= 1'b0;
            bx_m <= bx_m & ~res_oh;
        end
    end

    wire x_csr = xv[0] & (x0u.fu == FU_CSR);
    ooo_csr u_csr (
        .clk, .rst, .x_v(x_csr), .x_op(x0u.op[1:0]), .x_wen(x0u.imm[17]), .x_addr(x0u.imm[11:0]),
        .x_src(x0u.op[2] ? {27'd0, x0u.imm[16:12]} : xa[0]), .x_rdata(csr_rd), .x_ill(csr_ill),
        .trap_v, .trap_irq(irq_v), .trap_cause(irq_v ? irq_cause : h0.cause), .trap_pc(irq_v ? rpc0 : h0.pc), .trap_val,
        .mret_v, .trap_vec, .epc, .irq_software, .irq_timer, .irq_external, .irq_pend, .irq_cause, .retire(retire_cnt));

    // ---- multiply/divide pipe ----
    logic m_v, m_wr, l_v, l_wr;
    ooo_muldiv u_md (
        .clk, .rst, .flush, .res_oh, .res_mis(res_v & res_mis), .x_v(xv[3]), .x_u(xu3), .x_a(xa[3]), .x_b(xb[3]), .x_mask(xm[3]),
        .div_busy, .wb_v(m_v), .wb_wr(m_wr), .wb_prd(pwa[3]), .wb_rob(dn_i[4]), .wb_d(pwd[3]));
    assign pwe[3] = m_v & m_wr;
    assign dn_v[4] = m_v;
    assign dn_e[4] = 1'b0;

    // ---- load/store pipe ----
    ooo_lsu u_lsu (
        .clk, .rst, .flush, .res_oh, .res_mis(res_v & res_mis), .res_lqt(res_bi.lqt), .res_sqt(res_bi.sqt),
        .ld_n(nld), .st_n(nst), .ld_prd, .ld_wr, .ld_rob, .ld_sqp, .d_mask(dmask),
        .lq_head, .lq_tail, .sq_head, .sq_tail, .drained,
        .x_v(xv[4]), .x_u(x4u), .x_a(xa[4]), .x_b(xb[4]), .x_mask(xm[4]),
        .ag_done(dn_v[6]), .ag_exc(dn_e[6]), .ag_rob(dn_i[6]),
        .cm_ld, .cm_st, .rob_head(rob_head[5:0]), .lq_head_addr, .sq_cm_addr,
        .wb_v(l_v), .wb_wr(l_wr), .wb_prd(pwa[4]), .wb_rob(dn_i[5]), .wb_d(pwd[4]),
        .dmem_req_valid, .dmem_req_ready, .dmem_req_we, .dmem_req_addr, .dmem_req_wdata, .dmem_req_be,
        .dmem_resp_valid, .dmem_resp_data);
    assign pwe[4] = l_v & l_wr;
    assign dn_v[5] = l_v;
    assign dn_e[5] = 1'b0;

    // multiplies, divides and loads wake their dependents when they write the register file
    assign wk_v[4:3] = pwe[4:3];
    assign wk_t[3] = pwa[3];
    assign wk_t[4] = pwa[4];
endmodule
