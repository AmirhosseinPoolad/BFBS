// simt_gpu: programmable SIMT processor (GPU compute unit array) with on-chip global memory.
//
// CORES shader cores execute one kernel over an index space of work-groups. A core interleaves WARPS warps; a warp is
// LANES threads that share a program counter. Threads of a warp may take different branches: a stack of {pc, thread mask}
// per warp runs the paths one after the other and joins them again.
//
// Thread state: 32 registers of 32 bits (not cleared at start), 4 predicates P0..P3.
//
// Work-groups: a group is 2^wg_log warps (2^wg_log * LANES threads) on one core. Groups are handed to cores as soon as a core
// has an aligned set of free warps. Every group owns the scratchpad share of its warps, SLINES * LANES / WARPS words
// each; local addresses wrap inside it. Global memory has GBANKS * GLINES * LANES words; addresses wrap.
//
// Instruction word
//   [63:58] op   [57] guarded   [56] guard inverted   [55:54] guard predicate   [53:49] rd   [48:44] ra   [43:39] rb
//   [38:34] rc   [33] operand b is the immediate   [32] 0   [31:0] immediate
//   A guarded instruction acts only in threads whose predicate (xor inverted) is 1.
//    0 NOP
//    1 EXIT    the threads end; other threads of the warp go on (from the stack if none is active)
//    2 BRA     threads that pass the guard go to imm. If only some do, {next pc, the others} is pushed.
//    3 SSY     push {imm, active threads}: the point where a following divergence joins (guard ignored)
//    4 SYNC    pop {pc, threads} and continue there; threads that have ended are left out (guard ignored)
//    5 BAR     wait until all unfinished warps of the group are at a barrier (guard ignored)
//    8 MOV     rd = b              9 S2R   rd = special register imm[3:0]     10 SEL  rd = P[rc[1:0]] ^ rc[2] ? a : b
//   16 ADD    17 SUB (a - b)      18 AND  19 OR  20 XOR   21 SHL  22 SHR  23 SAR (count b[4:0])   24 MIN  25 MAX (signed)
//   26 MAD24   rd = low 32 bits of a[23:0] * b[23:0] + c, factors signed
//   27 ISET    P[rd[1:0]] = a rel b, rc[2:0] = 0 eq, 1 ne, 2 lt, 3 le, 4 lt unsigned, 5 le unsigned
//   32 FMA (a*b + c)   33 FADD   34 FMUL   35 FMIN   36 FMAX   37 FSET (relations 0..3)   38 I2F   39 F2I
//   40 FRCP, 41 FRSQ   seeds of 1/a and 1/sqrt(a), with relative error below 2^-7.9 for normal finite results.
//   FRCP returns signed 2^-126 at |a| = 2^126 and signed zero for larger magnitudes through infinity.
//   48 LDG  rd = global[ra + imm]   49 STG  global[ra + imm] = rb    50 LDL, 51 STL  the same in the scratchpad
//   Addresses count 32-bit words. If threads of one warp store to the same word, the highest thread wins.
//   Special registers: 0 thread in warp, 1 thread in group, 2 group, 3 global thread number, 4 threads per group,
//   5 number of groups, 6 core, 7 warp slot, 8..15 kernel arguments.
//
// Arithmetic uses the binary32 format. Subnormal inputs become signed zero. FADD, FMUL and fused FMA round once to
// 24 significant bits, nearest even, with unrestricted exponent. A rounded magnitude below 2^-126 becomes signed zero.
// Thus 2^-126 - 2^-150 flushes to zero, while binary32 rounding at subnormal precision would give 2^-126.
// NaN results are 7fc00000. FMIN/FMAX return the other operand if one is NaN
// and order -0 below +0; relations take the zeros as equal and are false with NaN, except ne. F2I truncates and saturates, NaN gives 0.
//
// Errors end the warp and set a sticky bit of err: 0 stack overflow (more than SDEPTH entries), 1 SYNC with an empty stack,
// 2 undefined op. Cleared by the next launch.
//
// Memory order: accesses of one core are done in the order of issue, so a barrier also orders memory inside a group.
// Groups on different cores have no order before the end of the kernel.
//
// Host port (valid / ready; one access at a time; h_sel 3 and the h_addr values not listed for h_sel 2 are not used)
//   h_sel 0: write instruction h_addr.
//   h_sel 1: global memory, 64 bits: words 2 * h_addr (low half) and 2 * h_addr + 1. Reads answer on r_valid / r_data.
//   h_sel 2: write h_addr 0: launch, {entry pc [57:48], wg_log [34:32], groups [15:0]} (groups = 0 ends at once).
//            write h_addr 4..7: arguments {2i+1, 2i} with i = h_addr - 4.
//   Selections 0 and 2 are write only and wait while busy. busy falls when all threads have ended and all stores are in memory.
//
// Reset (one clock is enough) ends the kernel, clears err and holds h_ready low. Every accepted instruction or argument write
// reaches all cores in order, including writes in flight at reset. Memories retain their contents. Pending global memory accesses
// may be dropped. A launch accepted before reset is aborted.
//
// Pipeline: an issued instruction reads registers, predicates and operands in 3 clocks and writes its result 12 clocks after
// it was selected. A core issues one instruction per clock as long as enough warps are ready; one warp alone reaches two
// instructions in five clocks, and an instruction that needs the result of the one before follows it after 14 clocks.
// A load takes an issue slot when each of its lines is read, and writes in that slot. A memory instruction needs one clock per
// different line (LANES words) its threads touch, two for global memory, and a core starts at most one in three clocks.
// Global lines also wait for the bank arbiter: a bank serves one line per clock.
//
// Limits: 2^wg_log <= WARPS. A divergence keeps at least one thread on each side, so SDEPTH >= LANES - 1 + (nested SSY) is
// always enough for structured code.
//
// Parameters: CORES >= 1. The others are powers of two: LANES >= 4, WARPS >= 2, GBANKS >= 2, GLINES >= 2, SLINES >= WARPS,
// SDEPTH >= 2, 64 <= IDEPTH <= 1024.

module simt_gpu #(
  parameter int CORES  = 32,
  parameter int LANES  = 32,
  parameter int WARPS  = 16,
  parameter int IDEPTH = 1024,
  parameter int SLINES = 1024,
  parameter int SDEPTH = 64,
  parameter int GBANKS = 8,
  parameter int GLINES = 2048
) (
  input  logic        clk,
  input  logic        rst,
  input  logic        h_valid,
  output logic        h_ready,
  input  logic        h_write,
  input  logic [1:0]  h_sel,
  input  logic [31:0] h_addr,
  input  logic [63:0] h_wdata,
  output logic        r_valid,
  output logic [63:0] r_data,
  output logic        busy,
  output logic [2:0]  err
);
  localparam int LW   = LANES * 32;                       // bits per line
  localparam int BKW  = $clog2(GBANKS);
  localparam int GLW  = $clog2(GLINES);
  localparam int LNW  = $clog2(LANES);
  localparam int NRQ  = CORES + 1;                        // requesters: cores, host
  localparam int RQW  = $clog2(NRQ);
  localparam int CIW  = CORES > 1 ? $clog2(CORES) : 1;

  // ------------------------------------------------------------------------------------------------ host port
  logic         hq_v, hq_we, hq_wait;                     // global memory access of the host
  logic [31:0]  hq_a;
  logic [63:0]  hq_d;
  logic         cb_v, cb_sel;                             // configuration bus: 0 instruction, 1 launch and arguments
  logic [9:0]   cb_a;
  logic [63:0]  cb_d;
  logic         h_go, launch;
  logic [NRQ-1:0] gnt;                                    // registered grants
  logic [8:0]   h_pipe;                                   // read in the bank pipeline

  assign h_ready = !rst && (h_sel == 2'd1 ? !hq_v && !hq_wait : !busy);
  assign h_go    = h_valid & h_ready;
  assign launch  = h_go && h_sel == 2'd2 && h_write && h_addr[2:0] == 3'd0;

  always_ff @(posedge clk) begin
    cb_v   <= h_go && h_write && !h_sel[0];
    cb_sel <= h_sel[1];
    cb_a   <= h_addr[9:0];
    cb_d   <= h_wdata;
    if (h_go && h_sel == 2'd1) begin
      hq_v    <= 1'b1;
      hq_we   <= h_write;
      hq_a    <= h_addr;
      hq_d    <= h_wdata;
      hq_wait <= !h_write;
    end
    if (gnt[CORES]) hq_v <= 1'b0;
    h_pipe <= {h_pipe[7:0], gnt[CORES] & ~hq_we};
    if (r_valid) hq_wait <= 1'b0;
    if (rst) begin
      hq_v    <= 1'b0;
      hq_wait <= 1'b0;
      h_pipe  <= '0;
    end
  end

  // ------------------------------------------------------------------------------------------------ dispatcher
  localparam int SETTLE = CORES + 24;                     // configuration bus delay; also longer than any store in flight
  logic [15:0]           groups, gnext;
  logic [$clog2(SETTLE+1)-1:0] settle;
  logic [CORES-1:0]      want, start, idle;
  logic [15:0]           start_gid;
  logic [CIW-1:0]        dptr, dsel;
  logic                  dgo;
  logic [CORES-1:0]      dcand;

  assign dcand = want & ~start;
  always_comb begin                                       // round robin over the cores that have room
    dsel = '0;
    dgo  = 1'b0;
    for (int i = CORES - 1; i >= 0; i--)
      if (dcand[i]) dsel = CIW'(i);
    for (int i = CORES - 1; i >= 0; i--)
      if (dcand[i] && CIW'(i) >= dptr) dsel = CIW'(i);
    dgo = |dcand && busy && settle == 0 && gnext != groups;
  end

  always_ff @(posedge clk) begin
    start     <= dgo ? CORES'(1) << dsel : '0;
    start_gid <= gnext;
    if (dgo) begin
      gnext <= gnext + 1'b1;
      dptr  <= dsel == CIW'(CORES - 1) ? '0 : dsel + 1'b1;
    end
    // "settle" runs down once before the first group (configuration bus) and once after the last thread has ended
    if (gnext == groups && (!(&idle) || |start)) settle <= ($clog2(SETTLE+1))'(SETTLE);
    else if (settle != 0)                        settle <= settle - 1'b1;
    if (busy && gnext == groups && settle == 0 && &idle && start == '0) busy <= 1'b0;
    if (launch) begin
      busy   <= 1'b1;
      groups <= h_wdata[15:0];
      gnext  <= '0;
      settle <= ($clog2(SETTLE+1))'(SETTLE);
    end
    if (rst) begin
      busy   <= 1'b0;
      start  <= '0;
      dptr   <= '0;
      gnext  <= '0;
      groups <= '0;
      settle <= '0;
    end
  end

  // ------------------------------------------------------------------------------------------------ cores
  logic [NRQ-1:0]             rq_v, rq_we;
  logic [NRQ-1:0][BKW-1:0]    rq_bk;
  logic [NRQ-1:0][GLW-1:0]    rq_ln;
  logic [NRQ-1:0][LANES-1:0]  rq_wm;
  logic [NRQ-1:0][LW-1:0]     rq_wd;
  logic [CORES-1:0][BKW-1:0]  rs_bk;
  logic [GBANKS-1:0][LW-1:0]  bq;                         // bank outputs, 9 clocks after the grant
  logic [CORES-1:0][2:0]      c_err;

  for (genvar c = 0; c < CORES; c++) begin : g_core
    logic        cv, cs;                                  // accepted configuration drains across reset
    logic [9:0]  ca;
    logic [63:0] cd;
    if (c == 0) begin : g_first
      always_ff @(posedge clk) begin
        cv <= cb_v;  cs <= cb_sel;  ca <= cb_a;  cd <= cb_d;
      end
    end else begin : g_next
      always_ff @(posedge clk) begin
        cv <= g_core[c-1].cv;  cs <= g_core[c-1].cs;  ca <= g_core[c-1].ca;  cd <= g_core[c-1].cd;
      end
    end
    gpu_core #(.CORE(c), .LANES(LANES), .WARPS(WARPS), .IDEPTH(IDEPTH), .SLINES(SLINES), .SDEPTH(SDEPTH),
               .GBANKS(GBANKS), .GLINES(GLINES)) u_core (
      .clk, .rst, .cb_v(cv), .cb_sel(cs), .cb_a(ca), .cb_d(cd),
      .want(want[c]), .start(start[c]), .start_gid, .idle(idle[c]), .err(c_err[c]),
      .rq_v(rq_v[c]), .rq_we(rq_we[c]), .rq_bk(rq_bk[c]), .rq_ln(rq_ln[c]), .rq_wm(rq_wm[c]), .rq_wd(rq_wd[c]),
      .gnt(gnt[c]), .rs_bk(rs_bk[c]), .rs_line(bq[rs_bk[c]]));
  end

  always_comb begin
    err = '0;
    for (int c = 0; c < CORES; c++) err |= c_err[c];
  end

  // host as the last requester; it moves two words of a line
  logic [LNW-2:0] hq_pair;
  assign hq_pair      = hq_a[LNW-2:0];
  assign rq_v[CORES]  = hq_v;
  assign rq_we[CORES] = hq_we;
  assign rq_bk[CORES] = hq_a[LNW-1 +: BKW];
  assign rq_ln[CORES] = hq_a[LNW-1+BKW +: GLW];
  assign rq_wm[CORES] = LANES'(3) << {hq_pair, 1'b0};
  assign rq_wd[CORES] = {(LANES/2){hq_d}};

  logic [LW-1:0] h_line;
  assign h_line = bq[hq_a[LNW-1 +: BKW]];
  always_ff @(posedge clk) begin
    r_valid <= h_pipe[8] & ~rst;
    r_data  <= h_line[hq_pair * 64 +: 64];
  end

  // ------------------------------------------------------------------------------------------------ global memory
  // Clock 0 is the clock in which the registered grant is seen: 1 request register, 2 memory input, 3 memory output,
  // 4..9 output pipeline. The delay is the same for every access, so answers need no flow control.
  logic [GBANKS-1:0][NRQ-1:0] bgnt;
  always_comb begin
    gnt = '0;
    for (int b = 0; b < GBANKS; b++) gnt |= bgnt[b];
  end

  for (genvar b = 0; b < GBANKS; b++) begin : g_bank
    logic [NRQ-1:0]   cand;
    logic [RQW-1:0]   ptr, sel, sel_q;
    logic             any, any_q;
    logic             v1, we1, v2, we2;
    logic [GLW-1:0]   ln1, ln2;
    logic [LANES-1:0] wm1, wm2;
    logic [LW-1:0]    wd1, wd2, q;
    logic [LW-1:0]    mem [GLINES];

    for (genvar r = 0; r < NRQ; r++) begin : g_cand
      assign cand[r] = rq_v[r] && rq_bk[r] == BKW'(b) && !gnt[r];
    end
    always_comb begin
      sel = '0;
      for (int i = NRQ - 1; i >= 0; i--)
        if (cand[i]) sel = RQW'(i);
      for (int i = NRQ - 1; i >= 0; i--)
        if (cand[i] && RQW'(i) >= ptr) sel = RQW'(i);
      any = |cand;
    end
    always_ff @(posedge clk) begin
      any_q   <= any & ~rst;
      sel_q   <= sel;
      bgnt[b] <= any && !rst ? NRQ'(1) << sel : '0;
      if (any) ptr <= sel == RQW'(NRQ - 1) ? '0 : sel + 1'b1;
      v1  <= any_q & ~rst;
      we1 <= rq_we[sel_q];
      ln1 <= rq_ln[sel_q];
      wm1 <= rq_wm[sel_q];
      if (any_q) wd1 <= rq_wd[sel_q];
      v2  <= v1 & ~rst;
      we2 <= v1 & we1 & ~rst;
      ln2 <= ln1;
      wm2 <= wm1;
      wd2 <= wd1;
      if (rst) ptr <= '0;
    end
    always_ff @(posedge clk) begin
      for (int j = 0; j < LANES; j++)
        if (we2 && wm2[j]) mem[ln2][j*32 +: 32] <= wd2[j*32 +: 32];
      q <= mem[ln2];
    end
    for (genvar p = 4; p <= 9; p++) begin : g_out
      logic [LW-1:0] d;
      if (p == 4) begin : g_i always_ff @(posedge clk) d <= q; end
      else        begin : g_p always_ff @(posedge clk) d <= g_out[p-1].d; end
    end
    assign bq[b] = g_out[9].d;
  end
endmodule

// One shader core. Clock numbers tN count from the clock in which an instruction is selected (t0).
module gpu_core #(
  parameter int CORE = 0, LANES = 32, WARPS = 16, IDEPTH = 1024, SLINES = 1024, SDEPTH = 64, GBANKS = 8, GLINES = 2048
) (
  input  logic                      clk,
  input  logic                      rst,
  input  logic                      cb_v,
  input  logic                      cb_sel,
  input  logic [9:0]                cb_a,
  input  logic [63:0]               cb_d,
  output logic                      want,
  input  logic                      start,
  input  logic [15:0]               start_gid,
  output logic                      idle,
  output logic [2:0]                err,
  output logic                      rq_v,
  output logic                      rq_we,
  output logic [$clog2(GBANKS)-1:0] rq_bk,
  output logic [$clog2(GLINES)-1:0] rq_ln,
  output logic [LANES-1:0]          rq_wm,
  output logic [LANES*32-1:0]       rq_wd,
  input  logic                      gnt,
  output logic [$clog2(GBANKS)-1:0] rs_bk,
  input  logic [LANES*32-1:0]       rs_line
);
  localparam int LW   = LANES * 32;
  localparam int WW   = $clog2(WARPS);
  localparam int LNW  = $clog2(LANES);
  localparam int PCW  = $clog2(IDEPTH);
  localparam int SPW  = $clog2(SDEPTH);
  localparam int BKW  = $clog2(GBANKS);
  localparam int SLW  = $clog2(SLINES);
  localparam int GAW  = BKW + $clog2(GLINES) + LNW;       // global word address
  localparam int SAW  = SLW + LNW;                        // scratchpad word address
  localparam int AW   = GAW > SAW ? GAW : SAW;
  localparam int TGW  = AW - LNW;                         // line address
  localparam int SHW  = SAW - WW;                         // scratchpad words per warp, log2

  typedef enum logic [5:0] {
    OP_NOP = 0, OP_EXIT = 1, OP_BRA = 2, OP_SSY = 3, OP_SYNC = 4, OP_BAR = 5, OP_MOV = 8, OP_S2R = 9, OP_SEL = 10,
    OP_ADD = 16, OP_SUB = 17, OP_AND = 18, OP_OR = 19, OP_XOR = 20, OP_SHL = 21, OP_SHR = 22, OP_SAR = 23, OP_MIN = 24,
    OP_MAX = 25, OP_MAD24 = 26, OP_ISET = 27, OP_FMA = 32, OP_FADD = 33, OP_FMUL = 34, OP_FMIN = 35, OP_FMAX = 36,
    OP_FSET = 37, OP_I2F = 38, OP_F2I = 39, OP_FRCP = 40, OP_FRSQ = 41, OP_LDG = 48, OP_STG = 49, OP_LDL = 50, OP_STL = 51
  } op_t;

  // ------------------------------------------------------------------------------------------------ configuration
  logic [7:0][31:0] args;
  logic [PCW-1:0]   entry;
  logic [2:0]       wlog;
  logic [15:0]      ngroups;
  logic [WW-1:0]    wgm;                                  // warp number bits inside a group
  logic             clr_err;
  assign wgm = WW'((16'd1 << wlog) - 16'd1);

  always_ff @(posedge clk) begin
    clr_err <= cb_v && cb_sel && !cb_a[2];
    if (cb_v && cb_sel) begin
      if (cb_a[2]) {args[{cb_a[1:0], 1'b1}], args[{cb_a[1:0], 1'b0}]} <= cb_d;
      else begin
        entry   <= cb_d[48 +: PCW];
        wlog    <= cb_d[34:32];
        ngroups <= cb_d[15:0];
      end
    end
  end

  // ------------------------------------------------------------------------------------------------ warp state
  logic [WARPS-1:0]            act;                       // warp slot in use
  logic [WARPS-1:0]            dying;                     // no threads left, waits for its last writes
  logic [WARPS-1:0]            blk;                       // control instruction not resolved yet
  logic [WARPS-1:0]            bar;                       // at a barrier
  logic [WARPS-1:0]            popq;                      // wants the next stack entry
  logic [WARPS-1:0][LANES-1:0] mask, alive;
  logic [WARPS-1:0][SPW:0]     sp;
  logic [WARPS-1:0][15:0]      gid;
  logic [WARPS-1:0]            rdy, rdy_mem;              // head instruction may issue
  logic [WARPS-1:0]            f_req, f_ep;
  logic [WARPS-1:0][PCW-1:0]   fpc;
  logic [WARPS-1:0][PCW-1:0]   h_pc;
  logic [WARPS-1:0][63:0]      h_in;
  logic [WARPS-1:0][8:0]       h_dec;
  logic [WARPS-1:0]            rel;                       // barrier release
  logic [WARPS-1:0]            gfree;                     // first warp of a free group slot

  // group start: lowest free aligned slot
  logic [WW-1:0] g_first;
  always_comb begin
    g_first = '0;
    for (int w = WARPS - 1; w >= 0; w--)
      if (gfree[w]) g_first = WW'(w);
  end
  always_ff @(posedge clk) begin
    want <= |gfree & ~start & ~rst;
    idle <= ~|act & ~start;
  end

  // ------------------------------------------------------------------------------------------------ fetch
  logic            f0_v, f1_v, f2_v, f1_ep, f2_ep;
  logic [WW-1:0]   f0_w, f1_w, f2_w, fptr;
  logic [PCW-1:0]  f1_pc, f2_pc;
  logic [63:0]     f2_q;
  logic [63:0]     imem [IDEPTH];
  logic [8:0]      f2_dec;

  always_comb begin
    f0_w = '0;
    for (int w = WARPS - 1; w >= 0; w--)
      if (f_req[w]) f0_w = WW'(w);
    for (int w = WARPS - 1; w >= 0; w--)
      if (f_req[w] && WW'(w) >= fptr) f0_w = WW'(w);
    f0_v = |f_req;
  end
  always_ff @(posedge clk) begin
    if (f0_v) fptr <= f0_w + 1'b1;
    f1_v  <= f0_v & ~rst;
    f1_w  <= f0_w;
    f1_pc <= fpc[f0_w];
    f1_ep <= f_ep[f0_w];
    f2_v  <= f1_v & ~rst;
    f2_w  <= f1_w;
    f2_pc <= f1_pc;
    f2_ep <= f1_ep;
    if (rst) fptr <= '0;
  end
  always_ff @(posedge clk) begin
    if (cb_v && !cb_sel) imem[cb_a[PCW-1:0]] <= cb_d;
    f2_q <= imem[f1_pc];
  end

  // decode: {reads a, reads b, reads c, writes rd, writes predicate, reads predicate rc, memory, store, control}
  always_comb begin
    case (f2_q[63:58])
      OP_NOP:                                                   f2_dec = 9'b000_000_000;
      OP_MOV:                                                   f2_dec = {1'b0, ~f2_q[33], 7'b0_100_000};
      OP_S2R:                                                   f2_dec = 9'b000_100_000;
      OP_SEL:                                                   f2_dec = {1'b1, ~f2_q[33], 7'b0_101_000};
      OP_ADD, OP_SUB, OP_AND, OP_OR, OP_XOR, OP_SHL, OP_SHR, OP_SAR, OP_MIN, OP_MAX, OP_FADD, OP_FMUL, OP_FMIN,
      OP_FMAX:                                                  f2_dec = {1'b1, ~f2_q[33], 7'b0_100_000};
      OP_MAD24, OP_FMA:                                         f2_dec = {1'b1, ~f2_q[33], 7'b1_100_000};
      OP_ISET, OP_FSET:                                         f2_dec = {1'b1, ~f2_q[33], 7'b0_010_000};
      OP_I2F, OP_F2I, OP_FRCP, OP_FRSQ:                         f2_dec = 9'b100_100_000;
      OP_LDG, OP_LDL:                                           f2_dec = 9'b100_100_100;
      OP_STG, OP_STL:                                           f2_dec = 9'b110_000_110;
      default:                                                  f2_dec = 9'b000_000_001;   // control or undefined
    endcase
  end

  // ------------------------------------------------------------------------------------------------ issue (t0)
  logic             s_v, tk_v;                            // instruction selected; load takes the slot
  logic [WW-1:0]    s_w, sptr;
  logic [WARPS-1:0] s_cand;
  logic [1:0]       cred;                                 // free places in the memory queue
  logic [63:0]      s_in;
  logic [8:0]       s_dec;
  logic             q_take;                               // memory queue entry moves on

  assign s_cand = rdy & ~(cred == 0 ? rdy_mem : '0);
  always_comb begin
    s_w = '0;
    for (int w = WARPS - 1; w >= 0; w--)
      if (s_cand[w]) s_w = WW'(w);
    for (int w = WARPS - 1; w >= 0; w--)
      if (s_cand[w] && WW'(w) >= sptr) s_w = WW'(w);
    s_v = |s_cand & ~tk_v;
  end
  assign s_in  = h_in[s_w];
  assign s_dec = h_dec[s_w];

  always_ff @(posedge clk) begin
    if (s_v) sptr <= s_w + 1'b1;
    cred <= cred - 2'(s_v & s_dec[2]) + 2'(q_take);
    if (rst) begin
      sptr <= '0;
      cred <= 2'd2;
    end
  end

  // ------------------------------------------------------------------------------------------------ pipeline control
  // cN_* belongs to clock tN. A load result ("token") enters at t1 like an instruction.
  localparam int NS = 12;
  logic [NS:1]              c_v, c_ld, c_wr, c_pw, c_last;
  logic [NS:1][WW-1:0]      c_w;
  logic [NS:1][4:0]         c_rd;
  logic [NS:1][5:0]         c_op;
  logic [3:1][LANES-1:0]    c_mask;
  logic [3:1][PCW-1:0]      c_pc;
  logic [3:1]               c_ctl, c_mem;
  logic                     c4_mem;
  logic [3:1][31:0]         c_imm;
  logic [3:1][2:0]          c_rc3;
  logic [2:1]               c_bi, c_g, c_gn;
  logic [1:0]               c1_gp;
  logic [4:0]               c1_ra, c1_rb, c1_rc;
  logic [WW-1:0]            tk_w;
  logic [4:0]               tk_rd;
  logic [LANES-1:0]         tk_hit;
  logic                     tk_last;
  logic [31:0]              sreg2;
  logic                     slane2;                       // special register: add the lane number

  always_ff @(posedge clk) begin
    c_v    <= {c_v[NS-1:1], s_v | tk_v};
    c_ld   <= {c_ld[NS-1:1], tk_v};
    c_wr   <= {c_wr[NS-1:1], tk_v | (s_v & s_dec[5] & ~s_dec[2])};
    c_pw   <= {c_pw[NS-1:1], s_v & s_dec[4]};
    c_last <= {c_last[NS-1:1], tk_last | ~tk_v};
    c_w    <= {c_w[NS-1:1], tk_v ? tk_w : s_w};
    c_rd   <= {c_rd[NS-1:1], tk_v ? tk_rd : s_in[53:49]};
    c_op   <= {c_op[NS-1:1], tk_v ? 6'd0 : s_in[63:58]};
    c_mask <= {c_mask[2:1], tk_v ? tk_hit : mask[s_w]};
    c_pc   <= {c_pc[2:1], h_pc[s_w]};
    c_ctl  <= {c_ctl[2:1], s_v & s_dec[0]};
    c_mem  <= {c_mem[2:1], s_v & s_dec[2]};
    c4_mem <= c_mem[3];
    c_imm  <= {c_imm[2:1], s_in[31:0]};
    c_rc3  <= {c_rc3[2:1], s_in[36:34]};
    c_bi   <= {c_bi[1], s_in[33]};
    c_g    <= {c_g[1], s_in[57] & ~tk_v};
    c_gn   <= {c_gn[1], s_in[56]};
    c1_gp  <= s_in[55:54];
    c1_ra  <= s_in[48:44];
    c1_rb  <= s_in[43:39];
    c1_rc  <= s_in[38:34];
    slane2 <= c_imm[1][3:0] == 4'd0 || c_imm[1][3:0] == 4'd1 || c_imm[1][3:0] == 4'd3;
    case (c_imm[1][3:0])
      4'd0:    sreg2 <= '0;
      4'd1:    sreg2 <= 32'(c_w[1] & wgm) << LNW;
      4'd2:    sreg2 <= 32'(gid[c_w[1]]);
      4'd3:    sreg2 <= (32'(gid[c_w[1]]) << (wlog + LNW)) | (32'(c_w[1] & wgm) << LNW);
      4'd4:    sreg2 <= 32'(LANES) << wlog;
      4'd5:    sreg2 <= 32'(ngroups);
      4'd6:    sreg2 <= 32'(CORE);
      4'd7:    sreg2 <= 32'(c_w[1]);
      default: sreg2 <= args[c_imm[1][2:0]];
    endcase
    if (rst) begin
      c_v    <= '0;
      c_ld   <= '0;
      c_wr   <= '0;
      c_pw   <= '0;
      c_ctl  <= '0;
      c_mem  <= '0;
      c4_mem <= 1'b0;
    end
  end

  // ------------------------------------------------------------------------------------------------ control flow (t3)
  logic [LANES-1:0]     ex3;                              // threads that pass the guard
  logic [LANES-1:0]     m3, nt3;
  logic [WW-1:0]        w3;
  logic                 bra_div, push, e_ovf, e_und, e_ill;
  logic [SPW:0]         sp3;
  logic [PCW-1:0]       npc3;
  logic [PCW+LANES-1:0] stk [WARPS*SDEPTH];
  logic [PCW+LANES-1:0] stk_q, stk_d;
  logic                 pk_v, pa_v, pa_empty;
  logic [WW-1:0]        pk_w, pa_w;
  logic [SPW-1:0]       pk_sp;
  logic [LANES-1:0]     pa_m;

  assign w3      = c_w[3];
  assign m3      = c_mask[3];
  assign nt3     = m3 & ~ex3;
  assign sp3     = sp[w3];
  assign npc3    = c_pc[3] + 1'b1;
  assign bra_div = c_op[3] == OP_BRA && |ex3 && |nt3;
  assign push    = c_ctl[3] && (bra_div || c_op[3] == OP_SSY) && sp3 != (SPW+1)'(SDEPTH);
  assign e_ovf   = c_ctl[3] && (bra_div || c_op[3] == OP_SSY) && sp3 == (SPW+1)'(SDEPTH);
  assign e_und   = c_ctl[3] && c_op[3] == OP_SYNC && sp3 == 0;
  assign e_ill   = c_ctl[3] && (c_op[3] == 6'd0 || c_op[3] > OP_BAR);
  assign stk_d   = c_op[3] == OP_SSY ? {c_imm[3][PCW-1:0], m3} : {npc3, nt3};

  // pop: pick a warp, read its top entry, drop ended threads; repeat if none is left
  always_comb begin
    pk_w = '0;
    for (int w = WARPS - 1; w >= 0; w--)
      if (popq[w]) pk_w = WW'(w);
    pk_v = |popq;
  end
  assign pk_sp = SPW'(sp[pk_w] - 1'b1);
  assign pa_m  = stk_q[LANES-1:0] & alive[pa_w];
  always_ff @(posedge clk) begin
    if (push) stk[{w3, sp3[SPW-1:0]}] <= stk_d;
    stk_q <= stk[{pk_w, pk_sp}];
  end
  always_ff @(posedge clk) begin
    pa_v     <= pk_v & ~rst;
    pa_w     <= pk_w;
    pa_empty <= sp[pk_w] == 0;
    if (clr_err) err <= '0;
    else         err <= err | {e_ill, e_und, e_ovf};
    if (rst) err <= '0;
  end

  // ------------------------------------------------------------------------------------------------ per-warp logic
  logic          st_done;                                 // last line of a store has left
  logic [WW-1:0] st_w;

  for (genvar w = 0; w < WARPS; w++) begin : g_warp
    logic                sel, ctl, pop, kill, redir, unblk, begin_w;
    logic [PCW-1:0]      rpc;
    logic [31:0]         sb;                              // registers with a write in flight
    logic [3:0]          psb;                             // predicates with a write in flight
    logic [1:0][63:0]    ib;                              // instruction buffer
    logic [1:0][PCW-1:0] ib_pc;
    logic [1:0][8:0]     ib_dec;
    logic [1:0]          ib_v;
    logic                ib_r, ib_w;
    logic [1:0]          fcnt;                            // places taken or on the way
    logic [2:0]          stc;                             // stores not yet done
    logic                haz;
    logic [WARPS-1:0]    same;                            // warps of this group
    logic                hv;
    logic [63:0]         hi;
    logic [8:0]          hd;

    for (genvar j = 0; j < WARPS; j++) begin : g_same
      assign same[j] = ((WW'(j) ^ WW'(w)) & ~wgm) == '0;
    end
    assign begin_w = start && ((WW'(w) ^ g_first) & ~wgm) == '0;
    assign gfree[w] = (WW'(w) & wgm) == '0 && (same & act) == '0;

    assign sel  = s_v && s_w == WW'(w);
    assign ctl  = c_ctl[3] && w3 == WW'(w);
    assign pop  = pa_v && pa_w == WW'(w);
    assign kill = (ctl && (e_ovf || e_und || e_ill)) || (pop && pa_empty);

    // redirection of the instruction stream
    always_comb begin
      redir = 1'b0;
      unblk = 1'b0;
      rpc   = c_imm[3][PCW-1:0];
      if (ctl) begin
        case (c_op[3])
          OP_BRA:          begin redir = |ex3; unblk = 1'b1; end
          OP_SSY, OP_BAR:  unblk = 1'b1;
          OP_EXIT:         unblk = |nt3;
          default:         ;
        endcase
      end
      if (pop) begin
        rpc   = stk_q[LANES +: PCW];
        redir = !pa_empty && |pa_m;
        unblk = redir;
      end
      if (begin_w) begin
        rpc   = entry;
        redir = 1'b1;
        unblk = 1'b1;
      end
    end

    always_ff @(posedge clk) begin
      if (sel && s_dec[0]) blk[w] <= 1'b1;
      if (unblk)           blk[w] <= 1'b0;

      popq[w] <= (popq[w] && !(pk_v && pk_w == WW'(w)))
               || (ctl && ((c_op[3] == OP_SYNC && !e_und) || (c_op[3] == OP_EXIT && nt3 == '0)))
               || (pop && !pa_empty && pa_m == '0);
      if (ctl) begin
        case (c_op[3])
          OP_EXIT: begin
            mask[w]  <= nt3;
            alive[w] <= alive[w] & ~ex3;
          end
          OP_BRA:  if (bra_div) mask[w] <= ex3;
          default: ;
        endcase
        if (push) sp[w] <= sp[w] + 1'b1;
      end
      if (pop && !pa_empty) begin
        sp[w]   <= sp[w] - 1'b1;
        mask[w] <= pa_m;
      end

      if (ctl && c_op[3] == OP_BAR) bar[w] <= 1'b1;
      else if (rel[w])              bar[w] <= 1'b0;
      rel[w] <= &(~same | ~act | dying | bar) && bar[w] && !rel[w];

      if (kill) dying[w] <= 1'b1;
      if (dying[w] && sb == '0 && psb == '0 && stc == '0) begin
        dying[w] <= 1'b0;
        act[w]   <= 1'b0;
      end
      if (begin_w) begin
        act[w]   <= 1'b1;
        mask[w]  <= '1;
        alive[w] <= '1;
        sp[w]    <= '0;
        gid[w]   <= start_gid;
      end
      if (rst) begin
        act[w]   <= 1'b0;
        dying[w] <= 1'b0;
        blk[w]   <= 1'b0;
        bar[w]   <= 1'b0;
        rel[w]   <= 1'b0;
        popq[w]  <= 1'b0;
      end
    end

    // instruction buffer; fetches made before a redirection carry the old epoch and are dropped
    logic arrive;
    assign arrive   = f2_v && f2_w == WW'(w) && f2_ep == f_ep[w];
    assign f_req[w] = act[w] && !dying[w] && fcnt != 2'd2;
    always_ff @(posedge clk) begin
      if (f0_v && f0_w == WW'(w)) fpc[w] <= fpc[w] + 1'b1;
      fcnt <= fcnt + 2'(f0_v && f0_w == WW'(w)) - 2'(sel);
      if (arrive) begin
        ib[ib_w]     <= f2_q;
        ib_pc[ib_w]  <= f2_pc;
        ib_dec[ib_w] <= f2_dec;
        ib_v[ib_w]   <= 1'b1;
        ib_w         <= ~ib_w;
      end
      if (sel) begin
        ib_v[ib_r] <= 1'b0;
        ib_r       <= ~ib_r;
      end
      if (redir) begin
        fpc[w]  <= rpc;
        fcnt    <= '0;
        ib_v    <= '0;
        ib_r    <= 1'b0;
        ib_w    <= 1'b0;
        f_ep[w] <= ~f_ep[w];
      end
      if (rst) begin
        fcnt    <= '0;
        ib_v    <= '0;
        ib_r    <= 1'b0;
        ib_w    <= 1'b0;
        f_ep[w] <= 1'b0;
      end
    end
    assign hv       = ib_v[ib_r];
    assign hi       = ib[ib_r];
    assign hd       = ib_dec[ib_r];
    assign h_in[w]  = hi;
    assign h_pc[w]  = ib_pc[ib_r];
    assign h_dec[w] = hd;

    // scoreboard
    assign haz = (hd[8] & sb[hi[48:44]]) | (hd[7] & sb[hi[43:39]]) | (hd[6] & sb[hi[38:34]]) | (hd[5] & sb[hi[53:49]])
               | (hi[57] & psb[hi[55:54]]) | (hd[4] & psb[hi[50:49]]) | (hd[3] & psb[hi[35:34]]);
    always_ff @(posedge clk) begin
      rdy[w]     <= act[w] && !dying[w] && !blk[w] && !bar[w] && hv && !haz && !sel && !redir && !rst;
      rdy_mem[w] <= hd[2];
      if (c_wr[NS] && c_last[NS] && c_w[NS] == WW'(w)) sb[c_rd[NS]] <= 1'b0;
      if (c_pw[NS] && c_w[NS] == WW'(w))               psb[c_rd[NS][1:0]] <= 1'b0;
      if (sel && s_dec[5]) sb[s_in[53:49]]  <= 1'b1;
      if (sel && s_dec[4]) psb[s_in[50:49]] <= 1'b1;
      stc <= stc + 3'(sel && s_dec[1]) - 3'(st_done && st_w == WW'(w));
      if (rst) begin
        sb  <= '0;
        psb <= '0;
        stc <= '0;
      end
    end
  end

  // ------------------------------------------------------------------------------------------------ lanes
  logic [LANES-1:0]           ex4;
  logic [LANES-1:0][AW-1:0]   ma4;                        // word address
  logic [LANES-1:0][31:0]     md4;                        // store data
  logic [LW-1:0]              line10;                     // line read for a load
  logic [LANES-1:0][LNW-1:0]  off10;                      // word of the line for every lane

  for (genvar l = 0; l < LANES; l++) begin : g_lane
    gpu_lane #(.WARPS(WARPS), .AW(AW)) u_lane (
      .clk,
      .r1_a({c_w[1], c1_ra}), .r1_b({c_w[1], c1_rb}), .r1_c({c_w[1], c1_rc}),
      .p1_w(c_w[1]), .p1_g(c1_gp), .p1_s(c1_rc[1:0]),
      .m2(c_mask[2][l]), .g2(c_g[2]), .gn2(c_gn[2]), .bi2(c_bi[2]), .imm2(c_imm[2]), .s2r2(c_op[2] == OP_S2R),
      .sreg2(sreg2 | (slane2 ? 32'(l) : 32'd0)),
      .op3(c_op[3]), .rc3(c_rc3[3]), .imm3(c_imm[3][AW-1:0]), .op4(c_op[4]), .op5(c_op[5]), .op6(c_op[6]),
      .op11(c_op[11]), .ld11(c_ld[11]), .ldata10(line10[off10[l]*32 +: 32]),
      .wr12(c_wr[NS]), .pw12(c_pw[NS]), .w12(c_w[NS]), .rd12(c_rd[NS]),
      .ex3(ex3[l]), .ex4(ex4[l]), .ma4(ma4[l]), .md4(md4[l]));
  end

  // ------------------------------------------------------------------------------------------------ memory unit
  // Queue of two instructions (q), the instruction being split into lines (u), one line (r1), the line in memory order (r2)
  logic [1:0]                       q_v;
  logic                             q_r, q_w;
  logic [1:0]                       q_we, q_gl;
  logic [1:0][WW-1:0]               q_wp;
  logic [1:0][4:0]                  q_rd;
  logic [1:0][LANES-1:0]            q_ex;
  logic [1:0][LANES-1:0][AW-1:0]    q_a;
  logic [1:0][LANES-1:0][31:0]      q_d;
  logic [LANES-1:0][AW-1:0]         q_head;               // addresses of the oldest entry

  logic                             u_v, u_we, u_gl;
  logic [WW-1:0]                    u_w;
  logic [4:0]                       u_rd;
  logic [LANES-1:0]                 u_pend, u_hit;
  logic [LANES-1:0][TGW-1:0]        u_tag;
  logic [LANES-1:0][LNW-1:0]        u_off;
  logic [LANES-1:0][31:0]           u_d;
  logic [LNW-1:0]                   u_first;
  logic [TGW-1:0]                   u_line;
  logic                             u_last, u_go;

  logic                             r1_v, r1_we, r1_gl, r1_last, r1_go;
  logic [WW-1:0]                    r1_w;
  logic [4:0]                       r1_rd;
  logic [LANES-1:0]                 r1_hit;
  logic [TGW-1:0]                   r1_line;
  logic [LANES-1:0][LNW-1:0]        r1_off;
  logic [LANES-1:0][31:0]           r1_d;

  logic                             r2_v, r2_we, r2_gl, r2_last, r2_go;
  logic [WW-1:0]                    r2_w;
  logic [4:0]                       r2_rd;
  logic [LANES-1:0]                 r2_hit, r2_wm;
  logic [TGW-1:0]                   r2_line;
  logic [LANES-1:0][LNW-1:0]        r2_off;
  logic [LW-1:0]                    r2_wd;

  assign q_head = q_a[q_r];
  assign q_take = q_v[q_r] && (!u_v || (u_go && u_last));

  always_ff @(posedge clk) begin
    if (c4_mem) begin
      q_v[q_w]  <= 1'b1;
      q_w       <= ~q_w;
      q_we[q_w] <= c_op[4][0];
      q_gl[q_w] <= !c_op[4][1];
      q_wp[q_w] <= c_w[4];
      q_rd[q_w] <= c_rd[4];
      q_ex[q_w] <= ex4;
      q_a[q_w]  <= ma4;
      q_d[q_w]  <= md4;
    end
    if (q_take) begin
      q_v[q_r] <= 1'b0;
      q_r      <= ~q_r;
    end
    if (rst) begin
      q_v <= '0;
      q_r <= 1'b0;
      q_w <= 1'b0;
    end
  end

  // local address: the group's share of the scratchpad starts at its first warp
  logic [SAW-1:0] loc_base, loc_mask;
  assign loc_base = SAW'(q_wp[q_r] & ~wgm) << SHW;
  assign loc_mask = {wgm, {SHW{1'b1}}};

  logic [LANES-1:0][LNW-1:0] q_off;
  logic [LANES-1:0][TGW-1:0] q_tag;
  for (genvar l = 0; l < LANES; l++) begin : g_addr
    logic [AW-1:0]  ga;
    logic [SAW-1:0] la;
    assign ga       = q_head[l];
    assign la       = (SAW'(ga) & loc_mask) | loc_base;
    assign q_off[l] = ga[LNW-1:0];
    assign q_tag[l] = q_gl[q_r] ? TGW'(ga[GAW-1:LNW]) : TGW'(la[SAW-1:LNW]);
  end

  // split: take the line of the lowest waiting thread and all threads that use the same line
  always_comb begin
    u_first = '0;
    for (int l = LANES - 1; l >= 0; l--)
      if (u_pend[l]) u_first = LNW'(l);
    u_line = u_tag[u_first];
    for (int l = 0; l < LANES; l++) u_hit[l] = u_pend[l] && u_tag[l] == u_line;
  end
  assign u_last = (u_pend & ~u_hit) == '0;
  assign u_go   = u_v && (!r1_v || r1_go);
  assign r1_go  = r1_v && (!r2_v || r2_go);
  assign r2_go  = r2_v && (!r2_gl || gnt);

  always_ff @(posedge clk) begin
    if (u_go) begin
      u_pend <= u_pend & ~u_hit;
      if (u_last) u_v <= 1'b0;
      r1_we   <= u_we;
      r1_gl   <= u_gl;
      r1_last <= u_last;
      r1_w    <= u_w;
      r1_rd   <= u_rd;
      r1_hit  <= u_hit;
      r1_line <= u_line;
      r1_off  <= u_off;
      r1_d    <= u_d;
    end
    if (q_take) begin
      u_v    <= 1'b1;
      u_we   <= q_we[q_r];
      u_gl   <= q_gl[q_r] && q_ex[q_r] != '0;             // nothing to do: no global access
      u_w    <= q_wp[q_r];
      u_rd   <= q_rd[q_r];
      u_pend <= q_ex[q_r];
      u_d    <= q_d[q_r];
      u_off  <= q_off;
      u_tag  <= q_tag;
    end
    r1_v <= u_go | (r1_v & ~r1_go);
    r2_v <= r1_go | (r2_v & ~r2_go);
    if (r1_go) begin
      r2_we   <= r1_we;
      r2_gl   <= r1_gl;
      r2_last <= r1_last;
      r2_w    <= r1_w;
      r2_rd   <= r1_rd;
      r2_hit  <= r1_hit;
      r2_line <= r1_line;
      r2_off  <= r1_off;
    end
    if (rst) begin
      u_v  <= 1'b0;
      r1_v <= 1'b0;
      r2_v <= 1'b0;
    end
  end

  // store data into memory order: for every word the highest thread that writes it
  for (genvar j = 0; j < LANES; j++) begin : g_word
    logic [LNW-1:0] src;
    logic           any;
    always_comb begin
      src = '0;
      any = 1'b0;
      for (int l = 0; l < LANES; l++)
        if (r1_hit[l] && r1_off[l] == LNW'(j)) begin
          src = LNW'(l);
          any = 1'b1;
        end
    end
    always_ff @(posedge clk)
      if (r1_go) begin
        r2_wm[j]          <= any & r1_we;
        r2_wd[j*32 +: 32] <= r1_d[src];
      end
  end

  assign rq_v  = r2_v & r2_gl;
  assign rq_we = r2_we;
  assign rq_bk = r2_line[BKW-1:0];
  assign rq_ln = r2_line[GAW-LNW-1:BKW];
  assign rq_wm = r2_wm;
  assign rq_wd = r2_wd;

  assign tk_v    = r2_go & ~r2_we;
  assign tk_w    = r2_w;
  assign tk_rd   = r2_rd;
  assign tk_hit  = r2_hit;
  assign tk_last = r2_last;
  assign st_done = r2_go & r2_we & r2_last;
  assign st_w    = r2_w;

  // scratchpad: accessed at t0, output at t1. A short delay memory brings it, with the word offsets, to t9, where the
  // global memory answers.
  logic [LW-1:0]                 smem [SLINES];
  logic [LW-1:0]                 sm_q;
  logic [LANES-1:0][LNW-1:0]     off1;
  logic [LW+LANES*LNW-1:0]       dly [8];
  logic [LW+LANES*LNW-1:0]       dly_q;
  logic [2:0]                    dptr;
  logic [9:1]                    gl_p;
  logic [9:1][BKW-1:0]           bk_p;

  always_ff @(posedge clk) begin
    for (int j = 0; j < LANES; j++)
      if (r2_go && !r2_gl && r2_wm[j]) smem[r2_line[SLW-1:0]][j*32 +: 32] <= r2_wd[j*32 +: 32];
    sm_q <= smem[r2_line[SLW-1:0]];
  end
  always_ff @(posedge clk) begin
    dly[dptr] <= {off1, sm_q};
    dly_q     <= dly[3'(dptr + 3'd1)];
  end
  always_ff @(posedge clk) begin
    off1   <= r2_off;
    dptr   <= rst ? '0 : dptr + 1'b1;
    gl_p   <= {gl_p[8:1], r2_gl};
    bk_p   <= {bk_p[8:1], r2_line[BKW-1:0]};
    off10  <= dly_q[LW +: LANES*LNW];
    line10 <= gl_p[9] ? rs_line : dly_q[LW-1:0];
  end
  assign rs_bk = bk_p[9];
endmodule

// One thread lane: registers, predicates, integer unit and floating-point unit. Inputs and registers carry the clock number.
module gpu_lane #(parameter int WARPS = 16, AW = 19) (
  input  logic                     clk,
  input  logic [$clog2(WARPS)+4:0] r1_a, r1_b, r1_c,      // register addresses {warp, register}
  input  logic [$clog2(WARPS)-1:0] p1_w,
  input  logic [1:0]               p1_g, p1_s,            // guard and select predicate
  input  logic                     m2, g2, gn2, bi2, s2r2,
  input  logic [31:0]              imm2, sreg2,
  input  logic [5:0]               op3,
  input  logic [2:0]               rc3,
  input  logic [AW-1:0]            imm3,
  input  logic [5:0]               op4, op5, op6, op11,
  input  logic                     ld11,
  input  logic [31:0]              ldata10,
  input  logic                     wr12, pw12,
  input  logic [$clog2(WARPS)-1:0] w12,
  input  logic [4:0]               rd12,
  output logic                     ex3, ex4,
  output logic [AW-1:0]            ma4,
  output logic [31:0]              md4
);
  localparam logic [5:0] SEL = 10, ADD = 16, SUB = 17, AND = 18, OR = 19, XOR = 20, SHL = 21, SHR = 22, SAR = 23, MIN = 24, MAX = 25,
    MAD24 = 26, ISET = 27, FMA = 32, FADD = 33, FMUL = 34, FMIN = 35, FMAX = 36, FSET = 37, I2F = 38, F2I = 39, FRCP = 40,
    FRSQ = 41;

  // ---------------------------------------------------------------- registers and predicates
  logic [31:0] rf_a [WARPS*32];
  logic [31:0] rf_b [WARPS*32];
  logic [31:0] rf_c [WARPS*32];
  logic [31:0] qa, qb, qc, a3, b3, c3, res12;
  logic        we12, pr12, pg2, ps2, ps3;
  logic [WARPS*4-1:0] pred;                               // {warp, predicate}
  logic [12:3] ex;

  assign we12 = wr12 & ex[12];
  always_ff @(posedge clk) begin
    if (we12) rf_a[{w12, rd12}] <= res12;
    qa <= rf_a[r1_a];
  end
  always_ff @(posedge clk) begin
    if (we12) rf_b[{w12, rd12}] <= res12;
    qb <= rf_b[r1_b];
  end
  always_ff @(posedge clk) begin
    if (we12) rf_c[{w12, rd12}] <= res12;
    qc <= rf_c[r1_c];
  end
  always_ff @(posedge clk) begin
    if (pw12 && ex[12]) pred[{w12, rd12[1:0]}] <= pr12;
    pg2 <= pred[{p1_w, p1_g}];
    ps2 <= pred[{p1_w, p1_s}];
    a3  <= qa;
    b3  <= s2r2 ? sreg2 : bi2 ? imm2 : qb;
    c3  <= qc;
    ps3 <= ps2;
    ex  <= {ex[11:3], m2 & (~g2 | (pg2 ^ gn2))};
    ma4 <= a3[AW-1:0] + imm3;
    md4 <= b3;
  end
  assign ex3 = ex[3];
  assign ex4 = ex[4];

  // ---------------------------------------------------------------- integer unit
  logic        a_z, b_z, a_nan, b_nan;                    // zero (after flushing subnormals), NaN
  logic        slt, ult, eq, flt, feq, uno, rel;
  logic [31:0] af, bf;
  logic [31:0] sum4, log4, sx4, shr;
  logic [4:0]  sa4;
  logic        fill4, pick4, f2i_neg4, f2i_big4, f2i_nan4, f2i_small4;
  logic [31:0] a4, b4;
  logic [11:0] seed4;
  logic [11:0] rom [512];
  logic [7:0]  se4;
  logic        ss4, s_inf4, s_limit4, s_min4, s_nan4;
  logic [31:0] i5, i6, c4, c5;
  logic        f2i_neg5;
  logic signed [49:0] p5;
  logic signed [8:0]  hexp;
  logic [12:4] prp;

  initial begin
    `include "seed_rom.vh"
  end

  assign a_z   = a3[30:23] == 8'd0;
  assign b_z   = b3[30:23] == 8'd0;
  assign a_nan = &a3[30:23] && |a3[22:0];
  assign b_nan = &b3[30:23] && |b3[22:0];
  assign af    = a_z ? {a3[31], 31'd0} : a3;
  assign bf    = b_z ? {b3[31], 31'd0} : b3;
  assign eq    = a3 == b3;
  assign ult   = a3 < b3;
  assign slt   = $signed(a3) < $signed(b3);
  assign uno   = a_nan | b_nan;
  assign feq   = !uno && (af == bf || (a_z && b_z));
  assign flt   = !uno && !(a_z && b_z) && (af[31] != bf[31] ? af[31] : af[31] ? af[30:0] > bf[30:0] : af[30:0] < bf[30:0]);
  assign hexp  = $signed({1'b0, a3[30:23]}) - 9'sd127;    // exponent for the square root seed

  always_comb begin
    if (op3 == FSET)
      case (rc3[1:0])
        2'd0:    rel = feq;
        2'd1:    rel = !feq;
        2'd2:    rel = flt;
        default: rel = flt | feq;
      endcase
    else
      case (rc3)
        3'd0:    rel = eq;
        3'd1:    rel = !eq;
        3'd2:    rel = slt;
        3'd3:    rel = slt | eq;
        3'd4:    rel = ult;
        default: rel = ult | eq;
      endcase
  end

  always_ff @(posedge clk) begin
    // t4: sums, logic, comparisons, shifter operands
    a4   <= op3 == FMIN || op3 == FMAX ? af : a3;
    b4   <= op3 == FMIN || op3 == FMAX ? bf : b3;
    c4   <= c3;
    sum4 <= op3 == SUB ? a3 - b3 : a3 + b3;
    log4 <= op3 == AND ? a3 & b3 : op3 == OR ? a3 | b3 : a3 ^ b3;
    case (op3)                                            // take a instead of b
      SEL:     pick4 <= ps3 ^ rc3[2];
      MIN:     pick4 <= slt;
      MAX:     pick4 <= !slt;
      FMIN:    pick4 <= b_nan || flt || (feq && a3[31]);
      FMAX:    pick4 <= b_nan || (!a_nan && !flt && !(feq && a3[31]));
      default: pick4 <= 1'b0;
    endcase
    fill4 <= op3 == SAR && a3[31];
    if (op3 == F2I) begin
      sx4 <= {1'b1, a3[22:0], 8'd0};
      sa4 <= 5'(8'd158 - a3[30:23]);
    end else begin
      sx4 <= op3 == SHL ? rev(a3) : a3;                   // a left shift is a right shift of the mirrored word
      sa4 <= b3[4:0];
    end
    f2i_neg4   <= a3[31];
    f2i_nan4   <= a_nan;
    f2i_big4   <= a3[30:23] >= 8'd158;
    f2i_small4 <= a3[30:23] < 8'd127;
    // seeds of 1/a and 1/sqrt(a)
    seed4   <= rom[{op3[0], ~a3[23], a3[22:16]}];
    se4     <= op3 == FRCP ? 8'd253 - a3[30:23] : 8'd126 - 8'(hexp >>> 1);
    ss4     <= a3[31];
    s_inf4  <= a_z;
    s_limit4 <= (&a3[30:23]) || (op3 == FRCP && a3[30:23] >= 8'd253);
    s_min4   <= a3[30:0] == 31'h7e80_0000;  // reciprocal at the normal boundary
    s_nan4  <= a_nan || (op3 == FRSQ && a3[31] && !a_z);

    // t5
    c5 <= c4;
    f2i_neg5 <= op4 == F2I && f2i_neg4 && !f2i_big4 && !f2i_small4;
    case (op4)
      ADD, SUB:      i5 <= sum4;
      AND, OR, XOR:  i5 <= log4;
      SHL:           i5 <= rev(shr);
      SHR, SAR:      i5 <= shr;
      F2I:           i5 <= f2i_nan4 || f2i_small4 ? '0 : f2i_big4 ? (f2i_neg4 ? 32'h8000_0000 : 32'h7fff_ffff) : shr;
      FRCP, FRSQ:    i5 <= s_nan4 ? 32'h7fc0_0000 : s_inf4 ? {ss4, 8'hff, 23'd0} : s_limit4 ? {ss4, 7'd0, s_min4, 23'd0}
                                  : {ss4, se4, seed4, 11'd0};
      FMIN, FMAX:    i5 <= f2i_nan4 && &b4[30:23] && |b4[22:0] ? 32'h7fc0_0000 : pick4 ? a4 : b4;
      default:       i5 <= pick4 ? a4 : b4;               // MOV, S2R, SEL, MIN, MAX
    endcase
    // t6
    i6 <= op5 == MAD24 ? p5[31:0] + c5 : f2i_neg5 ? -i5 : i5;
  end
  always_comb begin
    shr = 32'({{32{fill4}}, sx4} >> sa4);
  end

  // ---------------------------------------------------------------- floating-point unit: a * b + c
  // The product has its leading one at bit 46 or 47 of a 76-bit window. The addend starts at bit 74 and moves right by the
  // exponent difference; what falls out of the window only counts as "not zero" (sticky).
  logic [31:0] fb, fc;
  logic        fc_z, fc_nan, fb_z, fb_nan, fb_inf, fa_inf, fc_inf, spd;
  logic signed [24:0] ma4m, mb4m;
  logic [23:0] mc4, mc5;
  logic signed [10:0] ep4, d4;
  logic [7:0]  ec4;
  logic        sp4, sp5, sp6, sp7, sc4, pz4, cz4, nan4, inf4, sinf4;
  logic        sub5, sub6, st6, st7, neg7, st8, st9, st10;
  logic [6:0]  sh5, lz9;
  logic signed [10:0] et5, et6, et7, et8, et9, e10;
  logic [76:0] c6;
  logic [47:0] p6;
  logic [76:0] s7;
  logic [75:0] m8, m9, n10;
  logic        sg8, sg9, sg10, z9, z10, sub7, sub8;
  logic [31:0] a5, f11, fx, ldq;
  logic [11:5] nanp, infp, sinp;
  logic [31:0] i7, i8, i9, i10, i11;
  logic [99:0] csh;

  assign fb     = op3 == FADD ? 32'h3f80_0000 : b3;
  assign spd    = a3[31] ^ fb[31];
  assign fc     = op3 == FADD ? b3 : op3 == FMUL ? {spd, 31'd0} : c3;
  assign fb_z   = fb[30:23] == 8'd0;
  assign fc_z   = fc[30:23] == 8'd0;
  assign fb_nan = &fb[30:23] && |fb[22:0];
  assign fc_nan = &fc[30:23] && |fc[22:0];
  assign fa_inf = &a3[30:23] && a3[22:0] == 0;
  assign fb_inf = &fb[30:23] && fb[22:0] == 0;
  assign fc_inf = &fc[30:23] && fc[22:0] == 0;
  assign d4     = ep4 + 11'sd28 - $signed({3'b0, ec4});
  assign csh    = {1'b0, mc5, 75'd0} >> sh5;

  always_ff @(posedge clk) begin
    // t4: unpack
    if (op3 == MAD24) begin
      ma4m <= 25'($signed(a3[23:0]));
      mb4m <= 25'($signed(b3[23:0]));
    end else begin
      ma4m <= a_z  ? '0 : $signed({2'b01, a3[22:0]});
      mb4m <= fb_z ? '0 : $signed({2'b01, fb[22:0]});
    end
    mc4   <= fc_z ? '0 : {1'b1, fc[22:0]};
    ep4   <= $signed({3'b0, a3[30:23]}) + $signed({3'b0, fb[30:23]}) - 11'sd127;
    ec4   <= fc[30:23];
    sp4   <= spd;
    sc4   <= fc[31];
    pz4   <= a_z | fb_z;
    cz4   <= fc_z;
    nan4  <= a_nan | fb_nan | fc_nan | (fa_inf & fb_z) | (fb_inf & a_z)
           | ((fa_inf | fb_inf) & fc_inf & (spd ^ fc[31]));
    inf4  <= fa_inf | fb_inf | fc_inf;
    sinf4 <= fa_inf | fb_inf ? spd : fc[31];
    // t5: product, alignment distance, exponent of bit 75
    p5   <= ma4m * mb4m;
    mc5  <= mc4;
    a5   <= a4;
    sp5  <= op4 == I2F ? 1'b0 : sp4;
    sub5 <= op4 != I2F && (sp4 ^ sc4);
    if (pz4 || (d4 <= 0 && !cz4)) begin
      sh5 <= '0;
      et5 <= $signed({3'b0, ec4}) + 11'sd1;
    end else begin
      sh5 <= d4 > 11'sd75 ? 7'd75 : d4[6:0];
      et5 <= ep4 + 11'sd29;
    end
    if (op4 == I2F) et5 <= 11'sd202;
    // t6: aligned addend
    p6   <= op5 == I2F ? '0 : p5[47:0];
    c6   <= op5 == I2F ? 77'($signed(a5)) : {1'b0, csh[99:24]};
    st6  <= op5 != I2F && |csh[23:0];
    sub6 <= sub5;
    sp6  <= sp5;
    et6  <= et5;
    // t7: sum
    s7   <= {29'd0, p6} + (sub6 ? ~c6 : c6) + 77'(sub6 & ~st6);
    st7  <= st6;
    sp7  <= sp6;
    sub7 <= sub6;
    et7  <= et6;
    // t8: magnitude
    m8   <= s7[76] ? 76'(-s7) : s7[75:0];
    sg8  <= sp7 ^ s7[76];
    st8  <= st7;
    sub8 <= sub7;
    et8  <= et7;
    // t9: leading zeros
    m9   <= m8;
    lz9  <= clz(m8);
    z9   <= m8 == '0;
    sg9  <= m8 == '0 ? sg8 & ~sub8 : sg8;
    st9  <= st8;
    et9  <= et8;
    // t10: normalize
    n10  <= m9 << lz9;
    e10  <= et9 - $signed({4'b0, lz9});
    z10  <= z9;
    sg10 <= sg9;
    st10 <= st9;
    // t11: round and pack
    f11  <= fx;
    nanp <= {nanp[10:5], nan4 && op4 != I2F};
    infp <= {infp[10:5], inf4 && op4 != I2F};
    sinp <= {sinp[10:5], sinf4};
    i7   <= i6;
    i8   <= i7;
    i9   <= i8;
    i10  <= i9;
    i11  <= i10;
    ldq  <= ldata10;
    prp  <= {prp[11:4], rel};
    // t12: result
    res12 <= ld11 ? ldq : op11 == FMA || op11 == FADD || op11 == FMUL || op11 == I2F ? f11 : i11;
  end
  assign pr12 = prp[12];

  logic [24:0] rnd;
  logic signed [10:0] er;
  always_comb begin
    rnd = {1'b0, n10[75:52]} + 25'(n10[51] & (n10[52] | (|n10[50:0]) | st10));
    er  = e10 + 11'(rnd[24]);
    if (nanp[10])                        fx = 32'h7fc0_0000;
    else if (infp[10])                   fx = {sinp[10], 8'hff, 23'd0};
    else if (z10 || er < 11'sd1)         fx = {sg10, 31'd0};
    else if (er > 11'sd254)              fx = {sg10, 8'hff, 23'd0};
    else                                 fx = {sg10, er[7:0], rnd[22:0]};
  end

  // leading zeros by halving; the result for v = 0 is not used
  function automatic logic [6:0] clz(input logic [75:0] v);
    logic [127:0] x;
    x = {v, 52'd0};
    clz[6] = x[127:64] == '0;
    if (clz[6]) x = x << 64;
    clz[5] = x[127:96] == '0;
    if (clz[5]) x = x << 32;
    clz[4] = x[127:112] == '0;
    if (clz[4]) x = x << 16;
    clz[3] = x[127:120] == '0;
    if (clz[3]) x = x << 8;
    clz[2] = x[127:124] == '0;
    if (clz[2]) x = x << 4;
    clz[1] = x[127:126] == '0;
    if (clz[1]) x = x << 2;
    clz[0] = ~x[127];
  endfunction

  // bit 31 becomes bit 0
  function automatic logic [31:0] rev(input logic [31:0] v);
    rev = v;
    rev = {rev[15:0], rev[31:16]};
    rev = ((rev & 32'h00ff00ff) << 8) | ((rev >> 8) & 32'h00ff00ff);
    rev = ((rev & 32'h0f0f0f0f) << 4) | ((rev >> 4) & 32'h0f0f0f0f);
    rev = ((rev & 32'h33333333) << 2) | ((rev >> 2) & 32'h33333333);
    rev = ((rev & 32'h55555555) << 1) | ((rev >> 1) & 32'h55555555);
  endfunction
endmodule
