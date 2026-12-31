// RISC-V vector processor: scalar RV32I front end and an integer vector unit with LANES 32-bit lanes (subset of RVV 1.0).
//
//   IMEM -> scalar core -> decode -> uop queue -> issue -+-> operand queues <- 4-bank vector register file <-+
//             |                                          +-> ALU, MUL, PERM, LD, ST -> result queues --------+
//             +------------- scalar loads/stores ------------------------- LD, ST <-> DMEM
//
// Sizes (LANES = 128): DB = 4*LANES = 512 bytes move per clock and port, VLEN = 4*DB bytes = 16384 bits, ELEN = 32.
// DMEM holds DMEM_WORDS*DB bytes (1 MB), IMEM IMEM_WORDS instructions. Addresses wrap at the end of either memory.
//
// Vector instructions (SEW 8, 16, 32; LMUL 1/4 .. 8 with SEW <= 32*LMUL; every other vtype sets vill):
//   configuration  vsetvli, vsetivli, vsetvl. vl = min(AVL, VLMAX). vsetvl* x0, x0 with another VLMAX sets vill.
//   integer        vadd vsub vrsub vmin[u] vmax[u] vand vor vxor vsll vsrl vsra vnsrl vnsra vzext/vsext.vf2/.vf4 vmerge vmv.v
//                  vmseq vmsne vmslt[u] vmsle[u] vmsgt[u] vwadd[u] vwsub[u] (.v and .w forms)
//   multiply       vmul vmulh[u] vmulhsu vmacc vnmsac vmadd vnmsub vwmul[u] vwmulsu vwmacc[u] vwmaccsu vwmaccus
//   fixed point    vsadd[u] vssub[u] vssrl vssra vnclip[u], with vxrm and vxsat
//   reductions     vredsum vredand vredor vredxor vredmin[u] vredmax[u]
//   masks          vmand vmnand vmandn vmxor vmor vmnor vmorn vmxnor vcpop vfirst vmsbf vmsif vmsof viota vid
//   permutation    vmv.x.s vmv.s.x vslideup vslidedown vslide1up vslide1down vrgather.vx/.vi vmv<nr>r
//   memory         vle/vse, vlse/vsse, vl[ou]xei/vs[ou]xei with 8, 16, 32 bits, vlm vsm vl<nr>r vs<nr>r. Any byte address is allowed.
// Not implemented: divide, vrgather.vv, vrgatherei16, vcompress, carry (vadc ...), averaging, vsmul, vwredsum, segment and
// fault-only-first accesses, floating point. These, reserved encodings, misaligned register groups and forbidden overlaps of
// the destination stop the core with cause 2. Overlaps between sources with different element widths are not detected and
// work as if the registers were read twice.
// Tail and masked-off elements always keep their value (the agnostic policies allow this); this includes the tail bits of masks.
//
// Scalar instructions: RV32I with fence as a no-op; ecall stops the core (cause 1); ebreak stops it with cause 2. CSRs: vxsat,
// vxrm, vcsr (read/write), vl, vtype, vlenb, cycle (read only, clocks since the last reset). Loads and stores work at any byte address.
//
// Host port, used while halted = 1 (h_ready is low otherwise and while rst is high): h_valid/h_ready with h_we, h_imem (1: IMEM,
// write only; 0: DMEM), byte address h_addr and h_wdata; read data come in order with h_rvalid. A pulse on start while halted runs
// the program from start_pc. The low two bits of h_addr and start_pc are ignored. x registers and vector state keep their values
// between programs. When halted rises, all results are in memory, cause tells why the core stopped and halt_pc holds the address
// of that instruction. rst halts the core with cause 0 and halt_pc 0 and drops reads under way; it clears the x registers, vl, vtype (vill),
// vxrm and vxsat and retains the vector registers and committed memory contents. For a host DMEM write
// accepted on edge T, the commit edge is T+2 for LANES=8 or 16 and T+3 for LANES=32, 64 or 128.
// A reset strictly between acceptance and commit discards the write. Reset on the commit edge preserves it.
//
// Execution: scalar instructions take one clock, taken branches two, scalar loads about ten; scalar loads and stores wait for
// all vector memory instructions before them. Vector instructions issue in order, one per clock, and run in the five units at the
// same time, DB bytes per clock and unit. Each of the 128 register file words has a "write pending" bit: a reader waits for the
// word it needs next and not for the end of the writing instruction (chaining). Strided and indexed accesses take one element
// per clock and run without other memory instructions; unit-stride loads and stores overlap when their ranges are disjoint.
// The permutation unit starts an instruction when the one before has left it, for slides after the ceil(log2(DB)/3) clocks of the
// byte rotator; the ALU and the multiplier take instructions without such a gap.
//
// Memories: register file banks, DMEM (one RAM per byte, so any DB consecutive bytes come in one access), IMEM; the operand and
// result queues are small RAMs on purpose (8 or 16 words with clocked read).
//
// Parameters: LANES a power of two, 8..128; IMEM_WORDS, DMEM_WORDS powers of two, 2^AW = DB*DMEM_WORDS up to 2^30.

package rvv_pkg;
    // units
    localparam logic [2:0] U_ALU = 0, U_MUL = 1, U_PERM = 2, U_LD = 3, U_ST = 4;
    // ALU
    localparam logic [4:0] A_ADD = 0, A_SUB = 1, A_MIN = 2, A_MAX = 3, A_AND = 4, A_OR = 5, A_XOR = 6, A_SLL = 7, A_SRL = 8, A_SRA = 9,
        A_MRG = 10, A_MVY = 11, A_EQ = 12, A_LT = 13, A_SADD = 14, A_SSUB = 15, A_CLIP = 16, A_MLOG = 17, A_SBF = 18, A_SIF = 19,
        A_SOF = 20, A_CPOP = 21, A_FIRST = 22, A_MVX = 23;
    // PERM
    localparam logic [2:0] P_UP = 0, P_DOWN = 1, P_SPLAT = 2, P_MVXS = 3, P_IOTA = 4, P_RED0 = 5, P_RED = 6;
    // result forms
    localparam logic [1:0] K_FULL = 0, K_NARROW = 1, K_MASK = 2, K_BITS = 3;

    typedef struct packed {
        logic        use_q;
        logic [6:0]  word;                                               // first register file word
        logic [5:0]  n;                                                  // words, 0..32
    } src_t;

    typedef struct packed {
        logic [2:0]  unit;
        logic [4:0]  op;
        logic [2:0]  fn;                                                 // mask function, reduction operation
        logic [1:0]  ow;                                                 // width of the operation: 0, 1, 2 = 8, 16, 32 bits
        logic [1:0]  kind;
        logic [14:0] vl;                                                 // elements
        logic [5:0]  nb;                                                 // beats
        logic        masked;
        logic [1:0]  vxrm;
        src_t        s2, s1, so, sm;                                     // so: old destination or addend
        logic [1:0]  r2, r1;                                             // source width is ow - r
        logic        sg2, sg1;                                           // sign extension, signed operand
        logic        swap, inv, rnd, sub, hi, acc;
        logic [31:0] scalar;
        logic [31:0] aux;                                                // stride
        logic [6:0]  d0;                                                 // destination words
        logic [5:0]  dn;
        logic [1:0]  mode;                                               // memory: 0 unit stride, 1 strided, 2 indexed
        logic [1:0]  iw;                                                 // index width
        logic [5:0]  q;                                                  // PERM: offset in words and bytes
        logic [8:0]  r;
        logic        one;                                                // slide1
    } uop_t;
endpackage

// ---------------------------------------------------------------------------------------------------------------- helpers

// Queue with a clocked-read RAM and an output register: 2^LD words. `avail` counts words that no `take` has claimed yet; a word
// taken now may be popped now if `valid`, or one or more clocks later without looking at `valid`.
module rvv_fifo #(parameter int W = 8, parameter int LD = 3) (
    input  logic         clk, rst,
    input  logic         push,
    input  logic [W-1:0] din,
    input  logic         take, pop,
    output logic         valid, avail,
    output logic [W-1:0] dout
);
    logic [W-1:0]  mem [1<<LD];
    logic [LD:0]   wp, rp;
    logic [LD+1:0] cnt;
    wire load = (wp != rp) && (!valid || pop);
    assign avail = cnt != 0;
    always_ff @(posedge clk) begin
        if (push) mem[wp[LD-1:0]] <= din;
        if (load) dout <= mem[rp[LD-1:0]];
        if (push) wp <= wp + 1'b1;
        if (load) rp <= rp + 1'b1;
        if (load) valid <= 1'b1;
        else if (pop) valid <= 1'b0;
        cnt <= cnt + (LD+2)'(push) - (LD+2)'(take);
        if (rst) begin
            wp <= '0; rp <= '0; valid <= 1'b0; cnt <= '0;
        end
    end
endmodule

// Two-entry command queue in registers.
module rvv_cmdq #(parameter int W = 8) (
    input  logic         clk, rst,
    input  logic         push,
    input  logic [W-1:0] din,
    input  logic         pop,
    output logic         full, valid,
    output logic [W-1:0] dout
);
    logic [W-1:0] nxt;
    logic         nv;
    assign full = nv;
    always_ff @(posedge clk) begin
        if (pop || !valid) begin
            dout  <= nv ? nxt : din;
            valid <= nv || push;
            nv    <= nv && push;
        end else if (push) nv <= 1'b1;
        if (push) nxt <= din;
        if (rst) begin
            valid <= 1'b0; nv <= 1'b0;
        end
    end
endmodule

// Rotation to the right by amt units of W bits, a register after every three levels: RL = ceil(log2(N)/3) clocks.
module rvv_rotr #(parameter int N = 512, parameter int W = 8) (
    input  logic                 clk,
    input  logic [N*W-1:0]       d,
    input  logic [$clog2(N)-1:0] amt,
    output logic [N*W-1:0]       q
);
    localparam int L  = $clog2(N);
    localparam int RL = (L + 2) / 3;
    for (genvar s = 0; s < RL; s++) begin : g_s
        localparam int HI = 3*s + 3 < L ? 3*s + 3 : L;
        logic [N*W-1:0] i, o, r;
        logic [L-1:0]   ai, a;
        if (s == 0) begin : g_first
            assign i  = d;
            assign ai = amt;
        end else begin : g_next
            assign i  = g_s[s-1].r;
            assign ai = g_s[s-1].a;
        end
        always_comb begin
            o = i;
            for (int k = 3*s; k < HI; k++)
                if (ai[k]) o = (o >> (W << k)) | (o << (N*W - (W << k)));
        end
        always_ff @(posedge clk) begin
            r <= o;
            a <= ai;
        end
    end
    assign q = g_s[RL-1].r;
endmodule

// Mask bits of beat c, one per byte of the beat.
module rvv_mslice #(parameter int DB = 512) (
    input  logic [8*DB-1:0] w,
    input  logic [4:0]      c,
    input  logic [1:0]      ow,
    output logic [DB-1:0]   m
);
    logic [DB-1:0]   m8;
    logic [DB/2-1:0] m16;
    logic [DB/4-1:0] m32;
    assign m8  = w[int'(c[2:0])*DB     +: DB];
    assign m16 = w[int'(c[3:0])*(DB/2) +: DB/2];
    assign m32 = w[int'(c)*(DB/4)      +: DB/4];
    for (genvar i = 0; i < DB; i++) begin : g_b
        assign m[i] = ow == 0 ? m8[i] : ow == 1 ? m16[i/2] : m32[i/4];
    end
endmodule

// Bytes of word j that lie below nbytes.
module rvv_body #(parameter int DB = 512) (
    input  logic [14:0]   nbytes,
    input  logic [5:0]    j,
    output logic [DB-1:0] m
);
    localparam int LB = $clog2(DB);
    wire [14-LB:0] hi   = nbytes[14:LB];
    wire           full = 15'(hi) > 15'(j);
    wire           part = 15'(hi) == 15'(j);
    for (genvar i = 0; i < DB; i++) begin : g_b
        assign m[i] = full || (part && LB'(i) < nbytes[LB-1:0]);
    end
endmodule

// Elements of width ow from a part of a word with elements of width ow - r, or a scalar in every element.
module rvv_expand #(parameter int LANES = 128) (
    input  logic [32*LANES-1:0] w,
    input  logic [1:0]          ow, r, part,
    input  logic                sg,
    input  logic                use_scalar,
    input  logic [31:0]         scalar,
    output logic [32*LANES-1:0] y
);
    wire [31:0] sp = ow == 0 ? {4{scalar[7:0]}} : ow == 1 ? {2{scalar[15:0]}} : scalar;
    wire [16*LANES-1:0] half = part[0] ? w[16*LANES +: 16*LANES] : w[0 +: 16*LANES];
    wire [8*LANES-1:0]  quar = w[int'(part)*8*LANES +: 8*LANES];
    for (genvar l = 0; l < LANES; l++) begin : g_l
        wire [15:0] h = half[16*l +: 16];
        wire [7:0]  b = quar[8*l +: 8];
        assign y[32*l +: 32] = use_scalar ? sp :
                               r == 0     ? w[32*l +: 32] :
                               r == 2     ? {{24{sg & b[7]}}, b} :
                               ow == 1    ? {{8{sg & h[15]}}, h[15:8], {8{sg & h[7]}}, h[7:0]} :
                                            {{16{sg & h[15]}}, h};
    end
endmodule

// Adder for 4 x 8, 2 x 16 or 32 bits; a - b with sub. co: carry out of each element at its top byte.
module rvv_simd_add (
    input  logic [31:0] a, b,
    input  logic        sub,
    input  logic [1:0]  ow,
    output logic [31:0] s,
    output logic [3:0]  co
);
    wire [31:0] y  = b ^ {32{sub}};
    wire        k0 = ow == 0, k1 = ow != 2;                              // element ends after bytes 0 and 2, after byte 1
    // a gap bit between the bytes passes the carry on (1 + 0) or ends the element and feeds the carry-in of the next one
    wire [36:0] p = {1'b0, a[31:24], k0 ? sub : 1'b1, a[23:16], k1 ? sub : 1'b1, a[15:8], k0 ? sub : 1'b1, a[7:0], sub};
    wire [36:0] q = {1'b0, y[31:24], k0 & sub, y[23:16], k1 & sub, y[15:8], k0 & sub, y[7:0], sub};
    wire [36:0] t = p + q;
    assign s  = {t[35:28], t[26:19], t[17:10], t[8:1]};
    assign co = {t[36], t[27], t[18], t[9]};
endmodule

// ---------------------------------------------------------------------------------------------------- register file and queues

module rvv_bank #(parameter int DB = 512) (
    input  logic            clk,
    input  logic            re,
    input  logic [4:0]      ra,
    output logic [8*DB-1:0] rd,
    input  logic            we,
    input  logic [4:0]      wa,
    input  logic [DB-1:0]   be,
    input  logic [8*DB-1:0] wd
);
    logic [8*DB-1:0] mem [32];
    always_ff @(posedge clk) begin
        if (re) rd <= mem[ra];
        if (we)
            for (int i = 0; i < DB; i++)
                if (be[i]) mem[wa][8*i +: 8] <= wd[8*i +: 8];
    end
endmodule

// Operand stream: reads n consecutive register file words into a queue.
module rvv_opq #(parameter int DLEN = 4096) (
    input  logic              clk, rst,
    input  logic              start,
    input  rvv_pkg::src_t     src,
    input  logic [6:0]        own0,                                      // destination of the same instruction
    input  logic [5:0]        own_n,
    input  logic [127:0]      pending,
    output logic              busy,
    output logic [6:0]        cur,
    output logic [5:0]        left,
    output logic              req,
    input  logic              grant,
    input  logic [3:0][DLEN-1:0] rdata,
    input  logic              take, pop,
    output logic              valid, avail,
    output logic [DLEN-1:0]   dout
);
    logic [6:0] o0;
    logic [5:0] on;
    logic [3:0] room;                                                    // free queue words, including reads under way
    logic       g1;
    logic [1:0] b1;
    wire  [7:0] rel = {1'b0, cur} - {1'b0, o0};
    wire        own = rel < 8'(on);
    assign busy = left != 0;
    assign req  = busy && room != 0 && (own || !pending[cur]);

    always_ff @(posedge clk) begin
        if (start && src.use_q) begin
            cur  <= src.word;
            left <= src.n;
            o0   <= own0;
            on   <= own_n;
        end else if (grant) begin
            cur  <= cur + 1'b1;
            left <= left - 1'b1;
        end
        room <= room - 4'(grant) + 4'(pop);
        g1   <= grant;
        b1   <= cur[1:0];
        if (rst) begin
            left <= '0; room <= 4'd8; g1 <= 1'b0;
        end
    end
    rvv_fifo #(.W(DLEN), .LD(3)) u_q (.clk, .rst, .push(g1), .din(rdata[b1]), .take, .pop, .valid, .avail, .dout);
endmodule

// ------------------------------------------------------------------------------------------------------------------- ALU

module rvv_alu_lane (
    input  logic        clk,
    input  logic [31:0] x, y,
    input  logic [3:0]  m,                                               // mask as an operand
    input  logic [4:0]  op,
    input  logic [1:0]  ow, vxrm,
    input  logic        sg, inv, rnd,
    output logic [31:0] res,                                             // two clocks later
    output logic [3:0]  sat, cmp
);
    import rvv_pkg::*;
    logic [31:0] sum;
    logic [3:0]  co;
    wire         sub = op != A_ADD && op != A_SADD;
    rvv_simd_add u_add (.a(x), .b(y), .sub, .ow, .s(sum), .co);

    // element flags, copied to all bytes of the element
    logic [3:0] lt, eq, ovf, neg;
    logic [3:0] beq, blt, bovf, bneg;
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            beq[k]  = x[8*k +: 8] == y[8*k +: 8];
            blt[k]  = sg && x[8*k+7] != y[8*k+7] ? x[8*k+7] : !co[k];
            bovf[k] = sg ? (sub ? x[8*k+7] != y[8*k+7] : x[8*k+7] == y[8*k+7]) && sum[8*k+7] != x[8*k+7] : co[k] != sub;
            bneg[k] = x[8*k+7];
        end
        for (int k = 0; k < 4; k++) begin
            lt[k]  = ow == 0 ? blt[k]  : ow == 1 ? blt[k|1]  : blt[3];
            ovf[k] = ow == 0 ? bovf[k] : ow == 1 ? bovf[k|1] : bovf[3];
            neg[k] = ow == 0 ? bneg[k] : ow == 1 ? bneg[k|1] : bneg[3];
            eq[k]  = ow == 0 ? beq[k]  : ow == 1 ? beq[k|1] && beq[k&2] : &beq;
        end
    end

    // shifts; the bits shifted out to the right decide the rounding increment
    logic [31:0] sl, sr, inc;
    function automatic logic up(input logic [1:0] mode, input logic lsb, input logic half, input logic rest);
        case (mode)
            2'd0:    up = half;
            2'd1:    up = half && (rest || lsb);
            2'd2:    up = 1'b0;
            default: up = !lsb && (half || rest);
        endcase
    endfunction
    logic [31:0] sl8, sr8, in8, sl16, sr16, in16, sl32, sr32, in32;
    for (genvar k = 0; k < 4; k++) begin : g_s8
        wire signed [16:0] e = {sg & x[8*k+7], x[8*k +: 8], 8'b0};
        wire signed [16:0] t = e >>> y[8*k +: 3];
        assign sr8[8*k +: 8] = t[15:8];
        assign sl8[8*k +: 8] = x[8*k +: 8] << y[8*k +: 3];
        assign in8[8*k +: 8] = {7'b0, up(vxrm, t[8], t[7], |t[6:0])};
    end
    for (genvar k = 0; k < 2; k++) begin : g_s16
        wire signed [32:0] e = {sg & x[16*k+15], x[16*k +: 16], 16'b0};
        wire signed [32:0] t = e >>> y[16*k +: 4];
        assign sr16[16*k +: 16] = t[31:16];
        assign sl16[16*k +: 16] = x[16*k +: 16] << y[16*k +: 4];
        assign in16[16*k +: 16] = {15'b0, up(vxrm, t[16], t[15], |t[14:0])};
    end
    wire signed [64:0] e32 = {sg & x[31], x, 32'b0};
    wire signed [64:0] t32 = e32 >>> y[4:0];
    assign sr32 = t32[63:32];
    assign sl32 = x << y[4:0];
    assign in32 = {31'b0, up(vxrm, t32[32], t32[31], |t32[30:0])};
    assign sr  = ow == 0 ? sr8  : ow == 1 ? sr16 : sr32;
    assign sl  = ow == 0 ? sl8  : ow == 1 ? sl16 : sl32;
    assign inc = ow == 0 ? in8  : ow == 1 ? in16 : in32;

    // first clock: result before rounding and narrowing
    logic [31:0] r0, r1, inc0, inc1;
    logic [3:0]  sat0, sat1, cmp0, cmp1;
    logic [1:0]  ow1;
    logic        clip1, sg1;
    wire  [3:0]  top = ow == 0 ? 4'hf : ow == 1 ? 4'ha : 4'h8;           // bytes at the top of an element
    always_comb begin
        case (op)
            A_ADD, A_SUB:         r0 = sum;
            A_AND:                r0 = x & y;
            A_OR:                 r0 = x | y;
            A_XOR:                r0 = x ^ y;
            A_SLL:                r0 = sl;
            A_SRL, A_SRA, A_CLIP: r0 = sr;
            A_MVY:                r0 = y;
            default:              r0 = x;
        endcase
        for (int k = 0; k < 4; k++) begin
            if ((op == A_MIN && !lt[k]) || (op == A_MAX && lt[k]) || (op == A_MRG && m[k])) r0[8*k +: 8] = y[8*k +: 8];
            if (op == A_SADD || op == A_SSUB)
                r0[8*k +: 8] = !ovf[k] ? sum[8*k +: 8] : !sg ? {8{op == A_SADD}} : {neg[k] ^ !top[k], {7{!neg[k]}}};
        end
        inc0 = rnd ? inc : '0;
        sat0 = op == A_SADD || op == A_SSUB ? ovf : '0;
        cmp0 = (op == A_EQ ? eq : lt) ^ {4{inv}};
    end
    always_ff @(posedge clk) begin
        r1    <= r0;
        inc1  <= inc0;
        sat1  <= sat0;
        cmp1  <= cmp0;
        ow1   <= ow;
        clip1 <= op == A_CLIP;
        sg1   <= sg;
    end

    // second clock: rounding, clipping to half the width
    logic [31:0] rs;
    logic [3:0]  unused;
    rvv_simd_add u_rnd (.a(r1), .b(inc1), .sub(1'b0), .ow(ow1), .s(rs), .co(unused));
    logic [1:0] c16;                                                     // 16-bit elements that do not fit in 8 bits
    logic       c32;
    logic [31:0] rc;
    logic [3:0]  sc;
    always_comb begin
        for (int k = 0; k < 2; k++)
            c16[k] = sg1 ? !(&rs[16*k+7 +: 9] || ~|rs[16*k+7 +: 9]) : |rs[16*k+8 +: 8];
        c32 = sg1 ? !(&rs[31:15] || ~|rs[31:15]) : |rs[31:16];
        rc = rs;
        sc = sat1;
        if (clip1 && ow1 == 1) begin
            for (int k = 0; k < 2; k++)
                if (c16[k]) rc[16*k +: 8] = sg1 ? {rs[16*k+15], {7{!rs[16*k+15]}}} : 8'hff;
            sc = {{2{c16[1]}}, {2{c16[0]}}};
        end else if (clip1) begin
            if (c32) rc[15:0] = sg1 ? {rs[31], {15{!rs[31]}}} : 16'hffff;
            sc = {4{c32}};
        end
    end
    always_ff @(posedge clk) begin
        res <= rc;
        sat <= sc;
        cmp <= cmp1;
    end
endmodule

// Number of set bits and position of the first one, one register per tree level (log2(LANES) + 1 clocks).
module rvv_bitcount #(parameter int LANES = 128) (
    input  logic                       clk,
    input  logic [32*LANES-1:0]        d,
    output logic [$clog2(LANES)+5:0]   cnt,
    output logic                       any,
    output logic [$clog2(LANES)+4:0]   first
);
    localparam int L = $clog2(LANES);
    for (genvar v = 0; v <= L; v++) begin : g_v
        localparam int N = LANES >> v;
        logic [N-1:0][L+5:0] c;
        logic [N-1:0]        a;
        logic [N-1:0][L+4:0] f;
        if (v == 0) begin : g_leaf
            for (genvar l = 0; l < LANES; l++) begin : g_l
                wire [31:0] w = d[32*l +: 32];
                logic [15:0][1:0] c2;
                logic [7:0][2:0]  c4;
                logic [3:0][3:0]  c8;
                logic [4:0]       p;
                always_comb begin
                    for (int i = 0; i < 16; i++) c2[i] = {1'b0, w[2*i]} + {1'b0, w[2*i+1]};
                    for (int i = 0; i < 8; i++)  c4[i] = {1'b0, c2[2*i]} + {1'b0, c2[2*i+1]};
                    for (int i = 0; i < 4; i++)  c8[i] = {1'b0, c4[2*i]} + {1'b0, c4[2*i+1]};
                    p = '0;
                    for (int i = 31; i >= 0; i--)
                        if (w[i]) p = 5'(i);
                end
                always_ff @(posedge clk) begin
                    c[l] <= ((L+6)'(c8[0]) + (L+6)'(c8[1])) + ((L+6)'(c8[2]) + (L+6)'(c8[3]));
                    a[l] <= |w;
                    f[l] <= (L+5)'(p);
                end
            end
        end else begin : g_node
            always_ff @(posedge clk)
                for (int n = 0; n < N; n++) begin
                    c[n] <= g_v[v-1].c[2*n] + g_v[v-1].c[2*n+1];
                    a[n] <= g_v[v-1].a[2*n] | g_v[v-1].a[2*n+1];
                    f[n] <= g_v[v-1].a[2*n] ? g_v[v-1].f[2*n] : g_v[v-1].f[2*n+1] | (L+5)'(16 << v);
                end
        end
    end
    assign cnt   = g_v[L].c[0];
    assign any   = g_v[L].a[0];
    assign first = g_v[L].f[0];
endmodule

module rvv_alu #(parameter int LANES = 128) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                full, idle,
    input  logic                v2, v1, vo, vm,
    output logic                p2, p1, po, pm,
    input  logic [32*LANES-1:0] d2, d1, dold, dm,
    output logic                w_push,
    output logic [6:0]          w_word,
    output logic                w_last,
    output logic [4*LANES-1:0]  w_be,
    output logic [32*LANES-1:0] w_data,
    input  logic                w_pop,
    output logic                sat,
    output logic                x_valid,
    output logic [31:0]         x_data
);
    import rvv_pkg::*;
    localparam int DB   = 4 * LANES;
    localparam int DLEN = 32 * LANES;
    localparam int L    = $clog2(LANES);

    uop_t       u;
    logic       uv;
    logic [4:0] b;
    logic [4:0] room;                                                    // free words in the result queue
    logic       bitop, scal, go, last, cend;
    rvv_cmdq #(.W($bits(uop_t))) u_cq (.clk, .rst, .push, .din(u_in), .pop(go && last), .full, .valid(uv), .dout(u));

    assign bitop = u.kind == K_BITS;
    assign scal  = u.op == A_CPOP || u.op == A_FIRST;
    assign last  = 6'(b) + 1'b1 == u.nb;
    assign cend  = bitop || (u.ow == 0 ? &b[2:0] : u.ow == 1 ? &b[3:0] : &b);       // mask word used up
    assign go    = uv && (v2 || !u.s2.use_q) && (v1 || !u.s1.use_q) && (vo || !u.so.use_q) && (vm || !u.sm.use_q) && room != 0;
    assign p2    = go && u.s2.use_q && (last || u.r2 == 0 || (u.r2 == 1 ? b[0] : &b[1:0]));
    assign p1    = go && u.s1.use_q && (last || u.r1 == 0 || b[0]);
    assign po    = go && u.so.use_q && (last || cend);
    assign pm    = go && u.sm.use_q && (last || cend);

    // ---- operands
    logic [DLEN-1:0] e2, e1, mlog, bbody;
    logic [DB-1:0]   ms, os, body;
    rvv_expand #(LANES) u_e2 (.w(d2), .ow(u.ow), .r(u.r2), .part(b[1:0]), .sg(u.sg2), .use_scalar(1'b0), .scalar(32'b0), .y(e2));
    rvv_expand #(LANES) u_e1 (.w(d1), .ow(u.ow), .r(u.r1), .part(b[1:0]), .sg(u.sg1), .use_scalar(!u.s1.use_q), .scalar(u.scalar), .y(e1));
    rvv_mslice #(DB) u_ms (.w(dm), .c(b), .ow(u.ow), .m(ms));
    rvv_body #(DB) u_bd (.nbytes(15'(u.vl << u.ow)), .j(6'(b)), .m(body));
    for (genvar i = 0; i < DLEN; i++) begin : g_bb
        assign bbody[i] = u.vl[14:L+5] > (10-L)'(b) || (u.vl[14:L+5] == (10-L)'(b) && (L+5)'(i) < u.vl[L+4:0]);
    end
    always_comb
        case (u.fn)
            3'd0:    mlog = d2 & ~d1;
            3'd1:    mlog = d2 & d1;
            3'd2:    mlog = d2 | d1;
            3'd3:    mlog = d2 ^ d1;
            3'd4:    mlog = d2 | ~d1;
            3'd5:    mlog = ~(d2 & d1);
            3'd6:    mlog = ~(d2 | d1);
            default: mlog = ~(d2 ^ d1);
        endcase

    // ---- stage A: operand registers
    logic            av, al, aw, abits, amask;
    uop_t            au;
    logic [4:0]      ab;
    logic [DLEN-1:0] ax, ay, act;
    logic [DB-1:0]   am, abe;
    logic [DB-1:0]   aold;
    // old mask bits of the region that a comparison beat writes, one per element
    logic [DB-1:0]   oreg;
    assign oreg = u.ow == 0 ? dold[int'(b[2:0])*DB +: DB] :
                  u.ow == 1 ? DB'(dold[int'(b[3:0])*(DB/2) +: DB/2]) : DB'(dold[int'(b)*(DB/4) +: DB/4]);
    always_ff @(posedge clk) begin
        av <= go;
        if (go) begin
            au <= u;
            ab <= b;
            al <= last;
            if (u.op == A_MLOG)  ax <= (mlog & bbody) | (dold & ~bbody);
            else if (bitop)      ax <= d2 & bbody & (u.masked ? dm : '1);
            else                 ax <= u.swap ? e1 : e2;
            ay   <= bitop ? dold : u.swap ? e2 : e1;
            act  <= u.op == A_MLOG ? '1 : bbody & (u.masked ? dm : '1);
            am   <= ms;
            abe  <= body & (u.masked && u.op != A_MRG ? ms : '1);
            aold <= oreg;
        end
        if (rst) av <= 1'b0;
    end

    // ---- stages B, C: lanes
    logic [DLEN-1:0]    lr;
    logic [LANES-1:0][3:0] lsat, lcmp;
    for (genvar l = 0; l < LANES; l++) begin : g_l
        rvv_alu_lane u_l (.clk, .x(ax[32*l +: 32]), .y(ay[32*l +: 32]), .m(am[4*l +: 4]), .op(au.op), .ow(au.ow), .vxrm(au.vxrm),
                          .sg(au.sg2), .inv(au.inv), .rnd(au.rnd), .res(lr[32*l +: 32]), .sat(lsat[l]), .cmp(lcmp[l]));
    end

    // ---- side data for the stages
    typedef struct packed {
        logic         wr;
        logic         last;
        logic [1:0]   ow, kind;
        logic [4:0]   b;
        logic [6:0]   d0;
    } side_t;
    side_t         s1q, s2q;
    logic          bv, cv;
    logic [DB-1:0] be1, be2, old1, old2;
    always_ff @(posedge clk) begin
        bv   <= av;
        cv   <= bv;
        s1q.wr   <= au.op != A_CPOP && au.op != A_FIRST;
        s1q.last <= al;
        s1q.ow   <= au.ow;
        s1q.kind <= au.kind;
        s1q.b    <= ab;
        s1q.d0   <= au.d0;
        s2q  <= s1q;
        be1  <= abe;
        be2  <= be1;
        old1 <= aold;
        old2 <= old1;
        if (rst) begin
            bv <= 1'b0; cv <= 1'b0;
        end
    end

    // ---- mask bit operations: set-before/including/only-first in two clocks. First every lane on its own, then lanes behind the
    // first bit are replaced; there the result is 0 and only masked-off bits keep their old value.
    logic             found, sbf1;                                       // found: a bit set in an earlier word
    logic [LANES-1:0] lany, lany1, lbef;                                 // a bit set in the lane, in a lane before it
    logic [DLEN-1:0]  bbef, bres, bres1, bkeep, bres2;
    always_comb begin
        for (int l = 0; l < LANES; l++) begin
            logic [31:0] t;
            lany[l] = |ax[32*l +: 32];
            t = {ax[32*l +: 31], 1'b0};
            for (int k = 0; k < 5; k++) t = t | (t << (1 << k));
            bbef[32*l +: 32] = t;
        end
        case (au.op)
            A_SBF:   bres = ~(bbef | ax);
            A_SIF:   bres = ~bbef;
            A_SOF:   bres = ax & ~bbef;
            default: bres = ax;
        endcase
    end
    localparam int G = LANES / 8;                                        // groups of 8 lanes
    logic [G-1:0] gany, gbef;
    always_comb begin
        for (int g = 0; g < G; g++) gany[g] = |lany1[8*g +: 8];
        for (int g = 0; g < G; g++) gbef[g] = found || |(gany & G'((1 << g) - 1));
        for (int l = 0; l < LANES; l++) lbef[l] = gbef[l/8] || |(lany1[8*(l/8) +: 8] & 8'((1 << (l%8)) - 1));
    end
    always_ff @(posedge clk) begin
        bres1 <= (bres & act) | (ay & ~act);
        bkeep <= ay & ~act;
        lany1 <= lany;
        sbf1  <= au.op == A_SBF || au.op == A_SIF || au.op == A_SOF;
        for (int l = 0; l < LANES; l++) bres2[32*l +: 32] <= sbf1 && lbef[l] ? bkeep[32*l +: 32] : bres1[32*l +: 32];
        if (bv) found <= !s1q.last && (found || |lany1);
        if (rst) found <= 1'b0;
    end

    // ---- stage D: result word and byte enables
    logic [DB-1:0]   cbit, cact;                                         // one per element, packed from bit 0
    logic [DB-1:0]   cnew;
    logic [DLEN-1:0] rmask, rnarrow;
    logic [DB-1:0]   bemask, benarrow;
    for (genvar i = 0; i < DB; i++) begin : g_cb
        if (i < DB/4) begin : g_all
            assign cbit[i] = s2q.ow == 0 ? lcmp[i/4][i%4] : s2q.ow == 1 ? lcmp[i/2][2*(i%2)] : lcmp[i][0];
            assign cact[i] = s2q.ow == 0 ? be2[i] : s2q.ow == 1 ? be2[2*i] : be2[4*i];
        end else if (i < DB/2) begin : g_two
            assign cbit[i] = s2q.ow == 0 ? lcmp[i/4][i%4] : lcmp[i/2][2*(i%2)];
            assign cact[i] = s2q.ow == 0 ? be2[i] : be2[2*i];
        end else begin : g_one
            assign cbit[i] = lcmp[i/4][i%4];
            assign cact[i] = be2[i];
        end
    end
    assign cnew = (cbit & cact) | (old2 & ~cact);
    for (genvar i = 0; i < DLEN; i++) begin : g_rm
        assign rmask[i] = s2q.ow == 0 ? cnew[i % DB] : s2q.ow == 1 ? cnew[i % (DB/2)] : cnew[i % (DB/4)];
    end
    for (genvar i = 0; i < DB; i++) begin : g_bm
        assign bemask[i] = s2q.ow == 0 ? s2q.b[2:0] == 3'(i / (DB/8)) : s2q.ow == 1 ? s2q.b[3:0] == 4'(i / (DB/16)) :
                                                                                      s2q.b == 5'(i / (DB/32));
        // narrow results fill one half of the word
        localparam int K = i % (DB/2);
        assign rnarrow[8*i +: 8] = s2q.ow == 1 ? lr[16*K +: 8] : lr[32*(K/2) + 8*(K%2) +: 8];
        assign benarrow[i]       = s2q.b[0] == (i >= DB/2) && (s2q.ow == 1 ? be2[2*K] : be2[4*(K/2)]);
    end

    always_ff @(posedge clk) begin
        w_push <= cv && s2q.wr;
        case (s2q.kind)
            K_FULL: begin
                w_word <= s2q.d0 + 7'(s2q.b);
                w_last <= 1'b1;
                w_be   <= be2;
                w_data <= lr;
            end
            K_NARROW: begin
                w_word <= s2q.d0 + 7'(s2q.b >> 1);
                w_last <= s2q.b[0] || s2q.last;
                w_be   <= benarrow;
                w_data <= rnarrow;
            end
            K_MASK: begin
                w_word <= s2q.d0 + 7'(s2q.b >> (3 + s2q.ow));
                w_last <= s2q.last || (s2q.ow == 0 ? &s2q.b[2:0] : s2q.ow == 1 ? &s2q.b[3:0] : &s2q.b);
                w_be   <= bemask;
                w_data <= rmask;
            end
            default: begin
                w_word <= s2q.d0 + 7'(s2q.b);
                w_last <= 1'b1;
                w_be   <= '1;
                w_data <= bres2;
            end
        endcase
        sat <= 1'b0;
        if (cv && s2q.wr && s2q.kind != K_MASK && s2q.kind != K_BITS)
            for (int l = 0; l < LANES; l++)
                if (|(lsat[l] & be2[4*l +: 4])) sat <= 1'b1;
        if (rst) begin
            w_push <= 1'b0; sat <= 1'b0;
        end
    end

    // ---- vcpop, vfirst
    logic [L:0]    tv, tl, tf;                                           // through the tree: valid, last, vfirst
    logic [L+5:0]  tcnt;
    logic          tany;
    logic [L+4:0]  tfirst;
    logic [15:0]   total;
    logic          hit;
    logic [9-L:0]  wordno;
    rvv_bitcount #(LANES) u_bc (.clk, .d(ax), .cnt(tcnt), .any(tany), .first(tfirst));
    always_ff @(posedge clk) begin
        tv <= {tv[L-1:0], av && (au.op == A_CPOP || au.op == A_FIRST)};
        tl <= {tl[L-1:0], al};
        tf <= {tf[L-1:0], au.op == A_FIRST};
        x_valid <= tv[L] && tl[L];
        if (tv[L]) begin
            total  <= tl[L] ? '0 : total + 16'(tcnt);
            hit    <= !tl[L] && (hit || tany);
            wordno <= tl[L] ? '0 : wordno + 1'b1;
            if (!tf[L])              x_data <= 32'(total) + 32'(tcnt);
            else if (!hit)           x_data <= tany ? 32'({wordno, tfirst}) : '1;
        end
        if (rst) begin
            tv <= '0; x_valid <= 1'b0; total <= '0; hit <= 1'b0; wordno <= '0;
        end
    end

    // ---- sequence
    always_ff @(posedge clk) begin
        if (go) b <= last ? '0 : b + 1'b1;
        room <= room - 5'(go && !scal) + 5'(w_pop);
        if (rst) begin
            b <= '0; room <= 5'd16;
        end
    end
    assign idle = !uv && !av && !bv && !cv && !w_push && tv == '0 && !x_valid && room == 5'd16;
endmodule

// --------------------------------------------------------------------------------------------------------------- multiplier

// Four 17x17-bit products: four 8-bit, two 16-bit or one 32-bit multiplication. Clocks: operands, products, sums (2), result.
module rvv_mul_lane (
    input  logic        clk,
    input  logic [31:0] x, y,
    input  logic        sx, sy,
    input  logic [1:0]  ow,
    input  logic [1:0]  ow4,                                             // control of the last stage, four clocks later
    input  logic        hi4, acc4, sub4,
    input  logic [31:0] c4,
    output logic [31:0] res
);
    logic [3:0][16:0]        a, b, a_d, b_d;
    logic [3:0][33:0]        m, m_d;
    logic [1:0]              ow1, ow2;
    logic [63:0]             hl, hl_d, p, p_d;
    logic signed [34:0]      mid, mid_d;
    function automatic logic [16:0] by(input logic [7:0] v, input logic s);
        by = {{9{s & v[7]}}, v};
    endfunction
    function automatic logic [16:0] hw(input logic [15:0] v, input logic s);
        hw = {s & v[15], v};
    endfunction
    always_comb begin
        a_d[0] = ow == 0 ? by(x[7:0], sx)   : hw(x[15:0], sx && ow == 1);
        b_d[0] = ow == 0 ? by(y[7:0], sy)   : hw(y[15:0], sy && ow == 1);
        a_d[1] = ow == 0 ? by(x[15:8], sx)  : ow == 1 ? '0 : hw(x[15:0], 1'b0);
        b_d[1] = ow == 0 ? by(y[15:8], sy)  : ow == 1 ? '0 : hw(y[31:16], sy);
        a_d[2] = ow == 0 ? by(x[23:16], sx) : ow == 1 ? '0 : hw(x[31:16], sx);
        b_d[2] = ow == 0 ? by(y[23:16], sy) : ow == 1 ? '0 : hw(y[15:0], 1'b0);
        a_d[3] = ow == 0 ? by(x[31:24], sx) : hw(x[31:16], sx);
        b_d[3] = ow == 0 ? by(y[31:24], sy) : hw(y[31:16], sy);
        hl_d   = ow2 == 0 ? {m[3][15:0], m[2][15:0], m[1][15:0], m[0][15:0]} : {m[3][31:0], m[0][31:0]};
        mid_d  = ow2 == 2 ? {m[1][33], m[1]} + {m[2][33], m[2]} : '0;
        p_d    = hl + {{13{mid[34]}}, mid, 16'b0};
    end
    for (genvar k = 0; k < 4; k++) begin : g_m
        wire signed [16:0] ma = a[k];
        wire signed [16:0] mb = b[k];
        assign m_d[k] = ma * mb;
    end
    always_ff @(posedge clk) begin
        a   <= a_d;
        b   <= b_d;
        ow1 <= ow;
        m   <= m_d;
        ow2 <= ow1;
        hl  <= hl_d;
        mid <= mid_d;
        p   <= p_d;
    end
    wire [31:0] sel = ow4 == 0 ? (hi4 ? {p[63:56], p[47:40], p[31:24], p[15:8]} : {p[55:48], p[39:32], p[23:16], p[7:0]}) :
                      ow4 == 1 ? (hi4 ? {p[63:48], p[31:16]} : {p[47:32], p[15:0]}) : hi4 ? p[63:32] : p[31:0];
    logic [31:0] s;
    logic [3:0]  unused;
    rvv_simd_add u_acc (.a(acc4 ? c4 : 32'b0), .b(sel), .sub(sub4), .ow(ow4), .s, .co(unused));
    always_ff @(posedge clk) res <= s;
endmodule

module rvv_mul #(parameter int LANES = 128) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                full, idle,
    input  logic                v2, v1, ao, vm,                          // ao: an addend is in the queue or arrives in time
    output logic                p2, p1, to, po, pm,                      // to: claim an addend, po: take it five clocks later
    input  logic [32*LANES-1:0] d2, d1, dold, dm,
    output logic                w_push,
    output logic [6:0]          w_word,
    output logic [4*LANES-1:0]  w_be,
    output logic [32*LANES-1:0] w_data,
    input  logic                w_pop
);
    import rvv_pkg::*;
    localparam int DB   = 4 * LANES;
    localparam int DLEN = 32 * LANES;
    uop_t       u;
    logic       uv, go, last, cend;
    logic [4:0] b;
    logic [4:0] room;
    rvv_cmdq #(.W($bits(uop_t))) u_cq (.clk, .rst, .push, .din(u_in), .pop(go && last), .full, .valid(uv), .dout(u));
    assign last = 6'(b) + 1'b1 == u.nb;
    assign cend = u.ow == 0 ? &b[2:0] : u.ow == 1 ? &b[3:0] : &b;
    assign go   = uv && v2 && (v1 || !u.s1.use_q) && (ao || !u.so.use_q) && (vm || !u.sm.use_q) && room != 0;
    assign p2   = go && (last || u.r2 == 0 || b[0]);
    assign p1   = go && u.s1.use_q && (last || u.r1 == 0 || b[0]);
    assign to   = go && u.so.use_q;
    assign pm   = go && u.sm.use_q && (last || cend);

    logic [DLEN-1:0] e2, e1, ax, ay;
    logic [DB-1:0]   ms, body;
    rvv_expand #(LANES) u_e2 (.w(d2), .ow(u.ow), .r(u.r2), .part({1'b0, b[0]}), .sg(u.sg2), .use_scalar(1'b0), .scalar(32'b0), .y(e2));
    rvv_expand #(LANES) u_e1 (.w(d1), .ow(u.ow), .r(u.r1), .part({1'b0, b[0]}), .sg(u.sg1), .use_scalar(!u.s1.use_q), .scalar(u.scalar), .y(e1));
    rvv_mslice #(DB) u_ms (.w(dm), .c(b), .ow(u.ow), .m(ms));
    rvv_body #(DB) u_bd (.nbytes(15'(u.vl << u.ow)), .j(6'(b)), .m(body));

    typedef struct packed {
        logic [6:0]    word;
        logic [DB-1:0] be;
        logic [1:0]    ow;
        logic          sx, sy, hi, acc, sub;
    } side_t;
    side_t [5:0] q;                                                      // q[0] with ax, q[4] with the sum of the products
    side_t       q_in;
    logic [5:0]  qv;                                                     // valid bits of q
    always_comb begin
        q_in      = '0;
        q_in.word = u.d0 + 7'(b);
        q_in.be   = body & (u.masked ? ms : '1);
        q_in.ow   = u.ow;
        q_in.sx   = u.sg2;
        q_in.sy   = u.sg1;
        q_in.hi   = u.hi;
        q_in.acc  = u.acc;
        q_in.sub  = u.sub;
    end
    always_ff @(posedge clk) begin
        q  <= {q[4:0], q_in};
        qv <= {qv[4:0], go};
        if (go) begin
            ax <= e2;
            ay <= e1;
        end
        if (go) b <= last ? '0 : b + 1'b1;
        room <= room - 5'(go) + 5'(w_pop);
        if (rst) begin
            qv <= '0; b <= '0; room <= 5'd16;
        end
    end
    assign po = qv[4] && q[4].acc;
    for (genvar l = 0; l < LANES; l++) begin : g_l
        rvv_mul_lane u_l (.clk, .x(ax[32*l +: 32]), .y(ay[32*l +: 32]), .sx(q[0].sx), .sy(q[0].sy), .ow(q[0].ow), .ow4(q[4].ow),
                          .hi4(q[4].hi), .acc4(q[4].acc), .sub4(q[4].sub), .c4(dold[32*l +: 32]), .res(w_data[32*l +: 32]));
    end
    assign w_push = qv[5];
    assign w_word = q[5].word;
    assign w_be   = q[5].be;
    assign idle   = !uv && room == 5'd16;
endmodule

// -------------------------------------------------------------------------------- slides, splat, index generation, reductions

module rvv_red_op (
    input  logic [31:0] a, b,
    input  logic [2:0]  fn,                                              // funct6[2:0] of the reduction
    input  logic [1:0]  ow,
    output logic [31:0] y
);
    logic [31:0] s;
    logic [3:0]  co, lt, t;
    rvv_simd_add u_add (.a, .b, .sub(fn != 0), .ow, .s, .co);
    always_comb begin
        for (int k = 0; k < 4; k++) t[k] = fn[0] && a[8*k+7] != b[8*k+7] ? a[8*k+7] : !co[k];
        for (int k = 0; k < 4; k++) begin
            lt[k] = ow == 0 ? t[k] : ow == 1 ? t[k|1] : t[3];
            case (fn)
                3'd0:    y[8*k +: 8] = s[8*k +: 8];
                3'd1:    y[8*k +: 8] = a[8*k +: 8] & b[8*k +: 8];
                3'd2:    y[8*k +: 8] = a[8*k +: 8] | b[8*k +: 8];
                3'd3:    y[8*k +: 8] = a[8*k +: 8] ^ b[8*k +: 8];
                default: y[8*k +: 8] = lt[k] ^ fn[1] ? a[8*k +: 8] : b[8*k +: 8];
            endcase
        end
    end
endmodule

// One command at a time; a command starts when the pipeline of the one before is empty.
module rvv_perm #(parameter int LANES = 128) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                full, idle,
    input  logic                v2, vm,
    output logic                p2, pm,
    input  logic [32*LANES-1:0] d2, dm,
    output logic                w_push,
    output logic [6:0]          w_word,
    output logic [4*LANES-1:0]  w_be,
    output logic [32*LANES-1:0] w_data,
    input  logic                w_pop,
    output logic                x_valid,
    output logic [31:0]         x_data
);
    import rvv_pkg::*;
    localparam int DB   = 4 * LANES;
    localparam int DLEN = 32 * LANES;
    localparam int LB   = $clog2(DB);
    localparam int L    = $clog2(LANES);
    localparam int RL   = (LB + 2) / 3;                                  // clocks of the rotator

    uop_t       u;
    logic       uv, done, go, last, busy;                                // busy: all steps taken, results on their way
    logic [5:0] t;                                                       // step
    logic [5:0] j;                                                       // destination word of the step, from the start of the group
    logic [5:0] taken;                                                   // source words taken
    logic       more, emit, cend, slide;
    logic [4:0] room;
    logic [5:0] steps;
    rvv_cmdq #(.W($bits(uop_t))) u_cq (.clk, .rst, .push, .din(u_in), .pop(done), .full, .valid(uv), .dout(u));

    // u.nb results; a slide down takes one step more, because a result needs two source words
    wire up    = u.op == 5'(P_UP);
    wire down  = u.op == 5'(P_DOWN);
    wire splat = u.op == 5'(P_SPLAT);
    wire mvxs  = u.op == 5'(P_MVXS);
    wire iota  = u.op == 5'(P_IOTA);
    wire red0  = u.op == 5'(P_RED0);
    wire red   = u.op == 5'(P_RED);
    assign slide = up || down;
    assign steps = u.nb + 6'(down);
    assign last  = t + 1'b1 == steps;
    assign more  = taken != u.s2.n;                                      // else zeros
    assign emit  = !(down && t == 0) && !mvxs && !red0;
    assign j     = up ? t + u.q : t - 6'(down);
    assign cend  = u.ow == 0 ? &j[2:0] : u.ow == 1 ? &j[3:0] : &j[4:0];
    assign go    = uv && !busy && (v2 || !more) && (vm || !emit || !u.sm.use_q) && room != 0;
    // index generation uses one slice of its source per step, the splat its only word in every step
    assign p2    = go && more && (iota ? last || cend : splat ? last : 1'b1);
    assign pm    = go && emit && u.sm.use_q && (last || cend);

    logic [DB-1:0] ms, xs, body, low, be;
    rvv_mslice #(DB) u_ms (.w(dm), .c(j[4:0]), .ow(u.ow), .m(ms));
    rvv_mslice #(DB) u_xs (.w(d2), .c(j[4:0]), .ow(u.ow), .m(xs));
    rvv_body #(DB) u_bd (.nbytes(15'(u.vl << u.ow)), .j, .m(body));
    for (genvar i = 0; i < DB; i++) begin : g_low
        assign low[i] = up && !u.one && t == 0 && LB'(i) < u.r[LB-1:0];  // elements below the offset
    end
    assign be = body & (u.masked ? ms : '1) & ~low;

    // ---- slides and splat: rotate, join two neighbouring words
    logic [RL:1]         sv, se, sf, sl;                                 // valid, emits, first word of the group, last word
    logic [RL:1][5:0]    sj;
    logic [RL:1][DB-1:0] sb;
    logic [DLEN-1:0]     rin, rot, prev, joined;
    logic [LB-1:0]       amt;
    assign rin = more ? d2 : '0;
    assign amt = up ? LB'(0) - u.r[LB-1:0] : u.r[LB-1:0];
    rvv_rotr #(.N(DB), .W(8)) u_rot (.clk, .d(rin), .amt, .q(rot));
    always_ff @(posedge clk) begin
        sv <= {sv[RL-1:1], go && (slide || splat || mvxs)};
        se <= {se[RL-1:1], emit};
        sf <= {sf[RL-1:1], j == 0};
        sl <= {sl[RL-1:1], last};
        sj <= {sj[RL-1:1], j};
        sb <= {sb[RL-1:1], be};
        if (sv[RL]) prev <= rot;
        if (rst) sv <= '0;
    end
    // slide1: position of the scalar
    wire  [14:0]   lastb = 15'(u.vl << u.ow) - (15'd1 << u.ow);
    wire  [LB-1:0] spos  = up ? '0 : lastb[LB-1:0];
    wire           ins   = u.one && (up ? sf[RL] : sl[RL]);
    wire  [31:0]   sp    = u.ow == 0 ? {4{u.scalar[7:0]}} : u.ow == 1 ? {2{u.scalar[15:0]}} : u.scalar;
    wire  [31:0]   s0    = u.ow == 0 ? {4{rot[7:0]}} : u.ow == 1 ? {2{rot[15:0]}} : rot[31:0];
    // from this byte on (up) or from DB - r on (down) the later of the two words
    wire  [LB:0]   thr   = up ? {1'b0, u.r[LB-1:0]} : (LB+1)'(DB) - {1'b0, u.r[LB-1:0]};
    for (genvar i = 0; i < DB; i++) begin : g_j
        assign joined[8*i +: 8] = ins && (LB'(i) >> u.ow) == (spos >> u.ow) ? sp[8*(i%4) +: 8] :
                                  splat                                     ? s0[8*(i%4) +: 8] :
                                  (LB+1)'(i) >= thr                         ? rot[8*i +: 8] : prev[8*i +: 8];
    end

    // ---- viota, vid: count of the source bits before each element. Groups of 16 elements, then the groups.
    localparam int G = DB / 16;
    logic [DB-1:0]          xb, ixb;
    logic [G-1:0][15:0][3:0] cg, cin, cin1;                              // bits before each position in the group
    logic [G-1:0][4:0]      gsum;
    logic [G-1:0][LB:0]     gpre, gpre0;
    logic [14:0]            base;
    logic [3:0]             iv;
    logic [3:0][5:0]        ij;
    logic [3:0][DB-1:0]     ib;
    logic [DB-1:0][14:0]    val, val0;
    logic [DLEN-1:0]        ires;
    wire [DB-1:0] pick = (u.s2.use_q ? xs : '1) & (u.masked && u.s2.use_q ? ms : '1);
    for (genvar e = 0; e < DB; e++) begin : g_x                          // back to one bit per element
        if (e < DB/4) begin : g_all
            assign xb[e] = u.ow == 0 ? pick[e] : u.ow == 1 ? pick[2*e] : pick[4*e];
        end else if (e < DB/2) begin : g_two
            assign xb[e] = u.ow == 0 ? pick[e] : u.ow == 1 && pick[2*e];
        end else begin : g_one
            assign xb[e] = u.ow == 0 && pick[e];
        end
    end
    for (genvar g = 0; g < G; g++) begin : g_g
        wire [15:0] w = ixb[16*g +: 16];
        always_comb begin
            // counts of 1, 2, 4, 8 neighbours, joined on the way down
            logic [7:0][1:0] n2;
            logic [3:0][2:0] n4;
            logic [1:0][3:0] n8;
            for (int k = 0; k < 8; k++) n2[k] = {1'b0, w[2*k]} + {1'b0, w[2*k+1]};
            for (int k = 0; k < 4; k++) n4[k] = {1'b0, n2[2*k]} + {1'b0, n2[2*k+1]};
            for (int k = 0; k < 2; k++) n8[k] = {1'b0, n4[2*k]} + {1'b0, n4[2*k+1]};
            for (int k = 0; k < 16; k++)
                cg[g][k] = ((k & 8) != 0 ? n8[0] : 4'd0) + ((k & 4) != 0 ? {1'b0, n4[(k >> 3)*2]} : 4'd0)
                         + ((k & 2) != 0 ? {2'b0, n2[(k >> 2)*2]} : 4'd0) + ((k & 1) != 0 ? {3'b0, w[k & 14]} : 4'd0);
            gsum[g] = {1'b0, n8[0]} + {1'b0, n8[1]};
        end
    end
    logic [G-1:0][4:0]  gs1;
    logic [G-1:0][LB:0] acc;
    logic [14:0]        base_q;
    always_comb begin
        // parallel prefix over the groups: acc[g] = groups 0..g
        for (int g = 0; g < G; g++) acc[g] = (LB+1)'(gs1[g]);
        for (int v = 0; v < $clog2(G); v++)
            for (int g = 0; g < G; g++)
                if (((g >> v) & 1) != 0) acc[g] = acc[g] + acc[((g >> v) << v) - 1];
        for (int g = 0; g < G; g++) gpre0[g] = g == 0 ? '0 : acc[(g + G - 1) % G];
    end
    always_ff @(posedge clk) begin
        iv  <= {iv[2:0], go && iota};
        ij  <= {ij[2:0], j};
        ib  <= {ib[2:0], be};
        ixb <= xb;
        cin <= cg;
        gs1 <= gsum;
        cin1 <= cin;
        gpre <= gpre0;
        if (iv[1]) base <= base + 15'(acc[G-1]);
        base_q <= base;
        val <= val0;
        if (!uv || done) base <= '0;
        if (rst) iv <= '0;
    end
    for (genvar e = 0; e < DB; e++) begin : g_v0
        assign val0[e] = base_q + 15'(gpre[e/16]) + 15'(cin1[e/16][e%16]);
    end
    for (genvar l = 0; l < LANES; l++) begin : g_iv
        assign ires[32*l +: 32] = u.ow == 0 ? {val[4*l+3][7:0], val[4*l+2][7:0], val[4*l+1][7:0], val[4*l][7:0]} :
                                  u.ow == 1 ? {1'b0, val[2*l+1], 1'b0, val[2*l]} : {17'b0, val[l]};
    end

    // ---- reductions: tree over the lanes, accumulator, folding of the 32-bit word
    wire [31:0] ident = u.fn == 3'd1 || u.fn == 3'd4 ? '1 :
                        u.fn == 3'd5 ? (u.ow == 0 ? 32'h7f7f7f7f : u.ow == 1 ? 32'h7fff7fff : 32'h7fffffff) :
                        u.fn == 3'd7 ? (u.ow == 0 ? 32'h80808080 : u.ow == 1 ? 32'h80008000 : 32'h80000000) : '0;
    logic [L:0]   rv, rl;                                                // rv[0]: masked operands in the leaf registers
    for (genvar v = 0; v <= L; v++) begin : g_t
        logic [(LANES >> v)-1:0][31:0] n;
        if (v == 0) begin : g_leaf
            logic [DLEN-1:0] w;
            for (genvar i = 0; i < DB; i++) begin : g_b
                assign w[8*i +: 8] = be[i] ? d2[8*i +: 8] : ident[8*(i%4) +: 8];
            end
            always_ff @(posedge clk) n <= w;
        end else begin : g_node
            for (genvar k = 0; k < (LANES >> v); k++) begin : g_n
                logic [31:0] y;
                rvv_red_op u_op (.a(g_t[v-1].n[2*k]), .b(g_t[v-1].n[2*k+1]), .fn(u.fn), .ow(u.ow), .y);
                always_ff @(posedge clk) n[k] <= y;
            end
        end
    end
    logic [31:0] racc, ra, rb, ry;
    logic [1:0]  fold;                                                   // 1: halves, 2: bytes, 3: write
    logic        folding;
    assign ra = racc;
    assign rb = !folding ? g_t[L].n[0] : fold == 1 ? {16'b0, racc[31:16]} : {24'b0, racc[15:8]};
    rvv_red_op u_acc (.a(ra), .b(rb), .fn(u.fn), .ow(u.ow), .y(ry));
    always_ff @(posedge clk) begin
        rv <= {rv[L-1:0], go && red};
        rl <= {rl[L-1:0], last};
        if (go && red0) begin
            racc <= ident;
            if (u.ow == 0)      racc[7:0]  <= d2[7:0];
            else if (u.ow == 1) racc[15:0] <= d2[15:0];
            else                racc       <= d2[31:0];
        end else if (rv[L] || (folding && ((fold == 1 && u.ow != 2) || (fold == 2 && u.ow == 0)))) racc <= ry;
        if (rv[L] && rl[L]) begin
            folding <= 1'b1;
            fold    <= 2'd1;
        end else if (folding) begin
            fold    <= fold + 1'b1;
            folding <= fold != 3;
        end
        if (rst) begin
            rv <= '0; folding <= 1'b0;
        end
    end
    wire red_out = folding && fold == 3;

    // ---- results; only one kind of command is in the pipeline
    always_ff @(posedge clk) begin
        w_push <= (sv[RL] && se[RL]) || iv[3] || red_out;
        if (red) begin
            w_word <= u.d0;
            w_be   <= DB'(u.ow == 0 ? 4'h1 : u.ow == 1 ? 4'h3 : 4'hf);
            w_data <= DLEN'(racc);
        end else if (iota) begin
            w_word <= u.d0 + 7'(ij[3]);
            w_be   <= ib[3];
            w_data <= ires;
        end else begin
            w_word <= u.d0 + 7'(sj[RL]) - (up ? 7'(u.q) : 7'd0);
            w_be   <= sb[RL];
            w_data <= joined;
        end
        x_valid <= sv[RL] && mvxs;
        x_data  <= u.ow == 0 ? {{24{rot[7]}}, rot[7:0]} : u.ow == 1 ? {{16{rot[15]}}, rot[15:0]} : rot[31:0];
        if (rst) begin
            w_push <= 1'b0; x_valid <= 1'b0;
        end
    end

    // ---- sequence
    logic pipe_empty;
    assign pipe_empty = sv == '0 && iv == '0 && rv == '0 && !folding && !w_push && !x_valid;
    assign done       = busy && pipe_empty;
    always_ff @(posedge clk) begin
        if (go) t <= last ? '0 : t + 1'b1;
        if (go && last) busy <= 1'b1;
        else if (done)  busy <= 1'b0;
        if (p2) taken <= taken + 1'b1;
        if (done) taken <= '0;
        room <= room - 5'(go && emit && !(red && !last)) + 5'(w_pop);
        if (rst) begin
            t <= '0; busy <= 1'b0; taken <= '0; room <= 5'd16;
        end
    end
    assign idle = !uv && room == 5'd16;
endmodule

// ----------------------------------------------------------------------------------------------------------------- memory

// Access list of a load or store. An access moves up to DB bytes between one register file word and the DB bytes from address
// ea on; for a single element ea is the address that byte 0 of the word would have. Three clocks from go to the access.
module rvv_agu #(parameter int LANES = 128, parameter int AW = 20) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                act,
    input  logic                ok,                                      // room for the result or data at hand
    input  logic                vm, vi,
    output logic                pm, pi,
    input  logic [32*LANES-1:0] dm, di,
    output logic                go, go_end,                              // go_end: last access to its register file word
    output logic                v1, v2,
    output logic [AW-1:0]       ea,
    output logic [6:0]          word,
    output logic                word_end,
    output logic [4*LANES-1:0]  be
);
    import rvv_pkg::*;
    localparam int DB   = 4 * LANES;
    localparam int LB   = $clog2(DB);
    uop_t          u;
    logic [14:0]   i;                                                    // element or word
    logic [AW-1:0] acc;
    wire           elem = u.mode != 0;
    wire  [14:0]   pos  = i << u.ow;
    wire  [5:0]    j    = elem ? 6'(pos >> LB) : i[5:0];
    wire  [LB-1:0] eo   = elem ? pos[LB-1:0] : '0;
    wire           fin  = i + 1'b1 == (elem ? u.vl : 15'(u.nb));
    wire           cend = u.ow == 0 ? &j[2:0] : u.ow == 1 ? &j[3:0] : &j[4:0];
    assign go_end = fin || !elem || (LB'(eo >> u.ow) | ~(LB'('1) >> u.ow)) == '1;
    assign go     = act && ok && (vm || !u.sm.use_q) && (vi || u.mode != 2);
    assign pm     = go && u.sm.use_q && (fin || (go_end && cend));

    // index element
    wire  [14:0]   ipos = i << u.iw;
    logic [31:0]   iw32;
    wire  [31:0]   ish  = iw32 >> {ipos[1:0], 3'b0};
    assign iw32 = di[32*int'(ipos[LB-1:2]) +: 32];
    assign pi   = go && u.mode == 2 && (fin || (LB'(ipos[LB-1:0] >> u.iw) | ~(LB'('1) >> u.iw)) == '1);

    logic [DB-1:0] ms, body, sel;
    rvv_mslice #(DB) u_ms (.w(dm), .c(j[4:0]), .ow(u.ow), .m(ms));
    rvv_body #(DB) u_bd (.nbytes(15'(u.vl << u.ow)), .j, .m(body));
    for (genvar k = 0; k < DB; k++) begin : g_s
        assign sel[k] = !elem || (LB'(k) >> u.ow) == (eo >> u.ow);
    end

    logic [AW-1:0] acc1, idx1;
    logic [LB-1:0] eo1;
    logic [6:0]    word1;
    logic          end1;
    logic [DB-1:0] be1;
    always_ff @(posedge clk) begin
        if (push) begin
            act <= 1'b1;
            u   <= u_in;
            i   <= '0;
            acc <= u_in.scalar[AW-1:0];
        end else if (go) begin
            act <= !fin;
            i   <= i + 1'b1;
            acc <= acc + (u.mode == 0 ? AW'(DB) : u.mode == 1 ? u.aux[AW-1:0] : '0);
        end
        v1    <= go;
        acc1  <= acc;
        idx1  <= u.mode != 2 ? '0 : u.iw == 0 ? AW'(ish[7:0]) : u.iw == 1 ? AW'(ish[15:0]) : AW'(ish);
        eo1   <= eo;
        word1 <= u.d0 + 7'(j);
        end1  <= go_end;
        be1   <= body & sel & (u.masked ? ms : '1);
        v2       <= v1;
        ea       <= acc1 + idx1 - AW'(eo1);
        word     <= word1;
        word_end <= end1;
        be       <= be1;
        if (rst) begin
            act <= 1'b0; v1 <= 1'b0; v2 <= 1'b0;
        end
    end
endmodule

// Data memory: one RAM per byte, each with its own address, so that DB bytes from any address are one access. Byte k of a read
// or write is at the addresses with a mod DB = k; the units rotate.
module rvv_dmem #(parameter int DB = 512, parameter int AW = 20) (
    input  logic                    clk,
    input  logic                    re,
    input  logic [AW-1:0]           ra,
    output logic [8*DB-1:0]         rd,
    input  logic                    we,
    input  logic [AW-1:0]           wa,
    input  logic [DB-1:0]           be,
    input  logic [8*DB-1:0]         wd
);
    localparam int LB = $clog2(DB);
    localparam int RW = AW - LB;
    wire [RW-1:0] r0 = ra[AW-1:LB], r1 = r0 + 1'b1;
    wire [RW-1:0] w0 = wa[AW-1:LB], w1 = w0 + 1'b1;
    for (genvar k = 0; k < DB; k++) begin : g_b
        logic [7:0] mem [1<<RW];
        logic [7:0] q;
        wire [RW-1:0] a = LB'(k) < ra[LB-1:0] ? r1 : r0;
        wire [RW-1:0] b = LB'(k) < wa[LB-1:0] ? w1 : w0;
        always_ff @(posedge clk) begin
            if (re) q <= mem[a];
            if (we && be[k]) mem[b] <= wd[8*k +: 8];
        end
        assign rd[8*k +: 8] = q;
    end
endmodule

// Loads. Scalar and host reads use the same path while no vector load is active.
module rvv_ld #(parameter int LANES = 128, parameter int AW = 20) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                act,
    input  logic                vm, vi,
    output logic                pm, pi,
    input  logic [32*LANES-1:0] dm, di,
    input  logic                sreq, stag,                              // scalar or host read, only with sready
    input  logic [AW-1:0]       saddr,
    output logic                sready,
    output logic                svalid, svtag,
    output logic [31:0]         sdata,
    output logic                re,
    output logic [AW-1:0]       ra,
    input  logic [32*LANES-1:0] rd,
    output logic                w_push,
    output logic [6:0]          w_word,
    output logic                w_last,
    output logic [4*LANES-1:0]  w_be,
    output logic [32*LANES-1:0] w_data,
    input  logic                w_pop,
    output logic                idle
);
    localparam int DB = 4 * LANES;
    localparam int LB = $clog2(DB);
    localparam int RL = (LB + 2) / 3;
    logic          go, go_end, v1, v2, word_end;
    logic [AW-1:0] ea;
    logic [6:0]    word;
    logic [DB-1:0] be;
    logic [4:0]    room;
    rvv_agu #(.LANES(LANES), .AW(AW)) u_agu (.clk, .rst, .push, .u_in, .act, .ok(room != 0), .vm, .vi, .pm, .pi, .dm, .di,
                                             .go, .go_end, .v1, .v2, .ea, .word, .word_end, .be);
    assign re = v2 || sreq;
    assign ra = v2 ? ea : saddr;

    logic [RL:0]         qv, qs, qt, ql;                                   // [0]: memory output
    logic [RL:0][6:0]    qw;
    logic [RL:0][DB-1:0] qb;
    logic [LB-1:0]       amt;
    always_ff @(posedge clk) begin
        qv  <= {qv[RL-1:0], v2};
        qs  <= {qs[RL-1:0], sreq};
        qt  <= {qt[RL-1:0], stag};
        ql  <= {ql[RL-1:0], word_end};
        qw  <= {qw[RL-1:0], word};
        qb  <= {qb[RL-1:0], be};
        amt <= ra[LB-1:0];
        room <= room - 5'(go) + 5'(w_pop);
        if (rst) begin
            qv <= '0; qs <= '0; room <= 5'd16;
        end
    end
    rvv_rotr #(.N(DB), .W(8)) u_rot (.clk, .d(rd), .amt, .q(w_data));
    assign w_push = qv[RL];
    assign w_word = qw[RL];
    assign w_last = ql[RL];
    assign w_be   = qb[RL];
    assign svalid = qs[RL];
    assign svtag  = qt[RL];
    assign sready = !act && !v1 && !v2;
    assign sdata  = w_data[31:0];
    assign idle   = !act && room == 5'd16;
endmodule

// Stores, with scalar and host writes.
module rvv_st #(parameter int LANES = 128, parameter int AW = 20) (
    input  logic                clk, rst,
    input  logic                push,
    input  rvv_pkg::uop_t       u_in,
    output logic                act, busy,                               // busy until the memory holds everything
    input  logic                vm, vi, ad,
    output logic                pm, pi, td, pd,                          // data: claimed at go, popped two clocks later
    input  logic [32*LANES-1:0] dm, di, dd,
    input  logic                sreq,                                    // scalar or host write, only with sready
    input  logic [AW-1:0]       saddr,
    input  logic [3:0]          sbe,
    input  logic [31:0]         sdata,
    output logic                sready,
    output logic                we,
    output logic [AW-1:0]       wa,
    output logic [4*LANES-1:0]  wbe,
    output logic [32*LANES-1:0] wd
);
    localparam int DB = 4 * LANES;
    localparam int LB = $clog2(DB);
    localparam int RL = (LB + 2) / 3;
    logic          go, go_end, v1, v2, word_end;
    logic [AW-1:0] ea;
    logic [6:0]    word;
    logic [DB-1:0] be;
    rvv_agu #(.LANES(LANES), .AW(AW)) u_agu (.clk, .rst, .push, .u_in, .act, .ok(ad), .vm, .vi, .pm, .pi, .dm, .di,
                                             .go, .go_end, .v1, .v2, .ea, .word, .word_end, .be);
    assign td     = go && go_end;
    assign pd     = v2 && word_end;
    assign sready = !act && !v1 && !v2;

    logic [RL:1]         qv;
    logic [RL:1][AW-1:0] qa;
    wire  [AW-1:0]       a0 = v2 ? ea : saddr;
    logic [9*DB-1:0]     ri, ro;
    for (genvar k = 0; k < DB; k++) begin : g_b
        if (k < 4) begin : g_s
            assign ri[9*k +: 9] = v2 ? {be[k], dd[8*k +: 8]} : {sbe[k], sdata[8*k +: 8]};
        end else begin : g_v
            assign ri[9*k +: 9] = {be[k] && v2, dd[8*k +: 8]};
        end
        assign wbe[k]        = ro[9*k + 8];
        assign wd[8*k +: 8]  = ro[9*k +: 8];
    end
    rvv_rotr #(.N(DB), .W(9)) u_rot (.clk, .d(ri), .amt(LB'(0) - a0[LB-1:0]), .q(ro));
    always_ff @(posedge clk) begin
        qv <= rst ? '0 : {qv[RL-1:1], v2 || sreq};
        qa <= {qa[RL-1:1], a0};
    end
    assign we   = qv[RL];
    assign wa   = qa[RL];
    assign busy = act || v1 || v2 || qv != '0;
endmodule

// ----------------------------------------------------------------------------------------------------------------- decoder

module rvv_decode #(parameter int LANES = 128) (
    input  logic [31:0]   ir, rs1, rs2,
    input  logic [14:0]   vl,
    input  logic [1:0]    sew,
    input  logic signed [2:0] lmul,                                      // log2: -2..3
    input  logic          vill,
    input  logic [1:0]    vxrm,
    output logic          legal,
    output logic          nop,                                           // nothing to do (vl = 0, offset beyond vl)
    output logic          to_x,                                          // result for x[rd]
    output logic          two,                                           // reduction: u0 before u
    output rvv_pkg::uop_t u, u0
);
    import rvv_pkg::*;
    localparam int DB  = 4 * LANES;
    localparam int LB  = $clog2(DB);
    localparam int LBB = LB + 3;                                         // bits per word
    typedef logic signed [3:0] emul_t;

    wire [6:0] opc = ir[6:0];
    wire [5:0] f6  = ir[31:26];
    wire       vm  = ir[25];
    wire [4:0] v2  = ir[24:20], v1 = ir[19:15], vd = ir[11:7];
    wire [2:0] f3  = ir[14:12];
    wire opi = f3 == 0 || f3 == 3 || f3 == 4, opm = f3 == 2 || f3 == 6;
    wire vv  = f3 == 0 || f3 == 2, vi = f3 == 3, vx = f3 == 4 || f3 == 6;

    // words for n elements of 2^w bytes
    function automatic logic [5:0] words(input logic [14:0] n, input logic [1:0] w);
        logic [15:0] t;
        t = (16'(n) << w) + 16'(DB - 1);
        words = 6'(t >> LB);
    endfunction
    function automatic logic [5:0] mwords(input logic [14:0] n);        // for n mask bits
        logic [15:0] t;
        t = 16'(n) + 16'(8*DB - 1);
        mwords = 6'(t >> LBB);
    endfunction
    function automatic logic misreg(input logic [4:0] r, input emul_t e);
        misreg = e > 3 || e < -3 || (e == 1 && r[0]) || (e == 2 && |r[1:0]) || (e == 3 && |r[2:0]);
    endfunction
    // forbidden overlap of a destination group (width wd, mask: -1) with a source group
    function automatic logic clash(input logic [4:0] d, input emul_t ed, input logic signed [2:0] wd,
                                   input logic [4:0] s, input emul_t es, input logic signed [2:0] ws);
        logic [1:0] m, a;
        logic       hit;
        a = ed > 0 ? ed[1:0] : 2'd0;
        m = es > ed ? (es > 0 ? es[1:0] : 2'd0) : a;
        hit = (d >> m) == (s >> m);
        if (!hit || wd == ws) clash = 1'b0;
        else if (wd < ws)     clash = d != s;
        else                  clash = es < 0 || s != d + (5'd1 << a) - (5'd1 << es[1:0]);
    endfunction

    // operand description, filled by the decoder proper
    logic        is_op, use2, use1, use_old, dst, dmask, dred, nov2, mask_src2, x_res, whole, bits;
    logic signed [2:0] w2, w1, wdst;
    emul_t       e2, e1, ed;
    logic [2:0]  unit;
    logic [4:0]  op;
    logic [2:0]  fn;
    logic [1:0]  ow, kind;
    logic        sg2, sg1, swap, inv, rnd, sub, hi, acc, uimm, madd, one;
    logic        ok;
    logic [14:0] n;                                                      // elements
    wire signed [2:0] s0  = 3'(sew);
    wire signed [2:0] sp1 = 3'(sew) + 3'sd1;
    wire emul_t  l0  = 4'(lmul);
    wire [4:0]   lsm = ir[24:20];
    wire [2:0]   nf  = ir[31:29];
    wire [1:0]   mop = ir[27:26];
    wire [1:0]   mw  = f3 == 0 ? 2'd0 : f3 == 5 ? 2'd1 : 2'd2;
    wire         is_ld = opc == 7'b0000111, is_st = opc == 7'b0100111;
    wire         mem_unit = mop == 0, mem_idx = mop[0];
    wire         mem_whole = mem_unit && lsm == 5'b01000, mem_mask = mem_unit && lsm == 5'b01011;

    always_comb begin
        ok = 1'b0;
        is_op = 1'b0; use2 = 1'b0; use1 = 1'b0; use_old = 1'b0; dst = 1'b1; dmask = 1'b0; dred = 1'b0; nov2 = 1'b0;
        mask_src2 = 1'b0; x_res = 1'b0; whole = 1'b0; bits = 1'b0;
        w2 = s0; w1 = s0; wdst = s0;
        unit = U_ALU; op = A_ADD; fn = '0; ow = sew; kind = K_FULL;
        sg2 = 1'b0; sg1 = 1'b0; swap = 1'b0; inv = 1'b0; rnd = 1'b0; sub = 1'b0; hi = 1'b0; acc = 1'b0; uimm = 1'b0; madd = 1'b0; one = 1'b0;
        n = vl;
        if (opc == 7'b1010111 && opi) begin
            is_op = 1'b1; use2 = 1'b1; use1 = vv;
            case (f6)
                6'b000000: begin ok = 1'b1; op = A_ADD; end
                6'b000010: begin ok = !vi; op = A_SUB; end
                6'b000011: begin ok = !vv; op = A_SUB; swap = 1'b1; end
                6'b000100, 6'b000101: begin ok = !vi; op = A_MIN; sg2 = f6[0]; end
                6'b000110, 6'b000111: begin ok = !vi; op = A_MAX; sg2 = f6[0]; end
                6'b001001: begin ok = 1'b1; op = A_AND; end
                6'b001010: begin ok = 1'b1; op = A_OR; end
                6'b001011: begin ok = 1'b1; op = A_XOR; end
                6'b001100: begin ok = !vv; unit = U_PERM; op = 5'(P_SPLAT); nov2 = 1'b1; uimm = 1'b1; end
                6'b001110: begin ok = !vv; unit = U_PERM; op = 5'(P_UP); nov2 = 1'b1; uimm = 1'b1; end
                6'b001111: begin ok = !vv; unit = U_PERM; op = 5'(P_DOWN); uimm = 1'b1; end
                6'b010111: begin
                    ok = !vm || v2 == 0;
                    op = vm ? A_MVY : A_MRG;
                    use2 = !vm;
                end
                6'b011000, 6'b011001, 6'b011010, 6'b011011, 6'b011100, 6'b011101, 6'b011110, 6'b011111: begin
                    ok    = f6[2:1] == 2'b01 ? !vi : f6[2:1] == 2'b11 ? !vv : 1'b1;
                    op    = f6[2:1] == 0 ? A_EQ : A_LT;
                    inv   = f6[2:0] == 3'd1 || f6[2:1] == 2'b10;         // ne; le = not greater
                    swap  = f6[2];                                       // le, gt compare the operands the other way round
                    sg2   = f6[2:1] != 0 && f6[0];
                    dmask = 1'b1; use_old = 1'b1; kind = K_MASK;
                end
                6'b100000, 6'b100001: begin ok = 1'b1; op = A_SADD; sg2 = f6[0]; end
                6'b100010, 6'b100011: begin ok = !vi; op = A_SSUB; sg2 = f6[0]; end
                6'b100101: begin ok = 1'b1; op = A_SLL; uimm = 1'b1; end
                6'b100111: begin                                         // vmv<nr>r.v
                    ok = vi && vm && (v1 == 0 || v1 == 1 || v1 == 3 || v1 == 7);
                    op = A_MVX; whole = 1'b1; ow = 2'd0; w2 = 3'sd0; wdst = 3'sd0;
                    n  = 15'(v1[2:0] + 4'd1) << (LB + 2);
                end
                6'b101000, 6'b101010: begin ok = 1'b1; op = A_SRL; uimm = 1'b1; rnd = f6[1]; end
                6'b101001, 6'b101011: begin ok = 1'b1; op = A_SRA; sg2 = 1'b1; uimm = 1'b1; rnd = f6[1]; end
                6'b101100, 6'b101101, 6'b101110, 6'b101111: begin
                    ok = sew != 2; op = f6[1] ? A_CLIP : f6[0] ? A_SRA : A_SRL;
                    sg2 = f6[0]; rnd = f6[1]; uimm = 1'b1; ow = sew + 1'b1; w2 = sp1; kind = K_NARROW;
                end
                default: ;
            endcase
        end else if (opc == 7'b1010111 && opm) begin
            is_op = 1'b1; use2 = 1'b1; use1 = vv;
            case (f6)
                6'b000000, 6'b000001, 6'b000010, 6'b000011, 6'b000100, 6'b000101, 6'b000110, 6'b000111: begin
                    ok = vv; unit = U_PERM; op = 5'(P_RED); fn = f6[2:0]; dred = 1'b1;
                end
                6'b001110: begin ok = vx; unit = U_PERM; op = 5'(P_UP); nov2 = 1'b1; one = 1'b1; end
                6'b001111: begin ok = vx; unit = U_PERM; op = 5'(P_DOWN); one = 1'b1; end
                6'b010000:
                    if (vx) begin                                        // vmv.s.x
                        ok = vm && v2 == 0; op = A_MVY; use2 = 1'b0; dred = 1'b1;
                        n  = 15'(vl != 0);
                    end else begin
                        use1 = 1'b0; dst = 1'b0; x_res = 1'b1;
                        if (v1 == 5'b00000) begin
                            ok = vm; unit = U_PERM; op = 5'(P_MVXS); dred = 1'b1;
                        end else begin
                            ok = v1 == 5'b10000 || v1 == 5'b10001;
                            op = v1[0] ? A_FIRST : A_CPOP; mask_src2 = 1'b1; bits = 1'b1;
                        end
                    end
                6'b010010: begin
                    use1 = 1'b0;
                    ok   = vv && ((v1[4:1] == 4'b0010 && sew == 2) || (v1[4:1] == 4'b0011 && sew != 0));
                    op   = A_MVX; sg2 = v1[0];
                    w2   = v1[1] ? s0 - 3'sd1 : s0 - 3'sd2;
                end
                6'b010100: begin
                    use1 = 1'b0;
                    if (v1[4]) begin                                     // viota, vid
                        ok = vv && (v1 == 5'b10000 || (v1 == 5'b10001 && v2 == 0));
                        unit = U_PERM; op = 5'(P_IOTA); mask_src2 = 1'b1; nov2 = !v1[0]; use2 = !v1[0];
                    end else begin
                        ok = vv && (v1 == 1 || v1 == 2 || v1 == 3);
                        op = v1[1:0] == 1 ? A_SBF : v1[1:0] == 2 ? A_SOF : A_SIF;
                        mask_src2 = 1'b1; bits = 1'b1; dmask = 1'b1; use_old = 1'b1; nov2 = 1'b1;
                    end
                end
                6'b011000, 6'b011001, 6'b011010, 6'b011011, 6'b011100, 6'b011101, 6'b011110, 6'b011111: begin
                    ok = vv && vm; op = A_MLOG; fn = f6[2:0]; bits = 1'b1; dmask = 1'b1; use_old = 1'b1; mask_src2 = 1'b1;
                end
                6'b100100, 6'b100101, 6'b100110, 6'b100111: begin
                    ok = 1'b1; unit = U_MUL; hi = f6[1:0] != 1; sg2 = f6[1]; sg1 = f6[1:0] == 3;
                end
                6'b101001, 6'b101011, 6'b101101, 6'b101111: begin
                    ok = 1'b1; unit = U_MUL; acc = 1'b1; sub = f6[1]; use_old = 1'b1; madd = !f6[2];
                end
                6'b110000, 6'b110001, 6'b110010, 6'b110011, 6'b110100, 6'b110101, 6'b110110, 6'b110111: begin
                    ok = sew != 2; op = f6[1] ? A_SUB : A_ADD; sg2 = f6[0]; sg1 = f6[0];
                    ow = sew + 1'b1; wdst = sp1; w2 = f6[2] ? sp1 : s0;
                end
                6'b111000, 6'b111010, 6'b111011, 6'b111100, 6'b111101, 6'b111110, 6'b111111: begin
                    ok = sew != 2 && (f6[2:0] != 3'b110 || vx); unit = U_MUL; ow = sew + 1'b1; wdst = sp1;
                    acc = f6[2]; use_old = f6[2];
                    sg2 = f6[2:0] == 3'b010 || f6[2:0] == 3'b011 || f6[2:0] == 3'b101 || f6[2:0] == 3'b110;
                    sg1 = f6[2:0] == 3'b011 || f6[2:0] == 3'b101 || f6[2:0] == 3'b111;
                end
                default: ;
            endcase
        end else if (is_ld || is_st) begin
            unit = is_ld ? U_LD : U_ST;
            dst  = is_ld;
            ok   = (f3 == 0 || f3 == 5 || f3 == 6) && !ir[28] && (nf == 0 || mem_whole);
            if (mem_unit) begin
                ow = mw; wdst = 3'(mw);
                if (mem_whole) begin
                    ok = ok && vm && (nf == 0 || nf == 1 || nf == 3 || nf == 7) && (is_ld || f3 == 0);
                    whole = 1'b1; ow = 2'd0; wdst = 3'sd0; n = 15'(nf + 4'd1) << (LB + 2);
                end else if (mem_mask) begin
                    ok = ok && vm && f3 == 0;
                    n  = 15'((16'(vl) + 16'd7) >> 3);
                end else ok = ok && lsm == 0;
            end else if (mem_idx) begin
                use2 = 1'b1; w2 = 3'(mw);
            end else begin
                ow = mw; wdst = 3'(mw);
            end
        end
    end

    // ---- register groups
    logic [1:0] ewhole;
    logic       bad;
    always_comb begin
        ewhole = is_op ? (v1[2] ? 2'd3 : v1[1] ? 2'd2 : v1[0] ? 2'd1 : 2'd0) : (nf[2] ? 2'd3 : nf[1] ? 2'd2 : nf[0] ? 2'd1 : 2'd0);
        e2 = l0 + 4'(w2) - 4'(s0);
        e1 = l0 + 4'(w1) - 4'(s0);
        ed = l0 + 4'(wdst) - 4'(s0);
        if (mask_src2) e2 = 4'sd0;
        if (bits)      e1 = 4'sd0;                                       // mask logic: vs1 is a mask, too
        if (dmask || dred || mem_mask && !is_op) ed = 4'sd0;
        if (dred && unit == U_PERM) e1 = 4'sd0;                          // reductions: vs1 is a scalar
        if (whole) begin
            ed = {2'b0, ewhole};
            e2 = {2'b0, ewhole};
        end
        if (op == 5'(P_MVXS) && unit == U_PERM) e2 = 4'sd0;
        bad = 1'b0;
        if (use2 && misreg(v2, e2)) bad = 1'b1;
        if (use1 && misreg(v1, e1)) bad = 1'b1;
        if ((dst || is_st) && misreg(vd, ed)) bad = 1'b1;
        if (dst && !dred && !whole) begin
            if (!vm && vd == 0 && !dmask) bad = 1'b1;
            if (!vm && vd == 0 && bits)   bad = 1'b1;
            if (use2 && !mask_src2 && clash(vd, ed, dmask ? -3'sd1 : wdst, v2, e2, w2)) bad = 1'b1;
            if (use1 && !bits && clash(vd, ed, dmask ? -3'sd1 : wdst, v1, e1, w1)) bad = 1'b1;
            if (nov2 && (e2 > ed ? (vd >> (e2 > 0 ? e2[1:0] : 2'd0)) == (v2 >> (e2 > 0 ? e2[1:0] : 2'd0))
                                 : (vd >> (ed > 0 ? ed[1:0] : 2'd0)) == (v2 >> (ed > 0 ? ed[1:0] : 2'd0)))) bad = 1'b1;
        end
        legal = ok && !bad && (!vill || (whole && !is_op));
    end

    // ---- offsets of slides and vrgather
    logic [31:0] off;
    logic [14:0] vlmax;
    logic        beyond;                                                 // offset or index >= VLMAX
    logic [16:0] offb;
    logic [5:0]  q, nd, left;
    logic [5:0]  srcw;
    always_comb begin
        vlmax  = 15'((18'(DB) << 5) >> (3'd3 - lmul) >> sew);
        off    = one ? 32'd1 : vi ? {27'b0, v1} : rs1;
        beyond = off >= 32'(vlmax);
        offb   = 17'(off[14:0]) << ow;
        q      = beyond ? '0 : 6'(offb >> LB);
        nd     = words(n, ow);
        srcw   = 6'(6'd32 >> (3'd3 - lmul));
        left   = srcw - q;
    end

    // ---- uop
    logic [31:0] sc;
    logic [6:0]  first, lastw;
    logic [2:0]  chunk;
    always_comb begin
        sc = vi ? (uimm ? {27'b0, v1} : {{27{v1[4]}}, v1}) : rs1;
        // a scalar of a widening operation is extended from SEW
        if (vx && kind == K_FULL && ow != sew && is_op)
            sc = sew == 0 ? {{24{sg1 & rs1[7]}}, rs1[7:0]} : {{16{sg1 & rs1[15]}}, rs1[15:0]};
        u        = '0;
        u.unit   = unit;
        u.op     = op;
        u.fn     = fn;
        u.ow     = ow;
        u.kind   = bits ? K_BITS : kind;
        u.vl     = n;
        u.nb     = bits ? mwords(n) : nd;
        u.masked = !vm;
        u.vxrm   = vxrm;
        u.sg2 = sg2; u.sg1 = sg1; u.swap = swap; u.inv = inv; u.rnd = rnd; u.sub = sub; u.hi = hi; u.acc = acc; u.one = one;
        u.scalar = is_op ? sc : rs1;
        u.aux    = rs2;
        u.mode   = is_op || mem_unit ? 2'd0 : mem_idx ? 2'd2 : 2'd1;
        u.iw     = mw;
        u.r2     = is_op && !mask_src2 && unit != U_PERM ? 2'(3'(ow) - w2) : 2'd0;
        u.r1     = is_op && !bits ? 2'(3'(ow) - w1) : 2'd0;

        u.s2.use_q = use2;
        u.s2.word  = {v2, 2'b0};
        u.s2.n     = !use2 ? 6'd0 : mask_src2 ? mwords(n) : words(n, 2'(w2));
        u.s1.use_q = use1;
        u.s1.word  = {v1, 2'b0};
        u.s1.n     = bits ? mwords(n) : words(n, 2'(w1));
        u.so.use_q = use_old || is_st;
        u.so.word  = {vd, 2'b0};
        u.so.n     = dmask ? mwords(n) : nd;
        u.sm.use_q = u.masked;
        u.sm.word  = '0;
        u.sm.n     = mwords(n);
        u.d0       = {vd, 2'b0};
        u.dn       = !dst ? 6'd0 : dmask ? mwords(n) : words(n, 2'(wdst));
        nop        = n == 0 && !whole;

        if (madd) begin                                                  // vd * vs1 + vs2: the addend is vs2
            u.s2.word = {vd, 2'b0};
            u.so.word = {v2, 2'b0};
        end
        first = '0; lastw = '0; chunk = '0;
        if (is_op && unit == U_PERM) begin
            u.q = q;
            u.r = 9'(offb[LB-1:0]);
            case (op)
                5'(P_UP): begin
                    nop    = nop || (!one && off >= 32'(n));          // slide1up always has element 0 to write
                    u.nb   = nd - q;
                    u.s2.n = nd - q;
                    u.d0   = {vd, 2'b0} + 7'(q);
                    u.dn   = nd - q;
                    // mask words from the one that holds the bits of the first destination word
                    chunk  = 3'd3 + 3'(ow);
                    first  = 7'(q) >> chunk;
                    lastw  = (7'(nd) - 7'd1) >> chunk;
                    u.sm.word = first;
                    u.sm.n    = 6'(lastw - first) + 6'd1;
                end
                5'(P_DOWN): begin
                    u.s2.word = {v2, 2'b0} + 7'(q);
                    u.s2.n    = beyond ? 6'd0 : left > nd ? nd + 6'd1 : left;
                end
                5'(P_SPLAT): begin
                    u.s2.word = {v2, 2'b0} + 7'(q);
                    u.s2.n    = 6'(!beyond);
                end
                5'(P_MVXS): begin
                    u.r = '0; u.q = '0; u.nb = 6'd1; u.s2.n = 6'd1;
                    nop = 1'b0;
                end
                default: ;
            endcase
        end
        if (dred && dst) u.dn = 6'd1;
        if (dred && unit == U_ALU) u.nb = 6'd1;
        if (x_res && unit == U_ALU) nop = 1'b0;                          // vcpop and vfirst give a result for vl = 0

        to_x = x_res;
        two  = dred && dst && unit == U_PERM;
        u0           = u;
        u0.op        = 5'(P_RED0);
        u0.nb        = 6'd1;
        u0.masked    = 1'b0;
        u0.s2.word   = {v1, 2'b0};
        u0.s2.n      = 6'd1;
        u0.sm.use_q  = 1'b0;
        u0.s1.use_q  = 1'b0;
        u0.dn        = '0;
        if (unit == U_PERM) u.s1.use_q = 1'b0;
        if (x_res && unit == U_ALU && vl == 0) begin                     // one beat without active bits, no operands
            u.nb = 6'd1; u.s2.use_q = 1'b0; u.sm.use_q = 1'b0; u.masked = 1'b0;
        end
    end
endmodule

// --------------------------------------------------------------------------------------------------------------------- top

module rvv_core #(
    parameter int LANES      = 128,
    parameter int IMEM_WORDS = 2048,
    parameter int DMEM_WORDS = 2048                                      // of 4*LANES bytes
) (
    input  logic        clk,
    input  logic        rst,                                             // synchronous

    input  logic        start,
    input  logic [31:0] start_pc,
    output logic        halted,
    output logic [1:0]  cause,                                           // 1 ecall, 2 instruction not supported
    output logic [31:0] halt_pc,

    input  logic        h_valid,
    output logic        h_ready,
    input  logic        h_we,
    input  logic        h_imem,
    input  logic [31:0] h_addr,
    input  logic [31:0] h_wdata,
    output logic        h_rvalid,
    output logic [31:0] h_rdata
);
    import rvv_pkg::*;
    localparam int DB   = 4 * LANES;
    localparam int DLEN = 8 * DB;
    localparam int LB   = $clog2(DB);
    localparam int AW   = LB + $clog2(DMEM_WORDS);
    localparam int IW   = $clog2(IMEM_WORDS);

    // ------------------------------------------------------------------ scalar core: fetch, then everything else in one clock
    logic [31:0] imem [IMEM_WORDS];
    logic [31:0] ir, pc_f, pc;
    logic        ex_v, ex_done, take, stop;
    logic [31:0] target;
    wire         fetch = !halted && (!ex_v || ex_done) && !(ex_done && (take || stop));
    always_ff @(posedge clk) begin
        if (h_valid && h_ready && h_we && h_imem) imem[h_addr[IW+1:2]] <= h_wdata;
        if (fetch) ir <= imem[pc_f[IW+1:2]];
    end

    logic [31:0][31:0] x;
    wire  [6:0]  opc = ir[6:0];
    wire  [2:0]  f3  = ir[14:12];
    wire  [6:0]  f7  = ir[31:25];
    wire  [4:0]  rd  = ir[11:7];
    wire  [31:0] a   = x[ir[19:15]];
    wire  [31:0] b   = x[ir[24:20]];
    wire  [31:0] imm_i = {{20{ir[31]}}, ir[31:20]};
    wire  [31:0] imm_s = {{20{ir[31]}}, ir[31:25], ir[11:7]};
    wire  [31:0] imm_b = {{20{ir[31]}}, ir[7], ir[30:25], ir[11:8], 1'b0};
    wire  [31:0] imm_u = {ir[31:12], 12'b0};
    wire  [31:0] imm_j = {{12{ir[31]}}, ir[19:12], ir[20], ir[30:21], 1'b0};
    wire  is_op = opc == 7'b0110011, is_opi = opc == 7'b0010011, is_lui = opc == 7'b0110111, is_auipc = opc == 7'b0010111;
    wire  is_jal = opc == 7'b1101111, is_jalr = opc == 7'b1100111, is_br = opc == 7'b1100011;
    wire  is_load = opc == 7'b0000011, is_store = opc == 7'b0100011, is_sys = opc == 7'b1110011;
    wire  is_vset = opc == 7'b1010111 && f3 == 3'b111;
    wire  is_vec  = (opc == 7'b1010111 && f3 != 3'b111) || opc == 7'b0000111 || opc == 7'b0100111;

    // vector configuration
    logic [14:0]       vl;
    logic [7:0]        vtype;
    logic              vill;
    logic [1:0]        vxrm;
    logic              vxsat;
    logic signed [2:0] lmul;
    assign lmul = vtype[2:0];

    logic [31:0] alu_b, alu, res, vt_new, avl;
    logic        lts, ltu, s_ok, br, cfg_ok, keep;
    logic [14:0] vlmax_new, vl_new;
    logic [14:0] vlmax_old;
    function automatic logic [14:0] vlmax_of(input logic [7:0] t);
        logic signed [2:0] m;
        m = t[2:0];
        vlmax_of = 15'((18'(DB) << 5) >> (3'd3 - m) >> t[5:3]);
    endfunction
    always_comb begin
        alu_b = is_op ? b : imm_i;
        lts = $signed(a) < $signed(is_opi ? imm_i : b);
        ltu = a < (is_opi ? imm_i : b);
        case (f3)
            3'd0:    alu = is_op && f7[5] ? a - alu_b : a + alu_b;
            3'd1:    alu = a << alu_b[4:0];
            3'd2:    alu = {31'b0, lts};
            3'd3:    alu = {31'b0, ltu};
            3'd4:    alu = a ^ alu_b;
            3'd5:    alu = f7[5] ? $unsigned($signed(a) >>> alu_b[4:0]) : a >> alu_b[4:0];
            3'd6:    alu = a | alu_b;
            default: alu = a & alu_b;
        endcase
        br = (f3[2] ? (f3[1] ? ltu : lts) : a == b) ^ f3[0];

        // vset{i}vl{i}
        vt_new = !ir[31] ? {21'b0, ir[30:20]} : ir[30] ? {22'b0, ir[29:20]} : b;
        avl    = ir[31:30] == 2'b11 ? {27'b0, ir[19:15]} : a;
        cfg_ok = vt_new[31:8] == 0 && vt_new[5:3] <= 2 && vt_new[2:0] != 4 && $signed({vt_new[2], vt_new[2:0]}) >= $signed({1'b0, vt_new[5:3]}) - 4'sd2;
        vlmax_new = vlmax_of(vt_new[7:0]);
        vlmax_old = vlmax_of(vtype);
        keep   = ir[31:30] != 2'b11 && ir[19:15] == 0 && rd == 0;
        if (keep && (vill || vlmax_new != vlmax_old)) cfg_ok = 1'b0;
        if (!cfg_ok)                                                         vl_new = '0;
        else if (keep)                                                       vl_new = vl;
        else if ((ir[31:30] != 2'b11 && ir[19:15] == 0) || avl > 32'(vlmax_new)) vl_new = vlmax_new;
        else                                                                 vl_new = avl[14:0];
    end

    // CSRs
    wire  [11:0] csr = ir[31:20];
    logic [31:0] csr_r, csr_w, cycle;
    logic        csr_ok, csr_sat;
    wire         csr_we = f3[1:0] == 1 || ir[19:15] != 0;
    always_comb begin
        csr_ok  = f3[1:0] != 0;
        csr_sat = 1'b0;
        csr_r   = '0;
        case (csr)
            12'h009: begin csr_r = {31'b0, vxsat}; csr_sat = 1'b1; end
            12'h00a: csr_r = {30'b0, vxrm};
            12'h00f: begin csr_r = {29'b0, vxrm, vxsat}; csr_sat = 1'b1; end
            12'hc00: begin csr_r = cycle; csr_ok = csr_ok && !csr_we; end
            12'hc20: begin csr_r = 32'(vl); csr_ok = csr_ok && !csr_we; end
            12'hc21: begin csr_r = {vill, 23'b0, vtype}; csr_ok = csr_ok && !csr_we; end
            12'hc22: begin csr_r = 32'(4*DB); csr_ok = csr_ok && !csr_we; end
            default: csr_ok = 1'b0;
        endcase
        csr_w = f3[2] ? {27'b0, ir[19:15]} : a;
        if (f3[1:0] == 2) csr_w = csr_r | csr_w;
        if (f3[1:0] == 3) csr_w = csr_r & ~csr_w;
    end

    // vector decode
    logic v_legal, v_nop, v_to_x, v_two;
    uop_t v_u, v_u0;
    rvv_decode #(LANES) u_dec (.ir, .rs1(a), .rs2(b), .vl, .sew(vtype[4:3]), .lmul, .vill, .vxrm, .legal(v_legal), .nop(v_nop),
                               .to_x(v_to_x), .two(v_two), .u(v_u), .u0(v_u0));

    // control
    logic        phase;                                                  // second uop, or waiting for a result
    logic        v_idle, uq_full, uq_push, m_clear, ld_ready, st_ready, ld_valid, ld_tag, vx_valid;
    logic        wx, s_ld, s_st, st_busy;
    logic [31:0] ld_data, vx_data, ea;
    assign ea = a + (is_store ? imm_s : imm_i);
    always_comb begin
        s_ok = 1'b0; ex_done = 1'b0; take = 1'b0; stop = 1'b0; wx = 1'b0; uq_push = 1'b0; s_ld = 1'b0; s_st = 1'b0;
        res = alu;
        target = is_jalr ? {imm_i[31:1] + a[31:1] + 31'(imm_i[0] & a[0]), 1'b0} : pc + (is_jal ? imm_j : imm_b);
        case (1'b1)
            is_op:    s_ok = f7 == 0 || (f7 == 7'b0100000 && (f3 == 0 || f3 == 5));
            is_opi:   s_ok = f3 == 1 ? f7 == 0 : f3 == 5 ? (f7 == 0 || f7 == 7'b0100000) : 1'b1;
            is_lui, is_auipc: s_ok = 1'b1;
            is_jal:   s_ok = !target[1];
            is_jalr:  s_ok = f3 == 0 && !target[1];
            is_br:    s_ok = f3[2:1] != 1 && !(br && target[1]);
            is_load:  s_ok = f3 != 3 && f3 < 6;
            is_store: s_ok = f3 < 3;
            is_sys:   s_ok = csr_ok;
            is_vset:  s_ok = !ir[31] || ir[30] || f7 == 7'b1000000;
            is_vec:   s_ok = v_legal;
            default:  s_ok = opc == 7'b0001111 && f3 == 0;               // fence
        endcase
        if (ex_v && !halted) begin
            if (!s_ok) begin                                             // ecall and everything unknown
                stop    = 1'b1;
                ex_done = v_idle;
            end else if (is_vec) begin
                if (v_nop) ex_done = 1'b1;
                else if (v_to_x) begin
                    uq_push = !phase && !uq_full;
                    ex_done = phase && vx_valid;
                    wx      = 1'b1;
                    res     = vx_data;
                end else begin
                    uq_push = !uq_full;
                    ex_done = !uq_full && (phase || !v_two);
                end
            end else if (is_load) begin
                s_ld    = !phase && m_clear && ld_ready && !st_busy;
                ex_done = phase && ld_valid && !ld_tag;
                wx      = 1'b1;
                res     = f3[1:0] == 0 ? {{24{ld_data[7] & !f3[2]}}, ld_data[7:0]} :
                          f3[1:0] == 1 ? {{16{ld_data[15] & !f3[2]}}, ld_data[15:0]} : ld_data;
            end else if (is_store) begin
                s_st    = m_clear && ld_ready && st_ready;
                ex_done = s_st;
            end else begin
                ex_done = !(is_sys && csr_sat && !v_idle);
                take    = is_jal || is_jalr || (is_br && br);
                wx      = !is_br && opc != 7'b0001111;
                if (is_lui)             res = imm_u;
                if (is_auipc)           res = pc + imm_u;
                if (is_jal || is_jalr)  res = pc + 32'd4;
                if (is_sys)             res = csr_r;
                if (is_vset)            res = 32'(vl_new);
            end
        end
    end
    logic alu_sat;
    always_ff @(posedge clk) begin
        cycle <= cycle + 1'b1;
        if (alu_sat) vxsat <= 1'b1;
        if (ex_done) begin
            phase <= 1'b0;
            if (wx && rd != 0) x[rd] <= res;
            if (is_vset && s_ok) begin
                vl    <= vl_new;
                vill  <= !cfg_ok;
                vtype <= cfg_ok ? vt_new[7:0] : 8'd0;
            end
            if (is_sys && s_ok && csr_we) begin
                if (csr == 12'h009) vxsat <= csr_w[0];
                if (csr == 12'h00a) vxrm  <= csr_w[1:0];
                if (csr == 12'h00f) {vxrm, vxsat} <= csr_w[2:0];
            end
        end else if (uq_push || s_ld) phase <= 1'b1;

        if (ex_done) ex_v <= 1'b0;
        if (fetch) begin
            ex_v <= 1'b1;
            pc   <= pc_f;
            pc_f <= pc_f + 32'd4;
        end
        if (ex_done && take) pc_f <= target;
        if (ex_done && stop) begin
            halted  <= 1'b1;
            cause   <= ir == 32'h00000073 ? 2'd1 : 2'd2;
            halt_pc <= pc;
        end
        if (halted && start) begin
            halted <= 1'b0;
            cause  <= 2'd0;
            pc_f   <= {start_pc[31:2], 2'b0};
        end
        if (rst) begin
            halted <= 1'b1; cause <= 2'd0; halt_pc <= '0; ex_v <= 1'b0; phase <= 1'b0; cycle <= '0;
            x <= '0; vl <= '0; vtype <= '0; vill <= 1'b1; vxrm <= '0; vxsat <= 1'b0;
        end
    end

    // host port
    logic host_ld, host_st;
    assign h_ready  = halted && !rst && (!h_we ? ld_ready && !st_busy : h_imem || st_ready);
    assign host_ld  = h_valid && h_ready && !h_we;
    assign host_st  = h_valid && h_ready && h_we && !h_imem;
    assign h_rvalid = ld_valid && ld_tag;
    assign h_rdata  = ld_data;

    // ------------------------------------------------------------------------------------------------------------- issue
    // operand queues
    localparam int NR = 14;
    localparam int R_A2 = 0, R_A1 = 1, R_AO = 2, R_AM = 3, R_M2 = 4, R_M1 = 5, R_MO = 6, R_MM = 7, R_P2 = 8, R_PM = 9, R_LM = 10,
                   R_SD = 11, R_SM = 12, R_IX = 13;
    uop_t                    h;
    logic                    hv, issue;
    logic [127:0]            pending, dset, dclr;
    src_t [NR-1:0]           rsrc;
    logic [NR-1:0]           rsel, rbusy, rreq, rgnt, rtake, rpop, rvalid, ravail;
    logic [NR-1:0][6:0]      rcur;
    logic [NR-1:0][5:0]      rleft;
    logic [NR-1:0][DLEN-1:0] rq;
    logic [3:0][DLEN-1:0]    bank_q;
    rvv_cmdq #(.W($bits(uop_t))) u_uq (.clk, .rst, .push(uq_push), .din(v_two && !phase ? v_u0 : v_u), .pop(issue), .full(uq_full),
                                       .valid(hv), .dout(h));

    wire h_mem = h.unit == U_LD || h.unit == U_ST;
    wire h_x   = h.mode != 0;
    always_comb begin
        rsrc = '0;
        rsrc[R_A2] = h.s2;  rsrc[R_A1] = h.s1;  rsrc[R_AO] = h.so;  rsrc[R_AM] = h.sm;
        rsrc[R_M2] = h.s2;  rsrc[R_M1] = h.s1;  rsrc[R_MO] = h.so;  rsrc[R_MM] = h.sm;
        rsrc[R_P2] = h.s2;  rsrc[R_PM] = h.sm;
        rsrc[R_LM] = h.sm;
        rsrc[R_SD] = h.so;  rsrc[R_SM] = h.sm;
        rsrc[R_IX] = h.s2;
        rsel = '0;
        case (h.unit)
            U_ALU:   rsel[R_AM:R_A2] = '1;
            U_MUL:   rsel[R_MM:R_M2] = '1;
            U_PERM:  rsel[R_PM:R_P2] = '1;
            U_LD:    begin rsel[R_LM] = 1'b1; rsel[R_IX] = 1'b1; end
            default: begin rsel[R_SM:R_SD] = '1; rsel[R_IX] = 1'b1; end
        endcase
        for (int i = 0; i < NR; i++) rsel[i] = rsel[i] && rsrc[i].use_q;
    end

    // memory order: ranges of the load that still reads and of the store that is not finished. Scalar and host stores need no entry:
    // they are in the memory three clocks later, before the first read of any vector load behind them.
    logic          ld_act, ld_x, st_x, ld_idle;
    logic [AW-1:0] ld_lo, st_lo;
    logic [14:0]   ld_n, st_n;
    wire  [AW-1:0] h_lo = h.scalar[AW-1:0];
    wire  [14:0]   h_n  = 15'(h.vl << h.ow);
    function automatic logic meet(input logic [AW-1:0] lo1, input logic [14:0] n1, input logic [AW-1:0] lo2, input logic [14:0] n2);
        logic [AW-1:0] d12, d21;
        d12  = lo2 - lo1;
        d21  = lo1 - lo2;
        meet = 32'(d12) < 32'(n1) || 32'(d21) < 32'(n2);
    endfunction

    logic a_full, m_full, p_full, a_idle, m_idle, p_idle, unit_ok, war, waw;
    always_comb begin
        for (int k = 0; k < 128; k++) dset[k] = 8'(k) >= 8'(h.d0) && 8'(k) < 8'(h.d0) + 8'(h.dn);
        waw = |(dset & pending);
        war = 1'b0;
        for (int i = 0; i < NR; i++)
            if (rbusy[i] && 8'(h.d0) < 8'(rcur[i]) + 8'(rleft[i]) && 8'(rcur[i]) < 8'(h.d0) + 8'(h.dn)) war = 1'b1;
        case (h.unit)
            U_ALU:   unit_ok = !a_full;
            U_MUL:   unit_ok = !m_full;
            U_PERM:  unit_ok = !p_full;
            U_LD:    unit_ok = !ld_act && !(st_busy && (st_x || h_x || meet(h_lo, h_n, st_lo, st_n)));
            default: unit_ok = !st_busy && !(ld_act && (ld_x || h_x || meet(h_lo, h_n, ld_lo, ld_n)));
        endcase
        issue = hv && unit_ok && !waw && !war && !(|(rsel & rbusy));
    end
    logic [1:0] m_queued;                                                // memory uops in the queue
    wire        v_mem = v_u.unit == U_LD || v_u.unit == U_ST;
    assign m_clear = m_queued == 0;
    always_ff @(posedge clk) begin
        pending  <= (pending & ~dclr) | (issue ? dset : '0);
        m_queued <= m_queued + 2'(uq_push && v_mem) - 2'(issue && h_mem);
        if (issue && h.unit == U_LD) begin
            ld_x <= h_x; ld_lo <= h_lo; ld_n <= h_n;
        end
        if (issue && h.unit == U_ST) begin
            st_x <= h_x; st_lo <= h_lo; st_n <= h_n;
        end
        if (rst) begin
            pending <= '0; m_queued <= '0;
            st_x <= 1'b1;                                                // wait for a busy store until the first vector store defines its range
        end
    end

    // -------------------------------------------------------------------------------------------- register file and its ports
    for (genvar i = 0; i < NR; i++) begin : g_r
        rvv_opq #(DLEN) u_o (.clk, .rst, .start(issue && rsel[i]), .src(rsrc[i]), .own0(h.d0), .own_n(h.dn), .pending, .busy(rbusy[i]),
                             .cur(rcur[i]), .left(rleft[i]), .req(rreq[i]), .grant(rgnt[i]), .rdata(bank_q), .take(rtake[i]), .pop(rpop[i]),
                             .valid(rvalid[i]), .avail(ravail[i]), .dout(rq[i]));
    end

    localparam int NW = 4;                                               // ALU, MUL, PERM, LD
    localparam int WW = 8 + DB + DLEN;
    logic [NW-1:0]           wpush, wlast_i, wv, wpop, wlast;
    logic [NW-1:0][6:0]      wword_i, wword;
    logic [NW-1:0][DB-1:0]   wbe_i, wbe;
    logic [NW-1:0][DLEN-1:0] wdata_i, wdata;
    for (genvar i = 0; i < NW; i++) begin : g_w
        logic unused;
        rvv_fifo #(.W(WW), .LD(4)) u_wq (.clk, .rst, .push(wpush[i]), .din({wlast_i[i], wword_i[i], wbe_i[i], wdata_i[i]}), .take(wpop[i]),
                                         .pop(wpop[i]), .valid(wv[i]), .avail(unused), .dout({wlast[i], wword[i], wbe[i], wdata[i]}));
    end
    logic [NR-1:0][4:0] rrow;                                            // word = {row, bank}
    logic [NR-1:0][1:0] rbk;
    logic [NW-1:0][4:0] wrow;
    logic [NW-1:0][1:0] wbk;
    for (genvar i = 0; i < NR; i++) begin : g_ra
        assign {rrow[i], rbk[i]} = rcur[i];
    end
    for (genvar i = 0; i < NW; i++) begin : g_wa
        assign {wrow[i], wbk[i]} = wword[i];
    end
    logic [3:0][NR-1:0] bgnt;
    logic [3:0][NW-1:0] bwgnt;
    for (genvar k = 0; k < 4; k++) begin : g_bank
        // rotating priority: the requesters after the last winner come first
        logic [NR-1:0] rr, hi, pick, mask;
        logic [NW-1:0] wr, whi, wpick, wmask;
        logic [4:0]    ra, wa;
        logic [DB-1:0]   be;
        logic [DLEN-1:0] wd;
        always_comb begin
            for (int i = 0; i < NR; i++) rr[i] = rreq[i] && rbk[i] == 2'(k);
            hi   = rr & mask;
            pick = hi != 0 ? hi & (~hi + 1'b1) : rr & (~rr + 1'b1);
            ra   = '0;
            for (int i = 0; i < NR; i++) if (pick[i]) ra = ra | rrow[i];
            for (int i = 0; i < NW; i++) wr[i] = wv[i] && wbk[i] == 2'(k);
            whi   = wr & wmask;
            wpick = whi != 0 ? whi & (~whi + 1'b1) : wr & (~wr + 1'b1);
            wa    = '0;
            be    = '0;
            wd    = '0;
            for (int i = 0; i < NW; i++) if (wpick[i]) begin
                wa = wa | wrow[i];
                be = be | wbe[i];
                wd = wd | wdata[i];
            end
        end
        assign bgnt[k]  = pick;
        assign bwgnt[k] = wpick;
        always_ff @(posedge clk) begin
            if (pick != 0)  mask  <= ~(pick | (pick - 1'b1));
            if (wpick != 0) wmask <= ~(wpick | (wpick - 1'b1));
            if (rst) begin
                mask <= '0; wmask <= '0;
            end
        end
        rvv_bank #(DB) u_b (.clk, .re(pick != 0), .ra, .rd(bank_q[k]), .we(wpick != 0), .wa, .be, .wd);
    end
    assign rgnt = bgnt[0] | bgnt[1] | bgnt[2] | bgnt[3];
    assign wpop = bwgnt[0] | bwgnt[1] | bwgnt[2] | bwgnt[3];
    always_comb begin
        dclr = '0;
        for (int i = 0; i < NW; i++)
            if (wpop[i] && wlast[i]) dclr[wword[i]] = 1'b1;
    end

    // ------------------------------------------------------------------------------------------------------------- units
    wire to_alu  = issue && h.unit == U_ALU;
    wire to_mul  = issue && h.unit == U_MUL;
    wire to_perm = issue && h.unit == U_PERM;
    wire to_ld   = issue && h.unit == U_LD;
    wire to_st   = issue && h.unit == U_ST;
    logic ax_valid, px_valid, mo_take;
    logic [31:0] ax_data, px_data;
    assign vx_valid = ax_valid || px_valid;
    assign vx_data  = px_valid ? px_data : ax_data;

    rvv_alu #(LANES) u_alu (.clk, .rst, .push(to_alu), .u_in(h), .full(a_full), .idle(a_idle),
        .v2(rvalid[R_A2]), .v1(rvalid[R_A1]), .vo(rvalid[R_AO]), .vm(rvalid[R_AM]),
        .p2(rpop[R_A2]), .p1(rpop[R_A1]), .po(rpop[R_AO]), .pm(rpop[R_AM]),
        .d2(rq[R_A2]), .d1(rq[R_A1]), .dold(rq[R_AO]), .dm(rq[R_AM]),
        .w_push(wpush[0]), .w_word(wword_i[0]), .w_last(wlast_i[0]), .w_be(wbe_i[0]), .w_data(wdata_i[0]), .w_pop(wpop[0]),
        .sat(alu_sat), .x_valid(ax_valid), .x_data(ax_data));

    rvv_mul #(LANES) u_mul (.clk, .rst, .push(to_mul), .u_in(h), .full(m_full), .idle(m_idle),
        .v2(rvalid[R_M2]), .v1(rvalid[R_M1]), .ao(ravail[R_MO]), .vm(rvalid[R_MM]),
        .p2(rpop[R_M2]), .p1(rpop[R_M1]), .to(mo_take), .po(rpop[R_MO]), .pm(rpop[R_MM]),
        .d2(rq[R_M2]), .d1(rq[R_M1]), .dold(rq[R_MO]), .dm(rq[R_MM]),
        .w_push(wpush[1]), .w_word(wword_i[1]), .w_be(wbe_i[1]), .w_data(wdata_i[1]), .w_pop(wpop[1]));
    assign wlast_i[1] = 1'b1;

    rvv_perm #(LANES) u_perm (.clk, .rst, .push(to_perm), .u_in(h), .full(p_full), .idle(p_idle),
        .v2(rvalid[R_P2]), .vm(rvalid[R_PM]), .p2(rpop[R_P2]), .pm(rpop[R_PM]), .d2(rq[R_P2]), .dm(rq[R_PM]),
        .w_push(wpush[2]), .w_word(wword_i[2]), .w_be(wbe_i[2]), .w_data(wdata_i[2]), .w_pop(wpop[2]),
        .x_valid(px_valid), .x_data(px_data));
    assign wlast_i[2] = 1'b1;

    logic            re, we, l_pi, s_pi, sd_take;
    logic [AW-1:0]   ra, wa;
    logic [DLEN-1:0] rdat, wdat;
    logic [DB-1:0]   wben;
    rvv_ld #(.LANES(LANES), .AW(AW)) u_ld (.clk, .rst, .push(to_ld), .u_in(h), .act(ld_act),
        .vm(rvalid[R_LM]), .vi(rvalid[R_IX]), .pm(rpop[R_LM]), .pi(l_pi), .dm(rq[R_LM]), .di(rq[R_IX]),
        .sreq(s_ld || host_ld), .stag(halted), .saddr(halted ? {h_addr[AW-1:2], 2'b0} : ea[AW-1:0]), .sready(ld_ready), .svalid(ld_valid),
        .svtag(ld_tag), .sdata(ld_data), .re, .ra, .rd(rdat),
        .w_push(wpush[3]), .w_word(wword_i[3]), .w_last(wlast_i[3]), .w_be(wbe_i[3]), .w_data(wdata_i[3]), .w_pop(wpop[3]), .idle(ld_idle));

    logic st_act;
    rvv_st #(.LANES(LANES), .AW(AW)) u_st (.clk, .rst, .push(to_st), .u_in(h), .act(st_act), .busy(st_busy),
        .vm(rvalid[R_SM]), .vi(rvalid[R_IX]), .ad(ravail[R_SD]), .pm(rpop[R_SM]), .pi(s_pi), .td(sd_take), .pd(rpop[R_SD]),
        .dm(rq[R_SM]), .di(rq[R_IX]), .dd(rq[R_SD]),
        .sreq(s_st || host_st), .saddr(halted ? {h_addr[AW-1:2], 2'b0} : ea[AW-1:0]),
        .sbe(halted ? 4'hf : f3[1:0] == 0 ? 4'h1 : f3[1:0] == 1 ? 4'h3 : 4'hf), .sdata(halted ? h_wdata : b), .sready(st_ready),
        .we, .wa, .wbe(wben), .wd(wdat));
    rvv_dmem #(.DB(DB), .AW(AW)) u_dmem (.clk, .re, .ra, .rd(rdat), .we, .wa, .be(wben), .wd(wdat));

    assign rpop[R_IX] = l_pi || s_pi;
    always_comb begin
        rtake       = rpop;
        rtake[R_MO] = mo_take;
        rtake[R_SD] = sd_take;
    end
    assign v_idle = !hv && pending == 0 && !(|rbusy) && a_idle && m_idle && p_idle && ld_idle && !st_busy;
endmodule
