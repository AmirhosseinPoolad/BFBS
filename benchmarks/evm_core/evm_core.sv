// Ethereum Virtual Machine core: a 256-bit stack machine executing EVM bytecode from on-chip code
// memory with stack, byte-addressed memory and key/value storage in block RAM. Implements stop and
// arithmetic (incl. SDIV/SMOD/ADDMOD/MULMOD/EXP/SIGNEXTEND), comparison, bitwise and shift, POP,
// MLOAD/MSTORE/MSTORE8, SLOAD/SSTORE, JUMP/JUMPI with JUMPDEST validation (push data excluded), PC,
// MSIZE, GAS, CALLER, CALLVALUE, PUSH0-32, DUP, SWAP, RETURN, REVERT; anything else halts as
// invalid. Gas follows the Yellow Paper schedule, except that SLOAD / SSTORE cost a flat 2100 /
// 5000. Memory is limited to 8 KB and code to 8 KB.
module evm_core (
    input  logic         clk,
    input  logic         rst,          // also clears storage (1024 clocks, busy high)
    input  logic         code_we,
    input  logic [12:0]  code_addr,
    input  logic [7:0]   code_data,
    input  logic [13:0]  code_size,
    input  logic         env_we,       // shift a word into {callvalue, caller}
    input  logic [31:0]  env_data,
    input  logic         start,
    input  logic [31:0]  gas_in,
    output logic         busy,
    output logic         done,
    output logic [3:0]   status,       // 0 stop 1 return 2 revert 3 invalid 4 underflow 5 overflow
                                       // 6 bad jump 7 out of gas 8 memory limit
    output logic [31:0]  gas_left,
    output logic [10:0]  sp_out,
    output logic [8:0]   mem_words,
    output logic [12:0]  ret_off,
    output logic [13:0]  ret_len,
    input  logic         dbg_mem,      // host read while idle: 0 stack entry, 1 memory word
    input  logic [9:0]   dbg_addr,
    input  logic [2:0]   dbg_word,     // 32-bit slice, 0 = least significant
    output logic [31:0]  dbg_data      // two clocks later
);
    typedef enum logic [4:0] {CLR, IDLE, SCAN0, SCAN, FETCH, DEC, RD, EXEC, PUSHB, WB, SWP2, MEXP, MCLR, MACC,
                              MACC2, MRET, MULS, DIVS, DIVE, EXPS, STO0, STO1, STO2, HALT, MULE, JCHK, JCHK2} state_t;
    state_t st;

    logic [255:0] a, b, c, res;
    logic [31:0]  gas;
    logic [13:0]  pc;
    logic [10:0]  sp;
    logic [7:0]   ir;
    logic [1:0]   cnt;
    logic [5:0]   pcnt;
    logic [511:0] env;

    // ---- memories
    logic [7:0] code [0:8191];
    logic [7:0] cq;
    logic       jd [0:8191];                 // valid jump destination
    logic       jq, jd_we, jd_d;
    logic [12:0] ca, ja;
    logic [255:0] stk [0:1023];
    logic [255:0] sq, swd;
    logic         swe;
    logic [9:0]   sra, swa;
    always_ff @(posedge clk) begin
        if (code_we) code[code_addr] <= code_data;
        cq <= code[ca];
        if (jd_we) jd[ja] <= jd_d;
        jq <= jd[ja];
        if (swe) stk[swa] <= swd;
        sq <= stk[sra];
    end

    // ---- byte memory: 32 banks, rotated for unaligned 256-bit access; byte 0 is the MSB
    logic [12:0]  mo;                        // byte offset
    logic [31:0]  mbe;                       // write enables by value byte
    logic [255:0] mwd, mrd, mrot;
    logic         mclr;
    logic [8:0]   mw;                        // active words
    logic [7:0]   mclr_a;
    logic [12:0]  mo_q;
    wire  [12:0]  moa = (st == IDLE) ? {dbg_addr[7:0], 5'd0} : mo;
    logic [255:0] wrot;                      // write data / enables rotated to banks
    logic [31:0]  berot;
    // value byte k goes to bank (off + k) mod 32: rotate right by off bytes (MSB = byte 0)
    assign wrot  = 256'({mwd, mwd} >> {moa[4:0], 3'b000});
    assign berot = 32'({mbe, mbe} >> moa[4:0]);
    assign mrot  = 256'(({mrd, mrd} << {mo_q[4:0], 3'b000}) >> 256);
    for (genvar i = 0; i < 32; i++) begin : bk
        logic [7:0] m [0:255];
        logic [7:0] q;
        wire [7:0] row = moa[12:5] + {7'd0, (moa[4:0] > i)};
        always_ff @(posedge clk) begin
            if (mclr) m[mclr_a] <= 8'd0;
            else if (berot[31-i]) m[row] <= wrot[255-8*i -: 8];
            q <= m[row];
        end
        assign mrd[255-8*i -: 8] = q;
    end
    always_ff @(posedge clk) mo_q <= moa;

    // ---- storage: open addressing with linear probing on a 10-bit hash of the key
    logic [256:0] skey [0:1023];             // {valid, key}
    logic [255:0] sval [0:1023];
    logic [256:0] skq;
    logic [255:0] svq;
    logic [9:0]   sidx, clr_i;
    logic         swr;
    always_ff @(posedge clk) begin
        if (st == CLR) skey[clr_i] <= '0; else if (swr) skey[sidx] <= {1'b1, a};
        if (swr) sval[sidx] <= b;
        skq <= skey[sidx]; svq <= sval[sidx];
    end
    logic [9:0] khash;
    always_comb begin khash = '0; for (int i = 0; i < 25; i++) khash = khash ^ a[10*i +: 10]; end

    // ---- multiplier: 256 x 32 bits per clock
    logic [511:0] macc;
    logic [255:0] mx, my;
    logic [3:0]   mcnt;
    logic [255:0] pe, po;
    for (genvar i = 0; i < 4; i++) begin : mu
        always_ff @(posedge clk) begin
            pe[64*i +: 64] <= mx[64*i +: 32]    * my[255:224];
            po[64*i +: 64] <= mx[64*i+32 +: 32] * my[255:224];
        end
    end
    wire [288:0] prow = {33'd0, pe} + {1'b0, po, 32'd0};

    // ---- divider: 512 / 256 restoring, one bit per clock
    logic [511:0] dn;
    logic [255:0] dv, dr, dq;
    logic [9:0]   dcnt;
    wire [256:0]  dsh = {dr, dn[511]};
    wire [256:0]  dsub = dsh - {1'b0, dv};
    wire          dge = dsh >= {1'b0, dv};
    logic         neg_q, neg_r;

    // ---- ALU
    wire signed [255:0] as = a, bs = b;
    wire [255:0] abs_a = a[255] ? -a : a;
    wire [255:0] abs_b = b[255] ? -b : b;
    logic [255:0] alu;
    wire big = |a[255:8];
    logic [255:0] sext;
    always_comb begin
        sext = b;
        if (a < 256'd31)
            for (int i = 0; i < 256; i++) if (i > {a[4:0], 3'b111}) sext[i] = b[{a[4:0], 3'b111}];
        case (ir)
            8'h01: alu = a + b;
            8'h03: alu = a - b;
            8'h0b: alu = sext;
            8'h10: alu = {255'd0, a < b};
            8'h11: alu = {255'd0, a > b};
            8'h12: alu = {255'd0, as < bs};
            8'h13: alu = {255'd0, as > bs};
            8'h14: alu = {255'd0, a == b};
            8'h15: alu = {255'd0, a == 256'd0};
            8'h16: alu = a & b;
            8'h17: alu = a | b;
            8'h18: alu = a ^ b;
            8'h19: alu = ~a;
            8'h1a: alu = (a < 256'd32) ? {248'd0, 8'(b >> {~a[4:0], 3'b000})} : 256'd0;
            8'h1b: alu = big ? 256'd0 : b << a[7:0];
            8'h1c: alu = big ? 256'd0 : b >> a[7:0];
            8'h1d: alu = big ? {256{b[255]}} : 256'(bs >>> a[7:0]);
            8'h33: alu = env[255:0];
            8'h34: alu = env[511:256];
            8'h58: alu = {242'd0, pc};
            8'h59: alu = {242'd0, mw, 5'd0};
            8'h5a: alu = {224'd0, gas};
            default: alu = 256'd0;           // PUSH0
        endcase
    end

    // ---- decode: operands popped, results pushed, static gas
    logic [1:0] npop; logic npush, bad; logic [12:0] cost; logic [4:0] need;
    wire is_push = (ir[7:5] == 3'b011), is_dup = (ir[7:4] == 4'h8), is_swap = (ir[7:4] == 4'h9);
    always_comb begin
        npop = 0; npush = 0; bad = 0; cost = 0;
        casez (cq)
            8'h00: ;
            8'h01, 8'h03: begin npop = 2; npush = 1; cost = 3; end
            8'h02, 8'h04, 8'h05, 8'h06, 8'h07, 8'h0b: begin npop = 2; npush = 1; cost = 5; end
            8'h08, 8'h09: begin npop = 3; npush = 1; cost = 8; end
            8'h0a: begin npop = 2; npush = 1; cost = 10; end
            8'h10, 8'h11, 8'h12, 8'h13, 8'h14, 8'h16, 8'h17, 8'h18, 8'h1a, 8'h1b, 8'h1c, 8'h1d: begin npop = 2; npush = 1; cost = 3; end
            8'h15, 8'h19: begin npop = 1; npush = 1; cost = 3; end
            8'h33, 8'h34, 8'h58, 8'h59, 8'h5a, 8'h5f: begin npush = 1; cost = 2; end
            8'h50: begin npop = 1; cost = 2; end
            8'h51: begin npop = 1; npush = 1; cost = 3; end
            8'h52, 8'h53: begin npop = 2; cost = 3; end
            8'h54: begin npop = 1; npush = 1; cost = 2100; end
            8'h55: begin npop = 2; cost = 5000; end
            8'h56: begin npop = 1; cost = 8; end
            8'h57: begin npop = 2; cost = 10; end
            8'h5b: cost = 1;
            8'hf3, 8'hfd: npop = 2;
            8'b011?_????: begin npush = 1; cost = 3; end
            8'h8?: begin npush = 1; cost = 3; end
            8'h9?: cost = 3;
            default: bad = 1;
        endcase
        need = (cq[7:4] == 4'h8) ? {1'b0, cq[3:0]} + 5'd1 : (cq[7:4] == 4'h9) ? {1'b0, cq[3:0]} + 5'd2 : {3'd0, npop};
    end
    logic [1:0] pop_q; logic push_q;

    // ---- memory expansion
    wire is_m8 = (ir == 8'h53), is_ret = (ir == 8'hf3 || ir == 8'hfd);
    wire [13:0] msz = is_ret ? b[13:0] : is_m8 ? 14'd1 : 14'd32;
    wire        mzero = is_ret && b == 256'd0;
    wire [14:0] mend = {1'b0, a[13:0]} + {1'b0, msz};
    wire        mbad = !mzero && ((|a[255:14]) || (is_ret && |b[255:14]) || mend > 15'd8192);
    wire [14:0] mendr = mend + 15'd31;
    wire [8:0]  mneed = mendr[13:5];
    logic [17:0] sq_new, sq_old;
    logic [8:0]  mn;
    wire [31:0]  mcost = {21'd0, {2'd0, mn - mw} + {1'b0, mn - mw, 1'b0}} + {23'd0, sq_new[17:9]} - {23'd0, sq_old[17:9]};

    // EXP: byte length of the exponent and running square
    logic [5:0] eb;
    always_comb begin eb = '0; for (int i = 0; i < 32; i++) if (|b[8*i +: 8]) eb = 6'(i + 1); end
    wire [31:0] ecost = {21'd0, {eb, 5'd0} + {1'b0, eb, 4'd0} + {4'd0, eb, 1'b0}};
    logic [8:0] ecnt; logic ephase;

    always_comb begin
        ca = (st == FETCH || st == DEC || st == PUSHB) ? pc[12:0] : (st == SCAN0) ? 13'd0 : pc[12:0];
        ja = (st == SCAN) ? pc[12:0] - 13'd1 : a[12:0];
        sra = (st == IDLE) ? dbg_addr
            : (cnt == 0) ? (is_dup ? sp[9:0] - {6'd0, ir[3:0]} - 10'd1 : sp[9:0] - 10'd1)
            : (cnt == 1) ? (is_swap ? sp[9:0] - {6'd0, ir[3:0]} - 10'd2 : sp[9:0] - 10'd2)
            : sp[9:0] - 10'd3;
        swe = 1'b0; swa = sp[9:0]; swd = res;
        if (st == WB) begin
            swe = push_q | is_swap;
            swa = is_swap ? sp[9:0] - 10'd1 : sp[9:0] - {8'd0, pop_q};
            swd = is_swap ? b : res;
        end else if (st == SWP2) begin
            swe = 1'b1; swa = sp[9:0] - {6'd0, ir[3:0]} - 10'd2; swd = a;
        end
        mbe = '0; mwd = b;
        if (st == MACC) begin
            if (ir == 8'h52) mbe = '1;
            if (is_m8) begin mbe = 32'h80000000; mwd = {b[7:0], 248'd0}; end
        end
        mclr = (st == MCLR); mclr_a = mw[7:0];
    end
    // jump destination scan: skip = remaining push-data bytes
    logic [5:0] skip; logic sv;
    assign jd_we = (st == SCAN) && sv;
    assign jd_d  = (cq == 8'h5b) && (skip == 0);

    logic [2:0] dw_q; logic dm_q; logic [255:0] dsel;
    assign dsel = dm_q ? mrot : sq;
    always_ff @(posedge clk) begin dw_q <= dbg_word; dm_q <= dbg_mem; dbg_data <= dsel[32*dw_q +: 32]; end

    assign busy = (st != IDLE);
    assign sp_out = sp; assign mem_words = mw; assign gas_left = gas;

    always_ff @(posedge clk) begin
        done <= 1'b0; swr <= 1'b0;
        if (env_we) env <= {env_data, env[511:32]};
        case (st)
            CLR: begin clr_i <= clr_i + 1'b1; if (&clr_i) st <= IDLE; end
            IDLE: if (start) begin
                st <= SCAN0; pc <= '0; sp <= '0; gas <= gas_in; mw <= '0; skip <= '0; sv <= 1'b0; ret_off <= '0; ret_len <= '0;
            end
            SCAN0: begin pc <= 14'd1; st <= SCAN; sv <= 1'b1; end        // cq = code[0] next
            SCAN: begin
                if (sv) skip <= (skip != 0) ? skip - 1'b1 : (cq[7:5] == 3'b011) ? {1'b0, cq[4:0]} + 6'd1 : 6'd0;
                pc <= pc + 1'b1;
                if (pc >= code_size) begin pc <= '0; st <= FETCH; end
            end
            FETCH: st <= DEC;
            DEC: begin
                ir <= (pc >= code_size) ? 8'h00 : cq;
                pop_q <= npop; push_q <= npush; cnt <= '0;
                if (pc >= code_size) begin status <= 4'd0; st <= HALT; end
                else if (bad) begin status <= 4'd3; st <= HALT; end
                else if (sp < {6'd0, need}) begin status <= 4'd4; st <= HALT; end
                else if (npush && npop == 0 && sp == 11'd1024) begin status <= 4'd5; st <= HALT; end
                else if (gas < {19'd0, cost}) begin status <= 4'd7; st <= HALT; end
                else begin
                    gas <= gas - {19'd0, cost};
                    if (cq == 8'h00) begin status <= 4'd0; st <= HALT; end
                    else if (cq[7:5] == 3'b011) begin st <= PUSHB; pcnt <= '0; res <= '0; pc <= pc + 1'b1; end
                    else if (npop == 0 && cq[7:4] < 4'h8) st <= EXEC;
                    else st <= RD;
                end
            end
            PUSHB: begin                                                // one byte per clock
                pcnt <= pcnt + 1'b1;
                if (pcnt != 0) res <= {res[247:0], (pc - 14'd1 >= code_size) ? 8'd0 : cq};
                if (pcnt == {1'b0, ir[4:0]} + 6'd1) st <= WB;
                else pc <= pc + 1'b1;
            end
            RD: begin                                                   // operands arrive one clock later
                cnt <= cnt + 1'b1;
                if (cnt == 1) a <= sq;
                if (cnt == 2) b <= sq;
                if (cnt == 3) c <= sq;
                if (cnt == ((is_swap) ? 2'd2 : is_dup ? 2'd1 : pop_q)) begin cnt <= '0; st <= EXEC; end
            end
            EXEC: begin
                pc <= pc + 1'b1; st <= WB; res <= is_dup ? a : alu;
                case (ir)
                    8'h02, 8'h09: begin mx <= a; my <= b; mcnt <= '0; macc <= '0; st <= MULS; end
                    8'h04, 8'h06: begin dn <= {a, 256'd0}; dv <= b; dcnt <= 10'd256; neg_q <= 0; neg_r <= 0; dr <= '0; dq <= '0; st <= DIVS; end
                    8'h05, 8'h07: begin dn <= {abs_a, 256'd0}; dv <= abs_b; dcnt <= 10'd256; neg_q <= a[255] ^ b[255]; neg_r <= a[255]; dr <= '0; dq <= '0; st <= DIVS; end
                    8'h08: begin dn <= {{1'b0, a} + {1'b0, b}, 255'd0}; dv <= c; dcnt <= 10'd257; neg_q <= 0; neg_r <= 0; dr <= '0; dq <= '0; st <= DIVS; end
                    8'h0a: begin
                        if (gas < ecost) begin status <= 4'd7; st <= HALT; end
                        else begin gas <= gas - ecost; res <= 256'd1; ecnt <= 9'd256; ephase <= 1'b0; st <= EXPS; end
                    end
                    8'h51, 8'h52, 8'h53, 8'hf3, 8'hfd: begin
                        mo <= a[12:0]; mn <= mneed; sq_new <= mneed * mneed; sq_old <= mw * mw;
                        if (mbad) begin status <= 4'd8; st <= HALT; end
                        else if (mzero || mneed <= mw) st <= MACC;
                        else st <= MEXP;
                    end
                    8'h54, 8'h55: begin sidx <= khash; st <= STO0; end
                    8'h56: st <= JCHK;
                    8'h57: if (b != 0) st <= JCHK;
                    default: ;
                endcase
            end
            JCHK: st <= JCHK2;
            JCHK2:
                if ((|a[255:13]) || a[13:0] >= code_size || !jq) begin status <= 4'd6; st <= HALT; end
                else begin pc <= a[13:0]; st <= WB; end
            MEXP:
                if (gas < mcost) begin status <= 4'd7; st <= HALT; end
                else begin gas <= gas - mcost; st <= MCLR; end
            MCLR: begin mw <= mw + 1'b1; if (mw + 1'b1 == mn) st <= MACC; end
            MACC: begin
                if (is_ret) begin
                    status <= (ir == 8'hf3) ? 4'd1 : 4'd2; ret_off <= mzero ? 13'd0 : a[12:0]; ret_len <= b[13:0]; st <= HALT;
                end else if (ir == 8'h51) st <= MACC2;
                else st <= WB;
            end
            MACC2: begin res <= mrot; st <= WB; end
            MULS: begin
                mcnt <= mcnt + 1'b1; my <= {my[223:0], 32'd0};
                if (mcnt >= 1) macc <= {macc[479:0], 32'd0} + {223'd0, prow};
                if (mcnt == 4'd8) st <= MULE;
            end
            MULE:
                if (ir == 8'h09) begin dn <= macc; dv <= c; dcnt <= 10'd512; neg_q <= 0; neg_r <= 0; dr <= '0; dq <= '0; st <= DIVS; end
                else if (ir == 8'h0a) begin if (!ephase || b[255]) res <= macc[255:0]; ephase <= ~ephase; st <= EXPS;
                    if (ephase) begin b <= {b[254:0], 1'b0}; ecnt <= ecnt - 1'b1; end end
                else begin res <= macc[255:0]; st <= WB; end
            EXPS:                                                       // left-to-right square and multiply
                if (ecnt == 0) st <= WB;
                else if (!ephase && res == 256'd1 && !b[255]) begin b <= {b[254:0], 1'b0}; ecnt <= ecnt - 1'b1; end
                else begin mx <= res; my <= ephase ? a : res; mcnt <= '0; macc <= '0; st <= MULS; end
            DIVS: begin
                if (dcnt == 0) st <= DIVE;
                else begin
                    dcnt <= dcnt - 1'b1; dn <= {dn[510:0], 1'b0}; dr <= dge ? dsub[255:0] : dsh[255:0]; dq <= {dq[254:0], dge};
                end
            end
            DIVE: begin
                if (dv == 0) res <= '0;
                else if (ir == 8'h04 || ir == 8'h05) res <= neg_q ? -dq : dq;
                else res <= neg_r ? -dr : dr;
                st <= WB;
            end
            STO0: st <= STO1;
            STO1: begin
                if (!skq[256]) begin                                    // key absent
                    if (ir == 8'h55) begin swr <= 1'b1; st <= STO2; end else begin res <= '0; st <= WB; end
                end else if (skq[255:0] == a) begin
                    if (ir == 8'h55) begin swr <= 1'b1; st <= STO2; end else begin res <= svq; st <= WB; end
                end else begin sidx <= sidx + 1'b1; st <= STO0; end
            end
            STO2: st <= WB;
            WB: begin
                sp <= sp - {9'd0, pop_q} + {10'd0, push_q};
                if (is_swap) st <= SWP2; else st <= FETCH;
            end
            SWP2: st <= FETCH;
            HALT: begin done <= 1'b1; st <= IDLE; cnt <= '0; end
            default: st <= IDLE;
        endcase
        if (rst) begin st <= CLR; clr_i <= '0; done <= 1'b0; swr <= 1'b0; end
    end
endmodule
