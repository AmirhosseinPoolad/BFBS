// rv_manycore: 2D-torus manycore of RV32IM processors with nearest-neighbour message passing
// (Epiphany/RAW-style SPMD array).
//
// Each core: 2-stage RV32IM (instruction fetched from BRAM at the next PC, so taken branches
// cost nothing; single-cycle execute with a combinational 33x33 multiplier and a fully
// unrolled 32-step restoring divider; loads take one extra write-back cycle), 31 x 32-bit
// register file in flip-flops, 8 KB instruction BRAM and 8 KB data BRAM (4 byte lanes),
// and four 2-entry inbound mailbox FIFOs (from N, E, S, W).
// MMIO (address bit 31 set):
//   load  0x8000_0000: core id {row[7:0], col[7:0]}     load 0x8000_0008: {R, C}
//   store 0x8000_0004: halt, result <- data
//   store 0x8000_0010 + 4d: send word to neighbour d (0 N, 1 E, 2 S, 3 W); stalls while full
//   load  0x8000_0020 + 4d: receive word from neighbour d; stalls while empty
// Host: im_we/im_addr/im_data write the program image into every core's instruction and data
// memory; cores run while `run` is high (reset otherwise); rd_core selects a core whose
// {halted, result} appears on rd_data two clocks later; all_halted.

module rvm_core #(parameter MAW = 11) (    // memory word-address width (8 KB)
    input              clk,
    input              rst,
    input      [15:0]  id,
    input      [15:0]  dims,
    input              im_we,
    input      [MAW-1:0] im_addr,
    input      [31:0]  im_data,
    // mailboxes: inbound pushes from the neighbours, outbound pushes to them
    input      [3:0]   in_v,
    input      [127:0] in_d,
    output     [3:0]   in_full,
    output     [3:0]   out_v,
    output     [31:0]  out_d,
    input      [3:0]   out_full,
    output reg         halted,
    output reg [31:0]  result
);
    // ---------------- memories ----------------
    reg  [31:0] imem [0:(1<<MAW)-1];
    reg  [7:0]  dm0 [0:(1<<MAW)-1], dm1 [0:(1<<MAW)-1], dm2 [0:(1<<MAW)-1], dm3 [0:(1<<MAW)-1];
    reg  [31:0] instr;
    reg  [31:0] dq;
    reg  [31:0] pc;
    wire [31:0] pc_next;
    reg         wb;                         // load write-back cycle
    reg  [4:0]  wb_rd;
    reg  [2:0]  wb_f3;
    reg  [1:0]  wb_a;

    // ---------------- decode ----------------
    wire [6:0] op = instr[6:0];
    wire [4:0] rd = instr[11:7], rs1 = instr[19:15], rs2 = instr[24:20];
    wire [2:0] f3 = instr[14:12];
    wire [6:0] f7 = instr[31:25];
    wire [31:0] immI = {{20{instr[31]}}, instr[31:20]};
    wire [31:0] immS = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    wire [31:0] immB = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    wire [31:0] immU = {instr[31:12], 12'd0};
    wire [31:0] immJ = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};
    wire is_lui = op == 7'b0110111, is_auipc = op == 7'b0010111, is_jal = op == 7'b1101111;
    wire is_jalr = op == 7'b1100111, is_br = op == 7'b1100011, is_ld = op == 7'b0000011;
    wire is_st = op == 7'b0100011, is_opi = op == 7'b0010011, is_op = op == 7'b0110011;
    wire is_m = is_op && f7 == 7'b0000001;

    // ---------------- register file ----------------
    reg  [32*32-1:0] rf;
    reg  [31:0] a, b;
    integer k;
    always @* begin
        a = 32'd0; b = 32'd0;
        for (k = 1; k < 32; k = k + 1) begin
            if (rs1 == k) a = rf[32*k +: 32];
            if (rs2 == k) b = rf[32*k +: 32];
        end
    end

    // ---------------- ALU ----------------
    wire [31:0] y = is_opi ? immI : b;
    wire [4:0]  sh = y[4:0];
    wire        alt = is_op && f7[5];
    reg  [31:0] alu;
    always @* case (f3)
        3'd0: alu = alt ? a - y : a + y;
        3'd1: alu = a << sh;
        3'd2: alu = {31'd0, $signed(a) < $signed(y)};
        3'd3: alu = {31'd0, a < y};
        3'd4: alu = a ^ y;
        3'd5: alu = f7[5] ? $unsigned($signed(a) >>> sh) : a >> sh;
        3'd6: alu = a | y;
        default: alu = a & y;
    endcase

    // ---------------- M extension ----------------
    wire        sa = (f3 == 3'd1 || f3 == 3'd2) && a[31];       // mulh, mulhsu: rs1 signed
    wire        sb = (f3 == 3'd1) && b[31];                     // mulh: rs2 signed
    wire signed [65:0] prod = $signed({sa, a}) * $signed({sb, b});
    wire        dsg = !f3[0];                                   // div, rem signed
    wire        na = dsg && a[31], nb = dsg && b[31];
    wire [31:0] ua = na ? -a : a, ub = nb ? -b : b;
    reg  [31:0] q, r;
    reg  [32:0] t;
    integer i;
    always @* begin                         // restoring division, fully unrolled
        r = 32'd0; q = 32'd0;
        for (i = 31; i >= 0; i = i - 1) begin
            t = {r, ua[i]} - {1'b0, ub};
            if (!t[32]) begin r = t[31:0]; q[i] = 1'b1; end
            else r = {r[30:0], ua[i]};
        end
    end
    wire [31:0] quo = (b == 32'd0) ? 32'hffffffff : ((na ^ nb) ? -q : q);
    wire [31:0] rem = na ? -r : r;
    reg  [31:0] mres;
    always @* case (f3)
        3'd0: mres = prod[31:0];
        3'd1, 3'd2, 3'd3: mres = prod[63:32];
        3'd4, 3'd5: mres = quo;
        default: mres = (b == 32'd0) ? a : rem;
    endcase

    // ---------------- branches ----------------
    reg take;
    always @* case (f3)
        3'd0: take = a == b;
        3'd1: take = a != b;
        3'd4: take = $signed(a) < $signed(b);
        3'd5: take = $signed(a) >= $signed(b);
        3'd6: take = a < b;
        default: take = a >= b;
    endcase

    // ---------------- memory / MMIO ----------------
    wire [31:0] addr = a + (is_st ? immS : immI);
    wire        io = addr[31];
    wire [1:0]  dir = addr[3:2];
    wire        io_send = is_st && io && addr[5:4] == 2'd1;
    wire        io_recv = is_ld && io && addr[5:4] == 2'd2;
    wire        io_halt = is_st && io && addr[5:4] == 2'd0 && addr[2];
    // inbound FIFOs
    reg  [3:0]  fc0, fc1;                   // entry valid flags (2 entries per direction)
    reg  [127:0] fd0, fd1;
    wire [3:0]  fempty = ~fc0;
    assign in_full = fc0 & fc1;
    wire stall = !wb && ((io_send && out_full[dir]) || (io_recv && fempty[dir]));
    wire ex = !rst && !halted && !wb && !stall;
    wire pop = ex && io_recv;
    genvar g;
    generate for (g = 0; g < 4; g = g + 1) begin : g_fifo
        wire popg = pop && dir == g;
        always @(posedge clk) begin
            if (rst) begin fc0[g] <= 1'b0; fc1[g] <= 1'b0; end
            else begin
                // entry 0 is the head; entry 1 behind it
                case ({in_v[g], popg})
                    2'b10: if (!fc0[g]) begin fc0[g] <= 1'b1; fd0[32*g +: 32] <= in_d[32*g +: 32]; end
                           else begin fc1[g] <= 1'b1; fd1[32*g +: 32] <= in_d[32*g +: 32]; end
                    2'b01: begin fc0[g] <= fc1[g]; fd0[32*g +: 32] <= fd1[32*g +: 32]; fc1[g] <= 1'b0; end
                    2'b11: if (fc1[g]) begin fd0[32*g +: 32] <= fd1[32*g +: 32]; fd1[32*g +: 32] <= in_d[32*g +: 32]; end
                           else fd0[32*g +: 32] <= in_d[32*g +: 32];
                    default: ;
                endcase
            end
        end
    end endgenerate
    assign out_v = (ex && io_send) ? (4'b0001 << dir) : 4'b0000;
    assign out_d = b;
    wire [31:0] io_rd = addr[5:4] == 2'd2 ? fd0[32*dir +: 32] : (addr[3] ? {16'd0, dims} : {16'd0, id});

    // data memory: byte-lane writes, word read
    wire [MAW-1:0] dwa = addr[MAW+1:2];
    wire [31:0] sd = f3[1:0] == 2'd0 ? {4{b[7:0]}} : f3[1:0] == 2'd1 ? {2{b[15:0]}} : b;
    wire [3:0]  be = f3[1:0] == 2'd0 ? (4'b0001 << addr[1:0]) : f3[1:0] == 2'd1 ? (addr[1] ? 4'b1100 : 4'b0011) : 4'b1111;
    wire        dwe = ex && is_st && !io;
    wire [MAW-1:0] dma = im_we ? im_addr : dwa;
    wire [31:0]    dmd = im_we ? im_data : sd;
    wire [3:0]     dmw = im_we ? 4'b1111 : (dwe ? be : 4'b0000);
    always @(posedge clk) begin
        if (dmw[0]) dm0[dma] <= dmd[7:0];
        if (dmw[1]) dm1[dma] <= dmd[15:8];
        if (dmw[2]) dm2[dma] <= dmd[23:16];
        if (dmw[3]) dm3[dma] <= dmd[31:24];
        dq <= {dm3[dma], dm2[dma], dm1[dma], dm0[dma]};
    end
    // load formatting in the write-back cycle
    wire [31:0] dsh = dq >> {wb_a, 3'b000};
    wire [31:0] ldv = wb_f3 == 3'd0 ? {{24{dsh[7]}}, dsh[7:0]} : wb_f3 == 3'd1 ? {{16{dsh[15]}}, dsh[15:0]} :
                      wb_f3 == 3'd4 ? {24'd0, dsh[7:0]} : wb_f3 == 3'd5 ? {16'd0, dsh[15:0]} : dq;

    // ---------------- next PC, fetch ----------------
    wire [31:0] pc4 = pc + 32'd4;
    assign pc_next = rst ? 32'd0 :
                     (!ex || (is_ld && !io)) ? (ex ? pc4 : pc) :
                     is_jal ? pc + immJ :
                     is_jalr ? ((a + immI) & ~32'd1) :
                     (is_br && take) ? pc + immB : pc4;
    always @(posedge clk) begin
        if (im_we) imem[im_addr] <= im_data;
        instr <= imem[pc_next[MAW+1:2]];
    end

    // ---------------- write-back, state ----------------
    reg  [31:0] res;
    always @* begin
        if (is_lui) res = immU;
        else if (is_auipc) res = pc + immU;
        else if (is_jal || is_jalr) res = pc4;
        else if (is_ld) res = io_rd;
        else if (is_m) res = mres;
        else res = alu;
    end
    wire        ex_we = ex && (is_lui || is_auipc || is_jal || is_jalr || is_opi || is_op || (is_ld && io));
    wire        rwe = wb || ex_we;
    wire [4:0]  rwa = wb ? wb_rd : rd;
    wire [31:0] rwd = wb ? ldv : res;
    generate for (g = 1; g < 32; g = g + 1) begin : g_rf
        always @(posedge clk) if (rwe && rwa == g) rf[32*g +: 32] <= rwd;
    end endgenerate
    always @(posedge clk) rf[31:0] <= 32'd0;

    always @(posedge clk) begin
        if (rst) begin
            pc <= 32'd0; wb <= 1'b0; halted <= 1'b0; result <= 32'd0;
        end else begin
            pc <= pc_next;
            wb <= ex && is_ld && !io;
            wb_rd <= rd; wb_f3 <= f3; wb_a <= addr[1:0];
            if (ex && io_halt) begin halted <= 1'b1; result <= b; end
        end
    end
endmodule

module rv_manycore #(
    parameter R   = 32,               // torus rows
    parameter C   = 36,               // torus columns
    parameter MAW = 11,
    parameter IW  = 11                // core index width
) (
    input              clk,
    input              run,
    input              im_we,
    input      [MAW-1:0] im_addr,
    input      [31:0]  im_data,
    input      [IW-1:0] rd_core,
    output reg [32:0]  rd_data,       // {halted, result}
    output             all_halted
);
    localparam N = R * C;
    // registered host bus
    reg            rst_q, we_q;
    reg [MAW-1:0]  a_q;
    reg [31:0]     d_q;
    always @(posedge clk) begin
        rst_q <= !run; we_q <= im_we; a_q <= im_addr; d_q <= im_data;
    end

    wire [N-1:0]      halted;
    wire [32*N-1:0]   result;
    wire [4*N-1:0]    ov, ifull;
    wire [32*N-1:0]   od;
    genvar rr, cc;
    generate for (rr = 0; rr < R; rr = rr + 1) begin : g_r
        for (cc = 0; cc < C; cc = cc + 1) begin : g_c
            localparam integer ME = rr * C + cc;
            localparam [7:0] RID = rr, CID = cc, RN = R, CN = C;
            localparam integer NN = ((rr + R - 1) % R) * C + cc;   // north neighbour
            localparam integer EE = rr * C + (cc + 1) % C;
            localparam integer SS = ((rr + 1) % R) * C + cc;
            localparam integer WW = rr * C + (cc + C - 1) % C;
            // inbound d comes from neighbour d sending in the opposite direction
            wire [3:0]   in_v = {ov[4*WW + 1], ov[4*SS + 0], ov[4*EE + 3], ov[4*NN + 2]};
            wire [127:0] in_d = {od[32*WW +: 32], od[32*SS +: 32], od[32*EE +: 32], od[32*NN +: 32]};
            // outbound d is full when neighbour d's inbound FIFO from the opposite side is
            wire [3:0]   of = {ifull[4*WW + 1], ifull[4*SS + 0], ifull[4*EE + 3], ifull[4*NN + 2]};
            rvm_core #(.MAW(MAW)) u_core(.clk(clk), .rst(rst_q), .id({RID, CID}),
                .dims({RN, CN}), .im_we(we_q), .im_addr(a_q), .im_data(d_q),
                .in_v(in_v), .in_d(in_d), .in_full(ifull[4*ME +: 4]), .out_v(ov[4*ME +: 4]),
                .out_d(od[32*ME +: 32]), .out_full(of), .halted(halted[ME]), .result(result[32*ME +: 32]));
        end
    end endgenerate

    reg [IW-1:0] rc_q;
    reg [32:0]   sel;
    integer k;
    always @(posedge clk) begin
        rc_q <= rd_core;
        sel = 33'd0;
        for (k = 0; k < N; k = k + 1) if (rc_q == k) sel = {halted[k], result[32*k +: 32]};
        rd_data <= sel;
    end
    assign all_halted = &halted;
endmodule
