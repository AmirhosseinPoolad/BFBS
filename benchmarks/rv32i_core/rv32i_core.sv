// RV32I microcontroller: multi-cycle RV32I core (unprivileged base ISA; FENCE = nop,
// ECALL/EBREAK halt) with 64 KB unified dual-port memory and a BRAM register file.
//   Memory: 4 byte lanes x 16K, port A = instruction fetch, port B = data / host loader.
//   Register file: two BRAM copies (one per read port), written in parallel.
//   Cycles: fetch, decode/regread, execute (+ mem-wait for loads) = 3 CPI, 4 for loads.
//   MMIO (addr[31]=1): store to 0x8000_0000 -> io_out/io_valid; store to 0x8000_0004 ->
//   halt with exit code; load from 0x8000_0000 -> cycle counter.
//   Host loader: while rst=1, host_we writes word host_addr of memory.
module rv32i_core #(
    parameter int MEM_WORDS = 16384           // 64 KB
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        host_we,
    input  logic [13:0] host_addr,
    input  logic [31:0] host_data,
    output logic [31:0] io_out,
    output logic        io_valid,
    output logic        halted,
    output logic [31:0] exit_code
);
    localparam int AB = $clog2(MEM_WORDS);

    typedef enum logic [1:0] {S_FETCH, S_DECODE, S_EXEC, S_MEM} state_t;
    typedef enum logic [6:0] {
        OP_LUI = 7'b0110111, OP_AUIPC = 7'b0010111, OP_JAL = 7'b1101111, OP_JALR = 7'b1100111,
        OP_BRANCH = 7'b1100011, OP_LOAD = 7'b0000011, OP_STORE = 7'b0100011,
        OP_IMM = 7'b0010011, OP_OP = 7'b0110011, OP_FENCE = 7'b0001111, OP_SYSTEM = 7'b1110011
    } opcode_t;

    state_t      state;
    logic [31:0] pc, ir, cycles;

    // ---------------------------------------------------------------- memory
    logic [AB-1:0] a_addr, b_addr;
    logic [31:0]   a_q, b_q, b_wdata;
    logic [3:0]    b_we;
    for (genvar l = 0; l < 4; l++) begin : g_lane
        logic [7:0] mem [MEM_WORDS];
        always_ff @(posedge clk) begin
            a_q[8*l +: 8] <= mem[a_addr];
        end
        always_ff @(posedge clk) begin
            if (b_we[l]) mem[b_addr] <= b_wdata[8*l +: 8];
            b_q[8*l +: 8] <= mem[b_addr];
        end
    end

    // ---------------------------------------------------------------- register file
    logic [4:0]  rs1_a, rs2_a, rd_a;
    logic [31:0] rf1_q, rf2_q, rd_v;
    logic        rd_we;
    logic [31:0] rf1 [32];
    logic [31:0] rf2 [32];
    always_ff @(posedge clk) begin
        if (rd_we) begin rf1[rd_a] <= rd_v; rf2[rd_a] <= rd_v; end
        rf1_q <= rf1[rs1_a];
        rf2_q <= rf2[rs2_a];
    end
    logic [4:0] rs1_r, rs2_r;   // registered read addresses (for x0 masking)
    wire [31:0] rs1v = (rs1_r == 5'd0) ? 32'd0 : rf1_q;
    wire [31:0] rs2v = (rs2_r == 5'd0) ? 32'd0 : rf2_q;

    // ---------------------------------------------------------------- decode
    opcode_t opc;
    assign opc = opcode_t'(ir[6:0]);
    wire [2:0]  f3 = ir[14:12];
    wire        f7b5 = ir[30];
    wire [31:0] imm_i = {{20{ir[31]}}, ir[31:20]};
    wire [31:0] imm_s = {{20{ir[31]}}, ir[31:25], ir[11:7]};
    wire [31:0] imm_b = {{19{ir[31]}}, ir[31], ir[7], ir[30:25], ir[11:8], 1'b0};
    wire [31:0] imm_u = {ir[31:12], 12'd0};
    wire [31:0] imm_j = {{11{ir[31]}}, ir[31], ir[19:12], ir[20], ir[30:21], 1'b0};

    // ---------------------------------------------------------------- ALU
    logic [31:0] alu_b, alu_y;
    logic        is_sub;
    always_comb begin
        alu_b  = (opc == OP_OP) ? rs2v : imm_i;
        is_sub = (opc == OP_OP) && f7b5;
        unique case (f3)
            3'b000: alu_y = is_sub ? rs1v - alu_b : rs1v + alu_b;
            3'b001: alu_y = rs1v << alu_b[4:0];
            3'b010: alu_y = {31'd0, $signed(rs1v) < $signed(alu_b)};
            3'b011: alu_y = {31'd0, rs1v < alu_b};
            3'b100: alu_y = rs1v ^ alu_b;
            3'b101: alu_y = f7b5 ? 32'($signed(rs1v) >>> alu_b[4:0]) : rs1v >> alu_b[4:0];
            3'b110: alu_y = rs1v | alu_b;
            default: alu_y = rs1v & alu_b;
        endcase
    end
    logic take;
    always_comb begin
        unique case (f3)
            3'b000:  take = rs1v == rs2v;
            3'b001:  take = rs1v != rs2v;
            3'b100:  take = $signed(rs1v) <  $signed(rs2v);
            3'b101:  take = $signed(rs1v) >= $signed(rs2v);
            3'b110:  take = rs1v <  rs2v;
            3'b111:  take = rs1v >= rs2v;
            default: take = 1'b0;
        endcase
    end
    wire [31:0] ls_addr = rs1v + ((opc == OP_STORE) ? imm_s : imm_i);
    wire [31:0] pc4     = pc + 32'd4;

    // load data extraction (in S_MEM, using the latched address offset)
    logic [1:0]  ld_off;
    logic [2:0]  ld_f3;
    logic [4:0]  ld_rd;
    logic        ld_io;
    logic [31:0] ld_v;
    always_comb begin
        logic [31:0] w;
        w = ld_io ? cycles : (b_q >> (8 * ld_off));
        unique case (ld_f3)
            3'b000:  ld_v = {{24{w[7]}}, w[7:0]};
            3'b001:  ld_v = {{16{w[15]}}, w[15:0]};
            3'b100:  ld_v = {24'd0, w[7:0]};
            3'b101:  ld_v = {16'd0, w[15:0]};
            default: ld_v = w;
        endcase
    end

    // ---------------------------------------------------------------- control / datapath
    always_comb begin
        a_addr = pc[AB+1:2];
        rs1_a  = a_q[19:15];
        rs2_a  = a_q[24:20];
        // data port
        b_addr = ls_addr[AB+1:2]; b_we = 4'd0;
        b_wdata = rs2v << (8 * ls_addr[1:0]);
        if (rst) begin
            b_addr = host_addr[AB-1:0]; b_wdata = host_data; b_we = {4{host_we}};
        end else if (state == S_EXEC && opc == OP_STORE && !ls_addr[31]) begin
            unique case (f3)
                3'b000:  b_we = 4'b0001 << ls_addr[1:0];
                3'b001:  b_we = 4'b0011 << ls_addr[1:0];
                default: b_we = 4'b1111;
            endcase
        end
        // register write
        rd_a = ir[11:7]; rd_we = 1'b0; rd_v = alu_y;
        if (state == S_EXEC) begin
            unique case (opc)
                OP_LUI:         begin rd_we = 1'b1; rd_v = imm_u; end
                OP_AUIPC:       begin rd_we = 1'b1; rd_v = pc + imm_u; end
                OP_JAL, OP_JALR: begin rd_we = 1'b1; rd_v = pc4; end
                OP_IMM, OP_OP:  begin rd_we = 1'b1; rd_v = alu_y; end
                default: ;
            endcase
        end else if (state == S_MEM) begin
            rd_a = ld_rd; rd_we = 1'b1; rd_v = ld_v;
        end
        if (rd_a == 5'd0) rd_we = 1'b0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= S_FETCH; pc <= 32'd0; ir <= 32'd0; halted <= 1'b0; exit_code <= 32'd0;
            io_valid <= 1'b0; io_out <= 32'd0; cycles <= 32'd0; rs1_r <= 5'd0; rs2_r <= 5'd0;
        end else begin
            cycles   <= cycles + 1'b1;
            io_valid <= 1'b0;
            unique case (state)
                S_FETCH:  if (!halted) state <= S_DECODE;   // a_q valid next cycle
                S_DECODE: begin
                    ir <= a_q; rs1_r <= a_q[19:15]; rs2_r <= a_q[24:20];
                    state <= S_EXEC;                       // rf_q valid next cycle
                end
                S_EXEC: begin
                    pc    <= pc4;
                    state <= S_FETCH;
                    unique case (opc)
                        OP_JAL:    pc <= pc + imm_j;
                        OP_JALR:   pc <= (rs1v + imm_i) & ~32'd1;
                        OP_BRANCH: if (take) pc <= pc + imm_b;
                        OP_LOAD: begin
                            ld_off <= ls_addr[1:0]; ld_f3 <= f3; ld_rd <= ir[11:7];
                            ld_io <= ls_addr[31]; state <= S_MEM;
                        end
                        OP_STORE: if (ls_addr[31]) begin
                            if (ls_addr[2]) begin halted <= 1'b1; exit_code <= rs2v; end
                            else begin io_out <= rs2v; io_valid <= 1'b1; end
                        end
                        OP_SYSTEM: begin halted <= 1'b1; exit_code <= 32'hFFFF_FFFF; end
                        default: ;
                    endcase
                end
                S_MEM: state <= S_FETCH;
                default: state <= S_FETCH;
            endcase
        end
    end
endmodule
