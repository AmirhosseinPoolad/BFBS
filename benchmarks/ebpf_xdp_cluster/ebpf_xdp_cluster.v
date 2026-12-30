// ============================================================================
// ebpf_xdp_cluster.v
// Multi-Core 64-bit eBPF / XDP Programmable Packet-Processing Cluster
//
// Architecture:
//   - N_CORES (16) pipelined 64-bit eBPF execution cores implementing a clean
//     little-endian Linux eBPF 64-bit ISA subset:
//       * ALU64 & ALU32: ADD, SUB, MUL, OR, AND, LSH, RSH, NEG, XOR, MOV, ARSH
//       * BPF_END (0xD4 TO_LE, 0xDC TO_BE) for 16/32/64-bit widths
//       * JMP64: JA, JEQ, JGT, JGE, JSET, JNE, JSGT, JSGE, JLT, JLE, JSLT, JSLE,
//                CALL (helpers 1=MAP_LOOKUP, 2=MAP_UPDATE, 3=MAP_ATOMIC_ADD,
//                4=CSUM_FOLD), EXIT
//       * LDX/ST/STX (BPF_MEM mode, B/H/W/DW with arbitrary unaligned byte offsets)
//     Unsupported opcodes (DIV, MOD, JMP32, BPF_LD/LD_IMM64, BPF_ATOMIC,
//     unknown helpers, invalid BPF_END widths, reserved encodings) fault
//     cleanly without side effects and return XDP_ABORTED (0).
//   - Shared 4-bank, 4-way set-associative hardware BPF Hash Map (256 sets/bank,
//     32-bit key, 64-bit value, 3-bit tree-pLRU) built from synchronous 1R1W
//     BRAMs with atomic read-modify-write and 16-to-4 round-robin arbitration.
//   - Round-robin 64-bit AXI-Stream packet ingress dispatcher, 64-bit egress
//     arbiter with XDP action/core tagging, per-action & map telemetry counters,
//     and narrow host control/map-inspection interface (< 180 pins).
//
// Pure Verilog-2005, portable behavioral RTL (no hard macros).
// ============================================================================

`timescale 1ns/1ps

// ----------------------------------------------------------------------------
// 16-way Round-Robin Arbiter (combinational grant from current pointer)
// ----------------------------------------------------------------------------
module ebpf_rr16 (
    input  wire [15:0] req,
    input  wire [3:0]  rr_ptr,
    output reg         grant_valid,
    output reg  [3:0]  grant_id
);
    reg [15:0] mask_hi;
    reg [15:0] req_hi;
    reg        hi_valid;
    reg [3:0]  hi_id;
    reg        lo_valid;
    reg [3:0]  lo_id;
    integer    i;

    always @* begin
        mask_hi = 16'hFFFF << rr_ptr;
        req_hi  = req & mask_hi;

        hi_valid = 1'b0;
        hi_id    = 4'd0;
        for (i = 15; i >= 0; i = i - 1) begin
            if (req_hi[i]) begin
                hi_valid = 1'b1;
                hi_id    = i[3:0];
            end
        end

        lo_valid = 1'b0;
        lo_id    = 4'd0;
        for (i = 15; i >= 0; i = i - 1) begin
            if (req[i]) begin
                lo_valid = 1'b1;
                lo_id    = i[3:0];
            end
        end

        grant_valid = hi_valid | lo_valid;
        grant_id    = hi_valid ? hi_id : lo_id;
    end
endmodule

// ----------------------------------------------------------------------------
// Shared BPF Hash Map Bank (4-way set-associative, MAP_SETS sets, 1R1W BRAMs)
// Supports atomic LOOKUP (1), UPDATE (2), ATOMIC_ADD (3), and Host Readout.
// ----------------------------------------------------------------------------
module ebpf_map_bank #(
    parameter N_CORES  = 16,
    parameter MAP_SETS = 256
) (
    input  wire                   clk,
    input  wire                   rst,

    // 16-core request interface (filtered to this bank)
    input  wire [N_CORES-1:0]     req_valid,
    input  wire [N_CORES*2-1:0]   req_op_flat,
    input  wire [N_CORES*32-1:0]  req_key_flat,
    input  wire [N_CORES*64-1:0]  req_val_flat,
    input  wire [N_CORES*8-1:0]   req_set_flat,
    output reg  [N_CORES-1:0]     req_ack,

    // Response broadcast to cores
    output reg                    resp_valid,
    output reg  [3:0]             resp_core,
    output reg  [63:0]            resp_val,
    output reg                    resp_flag,

    // Host read-only inspection port
    input  wire                   host_req,
    input  wire [7:0]             host_set,
    input  wire [1:0]             host_way,
    output reg                    host_ack,
    output reg                    host_resp_valid,
    output reg                    host_resp_entry_valid,
    output reg  [2:0]             host_resp_plru,
    output reg  [31:0]            host_resp_key,
    output reg  [63:0]            host_resp_val,

    // Telemetry pulses
    output reg                    ev_hit,
    output reg                    ev_miss,
    output reg                    ev_evict
);
    localparam [1:0] OP_LOOKUP     = 2'd1;
    localparam [1:0] OP_UPDATE     = 2'd2;
    localparam [1:0] OP_ATOMIC_ADD = 2'd3;

    localparam [2:0] B_IDLE      = 3'd0;
    localparam [2:0] B_COMPARE   = 3'd1;
    localparam [2:0] B_WRITE     = 3'd2;
    localparam [2:0] B_HOST_RESP = 3'd3;

    // 4-way tag (32-bit) and value (64-bit) synchronous 1R1W BRAMs
    reg [31:0] tag_mem_w0 [0:MAP_SETS-1];
    reg [31:0] tag_mem_w1 [0:MAP_SETS-1];
    reg [31:0] tag_mem_w2 [0:MAP_SETS-1];
    reg [31:0] tag_mem_w3 [0:MAP_SETS-1];

    reg [63:0] val_mem_w0 [0:MAP_SETS-1];
    reg [63:0] val_mem_w1 [0:MAP_SETS-1];
    reg [63:0] val_mem_w2 [0:MAP_SETS-1];
    reg [63:0] val_mem_w3 [0:MAP_SETS-1];

    // Valid and 3-bit tree-pLRU bit-vectors (instant 1-cycle reset)
    reg [MAP_SETS-1:0] valid_w0;
    reg [MAP_SETS-1:0] valid_w1;
    reg [MAP_SETS-1:0] valid_w2;
    reg [MAP_SETS-1:0] valid_w3;

    reg [MAP_SETS-1:0] plru_b0;
    reg [MAP_SETS-1:0] plru_b1;
    reg [MAP_SETS-1:0] plru_b2;

    // Registered BRAM read outputs
    reg [31:0] r_tag0, r_tag1, r_tag2, r_tag3;
    reg [63:0] r_val0, r_val1, r_val2, r_val3;

    // Arbiter
    reg  [3:0]  rr_ptr;
    wire [15:0] req_vec16 = {{(16-N_CORES){1'b0}}, req_valid};
    wire        arb_valid;
    wire [3:0]  arb_id;

    ebpf_rr16 u_arb (
        .req         (req_vec16),
        .rr_ptr      (rr_ptr),
        .grant_valid (arb_valid),
        .grant_id    (arb_id)
    );

    // Selected request signals
    wire [1:0]  sel_op  = req_op_flat[arb_id*2 +: 2];
    wire [31:0] sel_key = req_key_flat[arb_id*32 +: 32];
    wire [63:0] sel_val = req_val_flat[arb_id*64 +: 64];
    wire [7:0]  sel_set = req_set_flat[arb_id*8 +: 8];

    // Bank FSM state & latched metadata
    reg [2:0]  state;
    reg [3:0]  cur_core;
    reg [1:0]  cur_op;
    reg [31:0] cur_key;
    reg [63:0] cur_val;
    reg [7:0]  cur_set;
    reg [3:0]  cur_valid_vec;
    reg [2:0]  cur_plru;
    reg [1:0]  cur_host_way;

    // Write stage latches
    reg [1:0]  wr_way;
    reg [63:0] wr_val;
    reg        wr_hit;
    reg        wr_evict;

    // BRAM address & write enables
    wire       start_host = (state == B_IDLE) && host_req;
    wire       start_core = (state == B_IDLE) && !host_req && arb_valid;
    wire [7:0] rd_addr    = start_host ? host_set : sel_set;
    wire       do_write   = (state == B_WRITE);

    // Synchronous 1R1W BRAMs
    always @(posedge clk) begin
        if (do_write && (wr_way == 2'd0)) begin
            tag_mem_w0[cur_set] <= cur_key;
            val_mem_w0[cur_set] <= wr_val;
        end
        r_tag0 <= tag_mem_w0[rd_addr];
        r_val0 <= val_mem_w0[rd_addr];
    end

    always @(posedge clk) begin
        if (do_write && (wr_way == 2'd1)) begin
            tag_mem_w1[cur_set] <= cur_key;
            val_mem_w1[cur_set] <= wr_val;
        end
        r_tag1 <= tag_mem_w1[rd_addr];
        r_val1 <= val_mem_w1[rd_addr];
    end

    always @(posedge clk) begin
        if (do_write && (wr_way == 2'd2)) begin
            tag_mem_w2[cur_set] <= cur_key;
            val_mem_w2[cur_set] <= wr_val;
        end
        r_tag2 <= tag_mem_w2[rd_addr];
        r_val2 <= val_mem_w2[rd_addr];
    end

    always @(posedge clk) begin
        if (do_write && (wr_way == 2'd3)) begin
            tag_mem_w3[cur_set] <= cur_key;
            val_mem_w3[cur_set] <= wr_val;
        end
        r_tag3 <= tag_mem_w3[rd_addr];
        r_val3 <= val_mem_w3[rd_addr];
    end

    // Compare logic in B_COMPARE
    wire hit0 = cur_valid_vec[0] && (r_tag0 == cur_key);
    wire hit1 = cur_valid_vec[1] && (r_tag1 == cur_key);
    wire hit2 = cur_valid_vec[2] && (r_tag2 == cur_key);
    wire hit3 = cur_valid_vec[3] && (r_tag3 == cur_key);
    wire any_hit = hit0 | hit1 | hit2 | hit3;

    reg [1:0]  hit_way;
    reg [63:0] hit_val;
    always @* begin
        if (hit0) begin
            hit_way = 2'd0;
            hit_val = r_val0;
        end else if (hit1) begin
            hit_way = 2'd1;
            hit_val = r_val1;
        end else if (hit2) begin
            hit_way = 2'd2;
            hit_val = r_val2;
        end else begin
            hit_way = 2'd3;
            hit_val = r_val3;
        end
    end

    // Victim / invalid way selection on miss
    wire all_valid = &cur_valid_vec;
    reg  [1:0] plru_victim;
    reg  [1:0] alloc_way;
    always @* begin
        if (!cur_plru[0])
            plru_victim = cur_plru[1] ? 2'd1 : 2'd0;
        else
            plru_victim = cur_plru[2] ? 2'd3 : 2'd2;

        if (!cur_valid_vec[0])
            alloc_way = 2'd0;
        else if (!cur_valid_vec[1])
            alloc_way = 2'd1;
        else if (!cur_valid_vec[2])
            alloc_way = 2'd2;
        else if (!cur_valid_vec[3])
            alloc_way = 2'd3;
        else
            alloc_way = plru_victim;
    end

    wire [1:0]  target_way = any_hit ? hit_way : alloc_way;
    wire [63:0] atomic_sum = hit_val + cur_val;

    // Host mux
    reg        h_valid;
    reg [31:0] h_key;
    reg [63:0] h_val;
    always @* begin
        case (cur_host_way)
            2'd0: begin h_valid = cur_valid_vec[0]; h_key = r_tag0; h_val = r_val0; end
            2'd1: begin h_valid = cur_valid_vec[1]; h_key = r_tag1; h_val = r_val1; end
            2'd2: begin h_valid = cur_valid_vec[2]; h_key = r_tag2; h_val = r_val2; end
            default: begin h_valid = cur_valid_vec[3]; h_key = r_tag3; h_val = r_val3; end
        endcase
    end

    // FSM & metadata update
    always @(posedge clk) begin
        if (rst) begin
            state                 <= B_IDLE;
            rr_ptr                <= 4'd0;
            req_ack               <= {N_CORES{1'b0}};
            resp_valid            <= 1'b0;
            resp_core             <= 4'd0;
            resp_val              <= 64'd0;
            resp_flag             <= 1'b0;
            host_ack              <= 1'b0;
            host_resp_valid       <= 1'b0;
            host_resp_entry_valid <= 1'b0;
            host_resp_plru        <= 3'd0;
            host_resp_key         <= 32'd0;
            host_resp_val         <= 64'd0;
            ev_hit                <= 1'b0;
            ev_miss               <= 1'b0;
            ev_evict              <= 1'b0;
            valid_w0              <= {MAP_SETS{1'b0}};
            valid_w1              <= {MAP_SETS{1'b0}};
            valid_w2              <= {MAP_SETS{1'b0}};
            valid_w3              <= {MAP_SETS{1'b0}};
            plru_b0               <= {MAP_SETS{1'b0}};
            plru_b1               <= {MAP_SETS{1'b0}};
            plru_b2               <= {MAP_SETS{1'b0}};
            cur_core              <= 4'd0;
            cur_op                <= 2'd0;
            cur_key               <= 32'd0;
            cur_val               <= 64'd0;
            cur_set               <= 8'd0;
            cur_valid_vec         <= 4'd0;
            cur_plru              <= 3'd0;
            cur_host_way          <= 2'd0;
            wr_way                <= 2'd0;
            wr_val                <= 64'd0;
            wr_hit                <= 1'b0;
            wr_evict              <= 1'b0;
        end else begin
            req_ack         <= {N_CORES{1'b0}};
            resp_valid      <= 1'b0;
            host_ack        <= 1'b0;
            host_resp_valid <= 1'b0;
            ev_hit          <= 1'b0;
            ev_miss         <= 1'b0;
            ev_evict        <= 1'b0;

            case (state)
                B_IDLE: begin
                    if (host_req) begin
                        host_ack      <= 1'b1;
                        cur_set       <= host_set;
                        cur_host_way  <= host_way;
                        cur_valid_vec <= {valid_w3[host_set], valid_w2[host_set],
                                          valid_w1[host_set], valid_w0[host_set]};
                        cur_plru      <= {plru_b2[host_set], plru_b1[host_set], plru_b0[host_set]};
                        state         <= B_HOST_RESP;
                    end else if (arb_valid) begin
                        req_ack[arb_id] <= 1'b1;
                        rr_ptr          <= arb_id + 4'd1;
                        cur_core        <= arb_id;
                        cur_op          <= sel_op;
                        cur_key         <= sel_key;
                        cur_val         <= sel_val;
                        cur_set         <= sel_set;
                        cur_valid_vec   <= {valid_w3[sel_set], valid_w2[sel_set],
                                            valid_w1[sel_set], valid_w0[sel_set]};
                        cur_plru        <= {plru_b2[sel_set], plru_b1[sel_set], plru_b0[sel_set]};
                        state           <= B_COMPARE;
                    end
                end

                B_COMPARE: begin
                    if (cur_op == OP_LOOKUP) begin
                        resp_valid <= 1'b1;
                        resp_core  <= cur_core;
                        resp_val   <= any_hit ? hit_val : 64'd0;
                        resp_flag  <= any_hit;
                        ev_hit     <= any_hit;
                        ev_miss    <= ~any_hit;
                        if (any_hit) begin
                            case (hit_way)
                                2'd0: begin plru_b0[cur_set] <= 1'b1; plru_b1[cur_set] <= 1'b1; end
                                2'd1: begin plru_b0[cur_set] <= 1'b1; plru_b1[cur_set] <= 1'b0; end
                                2'd2: begin plru_b0[cur_set] <= 1'b0; plru_b2[cur_set] <= 1'b1; end
                                2'd3: begin plru_b0[cur_set] <= 1'b0; plru_b2[cur_set] <= 1'b0; end
                            endcase
                        end
                        state <= B_IDLE;
                    end else begin
                        wr_way   <= target_way;
                        wr_hit   <= any_hit;
                        wr_evict <= (~any_hit) & all_valid;
                        if ((cur_op == OP_ATOMIC_ADD) && any_hit)
                            wr_val <= atomic_sum;
                        else
                            wr_val <= cur_val;
                        state <= B_WRITE;
                    end
                end

                B_WRITE: begin
                    case (wr_way)
                        2'd0: begin
                            valid_w0[cur_set] <= 1'b1;
                            plru_b0[cur_set]  <= 1'b1;
                            plru_b1[cur_set]  <= 1'b1;
                        end
                        2'd1: begin
                            valid_w1[cur_set] <= 1'b1;
                            plru_b0[cur_set]  <= 1'b1;
                            plru_b1[cur_set]  <= 1'b0;
                        end
                        2'd2: begin
                            valid_w2[cur_set] <= 1'b1;
                            plru_b0[cur_set]  <= 1'b0;
                            plru_b2[cur_set]  <= 1'b1;
                        end
                        2'd3: begin
                            valid_w3[cur_set] <= 1'b1;
                            plru_b0[cur_set]  <= 1'b0;
                            plru_b2[cur_set]  <= 1'b0;
                        end
                    endcase

                    resp_valid <= 1'b1;
                    resp_core  <= cur_core;
                    if (cur_op == OP_ATOMIC_ADD) begin
                        resp_val  <= wr_val;
                        resp_flag <= wr_hit;
                    end else begin
                        resp_val  <= 64'd0;
                        resp_flag <= wr_evict;
                    end
                    ev_hit   <= wr_hit;
                    ev_miss  <= ~wr_hit;
                    ev_evict <= wr_evict;
                    state    <= B_IDLE;
                end

                B_HOST_RESP: begin
                    host_resp_valid       <= 1'b1;
                    host_resp_entry_valid <= h_valid;
                    host_resp_plru        <= cur_plru;
                    host_resp_key         <= h_key;
                    host_resp_val         <= h_val;
                    state                 <= B_IDLE;
                end

                default: state <= B_IDLE;
            endcase
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Pipelined 64-bit eBPF Execution Core
// ----------------------------------------------------------------------------
module ebpf_core #(
    parameter [3:0] CORE_ID     = 4'd0,
    parameter       IMEM_DEPTH  = 256,
    parameter       STACK_WORDS = 64,
    parameter       PKT_WORDS   = 32
) (
    input  wire        clk,
    input  wire        rst,

    // Broadcast program loader
    input  wire        prog_we,
    input  wire [7:0]  prog_addr,
    input  wire [63:0] prog_inst,

    // Packet ingress from RX dispatcher
    output wire        idle,
    input  wire        rx_wr_en,
    input  wire [4:0]  rx_wr_addr,
    input  wire [63:0] rx_wr_data,
    input  wire        rx_done,
    input  wire [5:0]  rx_pkt_words,

    // Packet egress to TX arbiter
    output wire        tx_req,
    output reg  [2:0]  tx_action,
    output reg  [5:0]  tx_pkt_words,
    input  wire [4:0]  tx_rd_addr,
    output wire [63:0] tx_rd_data,
    input  wire        tx_done,

    // Shared BPF Hash Map crossbar port
    output reg         map_req_valid,
    output reg  [1:0]  map_req_bank,
    output reg  [7:0]  map_req_set,
    output reg  [1:0]  map_req_op,
    output reg  [31:0] map_req_key,
    output reg  [63:0] map_req_val,
    input  wire        map_req_ack,
    input  wire        map_resp_valid,
    input  wire [63:0] map_resp_val,
    input  wire        map_resp_flag
);
    // Core top-level states
    localparam [1:0] C_IDLE    = 2'd0;
    localparam [1:0] C_EXEC    = 2'd1;
    localparam [1:0] C_TX_WAIT = 2'd2;

    // Multi-cycle EX sub-states
    localparam [3:0] EX_READY   = 4'd0;
    localparam [3:0] EX_MUL2    = 4'd1;
    localparam [3:0] EX_LD_W0   = 4'd2;
    localparam [3:0] EX_LD_W1   = 4'd3;
    localparam [3:0] EX_LD_DONE = 4'd4;
    localparam [3:0] EX_ST_W1   = 4'd5;
    localparam [3:0] EX_MAP_REQ = 4'd6;
    localparam [3:0] EX_MAP_WT  = 4'd7;

    // eBPF instruction classes (opcode[2:0])
    localparam [2:0] CLS_LDX   = 3'h1;
    localparam [2:0] CLS_ST    = 3'h2;
    localparam [2:0] CLS_STX   = 3'h3;
    localparam [2:0] CLS_ALU   = 3'h4;
    localparam [2:0] CLS_JMP   = 3'h5;
    localparam [2:0] CLS_ALU64 = 3'h7;

    // eBPF ALU ops (opcode[7:4])
    localparam [3:0] ALU_ADD  = 4'h0;
    localparam [3:0] ALU_SUB  = 4'h1;
    localparam [3:0] ALU_MUL  = 4'h2;
    localparam [3:0] ALU_OR   = 4'h4;
    localparam [3:0] ALU_AND  = 4'h5;
    localparam [3:0] ALU_LSH  = 4'h6;
    localparam [3:0] ALU_RSH  = 4'h7;
    localparam [3:0] ALU_NEG  = 4'h8;
    localparam [3:0] ALU_XOR  = 4'hA;
    localparam [3:0] ALU_MOV  = 4'hB;
    localparam [3:0] ALU_ARSH = 4'hC;
    localparam [3:0] ALU_END  = 4'hD;

    // eBPF JMP ops (opcode[7:4])
    localparam [3:0] JMP_JA   = 4'h0;
    localparam [3:0] JMP_JEQ  = 4'h1;
    localparam [3:0] JMP_JGT  = 4'h2;
    localparam [3:0] JMP_JGE  = 4'h3;
    localparam [3:0] JMP_JSET = 4'h4;
    localparam [3:0] JMP_JNE  = 4'h5;
    localparam [3:0] JMP_JSGT = 4'h6;
    localparam [3:0] JMP_JSGE = 4'h7;
    localparam [3:0] JMP_CALL = 4'h8;
    localparam [3:0] JMP_EXIT = 4'h9;
    localparam [3:0] JMP_JLT  = 4'hA;
    localparam [3:0] JMP_JLE  = 4'hB;
    localparam [3:0] JMP_JSLT = 4'hC;
    localparam [3:0] JMP_JSLE = 4'hD;

    // Frame pointer constant (top of 512B stack [0x1000..0x11FF])
    localparam [63:0] FP_ADDR = 64'h0000_0000_0000_1200;

    // ------------------------------------------------------------------------
    // Hash function for BPF Map (32-bit avalanche mix)
    // ------------------------------------------------------------------------
    function [31:0] bpf_hash32;
        input [31:0] k;
        reg   [31:0] x;
        begin
            x = k ^ {k[15:0], k[31:16]};
            x = x ^ {7'd0, x[31:7]};
            x = x ^ {x[21:0], x[31:22]};
            bpf_hash32 = x;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Core state & architectural registers (R0..R9; R10 is read-only FP_ADDR)
    // ------------------------------------------------------------------------
    reg [1:0]  c_state;
    reg [3:0]  ex_sub;
    reg [11:0] step_cnt;

    reg [63:0] r0, r1, r2, r3, r4, r5, r6, r7, r8, r9;

    assign idle   = (c_state == C_IDLE);
    assign tx_req = (c_state == C_TX_WAIT);

    // ------------------------------------------------------------------------
    // Per-core IMEM (256 x 64-bit synchronous 1R1W BRAM)
    // ------------------------------------------------------------------------
    reg [63:0] imem [0:IMEM_DEPTH-1];
    reg [63:0] if_inst;
    reg [7:0]  if_pc;
    reg        if_valid;

    wire [7:0] imem_raddr;

    always @(posedge clk) begin
        if (prog_we)
            imem[prog_addr] <= prog_inst;
        if_inst <= imem[imem_raddr];
    end

    // ------------------------------------------------------------------------
    // Per-core Packet BRAM (32 x 64-bit as 8 x 32x8b synchronous 1R1W lanes)
    // ------------------------------------------------------------------------
    reg [7:0] pkt_b0 [0:PKT_WORDS-1];
    reg [7:0] pkt_b1 [0:PKT_WORDS-1];
    reg [7:0] pkt_b2 [0:PKT_WORDS-1];
    reg [7:0] pkt_b3 [0:PKT_WORDS-1];
    reg [7:0] pkt_b4 [0:PKT_WORDS-1];
    reg [7:0] pkt_b5 [0:PKT_WORDS-1];
    reg [7:0] pkt_b6 [0:PKT_WORDS-1];
    reg [7:0] pkt_b7 [0:PKT_WORDS-1];

    reg [7:0] pkt_rd0, pkt_rd1, pkt_rd2, pkt_rd3;
    reg [7:0] pkt_rd4, pkt_rd5, pkt_rd6, pkt_rd7;
    wire [63:0] pkt_rdata = {pkt_rd7, pkt_rd6, pkt_rd5, pkt_rd4,
                             pkt_rd3, pkt_rd2, pkt_rd1, pkt_rd0};
    assign tx_rd_data = pkt_rdata;

    wire       core_pkt_we;
    wire [7:0] core_pkt_be;
    wire [4:0] core_pkt_waddr;
    wire [63:0] core_pkt_wdata;
    wire [4:0] core_pkt_raddr;

    wire       pkt_we_mux    = (c_state == C_IDLE) ? rx_wr_en   : core_pkt_we;
    wire [7:0] pkt_be_mux    = (c_state == C_IDLE) ? 8'hFF      : core_pkt_be;
    wire [4:0] pkt_waddr_mux = (c_state == C_IDLE) ? rx_wr_addr : core_pkt_waddr;
    wire [63:0] pkt_wdata_mux = (c_state == C_IDLE) ? rx_wr_data : core_pkt_wdata;
    wire [4:0] pkt_raddr_mux = (c_state == C_TX_WAIT) ? tx_rd_addr : core_pkt_raddr;

    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[0]) pkt_b0[pkt_waddr_mux] <= pkt_wdata_mux[7:0];
        pkt_rd0 <= pkt_b0[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[1]) pkt_b1[pkt_waddr_mux] <= pkt_wdata_mux[15:8];
        pkt_rd1 <= pkt_b1[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[2]) pkt_b2[pkt_waddr_mux] <= pkt_wdata_mux[23:16];
        pkt_rd2 <= pkt_b2[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[3]) pkt_b3[pkt_waddr_mux] <= pkt_wdata_mux[31:24];
        pkt_rd3 <= pkt_b3[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[4]) pkt_b4[pkt_waddr_mux] <= pkt_wdata_mux[39:32];
        pkt_rd4 <= pkt_b4[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[5]) pkt_b5[pkt_waddr_mux] <= pkt_wdata_mux[47:40];
        pkt_rd5 <= pkt_b5[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[6]) pkt_b6[pkt_waddr_mux] <= pkt_wdata_mux[55:48];
        pkt_rd6 <= pkt_b6[pkt_raddr_mux];
    end
    always @(posedge clk) begin
        if (pkt_we_mux && pkt_be_mux[7]) pkt_b7[pkt_waddr_mux] <= pkt_wdata_mux[63:56];
        pkt_rd7 <= pkt_b7[pkt_raddr_mux];
    end

    // ------------------------------------------------------------------------
    // Per-core Stack BRAM (64 x 64-bit as 8 x 64x8b synchronous 1R1W lanes)
    // ------------------------------------------------------------------------
    reg [7:0] stk_b0 [0:STACK_WORDS-1];
    reg [7:0] stk_b1 [0:STACK_WORDS-1];
    reg [7:0] stk_b2 [0:STACK_WORDS-1];
    reg [7:0] stk_b3 [0:STACK_WORDS-1];
    reg [7:0] stk_b4 [0:STACK_WORDS-1];
    reg [7:0] stk_b5 [0:STACK_WORDS-1];
    reg [7:0] stk_b6 [0:STACK_WORDS-1];
    reg [7:0] stk_b7 [0:STACK_WORDS-1];

    reg [7:0] stk_rd0, stk_rd1, stk_rd2, stk_rd3;
    reg [7:0] stk_rd4, stk_rd5, stk_rd6, stk_rd7;
    wire [63:0] stk_rdata = {stk_rd7, stk_rd6, stk_rd5, stk_rd4,
                             stk_rd3, stk_rd2, stk_rd1, stk_rd0};

    wire       core_stk_we;
    wire [7:0] core_stk_be;
    wire [5:0] core_stk_waddr;
    wire [63:0] core_stk_wdata;
    wire [5:0] core_stk_raddr;

    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[0]) stk_b0[core_stk_waddr] <= core_stk_wdata[7:0];
        stk_rd0 <= stk_b0[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[1]) stk_b1[core_stk_waddr] <= core_stk_wdata[15:8];
        stk_rd1 <= stk_b1[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[2]) stk_b2[core_stk_waddr] <= core_stk_wdata[23:16];
        stk_rd2 <= stk_b2[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[3]) stk_b3[core_stk_waddr] <= core_stk_wdata[31:24];
        stk_rd3 <= stk_b3[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[4]) stk_b4[core_stk_waddr] <= core_stk_wdata[39:32];
        stk_rd4 <= stk_b4[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[5]) stk_b5[core_stk_waddr] <= core_stk_wdata[47:40];
        stk_rd5 <= stk_b5[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[6]) stk_b6[core_stk_waddr] <= core_stk_wdata[55:48];
        stk_rd6 <= stk_b6[core_stk_raddr];
    end
    always @(posedge clk) begin
        if (core_stk_we && core_stk_be[7]) stk_b7[core_stk_waddr] <= core_stk_wdata[63:56];
        stk_rd7 <= stk_b7[core_stk_raddr];
    end

    // ------------------------------------------------------------------------
    // Stage 2: ID / Register Read
    // ------------------------------------------------------------------------
    wire [7:0]  id_opcode = if_inst[7:0];
    wire [2:0]  id_cls    = id_opcode[2:0];
    wire        id_src_x  = id_opcode[3];
    wire [3:0]  id_op     = id_opcode[7:4];
    wire [1:0]  id_size   = id_opcode[4:3];
    wire [3:0]  id_dst    = if_inst[11:8];
    wire [3:0]  id_src    = if_inst[15:12];
    wire [15:0] id_off    = if_inst[31:16];
    wire [31:0] id_imm    = if_inst[63:32];

    wire [63:0] id_imm_sext = {{32{id_imm[31]}}, id_imm};
    wire [63:0] id_off_sext = {{48{id_off[15]}}, id_off};

    wire id_is_alu64 = (id_cls == CLS_ALU64);
    wire id_is_alu32 = (id_cls == CLS_ALU);
    wire id_is_alu   = id_is_alu64 | id_is_alu32;
    wire id_is_jmp   = (id_cls == CLS_JMP);
    wire id_is_call  = id_is_jmp && (id_op == JMP_CALL);
    wire id_is_exit  = id_is_jmp && (id_op == JMP_EXIT);
    wire id_is_ja    = id_is_jmp && (id_op == JMP_JA);
    wire id_is_jcond = id_is_jmp && !id_is_call && !id_is_exit && !id_is_ja;
    wire id_is_ldx   = (id_cls == CLS_LDX);
    wire id_is_st    = (id_cls == CLS_ST);
    wire id_is_stx   = (id_cls == CLS_STX);

    // Register file read muxes (port A and port B)
    wire [3:0] id_ra = id_is_exit ? 4'd0 :
                       id_is_call ? 4'd1 :
                       id_is_ldx  ? id_src : id_dst;

    wire [3:0] id_rb = id_is_call ? 4'd2 : id_src;

    reg [63:0] rf_va, rf_vb;
    always @* begin
        case (id_ra)
            4'd0:  rf_va = r0;
            4'd1:  rf_va = r1;
            4'd2:  rf_va = r2;
            4'd3:  rf_va = r3;
            4'd4:  rf_va = r4;
            4'd5:  rf_va = r5;
            4'd6:  rf_va = r6;
            4'd7:  rf_va = r7;
            4'd8:  rf_va = r8;
            4'd9:  rf_va = r9;
            4'd10: rf_va = FP_ADDR;
            default: rf_va = 64'd0;
        endcase
        case (id_rb)
            4'd0:  rf_vb = r0;
            4'd1:  rf_vb = r1;
            4'd2:  rf_vb = r2;
            4'd3:  rf_vb = r3;
            4'd4:  rf_vb = r4;
            4'd5:  rf_vb = r5;
            4'd6:  rf_vb = r6;
            4'd7:  rf_vb = r7;
            4'd8:  rf_vb = r8;
            4'd9:  rf_vb = r9;
            4'd10: rf_vb = FP_ADDR;
            default: rf_vb = 64'd0;
        endcase
    end

    // Which operands does ID actually consume?
    wire id_uses_a = (id_is_alu && (id_op != ALU_MOV)) ||
                     id_is_jcond || id_is_ldx || id_is_st || id_is_stx ||
                     id_is_call || id_is_exit;

    wire id_uses_b = (id_is_alu && id_src_x && (id_op != ALU_NEG) && (id_op != ALU_END)) ||
                     (id_is_jcond && id_src_x) ||
                     id_is_stx ||
                     (id_is_call && ((id_imm == 32'd2) || (id_imm == 32'd3)));

    // ------------------------------------------------------------------------
    // ID/EX Pipeline Registers
    // ------------------------------------------------------------------------
    reg        ex_valid;
    reg [7:0]  ex_pc;
    reg [7:0]  ex_opcode;
    reg [3:0]  ex_dst;
    reg [15:0] ex_off;
    reg [31:0] ex_imm;
    reg [63:0] ex_a;
    reg [63:0] ex_b;

    wire [2:0] ex_cls    = ex_opcode[2:0];
    wire       ex_src_x  = ex_opcode[3];
    wire [3:0] ex_op     = ex_opcode[7:4];
    wire [1:0] ex_size   = ex_opcode[4:3];

    wire ex_is_alu64 = (ex_cls == CLS_ALU64);
    wire ex_is_alu32 = (ex_cls == CLS_ALU);
    wire ex_is_alu   = ex_is_alu64 | ex_is_alu32;
    wire ex_is_mul   = ex_is_alu && (ex_op == ALU_MUL);
    wire ex_is_jmp   = (ex_cls == CLS_JMP);
    wire ex_is_call  = ex_is_jmp && (ex_op == JMP_CALL);
    wire ex_is_exit  = ex_is_jmp && (ex_op == JMP_EXIT);
    wire ex_is_ja    = ex_is_jmp && (ex_op == JMP_JA);
    wire ex_is_jcond = ex_is_jmp && !ex_is_call && !ex_is_exit && !ex_is_ja;
    wire ex_is_ldx   = (ex_cls == CLS_LDX);
    wire ex_is_st    = (ex_cls == CLS_ST);
    wire ex_is_stx   = (ex_cls == CLS_STX);
    wire ex_is_store = ex_is_st | ex_is_stx;

    // RAW hazard detection between EX and ID (zero combinational forwarding path)
    wire ex_writes_dst = ex_valid && (ex_is_alu || ex_is_ldx) && (ex_dst < 4'd10);
    wire ex_writes_r0  = ex_valid && ex_is_call;
    wire ex_writes_r1  = ex_valid && ex_is_call && (ex_imm != 32'd4);

    wire haz_a = id_uses_a && (
                     (ex_writes_dst && (ex_dst == id_ra)) ||
                     (ex_writes_r0  && (id_ra == 4'd0))   ||
                     (ex_writes_r1  && (id_ra == 4'd1))
                 );
    wire haz_b = id_uses_b && (
                     (ex_writes_dst && (ex_dst == id_rb)) ||
                     (ex_writes_r0  && (id_rb == 4'd0))   ||
                     (ex_writes_r1  && (id_rb == 4'd1))
                 );
    wire raw_stall = if_valid && (haz_a | haz_b);

    // ------------------------------------------------------------------------
    // Stage 3: EX — ALU64, ALU32, BSWAP, Pipelined 64x64 MUL, JMP64, MEM, CALL
    // ------------------------------------------------------------------------

    // --- Single-cycle ALU64 & ALU32 ---
    wire [5:0]  sh64 = ex_b[5:0];
    wire [4:0]  sh32 = ex_b[4:0];
    wire [31:0] a32  = ex_a[31:0];
    wire [31:0] b32  = ex_b[31:0];

    wire [63:0]        add64    = ex_a + ex_b;
    wire [63:0]        sub64    = ex_a - ex_b;
    wire [63:0]        neg64    = -ex_a;
    wire signed [63:0] s_ex_a   = ex_a;
    wire signed [63:0] s_arsh64 = s_ex_a >>> sh64;
    wire [63:0]        arsh64   = s_arsh64;

    wire [31:0]        add32    = a32 + b32;
    wire [31:0]        sub32    = a32 - b32;
    wire [31:0]        neg32    = -a32;
    wire signed [31:0] s_a32    = a32;
    wire signed [31:0] s_arsh32 = s_a32 >>> sh32;
    wire [31:0]        arsh32   = s_arsh32;

    // --- Instruction Legality Check (unsupported opcodes fault to XDP_ABORTED) ---
    wire ex_mem_mode_ok   = (ex_opcode[7:5] == 3'b011);
    wire ex_end_imm_ok    = (ex_imm == 32'd16) || (ex_imm == 32'd32) || (ex_imm == 32'd64);
    wire ex_alu_op_common = (ex_op == ALU_ADD) || (ex_op == ALU_SUB) || (ex_op == ALU_MUL) ||
                            (ex_op == ALU_OR)  || (ex_op == ALU_AND) || (ex_op == ALU_LSH) ||
                            (ex_op == ALU_RSH) || (ex_op == ALU_XOR) || (ex_op == ALU_MOV) ||
                            (ex_op == ALU_ARSH)|| ((ex_op == ALU_NEG) && !ex_src_x);
    wire ex_alu32_ok      = ex_is_alu32 && (ex_alu_op_common || ((ex_op == ALU_END) && ex_end_imm_ok));
    wire ex_alu64_ok      = ex_is_alu64 && ex_alu_op_common;
    wire ex_jmp_cond_op   = (ex_op == JMP_JEQ)  || (ex_op == JMP_JGT)  || (ex_op == JMP_JGE)  ||
                            (ex_op == JMP_JSET) || (ex_op == JMP_JNE)  || (ex_op == JMP_JSGT) ||
                            (ex_op == JMP_JSGE) || (ex_op == JMP_JLT)  || (ex_op == JMP_JLE)  ||
                            (ex_op == JMP_JSLT) || (ex_op == JMP_JSLE);
    wire ex_call_ok       = (ex_op == JMP_CALL) && !ex_src_x &&
                            ((ex_imm == 32'd1) || (ex_imm == 32'd2) || (ex_imm == 32'd3) || (ex_imm == 32'd4));
    wire ex_jmp_ok        = ex_is_jmp && (
                                ((ex_op == JMP_JA) && !ex_src_x) ||
                                ex_jmp_cond_op ||
                                ex_call_ok ||
                                ((ex_op == JMP_EXIT) && !ex_src_x)
                            );
    wire ex_mem_ok        = (ex_is_ldx || ex_is_st || ex_is_stx) && ex_mem_mode_ok;
    wire ex_legal         = ex_alu32_ok || ex_alu64_ok || ex_jmp_ok || ex_mem_ok;
    wire ex_illegal       = ex_valid && (ex_sub == EX_READY) && !ex_legal;

    // Endianness conversion for BPF_END (ex_src_x=0: TO_LE, ex_src_x=1: TO_BE; imm = 16/32/64)
    reg [63:0] end_res;
    always @* begin
        if (ex_src_x) begin
            case (ex_imm)
                32'd16:  end_res = {48'd0, ex_a[7:0], ex_a[15:8]};
                32'd32:  end_res = {32'd0, ex_a[7:0], ex_a[15:8], ex_a[23:16], ex_a[31:24]};
                32'd64:  end_res = {ex_a[7:0],   ex_a[15:8],  ex_a[23:16], ex_a[31:24],
                                    ex_a[39:32], ex_a[47:40], ex_a[55:48], ex_a[63:56]};
                default: end_res = ex_a;
            endcase
        end else begin
            case (ex_imm)
                32'd16:  end_res = {48'd0, ex_a[15:0]};
                32'd32:  end_res = {32'd0, ex_a[31:0]};
                32'd64:  end_res = ex_a;
                default: end_res = ex_a;
            endcase
        end
    end

    reg [63:0] alu64_res;
    always @* begin
        case (ex_op)
            ALU_ADD:  alu64_res = add64;
            ALU_SUB:  alu64_res = sub64;
            ALU_OR:   alu64_res = ex_a | ex_b;
            ALU_AND:  alu64_res = ex_a & ex_b;
            ALU_LSH:  alu64_res = ex_a << sh64;
            ALU_RSH:  alu64_res = ex_a >> sh64;
            ALU_NEG:  alu64_res = neg64;
            ALU_XOR:  alu64_res = ex_a ^ ex_b;
            ALU_MOV:  alu64_res = ex_b;
            ALU_ARSH: alu64_res = arsh64;
            default:  alu64_res = ex_a;
        endcase
    end

    reg [31:0] alu32_res;
    always @* begin
        case (ex_op)
            ALU_ADD:  alu32_res = add32;
            ALU_SUB:  alu32_res = sub32;
            ALU_OR:   alu32_res = a32 | b32;
            ALU_AND:  alu32_res = a32 & b32;
            ALU_LSH:  alu32_res = a32 << sh32;
            ALU_RSH:  alu32_res = a32 >> sh32;
            ALU_NEG:  alu32_res = neg32;
            ALU_XOR:  alu32_res = a32 ^ b32;
            ALU_MOV:  alu32_res = b32;
            ALU_ARSH: alu32_res = arsh32;
            default:  alu32_res = a32;
        endcase
    end

    wire [63:0] alu_final = ex_is_alu32 ? ((ex_op == ALU_END) ? end_res : {32'd0, alu32_res}) : alu64_res;

    // --- Pipelined 64x64 Multiplier (3 x 32x32 DSP multiplies + stage-2 add) ---
    reg [63:0] mul_ll;
    reg [31:0] mul_lh;
    reg [31:0] mul_hl;
    wire [63:0] prod_ll = ex_a[31:0] * ex_b[31:0];
    wire [63:0] prod_lh = ex_a[31:0] * ex_b[63:32];
    wire [63:0] prod_hl = ex_a[63:32] * ex_b[31:0];
    wire [63:0] mul64_res = mul_ll + {mul_lh + mul_hl, 32'd0};
    wire [63:0] mul_final = ex_is_alu32 ? {32'd0, mul_ll[31:0]} : mul64_res;

    // --- Shared 64-bit Comparator for Signed & Unsigned JMP64 ---
    wire jmp_signed = (ex_op == JMP_JSGT) || (ex_op == JMP_JSGE) ||
                      (ex_op == JMP_JSLT) || (ex_op == JMP_JSLE);
    wire [63:0] cmp_a = jmp_signed ? {~ex_a[63], ex_a[62:0]} : ex_a;
    wire [63:0] cmp_b = jmp_signed ? {~ex_b[63], ex_b[62:0]} : ex_b;
    wire        cmp_eq = (ex_a == ex_b);
    wire        cmp_lt = (cmp_a < cmp_b);
    wire        cmp_set = |(ex_a & ex_b);

    reg jmp_cond;
    always @* begin
        case (ex_op)
            JMP_JA:   jmp_cond = 1'b1;
            JMP_JEQ:  jmp_cond = cmp_eq;
            JMP_JNE:  jmp_cond = ~cmp_eq;
            JMP_JGT,
            JMP_JSGT: jmp_cond = (~cmp_lt) & (~cmp_eq);
            JMP_JGE,
            JMP_JSGE: jmp_cond = ~cmp_lt;
            JMP_JLT,
            JMP_JSLT: jmp_cond = cmp_lt;
            JMP_JLE,
            JMP_JSLE: jmp_cond = cmp_lt | cmp_eq;
            JMP_JSET: jmp_cond = cmp_set;
            default:  jmp_cond = 1'b0;
        endcase
    end

    wire branch_taken  = (c_state == C_EXEC) && ex_valid && (ex_sub == EX_READY) &&
                         ex_legal && (ex_is_ja || ex_is_jcond) && jmp_cond;
    wire [7:0] branch_target = ex_pc + 8'd1 + ex_off[7:0];

    // --- Local Helper: HELPER_CSUM_FOLD (imm == 4) ---
    wire [16:0] csum_s1   = {1'b0, ex_a[15:0]} + {1'b0, ex_a[31:16]};
    wire [15:0] csum_s2   = csum_s1[15:0] + {15'd0, csum_s1[16]};
    wire [63:0] csum_fold = {48'd0, ~csum_s2};

    // --- Unaligned Byte-Lane Memory Engine (PKT [0x0000..0x00FF] & STACK [0x1000..0x11FF]) ---
    wire [63:0] mem_ea     = ex_a + {{48{ex_off[15]}}, ex_off};
    wire        ea_is_pkt  = (mem_ea[63:8] == 56'd0);
    wire        ea_is_stk  = (mem_ea[63:9] == 55'h00000000000008);
    wire [2:0]  ea_boff    = mem_ea[2:0];
    wire [5:0]  ea_waddr   = mem_ea[8:3];
    wire [5:0]  ea_waddr_p1 = ea_waddr + 6'd1;

    reg [3:0] mem_nbytes;
    reg [7:0] mem_bmask;
    always @* begin
        case (ex_size)
            2'b10: begin mem_nbytes = 4'd1; mem_bmask = 8'b0000_0001; end // B
            2'b01: begin mem_nbytes = 4'd2; mem_bmask = 8'b0000_0011; end // H
            2'b00: begin mem_nbytes = 4'd4; mem_bmask = 8'b0000_1111; end // W
            2'b11: begin mem_nbytes = 4'd8; mem_bmask = 8'b1111_1111; end // DW
        endcase
    end

    wire        mem_crosses = ({1'b0, ea_boff} + mem_nbytes) > 4'd8;
    wire        w1_in_pkt   = ea_is_pkt && (ea_waddr[4:0] < 5'd31);
    wire        w1_in_stk   = ea_is_stk && (ea_waddr < 6'd63);

    // Store alignment across 2 64-bit words
    wire [15:0]  st_mask16 = {8'd0, mem_bmask} << ea_boff;
    wire [127:0] st_data16 = {64'd0, ex_b} << {ea_boff, 3'b000};

    // Load latches
    reg        ld_is_pkt_r;
    reg        ld_is_stk_r;
    reg        ld_cross_r;
    reg [2:0]  ld_boff_r;
    reg [1:0]  ld_size_r;
    reg [63:0] ld_lo_word;

    wire [63:0] mem_rdata_sel = ld_is_pkt_r ? pkt_rdata : (ld_is_stk_r ? stk_rdata : 64'd0);
    wire [127:0] ld_comb      = ld_cross_r ? {mem_rdata_sel, ld_lo_word} : {64'd0, mem_rdata_sel};
    wire [127:0] ld_shifted   = ld_comb >> {ld_boff_r, 3'b000};

    reg [63:0] ld_final;
    always @* begin
        case (ld_size_r)
            2'b10:   ld_final = {56'd0, ld_shifted[7:0]};
            2'b01:   ld_final = {48'd0, ld_shifted[15:0]};
            2'b00:   ld_final = {32'd0, ld_shifted[31:0]};
            default: ld_final = ld_shifted[63:0];
        endcase
    end

    // Drive PKT and STACK BRAM read/write ports during C_EXEC
    wire st_phase0 = (c_state == C_EXEC) && ex_valid && (ex_sub == EX_READY) && ex_is_store && ex_mem_mode_ok;
    wire st_phase1 = (c_state == C_EXEC) && ex_valid && (ex_sub == EX_ST_W1);

    assign core_pkt_we    = (st_phase0 && ea_is_pkt) || (st_phase1 && w1_in_pkt);
    assign core_pkt_be    = st_phase1 ? st_mask16[15:8] : st_mask16[7:0];
    assign core_pkt_waddr = st_phase1 ? ea_waddr_p1[4:0] : ea_waddr[4:0];
    assign core_pkt_wdata = st_phase1 ? st_data16[127:64] : st_data16[63:0];
    assign core_pkt_raddr = (ex_sub == EX_LD_W1) ? ea_waddr_p1[4:0] : ea_waddr[4:0];

    assign core_stk_we    = (st_phase0 && ea_is_stk) || (st_phase1 && w1_in_stk);
    assign core_stk_be    = st_phase1 ? st_mask16[15:8] : st_mask16[7:0];
    assign core_stk_waddr = st_phase1 ? ea_waddr_p1 : ea_waddr;
    assign core_stk_wdata = st_phase1 ? st_data16[127:64] : st_data16[63:0];
    assign core_stk_raddr = (ex_sub == EX_LD_W1) ? ea_waddr_p1 : ea_waddr;

    // --- Pipeline Stall & IMEM Read Address Control ---
    wire ex_starts_multi = ex_valid && (ex_sub == EX_READY) && ex_legal && (
                               ex_is_mul ||
                               ex_is_ldx ||
                               (ex_is_store && mem_crosses) ||
                               (ex_is_call && (ex_imm != 32'd4))
                           );
    wire ex_busy = (ex_sub != EX_READY) || ex_starts_multi;
    wire pipe_stall = ex_busy | raw_stall;

    assign imem_raddr = (c_state != C_EXEC) ? 8'd0 :
                        branch_taken        ? branch_target :
                        pipe_stall          ? if_pc :
                                              (if_pc + 8'd1);

    // Map helper hash calculation
    wire [31:0] map_hash = bpf_hash32(ex_a[31:0]);

    // Register file writeback task-style helper signals
    reg        wb_en;
    reg [3:0]  wb_dst;
    reg [63:0] wb_data;
    reg        wb_r1_en;
    reg [63:0] wb_r1_data;

    always @* begin
        wb_en      = 1'b0;
        wb_dst     = ex_dst;
        wb_data    = 64'd0;
        wb_r1_en   = 1'b0;
        wb_r1_data = 64'd0;

        if (c_state == C_EXEC && ex_valid) begin
            if (ex_sub == EX_READY) begin
                if (ex_legal && ex_is_alu && !ex_is_mul) begin
                    wb_en   = 1'b1;
                    wb_dst  = ex_dst;
                    wb_data = alu_final;
                end else if (ex_legal && ex_is_call && (ex_imm == 32'd4)) begin
                    wb_en   = 1'b1;
                    wb_dst  = 4'd0;
                    wb_data = csum_fold;
                end
            end else if (ex_sub == EX_MUL2) begin
                wb_en   = 1'b1;
                wb_dst  = ex_dst;
                wb_data = mul_final;
            end else if (ex_sub == EX_LD_DONE) begin
                wb_en   = 1'b1;
                wb_dst  = ex_dst;
                wb_data = ld_final;
            end else if ((ex_sub == EX_MAP_WT) && map_resp_valid) begin
                wb_en      = 1'b1;
                wb_dst     = 4'd0;
                wb_data    = map_resp_val;
                wb_r1_en   = 1'b1;
                wb_r1_data = {63'd0, map_resp_flag};
            end
        end
    end

    // ------------------------------------------------------------------------
    // Sequential Pipeline & State Machine
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            c_state       <= C_IDLE;
            ex_sub        <= EX_READY;
            step_cnt      <= 12'd0;
            if_pc         <= 8'd0;
            if_valid      <= 1'b0;
            ex_valid      <= 1'b0;
            ex_pc         <= 8'd0;
            ex_opcode     <= 8'd0;
            ex_dst        <= 4'd0;
            ex_off        <= 16'd0;
            ex_imm        <= 32'd0;
            ex_a          <= 64'd0;
            ex_b          <= 64'd0;
            r0            <= 64'd0;
            r1            <= 64'd0;
            r2            <= 64'd0;
            r3            <= 64'd0;
            r4            <= 64'd0;
            r5            <= 64'd0;
            r6            <= 64'd0;
            r7            <= 64'd0;
            r8            <= 64'd0;
            r9            <= 64'd0;
            tx_action     <= 3'd0;
            tx_pkt_words  <= 6'd0;
            mul_ll        <= 64'd0;
            mul_lh        <= 32'd0;
            mul_hl        <= 32'd0;
            ld_is_pkt_r   <= 1'b0;
            ld_is_stk_r   <= 1'b0;
            ld_cross_r    <= 1'b0;
            ld_boff_r     <= 3'd0;
            ld_size_r     <= 2'd0;
            ld_lo_word    <= 64'd0;
            map_req_valid <= 1'b0;
            map_req_bank  <= 2'd0;
            map_req_set   <= 8'd0;
            map_req_op    <= 2'd0;
            map_req_key   <= 32'd0;
            map_req_val   <= 64'd0;
        end else begin
            case (c_state)
                C_IDLE: begin
                    map_req_valid <= 1'b0;
                    if (rx_done) begin
                        c_state      <= C_EXEC;
                        ex_sub       <= EX_READY;
                        step_cnt     <= 12'd0;
                        tx_pkt_words <= rx_pkt_words;
                        if_pc        <= 8'd0;
                        if_valid     <= 1'b1;
                        ex_valid     <= 1'b0;
                        r0           <= 64'd0;
                        r1           <= 64'd0; // Packet base address 0x0000
                        r2           <= {55'd0, rx_pkt_words, 3'b000}; // Packet length in bytes
                        r3           <= {60'd0, CORE_ID};
                        r4           <= 64'd0;
                        r5           <= 64'd0;
                        r6           <= 64'd0;
                        r7           <= 64'd0;
                        r8           <= 64'd0;
                        r9           <= 64'd0;
                    end
                end

                C_EXEC: begin
                    step_cnt <= step_cnt + 12'd1;

                    // Register file writeback
                    if (wb_en) begin
                        case (wb_dst)
                            4'd0: r0 <= wb_data;
                            4'd1: r1 <= wb_data;
                            4'd2: r2 <= wb_data;
                            4'd3: r3 <= wb_data;
                            4'd4: r4 <= wb_data;
                            4'd5: r5 <= wb_data;
                            4'd6: r6 <= wb_data;
                            4'd7: r7 <= wb_data;
                            4'd8: r8 <= wb_data;
                            4'd9: r9 <= wb_data;
                            default: ; // R10 is read-only
                        endcase
                    end
                    if (wb_r1_en)
                        r1 <= wb_r1_data;

                    // Watchdog / illegal-opcode abort or EXIT instruction
                    if ((step_cnt == 12'hFFF) || ex_illegal) begin
                        tx_action     <= 3'd0; // XDP_ABORTED
                        c_state       <= C_TX_WAIT;
                        ex_sub        <= EX_READY;
                        if_valid      <= 1'b0;
                        ex_valid      <= 1'b0;
                        map_req_valid <= 1'b0;
                    end else if (ex_valid && (ex_sub == EX_READY) && ex_legal && ex_is_exit) begin
                        tx_action     <= ex_a[2:0];
                        c_state       <= C_TX_WAIT;
                        ex_sub        <= EX_READY;
                        if_valid      <= 1'b0;
                        ex_valid      <= 1'b0;
                        map_req_valid <= 1'b0;
                    end else begin
                        // Multi-cycle EX FSM progression
                        case (ex_sub)
                            EX_READY: begin
                                if (ex_valid) begin
                                    if (ex_is_mul) begin
                                        mul_ll <= prod_ll;
                                        mul_lh <= prod_lh[31:0];
                                        mul_hl <= prod_hl[31:0];
                                        ex_sub <= EX_MUL2;
                                    end else if (ex_is_ldx) begin
                                        ld_is_pkt_r <= ea_is_pkt;
                                        ld_is_stk_r <= ea_is_stk;
                                        ld_cross_r  <= mem_crosses;
                                        ld_boff_r   <= ea_boff;
                                        ld_size_r   <= ex_size;
                                        if (mem_crosses)
                                            ex_sub <= EX_LD_W1;
                                        else
                                            ex_sub <= EX_LD_DONE;
                                    end else if (ex_is_store && mem_crosses) begin
                                        ex_sub <= EX_ST_W1;
                                    end else if (ex_is_call && (ex_imm != 32'd4)) begin
                                        map_req_valid <= 1'b1;
                                        map_req_bank  <= map_hash[1:0];
                                        map_req_set   <= map_hash[9:2];
                                        map_req_op    <= ex_imm[1:0];
                                        map_req_key   <= ex_a[31:0];
                                        map_req_val   <= ex_b;
                                        ex_sub        <= EX_MAP_REQ;
                                    end
                                end
                            end

                            EX_MUL2: begin
                                ex_sub <= EX_READY;
                            end

                            EX_LD_W1: begin
                                ld_lo_word <= ld_is_pkt_r ? pkt_rdata :
                                              (ld_is_stk_r ? stk_rdata : 64'd0);
                                ex_sub <= EX_LD_DONE;
                            end

                            EX_LD_DONE: begin
                                ex_sub <= EX_READY;
                            end

                            EX_ST_W1: begin
                                ex_sub <= EX_READY;
                            end

                            EX_MAP_REQ: begin
                                if (map_req_ack) begin
                                    map_req_valid <= 1'b0;
                                    ex_sub        <= EX_MAP_WT;
                                end
                            end

                            EX_MAP_WT: begin
                                if (map_resp_valid) begin
                                    ex_sub <= EX_READY;
                                end
                            end

                            default: ex_sub <= EX_READY;
                        endcase

                        // Pipeline advance / stall / branch-flush
                        if (branch_taken) begin
                            if_pc    <= branch_target;
                            if_valid <= 1'b1;
                            ex_valid <= 1'b0;
                        end else if (ex_busy) begin
                            // Hold IF and EX while multi-cycle op finishes
                            // When a multi-cycle EX finishes on THIS cycle, clear ex_valid
                            // so next cycle ID can advance cleanly without re-executing EX
                            if ((ex_sub == EX_MUL2) ||
                                (ex_sub == EX_LD_DONE) ||
                                (ex_sub == EX_ST_W1) ||
                                ((ex_sub == EX_MAP_WT) && map_resp_valid)) begin
                                ex_valid <= 1'b0;
                            end
                        end else if (raw_stall) begin
                            // Insert bubble into EX while holding IF
                            ex_valid <= 1'b0;
                        end else begin
                            // Normal pipeline advance: ID -> EX, IF -> IF+1
                            if_pc     <= if_pc + 8'd1;
                            if_valid  <= 1'b1;
                            ex_valid  <= if_valid;
                            ex_pc     <= if_pc;
                            ex_opcode <= id_opcode;
                            ex_dst    <= id_dst;
                            ex_off    <= id_off;
                            ex_imm    <= id_imm;
                            ex_a      <= rf_va;
                            if (id_is_st)
                                ex_b <= id_imm_sext;
                            else if (id_is_stx || id_is_call)
                                ex_b <= rf_vb;
                            else if ((id_is_alu || id_is_jcond) && !id_src_x)
                                ex_b <= id_imm_sext;
                            else
                                ex_b <= rf_vb;
                        end
                    end
                end

                C_TX_WAIT: begin
                    if (tx_done) begin
                        c_state <= C_IDLE;
                    end
                end

                default: c_state <= C_IDLE;
            endcase
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Top-Level: ebpf_xdp_cluster
// 178 I/O pins total (< 180 pins):
//   - prog_we + prog_addr[7:0] writes rx_tdata[63:0] to all N_CORES IMEMs
//   - 64-bit AXI-Stream packet RX & TX with XDP action + core ID tags
//   - Narrow host readout port for 8 x 32-bit telemetry counters & full
//     4-bank x 4-way x 256-set BPF Hash Map inspection
// ----------------------------------------------------------------------------
module ebpf_xdp_cluster #(
    parameter N_CORES     = 16,
    parameter IMEM_DEPTH  = 256,
    parameter STACK_WORDS = 64,
    parameter PKT_WORDS   = 32,
    parameter MAP_BANKS   = 4,
    parameter MAP_SETS    = 256,
    parameter MAP_WAYS    = 4
) (
    input  wire        clk,
    input  wire        rst,

    // Program loader (uses rx_tdata[63:0] as 64-bit eBPF instruction when prog_we=1)
    input  wire        prog_we,
    input  wire [7:0]  prog_addr,

    // 64-bit packet ingress stream
    input  wire [63:0] rx_tdata,
    input  wire        rx_tvalid,
    output wire        rx_tready,
    input  wire        rx_tlast,

    // 64-bit packet egress stream
    output wire [63:0] tx_tdata,
    output wire        tx_tvalid,
    input  wire        tx_tready,
    output wire        tx_tlast,
    output wire [2:0]  tx_xdp_action,
    output wire [3:0]  tx_core_id,

    // Narrow host telemetry & BPF hash map readout interface
    // host_rd_mode=0: read 32-bit stat counter prog_addr[2:0] (slice 0=lo16, 1=hi16)
    // host_rd_mode=1: read map entry (bank=host_rd_bank, set=prog_addr, way=host_rd_way)
    //   slice 0..3: val[15:0], val[31:16], val[47:32], val[63:48]
    //   slice 4..5: key[15:0], key[31:16]
    //   slice 6:    {15'd0, entry_valid}
    //   slice 7:    {13'd0, plru[2:0]}
    input  wire        host_rd_en,
    input  wire        host_rd_mode,
    input  wire [1:0]  host_rd_bank,
    input  wire [1:0]  host_rd_way,
    input  wire [2:0]  host_rd_slice,
    output reg         host_rd_valid,
    output reg  [15:0] host_rd_data
);
    // ------------------------------------------------------------------------
    // Interconnect wires between cores, dispatchers, and shared map banks
    // ------------------------------------------------------------------------
    wire [N_CORES-1:0]     core_idle;
    wire [N_CORES-1:0]     core_tx_req;
    wire [N_CORES*3-1:0]   core_tx_action_flat;
    wire [N_CORES*6-1:0]   core_tx_words_flat;
    wire [N_CORES*64-1:0]  core_tx_rdata_flat;

    wire [N_CORES-1:0]     core_map_req_valid;
    wire [N_CORES*2-1:0]   core_map_req_bank_flat;
    wire [N_CORES*8-1:0]   core_map_req_set_flat;
    wire [N_CORES*2-1:0]   core_map_req_op_flat;
    wire [N_CORES*32-1:0]  core_map_req_key_flat;
    wire [N_CORES*64-1:0]  core_map_req_val_flat;

    // Per-bank request / ack / response buses
    wire [N_CORES-1:0]     bank_req_valid [0:MAP_BANKS-1];
    wire [N_CORES-1:0]     bank_req_ack   [0:MAP_BANKS-1];
    wire [MAP_BANKS-1:0]   bank_resp_valid;
    wire [3:0]             bank_resp_core [0:MAP_BANKS-1];
    wire [63:0]            bank_resp_val  [0:MAP_BANKS-1];
    wire [MAP_BANKS-1:0]   bank_resp_flag;

    wire [MAP_BANKS-1:0]   bank_ev_hit;
    wire [MAP_BANKS-1:0]   bank_ev_miss;
    wire [MAP_BANKS-1:0]   bank_ev_evict;

    // Host map readout bank signals
    reg                    host_map_pending;
    reg  [1:0]             host_map_bank_r;
    reg  [7:0]             host_map_set_r;
    reg  [1:0]             host_map_way_r;
    reg  [2:0]             host_map_slice_r;

    wire [MAP_BANKS-1:0]   bank_host_ack;
    wire [MAP_BANKS-1:0]   bank_host_resp_valid;
    wire [MAP_BANKS-1:0]   bank_host_entry_valid;
    wire [2:0]             bank_host_plru [0:MAP_BANKS-1];
    wire [31:0]            bank_host_key  [0:MAP_BANKS-1];
    wire [63:0]            bank_host_val  [0:MAP_BANKS-1];

    // ------------------------------------------------------------------------
    // RX Packet Dispatcher (Round-Robin to Idle Cores)
    // ------------------------------------------------------------------------
    reg        rx_active;
    reg [3:0]  rx_rr_ptr;
    reg [3:0]  rx_cur_core;
    reg [4:0]  rx_word_cnt;

    wire [15:0] idle_vec16 = {{(16-N_CORES){1'b0}}, core_idle};
    wire        any_idle;
    wire [3:0]  idle_core_id;

    ebpf_rr16 u_rx_arb (
        .req         (idle_vec16),
        .rr_ptr      (rx_rr_ptr),
        .grant_valid (any_idle),
        .grant_id    (idle_core_id)
    );

    assign rx_tready = !prog_we && (rx_active || any_idle);

    wire       rx_fire     = rx_tvalid && rx_tready;
    wire [3:0] rx_tgt_core = rx_active ? rx_cur_core : idle_core_id;
    wire [4:0] rx_waddr    = rx_active ? rx_word_cnt : 5'd0;
    wire       rx_pkt_end  = rx_fire && (rx_tlast || (rx_waddr == (PKT_WORDS - 1)));
    wire [5:0] rx_total_w  = {1'b0, rx_waddr} + 6'd1;

    always @(posedge clk) begin
        if (rst) begin
            rx_active   <= 1'b0;
            rx_rr_ptr   <= 4'd0;
            rx_cur_core <= 4'd0;
            rx_word_cnt <= 5'd0;
        end else if (rx_fire) begin
            if (!rx_active) begin
                rx_rr_ptr <= idle_core_id + 4'd1;
                if (!rx_tlast && (PKT_WORDS > 1)) begin
                    rx_active   <= 1'b1;
                    rx_cur_core <= idle_core_id;
                    rx_word_cnt <= 5'd1;
                end
            end else begin
                if (rx_tlast || (rx_word_cnt == (PKT_WORDS - 1))) begin
                    rx_active   <= 1'b0;
                    rx_word_cnt <= 5'd0;
                end else begin
                    rx_word_cnt <= rx_word_cnt + 5'd1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // TX Packet Egress Arbiter (Round-Robin across Finished Cores)
    // ------------------------------------------------------------------------
    localparam TX_IDLE   = 1'b0;
    localparam TX_STREAM = 1'b1;

    reg        tx_state;
    reg [3:0]  tx_rr_ptr;
    reg [3:0]  tx_cur_core;
    reg [2:0]  tx_cur_action;
    reg [5:0]  tx_cur_words;
    reg [4:0]  tx_word_idx;

    wire [15:0] tx_req_vec16 = {{(16-N_CORES){1'b0}}, core_tx_req};
    wire        tx_arb_valid;
    wire [3:0]  tx_arb_id;

    ebpf_rr16 u_tx_arb (
        .req         (tx_req_vec16),
        .rr_ptr      (tx_rr_ptr),
        .grant_valid (tx_arb_valid),
        .grant_id    (tx_arb_id)
    );

    wire       tx_last_beat = ({1'b0, tx_word_idx} + 6'd1 >= tx_cur_words);
    wire       tx_fire      = (tx_state == TX_STREAM) && tx_tready;
    wire       tx_pkt_done  = tx_fire && tx_last_beat;
    wire [4:0] tx_raddr_mux = (tx_state == TX_IDLE) ? 5'd0 :
                              (tx_tready && !tx_last_beat) ? (tx_word_idx + 5'd1) :
                              tx_word_idx;

    assign tx_tvalid     = (tx_state == TX_STREAM);
    assign tx_tlast      = tx_last_beat;
    assign tx_xdp_action = tx_cur_action;
    assign tx_core_id    = tx_cur_core;
    assign tx_tdata      = core_tx_rdata_flat[tx_cur_core*64 +: 64];

    // Telemetry counters
    reg [31:0] cnt_aborted;
    reg [31:0] cnt_drop;
    reg [31:0] cnt_pass;
    reg [31:0] cnt_tx;
    reg [31:0] cnt_redirect;
    reg [31:0] cnt_map_hits;
    reg [31:0] cnt_map_misses;
    reg [31:0] cnt_map_evicts;

    wire [2:0] hits_inc   = {2'd0, bank_ev_hit[0]}   + {2'd0, bank_ev_hit[1]} +
                            {2'd0, bank_ev_hit[2]}   + {2'd0, bank_ev_hit[3]};
    wire [2:0] misses_inc = {2'd0, bank_ev_miss[0]}  + {2'd0, bank_ev_miss[1]} +
                            {2'd0, bank_ev_miss[2]}  + {2'd0, bank_ev_miss[3]};
    wire [2:0] evicts_inc = {2'd0, bank_ev_evict[0]} + {2'd0, bank_ev_evict[1]} +
                            {2'd0, bank_ev_evict[2]} + {2'd0, bank_ev_evict[3]};

    always @(posedge clk) begin
        if (rst) begin
            tx_state       <= TX_IDLE;
            tx_rr_ptr      <= 4'd0;
            tx_cur_core    <= 4'd0;
            tx_cur_action  <= 3'd0;
            tx_cur_words   <= 6'd0;
            tx_word_idx    <= 5'd0;
            cnt_aborted    <= 32'd0;
            cnt_drop       <= 32'd0;
            cnt_pass       <= 32'd0;
            cnt_tx         <= 32'd0;
            cnt_redirect   <= 32'd0;
            cnt_map_hits   <= 32'd0;
            cnt_map_misses <= 32'd0;
            cnt_map_evicts <= 32'd0;
        end else begin
            cnt_map_hits   <= cnt_map_hits   + {29'd0, hits_inc};
            cnt_map_misses <= cnt_map_misses + {29'd0, misses_inc};
            cnt_map_evicts <= cnt_map_evicts + {29'd0, evicts_inc};

            case (tx_state)
                TX_IDLE: begin
                    if (tx_arb_valid) begin
                        tx_state      <= TX_STREAM;
                        tx_cur_core   <= tx_arb_id;
                        tx_cur_action <= core_tx_action_flat[tx_arb_id*3 +: 3];
                        tx_cur_words  <= core_tx_words_flat[tx_arb_id*6 +: 6];
                        tx_word_idx   <= 5'd0;
                        tx_rr_ptr     <= tx_arb_id + 4'd1;
                    end
                end

                TX_STREAM: begin
                    if (tx_tready) begin
                        if (tx_last_beat) begin
                            tx_state <= TX_IDLE;
                            case (tx_cur_action)
                                3'd0: cnt_aborted  <= cnt_aborted  + 32'd1;
                                3'd1: cnt_drop     <= cnt_drop     + 32'd1;
                                3'd2: cnt_pass     <= cnt_pass     + 32'd1;
                                3'd3: cnt_tx       <= cnt_tx       + 32'd1;
                                3'd4: cnt_redirect <= cnt_redirect + 32'd1;
                                default: cnt_aborted <= cnt_aborted + 32'd1;
                            endcase
                        end else begin
                            tx_word_idx <= tx_word_idx + 5'd1;
                        end
                    end
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Instantiate N_CORES (16) Pipelined 64-bit eBPF Cores
    // ------------------------------------------------------------------------
    genvar gc, gb;
    generate
        for (gc = 0; gc < N_CORES; gc = gc + 1) begin : gen_core
            wire [1:0]  c_bank = core_map_req_bank_flat[gc*2 +: 2];
            wire        c_ack  = bank_req_ack[0][gc] | bank_req_ack[1][gc] |
                                 bank_req_ack[2][gc] | bank_req_ack[3][gc];

            wire        c_resp_v = (bank_resp_valid[0] && (bank_resp_core[0] == gc[3:0])) ||
                                   (bank_resp_valid[1] && (bank_resp_core[1] == gc[3:0])) ||
                                   (bank_resp_valid[2] && (bank_resp_core[2] == gc[3:0])) ||
                                   (bank_resp_valid[3] && (bank_resp_core[3] == gc[3:0]));

            wire [63:0] c_resp_val  = (c_bank == 2'd0) ? bank_resp_val[0] :
                                      (c_bank == 2'd1) ? bank_resp_val[1] :
                                      (c_bank == 2'd2) ? bank_resp_val[2] :
                                                         bank_resp_val[3];
            wire        c_resp_flag = (c_bank == 2'd0) ? bank_resp_flag[0] :
                                      (c_bank == 2'd1) ? bank_resp_flag[1] :
                                      (c_bank == 2'd2) ? bank_resp_flag[2] :
                                                         bank_resp_flag[3];

            ebpf_core #(
                .CORE_ID     (gc[3:0]),
                .IMEM_DEPTH  (IMEM_DEPTH),
                .STACK_WORDS (STACK_WORDS),
                .PKT_WORDS   (PKT_WORDS)
            ) u_core (
                .clk            (clk),
                .rst            (rst),
                .prog_we        (prog_we),
                .prog_addr      (prog_addr),
                .prog_inst      (rx_tdata),

                .idle           (core_idle[gc]),
                .rx_wr_en       (rx_fire && (rx_tgt_core == gc[3:0])),
                .rx_wr_addr     (rx_waddr),
                .rx_wr_data     (rx_tdata),
                .rx_done        (rx_pkt_end && (rx_tgt_core == gc[3:0])),
                .rx_pkt_words   (rx_total_w),

                .tx_req         (core_tx_req[gc]),
                .tx_action      (core_tx_action_flat[gc*3 +: 3]),
                .tx_pkt_words   (core_tx_words_flat[gc*6 +: 6]),
                .tx_rd_addr     (tx_raddr_mux),
                .tx_rd_data     (core_tx_rdata_flat[gc*64 +: 64]),
                .tx_done        (tx_pkt_done && (tx_cur_core == gc[3:0])),

                .map_req_valid  (core_map_req_valid[gc]),
                .map_req_bank   (core_map_req_bank_flat[gc*2 +: 2]),
                .map_req_set    (core_map_req_set_flat[gc*8 +: 8]),
                .map_req_op     (core_map_req_op_flat[gc*2 +: 2]),
                .map_req_key    (core_map_req_key_flat[gc*32 +: 32]),
                .map_req_val    (core_map_req_val_flat[gc*64 +: 64]),
                .map_req_ack    (c_ack),
                .map_resp_valid (c_resp_v),
                .map_resp_val   (c_resp_val),
                .map_resp_flag  (c_resp_flag)
            );

            // Route core map request to its target bank
            for (gb = 0; gb < MAP_BANKS; gb = gb + 1) begin : gen_xbar_req
                assign bank_req_valid[gb][gc] = core_map_req_valid[gc] &&
                                                (core_map_req_bank_flat[gc*2 +: 2] == gb[1:0]);
            end
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Instantiate MAP_BANKS (4) Shared 4-Way Set-Associative BPF Map Banks
    // ------------------------------------------------------------------------
    generate
        for (gb = 0; gb < MAP_BANKS; gb = gb + 1) begin : gen_bank
            ebpf_map_bank #(
                .N_CORES  (N_CORES),
                .MAP_SETS (MAP_SETS)
            ) u_bank (
                .clk                   (clk),
                .rst                   (rst),
                .req_valid             (bank_req_valid[gb]),
                .req_op_flat           (core_map_req_op_flat),
                .req_key_flat          (core_map_req_key_flat),
                .req_val_flat          (core_map_req_val_flat),
                .req_set_flat          (core_map_req_set_flat),
                .req_ack               (bank_req_ack[gb]),
                .resp_valid            (bank_resp_valid[gb]),
                .resp_core             (bank_resp_core[gb]),
                .resp_val              (bank_resp_val[gb]),
                .resp_flag             (bank_resp_flag[gb]),
                .host_req              (host_map_pending && (host_map_bank_r == gb[1:0])),
                .host_set              (host_map_set_r),
                .host_way              (host_map_way_r),
                .host_ack              (bank_host_ack[gb]),
                .host_resp_valid       (bank_host_resp_valid[gb]),
                .host_resp_entry_valid (bank_host_entry_valid[gb]),
                .host_resp_plru        (bank_host_plru[gb]),
                .host_resp_key         (bank_host_key[gb]),
                .host_resp_val         (bank_host_val[gb]),
                .ev_hit                (bank_ev_hit[gb]),
                .ev_miss               (bank_ev_miss[gb]),
                .ev_evict              (bank_ev_evict[gb])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Narrow Host Telemetry & Map Readout Controller
    // ------------------------------------------------------------------------
    reg [31:0] stat_mux;
    always @* begin
        case (prog_addr[2:0])
            3'd0: stat_mux = cnt_aborted;
            3'd1: stat_mux = cnt_drop;
            3'd2: stat_mux = cnt_pass;
            3'd3: stat_mux = cnt_tx;
            3'd4: stat_mux = cnt_redirect;
            3'd5: stat_mux = cnt_map_hits;
            3'd6: stat_mux = cnt_map_misses;
            3'd7: stat_mux = cnt_map_evicts;
        endcase
    end

    wire        b_hresp_v = |bank_host_resp_valid;
    wire        b_h_ev    = bank_host_entry_valid[host_map_bank_r];
    wire [2:0]  b_h_plru  = bank_host_plru[host_map_bank_r];
    wire [31:0] b_h_key   = bank_host_key[host_map_bank_r];
    wire [63:0] b_h_val   = bank_host_val[host_map_bank_r];

    reg [15:0] map_slice_mux;
    always @* begin
        case (host_map_slice_r)
            3'd0: map_slice_mux = b_h_val[15:0];
            3'd1: map_slice_mux = b_h_val[31:16];
            3'd2: map_slice_mux = b_h_val[47:32];
            3'd3: map_slice_mux = b_h_val[63:48];
            3'd4: map_slice_mux = b_h_key[15:0];
            3'd5: map_slice_mux = b_h_key[31:16];
            3'd6: map_slice_mux = {15'd0, b_h_ev};
            3'd7: map_slice_mux = {13'd0, b_h_plru};
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            host_map_pending <= 1'b0;
            host_map_bank_r  <= 2'd0;
            host_map_set_r   <= 8'd0;
            host_map_way_r   <= 2'd0;
            host_map_slice_r <= 3'd0;
            host_rd_valid    <= 1'b0;
            host_rd_data     <= 16'd0;
        end else begin
            host_rd_valid <= 1'b0;

            if (|bank_host_ack)
                host_map_pending <= 1'b0;

            if (b_hresp_v) begin
                host_rd_valid <= 1'b1;
                host_rd_data  <= map_slice_mux;
            end else if (host_rd_en) begin
                if (!host_rd_mode) begin
                    host_rd_valid <= 1'b1;
                    host_rd_data  <= host_rd_slice[0] ? stat_mux[31:16] : stat_mux[15:0];
                end else begin
                    host_map_pending <= 1'b1;
                    host_map_bank_r  <= host_rd_bank;
                    host_map_set_r   <= prog_addr;
                    host_map_way_r   <= host_rd_way;
                    host_map_slice_r <= host_rd_slice;
                end
            end
        end
    end
endmodule
