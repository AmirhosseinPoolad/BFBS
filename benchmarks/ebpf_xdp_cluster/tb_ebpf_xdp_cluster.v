// ============================================================================
// tb_ebpf_xdp_cluster.v
// Self-checking testbench for ebpf_xdp_cluster at FULL default N_CORES=16.
//
// Includes an independent behavioral eBPF VM + golden 4-bank 4-way pLRU hash
// map + independent RFC 1071 big-endian IPv4 header checksum verifier.
//
// Tests:
//   1. Comprehensive eBPF ISA Unit Suite (ALU64, ALU32, MUL64/MUL32, ARSH,
//      BSWAP, signed/unsigned JMP64, unaligned B/H/W/DW packet & stack ops,
//      R10 read-only guard, CSUM_FOLD) verified bit-for-bit vs SW eBPF VM.
//   2. 5-Way Set Collision & 4-Way Tree-pLRU Eviction + MAP_UPDATE/LOOKUP
//      verified against golden hash map & host BRAM readout port.
//   3. Real 46-instruction eBPF XDP DDoS/Firewall/Flow-Accounting/Header-
//      Rewrite program streaming 48 concurrent packets across all 16 cores
//      with randomized TX backpressure, colliding multi-core flows, TTL
//      decrement & RFC 1071 checksum recomputation, rate-limiting, stat
//      counters, and final host map verification.
// ============================================================================

`timescale 1ns/1ps

module tb_ebpf_xdp_cluster;

    localparam N_CORES     = 16;
    localparam IMEM_DEPTH  = 256;
    localparam STACK_WORDS = 64;
    localparam PKT_WORDS   = 32;
    localparam MAP_BANKS   = 4;
    localparam MAP_SETS    = 256;
    localparam MAP_WAYS    = 4;

    // XDP action codes
    localparam [2:0] XDP_ABORTED  = 3'd0;
    localparam [2:0] XDP_DROP     = 3'd1;
    localparam [2:0] XDP_PASS     = 3'd2;
    localparam [2:0] XDP_TX       = 3'd3;
    localparam [2:0] XDP_REDIRECT = 3'd4;

    // eBPF opcodes
    localparam [7:0] OP_ALU64_ADD_K  = 8'h07, OP_ALU64_ADD_X  = 8'h0F;
    localparam [7:0] OP_ALU64_SUB_K  = 8'h17, OP_ALU64_SUB_X  = 8'h1F;
    localparam [7:0] OP_ALU64_MUL_K  = 8'h27, OP_ALU64_MUL_X  = 8'h2F;
    localparam [7:0] OP_ALU64_OR_K   = 8'h47, OP_ALU64_OR_X   = 8'h4F;
    localparam [7:0] OP_ALU64_AND_K  = 8'h57, OP_ALU64_AND_X  = 8'h5F;
    localparam [7:0] OP_ALU64_LSH_K  = 8'h67, OP_ALU64_LSH_X  = 8'h6F;
    localparam [7:0] OP_ALU64_RSH_K  = 8'h77, OP_ALU64_RSH_X  = 8'h7F;
    localparam [7:0] OP_ALU64_NEG    = 8'h87;
    localparam [7:0] OP_ALU64_XOR_K  = 8'hA7, OP_ALU64_XOR_X  = 8'hAF;
    localparam [7:0] OP_ALU64_MOV_K  = 8'hB7, OP_ALU64_MOV_X  = 8'hBF;
    localparam [7:0] OP_ALU64_ARSH_K = 8'hC7, OP_ALU64_ARSH_X = 8'hCF;

    localparam [7:0] OP_ALU32_ADD_K  = 8'h04, OP_ALU32_SUB_X  = 8'h1C;
    localparam [7:0] OP_ALU32_MUL_X  = 8'h2C, OP_ALU32_NEG    = 8'h84;
    localparam [7:0] OP_ALU32_MOV_K  = 8'hB4, OP_ALU32_MOV_X  = 8'hBC;
    localparam [7:0] OP_ALU32_ARSH_K = 8'hC4;
    localparam [7:0] OP_END_LE       = 8'hD4;
    localparam [7:0] OP_END_BE       = 8'hDC;

    // Unsupported opcodes (tested to verify clean fault -> XDP_ABORTED)
    localparam [7:0] OP_ALU64_DIV_K  = 8'h37;
    localparam [7:0] OP_ALU32_MOD_K  = 8'h94;
    localparam [7:0] OP_JMP32_JEQ_K  = 8'h16;
    localparam [7:0] OP_LD_IMM64     = 8'h18;
    localparam [7:0] OP_STX_ATOMIC   = 8'hDB;

    localparam [7:0] OP_JMP_JA       = 8'h05;
    localparam [7:0] OP_JMP_JEQ_K    = 8'h15, OP_JMP_JEQ_X    = 8'h1D;
    localparam [7:0] OP_JMP_JGT_K    = 8'h25, OP_JMP_JGT_X    = 8'h2D;
    localparam [7:0] OP_JMP_JGE_K    = 8'h35;
    localparam [7:0] OP_JMP_JSET_K   = 8'h45;
    localparam [7:0] OP_JMP_JNE_K    = 8'h55, OP_JMP_JNE_X    = 8'h5D;
    localparam [7:0] OP_JMP_JSGT_K   = 8'h65, OP_JMP_JSGT_X   = 8'h6D;
    localparam [7:0] OP_JMP_JSGE_K   = 8'h75, OP_JMP_JSGE_X   = 8'h7D;
    localparam [7:0] OP_JMP_CALL     = 8'h85;
    localparam [7:0] OP_JMP_EXIT     = 8'h95;
    localparam [7:0] OP_JMP_JLT_K    = 8'hA5, OP_JMP_JLT_X    = 8'hAD;
    localparam [7:0] OP_JMP_JLE_K    = 8'hB5;
    localparam [7:0] OP_JMP_JSLT_X   = 8'hCD;
    localparam [7:0] OP_JMP_JSLE_K   = 8'hD5;

    localparam [7:0] OP_LDX_W  = 8'h61, OP_LDX_H  = 8'h69, OP_LDX_B  = 8'h71, OP_LDX_DW = 8'h79;
    localparam [7:0] OP_ST_W   = 8'h62, OP_ST_H   = 8'h6A, OP_ST_B   = 8'h72, OP_ST_DW  = 8'h7A;
    localparam [7:0] OP_STX_W  = 8'h63, OP_STX_H  = 8'h6B, OP_STX_B  = 8'h73, OP_STX_DW = 8'h7B;

    // ------------------------------------------------------------------------
    // DUT signals
    // ------------------------------------------------------------------------
    reg         clk;
    reg         rst;
    reg         prog_we;
    reg  [7:0]  prog_addr;
    reg  [63:0] rx_tdata;
    reg         rx_tvalid;
    wire        rx_tready;
    reg         rx_tlast;

    wire [63:0] tx_tdata;
    wire        tx_tvalid;
    reg         tx_tready;
    wire        tx_tlast;
    wire [2:0]  tx_xdp_action;
    wire [3:0]  tx_core_id;

    reg         host_rd_en;
    reg         host_rd_mode;
    reg  [1:0]  host_rd_bank;
    reg  [1:0]  host_rd_way;
    reg  [2:0]  host_rd_slice;
    wire        host_rd_valid;
    wire [15:0] host_rd_data;

    ebpf_xdp_cluster #(
        .N_CORES     (N_CORES),
        .IMEM_DEPTH  (IMEM_DEPTH),
        .STACK_WORDS (STACK_WORDS),
        .PKT_WORDS   (PKT_WORDS),
        .MAP_BANKS   (MAP_BANKS),
        .MAP_SETS    (MAP_SETS),
        .MAP_WAYS    (MAP_WAYS)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .prog_we       (prog_we),
        .prog_addr     (prog_addr),
        .rx_tdata      (rx_tdata),
        .rx_tvalid     (rx_tvalid),
        .rx_tready     (rx_tready),
        .rx_tlast      (rx_tlast),
        .tx_tdata      (tx_tdata),
        .tx_tvalid     (tx_tvalid),
        .tx_tready     (tx_tready),
        .tx_tlast      (tx_tlast),
        .tx_xdp_action (tx_xdp_action),
        .tx_core_id    (tx_core_id),
        .host_rd_en    (host_rd_en),
        .host_rd_mode  (host_rd_mode),
        .host_rd_bank  (host_rd_bank),
        .host_rd_way   (host_rd_way),
        .host_rd_slice (host_rd_slice),
        .host_rd_valid (host_rd_valid),
        .host_rd_data  (host_rd_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;

    // ------------------------------------------------------------------------
    // eBPF instruction encoder helper
    // ------------------------------------------------------------------------
    function [63:0] insn;
        input [7:0]  op;
        input [3:0]  dst;
        input [3:0]  src;
        input [15:0] off;
        input [31:0] imm;
        begin
            insn = {imm, off, src, dst, op};
        end
    endfunction

    // Independent hash matching hardware spec
    function [31:0] sw_hash32;
        input [31:0] k;
        reg   [31:0] x;
        begin
            x = k ^ {k[15:0], k[31:16]};
            x = x ^ {7'd0, x[31:7]};
            x = x ^ {x[21:0], x[31:22]};
            sw_hash32 = x;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Independent Golden 4-Bank 4-Way Set-Associative BPF Hash Map
    // ------------------------------------------------------------------------
    reg        gm_valid [0:MAP_BANKS*MAP_SETS*MAP_WAYS-1];
    reg [31:0] gm_key   [0:MAP_BANKS*MAP_SETS*MAP_WAYS-1];
    reg [63:0] gm_val   [0:MAP_BANKS*MAP_SETS*MAP_WAYS-1];
    reg [2:0]  gm_plru  [0:MAP_BANKS*MAP_SETS-1];

    task gm_reset;
        integer idx;
        begin
            for (idx = 0; idx < MAP_BANKS*MAP_SETS*MAP_WAYS; idx = idx + 1) begin
                gm_valid[idx] = 1'b0;
                gm_key[idx]   = 32'd0;
                gm_val[idx]   = 64'd0;
            end
            for (idx = 0; idx < MAP_BANKS*MAP_SETS; idx = idx + 1) begin
                gm_plru[idx]  = 3'd0;
            end
        end
    endtask

    task gm_access;
        input  [1:0]  op;    // 1=lookup, 2=update, 3=atomic_add
        input  [31:0] key;
        input  [63:0] val;
        output [63:0] out_r0;
        output [63:0] out_r1;
        reg    [31:0] h;
        integer       b, s, w, hit_w, base, ps_idx, victim;
        reg           hit, all_v;
        reg    [2:0]  p;
        begin
            h      = sw_hash32(key);
            b      = h[1:0];
            s      = h[9:2];
            ps_idx = b * MAP_SETS + s;
            base   = ps_idx * MAP_WAYS;
            hit    = 1'b0;
            hit_w  = 0;
            all_v  = 1'b1;
            for (w = 0; w < 4; w = w + 1) begin
                if (!gm_valid[base + w]) all_v = 1'b0;
                if (gm_valid[base + w] && gm_key[base + w] == key) begin
                    hit   = 1'b1;
                    hit_w = w;
                end
            end

            p = gm_plru[ps_idx];
            if (op == 2'd1) begin
                if (hit) begin
                    out_r0 = gm_val[base + hit_w];
                    out_r1 = 64'd1;
                    case (hit_w)
                        0: begin p[0] = 1'b1; p[1] = 1'b1; end
                        1: begin p[0] = 1'b1; p[1] = 1'b0; end
                        2: begin p[0] = 1'b0; p[2] = 1'b1; end
                        3: begin p[0] = 1'b0; p[2] = 1'b0; end
                    endcase
                    gm_plru[ps_idx] = p;
                end else begin
                    out_r0 = 64'd0;
                    out_r1 = 64'd0;
                end
            end else begin
                if (hit) begin
                    victim = hit_w;
                end else if (!gm_valid[base + 0]) begin
                    victim = 0;
                end else if (!gm_valid[base + 1]) begin
                    victim = 1;
                end else if (!gm_valid[base + 2]) begin
                    victim = 2;
                end else if (!gm_valid[base + 3]) begin
                    victim = 3;
                end else begin
                    if (!p[0]) victim = p[1] ? 1 : 0;
                    else       victim = p[2] ? 3 : 2;
                end

                gm_valid[base + victim] = 1'b1;
                gm_key[base + victim]   = key;
                if (op == 2'd3 && hit)
                    gm_val[base + victim] = gm_val[base + victim] + val;
                else
                    gm_val[base + victim] = val;

                case (victim)
                    0: begin p[0] = 1'b1; p[1] = 1'b1; end
                    1: begin p[0] = 1'b1; p[1] = 1'b0; end
                    2: begin p[0] = 1'b0; p[2] = 1'b1; end
                    3: begin p[0] = 1'b0; p[2] = 1'b0; end
                endcase
                gm_plru[ps_idx] = p;

                if (op == 2'd3) begin
                    out_r0 = gm_val[base + victim];
                    out_r1 = hit ? 64'd1 : 64'd0;
                end else begin
                    out_r0 = 64'd0;
                    out_r1 = (!hit && all_v) ? 64'd1 : 64'd0;
                end
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // Independent Software eBPF VM (byte-addressed memory + golden map)
    // ------------------------------------------------------------------------
    reg [63:0] sw_prog [0:IMEM_DEPTH-1];
    reg [7:0]  sw_pkt  [0:255];
    reg [7:0]  sw_stk  [0:511];
    reg [63:0] sw_reg  [0:10];

    function [63:0] sw_mem_rd;
        input [63:0] addr;
        input [3:0]  nbytes;
        reg   [63:0] res;
        integer      bi;
        reg   [63:0] a;
        begin
            res = 64'd0;
            for (bi = 0; bi < nbytes; bi = bi + 1) begin
                a = addr + bi;
                if (a < 64'h100)
                    res[bi*8 +: 8] = sw_pkt[a[7:0]];
                else if (a >= 64'h1000 && a < 64'h1200)
                    res[bi*8 +: 8] = sw_stk[a - 64'h1000];
            end
            sw_mem_rd = res;
        end
    endfunction

    task sw_mem_wr;
        input [63:0] addr;
        input [3:0]  nbytes;
        input [63:0] val;
        integer      bi;
        reg   [63:0] a;
        begin
            for (bi = 0; bi < nbytes; bi = bi + 1) begin
                a = addr + bi;
                if (a < 64'h100)
                    sw_pkt[a[7:0]] = val[bi*8 +: 8];
                else if (a >= 64'h1000 && a < 64'h1200)
                    sw_stk[a - 64'h1000] = val[bi*8 +: 8];
            end
        end
    endtask

    task sw_ebpf_run;
        input  [31:0] pkt_bytes;
        input  [3:0]  core_id_in;
        output [2:0]  action_out;
        integer       pc, steps, idx;
        reg    [63:0] inst, a, b, res, ea, mr0, mr1;
        reg    [7:0]  op;
        reg    [2:0]  cls;
        reg    [3:0]  dst, src, op4, nb;
        reg    [15:0] off;
        reg    [31:0] imm;
        reg    [63:0] imm64, off64;
        reg           done, take;
        reg    [31:0] a32, b32, r32;
        reg    [16:0] cs1;
        reg    [15:0] cs2;
        reg signed [63:0] sa, sb, sar;
        reg signed [31:0] sa32, sar32;
        begin
            for (idx = 0; idx < 10; idx = idx + 1) sw_reg[idx] = 64'd0;
            sw_reg[1]  = 64'd0;
            sw_reg[2]  = {32'd0, pkt_bytes};
            sw_reg[3]  = {60'd0, core_id_in};
            sw_reg[10] = 64'h0000_0000_0000_1200;
            for (idx = 0; idx < 512; idx = idx + 1) sw_stk[idx] = 8'd0;

            pc         = 0;
            steps      = 0;
            done       = 1'b0;
            action_out = XDP_ABORTED;

            while (!done && steps < 4096) begin
                inst  = sw_prog[pc & 8'hFF];
                op    = inst[7:0];
                cls   = op[2:0];
                dst   = inst[11:8];
                src   = inst[15:12];
                off   = inst[31:16];
                imm   = inst[63:32];
                op4   = op[7:4];
                imm64 = {{32{imm[31]}}, imm};
                off64 = {{48{off[15]}}, off};
                pc    = (pc + 1) & 8'hFF;
                steps = steps + 1;

                if (cls == 3'h7) begin // ALU64
                    a = sw_reg[dst];
                    b = op[3] ? sw_reg[src] : imm64;
                    sa = a;
                    case (op4)
                        4'h0: res = a + b;
                        4'h1: res = a - b;
                        4'h2: res = a * b;
                        4'h4: res = a | b;
                        4'h5: res = a & b;
                        4'h6: res = a << b[5:0];
                        4'h7: res = a >> b[5:0];
                        4'h8: res = -a;
                        4'hA: res = a ^ b;
                        4'hB: res = b;
                        4'hC: begin sar = sa >>> b[5:0]; res = sar; end
                        default: res = a;
                    endcase
                    if (dst < 10) sw_reg[dst] = res;
                end else if (cls == 3'h4) begin // ALU32 / END
                    if (op4 == 4'hD) begin
                        a = sw_reg[dst];
                        if (op[3]) begin
                            case (imm)
                                32'd16: res = {48'd0, a[7:0], a[15:8]};
                                32'd32: res = {32'd0, a[7:0], a[15:8], a[23:16], a[31:24]};
                                32'd64: res = {a[7:0], a[15:8], a[23:16], a[31:24],
                                               a[39:32], a[47:40], a[55:48], a[63:56]};
                                default: res = a;
                            endcase
                        end else begin
                            case (imm)
                                32'd16: res = {48'd0, a[15:0]};
                                32'd32: res = {32'd0, a[31:0]};
                                32'd64: res = a;
                                default: res = a;
                            endcase
                        end
                        if (dst < 10) sw_reg[dst] = res;
                    end else begin
                        a32 = sw_reg[dst][31:0];
                        b32 = op[3] ? sw_reg[src][31:0] : imm;
                        sa32 = a32;
                        case (op4)
                            4'h0: r32 = a32 + b32;
                            4'h1: r32 = a32 - b32;
                            4'h2: r32 = a32 * b32;
                            4'h4: r32 = a32 | b32;
                            4'h5: r32 = a32 & b32;
                            4'h6: r32 = a32 << b32[4:0];
                            4'h7: r32 = a32 >> b32[4:0];
                            4'h8: r32 = -a32;
                            4'hA: r32 = a32 ^ b32;
                            4'hB: r32 = b32;
                            4'hC: begin sar32 = sa32 >>> b32[4:0]; r32 = sar32; end
                            default: r32 = a32;
                        endcase
                        if (dst < 10) sw_reg[dst] = {32'd0, r32};
                    end
                end else if (cls == 3'h5) begin // JMP64
                    if (op4 == 4'h9) begin
                        action_out = sw_reg[0][2:0];
                        done = 1'b1;
                    end else if (op4 == 4'h8) begin
                        if (imm == 32'd4) begin
                            cs1 = {1'b0, sw_reg[1][15:0]} + {1'b0, sw_reg[1][31:16]};
                            cs2 = cs1[15:0] + {15'd0, cs1[16]};
                            sw_reg[0] = {48'd0, ~cs2};
                        end else begin
                            gm_access(imm[1:0], sw_reg[1][31:0], sw_reg[2], mr0, mr1);
                            sw_reg[0] = mr0;
                            sw_reg[1] = mr1;
                        end
                    end else begin
                        a  = sw_reg[dst];
                        b  = op[3] ? sw_reg[src] : imm64;
                        sa = a;
                        sb = b;
                        case (op4)
                            4'h0: take = 1'b1;
                            4'h1: take = (a == b);
                            4'h2: take = (a > b);
                            4'h3: take = (a >= b);
                            4'h4: take = |(a & b);
                            4'h5: take = (a != b);
                            4'h6: take = (sa > sb);
                            4'h7: take = (sa >= sb);
                            4'hA: take = (a < b);
                            4'hB: take = (a <= b);
                            4'hC: take = (sa < sb);
                            4'hD: take = (sa <= sb);
                            default: take = 1'b0;
                        endcase
                        if (take) pc = (pc + {{24{off[7]}}, off[7:0]}) & 8'hFF;
                    end
                end else if (cls == 3'h1 || cls == 3'h2 || cls == 3'h3) begin
                    case (op[4:3])
                        2'b10: nb = 4'd1;
                        2'b01: nb = 4'd2;
                        2'b00: nb = 4'd4;
                        2'b11: nb = 4'd8;
                    endcase
                    if (cls == 3'h1) begin
                        ea = sw_reg[src] + off64;
                        if (dst < 10) sw_reg[dst] = sw_mem_rd(ea, nb);
                    end else begin
                        ea = sw_reg[dst] + off64;
                        sw_mem_wr(ea, nb, (cls == 3'h3) ? sw_reg[src] : imm64);
                    end
                end
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // Independent RFC 1071 Big-Endian IPv4 Header Checksum Verifier
    // ------------------------------------------------------------------------
    function [15:0] verify_ipv4_csum;
        input [159:0] hdr_bytes_le; // bytes 14..33 packed: byte14 at [7:0], byte33 at [159:152]
        integer hi;
        reg [31:0] acc;
        reg [15:0] hw_be;
        begin
            acc = 32'd0;
            for (hi = 0; hi < 10; hi = hi + 1) begin
                hw_be = {hdr_bytes_le[(hi*2)*8 +: 8], hdr_bytes_le[(hi*2+1)*8 +: 8]};
                acc   = acc + {16'd0, hw_be};
            end
            while (acc[31:16] != 16'd0)
                acc = {16'd0, acc[15:0]} + {16'd0, acc[31:16]};
            verify_ipv4_csum = acc[15:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // DUT Bus Helper Tasks
    // ------------------------------------------------------------------------
    task do_reset;
        begin
            rst           = 1'b1;
            prog_we       = 1'b0;
            prog_addr     = 8'd0;
            rx_tdata      = 64'd0;
            rx_tvalid     = 1'b0;
            rx_tlast      = 1'b0;
            tx_tready     = 1'b1;
            host_rd_en    = 1'b0;
            host_rd_mode  = 1'b0;
            host_rd_bank  = 2'd0;
            host_rd_way   = 2'd0;
            host_rd_slice = 3'd0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            @(posedge clk);
        end
    endtask

    task load_program;
        input integer n_insns;
        integer pc_i;
        begin
            for (pc_i = 0; pc_i < n_insns; pc_i = pc_i + 1) begin
                @(negedge clk);
                prog_we   = 1'b1;
                prog_addr = pc_i[7:0];
                rx_tdata  = sw_prog[pc_i];
                @(posedge clk);
            end
            @(negedge clk);
            prog_we   = 1'b0;
            prog_addr = 8'd0;
            rx_tdata  = 64'd0;
            @(posedge clk);
        end
    endtask

    task read_stat32;
        input  [2:0]  sel;
        output [31:0] val;
        reg    [15:0] lo, hi;
        begin
            @(negedge clk);
            host_rd_en    = 1'b1;
            host_rd_mode  = 1'b0;
            prog_addr     = {5'd0, sel};
            host_rd_slice = 3'd0;
            @(posedge clk);
            @(negedge clk);
            host_rd_en = 1'b0;
            while (!host_rd_valid) @(posedge clk);
            lo = host_rd_data;

            @(negedge clk);
            host_rd_en    = 1'b1;
            host_rd_mode  = 1'b0;
            prog_addr     = {5'd0, sel};
            host_rd_slice = 3'd1;
            @(posedge clk);
            @(negedge clk);
            host_rd_en = 1'b0;
            while (!host_rd_valid) @(posedge clk);
            hi = host_rd_data;
            val = {hi, lo};
        end
    endtask

    task read_map_slice;
        input  [1:0]  bank;
        input  [7:0]  set_idx;
        input  [1:0]  way;
        input  [2:0]  sl;
        output [15:0] out_d;
        begin
            @(negedge clk);
            host_rd_en    = 1'b1;
            host_rd_mode  = 1'b1;
            host_rd_bank  = bank;
            prog_addr     = set_idx;
            host_rd_way   = way;
            host_rd_slice = sl;
            @(posedge clk);
            @(negedge clk);
            host_rd_en = 1'b0;
            while (!host_rd_valid) @(posedge clk);
            out_d = host_rd_data;
        end
    endtask

    task read_map_entry;
        input  [1:0]  bank;
        input  [7:0]  set_idx;
        input  [1:0]  way;
        output        ev;
        output [2:0]  plru_out;
        output [31:0] key_out;
        output [63:0] val_out;
        reg    [15:0] s0, s1, s2, s3, s4, s5, s6, s7;
        begin
            read_map_slice(bank, set_idx, way, 3'd0, s0);
            read_map_slice(bank, set_idx, way, 3'd1, s1);
            read_map_slice(bank, set_idx, way, 3'd2, s2);
            read_map_slice(bank, set_idx, way, 3'd3, s3);
            read_map_slice(bank, set_idx, way, 3'd4, s4);
            read_map_slice(bank, set_idx, way, 3'd5, s5);
            read_map_slice(bank, set_idx, way, 3'd6, s6);
            read_map_slice(bank, set_idx, way, 3'd7, s7);
            val_out  = {s3, s2, s1, s0};
            key_out  = {s5, s4};
            ev       = s6[0];
            plru_out = s7[2:0];
        end
    endtask

    // Send a single packet (n_words x 64b) and receive its single egress packet
    reg [63:0] tx_buf [0:31];
    reg [63:0] rx_buf [0:31];

    task send_and_recv_single;
        input  integer n_words;
        output [2:0]   act;
        output [3:0]   cid;
        integer        w, rcnt, guard;
        begin
            for (w = 0; w < n_words; w = w + 1) begin
                @(negedge clk);
                rx_tvalid = 1'b1;
                rx_tdata  = rx_buf[w];
                rx_tlast  = (w == n_words - 1);
                @(posedge clk);
                while (!rx_tready) @(posedge clk);
            end
            @(negedge clk);
            rx_tvalid = 1'b0;
            rx_tlast  = 1'b0;

            tx_tready = 1'b1;
            rcnt      = 0;
            guard     = 0;
            act       = 3'd0;
            cid       = 4'd0;
            while (guard < 2000) begin
                @(posedge clk);
                guard = guard + 1;
                if (tx_tvalid && tx_tready) begin
                    tx_buf[rcnt] = tx_tdata;
                    act          = tx_xdp_action;
                    cid          = tx_core_id;
                    rcnt         = rcnt + 1;
                    if (tx_tlast) guard = 9999;
                end
            end
            if (rcnt != n_words) begin
                $display("FAIL: single pkt expected %0d words, got %0d", n_words, rcnt);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // Packet Builder: Real 64-Byte Ethernet + IPv4 + UDP/TCP Frame
    // ------------------------------------------------------------------------
    // Bytes 0..5:   Dst MAC
    // Bytes 6..11:  Src MAC
    // Bytes 12..13: EtherType (big-endian, e.g. 0x0800 IPv4, 0x0806 ARP)
    // Bytes 14..33: 20B IPv4 header (byte 22=TTL, 23=Proto, 24..25=CSUM,
    //               26..29=SrcIP, 30..33=DstIP [crosses 8B boundary!])
    // Bytes 34..41: 8B UDP header (byte 34..35=SrcPort, 36..37=DstPort)
    // Bytes 42..63: Payload (includes pkt_id tag at bytes 48..51)
    task build_eth_ipv4_pkt;
        input [15:0] ethertype_be;
        input [7:0]  ttl;
        input [7:0]  proto;
        input [31:0] src_ip_be;
        input [31:0] dst_ip_be;
        input [15:0] dst_port_be;
        input [31:0] pkt_tag;
        reg   [7:0]  p [0:63];
        reg   [159:0] hdr_le;
        reg   [15:0] csum_be;
        integer      bi, wi;
        begin
            for (bi = 0; bi < 64; bi = bi + 1) p[bi] = 8'd0;
            // Ethernet MACs
            p[0] = 8'hDE; p[1] = 8'hAD; p[2] = 8'hBE; p[3] = 8'hEF; p[4] = 8'h00; p[5] = 8'h01;
            p[6] = 8'h12; p[7] = 8'h34; p[8] = 8'h56; p[9] = 8'h78; p[10]= 8'h9A; p[11]= 8'hBC;
            p[12] = ethertype_be[15:8];
            p[13] = ethertype_be[7:0];

            // IPv4 header (20 bytes)
            p[14] = 8'h45; // Ver=4, IHL=5
            p[15] = 8'h00;
            p[16] = 8'h00; p[17] = 8'h32; // Total length = 50 bytes
            p[18] = pkt_tag[15:8]; p[19] = pkt_tag[7:0]; // IP ID
            p[20] = 8'h40; p[21] = 8'h00; // DF
            p[22] = ttl;
            p[23] = proto;
            p[24] = 8'h00; p[25] = 8'h00; // Checksum placeholder
            p[26] = src_ip_be[31:24]; p[27] = src_ip_be[23:16];
            p[28] = src_ip_be[15:8];  p[29] = src_ip_be[7:0];
            p[30] = dst_ip_be[31:24]; p[31] = dst_ip_be[23:16];
            p[32] = dst_ip_be[15:8];  p[33] = dst_ip_be[7:0];

            // Compute authentic initial IPv4 checksum
            for (bi = 0; bi < 20; bi = bi + 1)
                hdr_le[bi*8 +: 8] = p[14 + bi];
            csum_be = ~verify_ipv4_csum(hdr_le);
            p[24] = csum_be[15:8];
            p[25] = csum_be[7:0];

            // UDP header
            p[34] = 8'h13; p[35] = 8'h88; // src port 5000
            p[36] = dst_port_be[15:8];
            p[37] = dst_port_be[7:0];
            p[38] = 8'h00; p[39] = 8'h1E; // UDP len = 30
            p[40] = 8'h00; p[41] = 8'h00;

            // Payload with unique pkt_tag at bytes 48..51
            for (bi = 42; bi < 64; bi = bi + 1) p[bi] = bi[7:0] ^ pkt_tag[7:0];
            p[48] = pkt_tag[7:0];
            p[49] = pkt_tag[15:8];
            p[50] = pkt_tag[23:16];
            p[51] = pkt_tag[31:24];

            // Pack into rx_buf[0..7] (little-endian) and sw_pkt[0..63]
            for (wi = 0; wi < 8; wi = wi + 1) begin
                rx_buf[wi] = {p[wi*8+7], p[wi*8+6], p[wi*8+5], p[wi*8+4],
                              p[wi*8+3], p[wi*8+2], p[wi*8+1], p[wi*8+0]};
            end
            for (bi = 0; bi < 64; bi = bi + 1)
                sw_pkt[bi] = p[bi];
        end
    endtask

    // ------------------------------------------------------------------------
    // Storage for Phase 3 (48 concurrent packets)
    // ------------------------------------------------------------------------
    reg [63:0] p3_in_pkts  [0:47][0:7];
    reg [63:0] p3_out_pkts [0:47][0:7];
    reg [2:0]  p3_out_act  [0:47];
    reg [3:0]  p3_out_cid  [0:47];
    reg [31:0] p3_src_ip   [0:47];
    reg [7:0]  p3_ttl      [0:47];
    reg [7:0]  p3_proto    [0:47];
    reg [15:0] p3_eth      [0:47];
    reg [15:0] p3_dport    [0:47];

    // Variables for main test sequence
    integer p, idx, wi, bi, found_cnt, k_cand, k_idx;
    reg [2:0]  act_dut, act_sw;
    reg [3:0]  cid_dut;
    reg [63:0] exp_w;
    reg [31:0] coll_keys [0:7];
    reg [31:0] h_tmp, target_bs;
    reg [31:0] stat_v;
    reg        m_ev;
    reg [2:0]  m_plru;
    reg [31:0] m_key;
    reg [63:0] m_val;
    reg [63:0] exp_r0, exp_r1;

    // Phase 3 concurrent streaming trackers
    integer    tx_pkt_idx, tx_beat_idx, rx_pkt_idx, rx_beat_idx, cyc;
    reg [15:0] core_used_mask;
    reg [15:0] lfsr;
    reg [31:0] tag_rec;
    reg [159:0] chk_hdr;
    reg [15:0] chk_sum;
    integer    c_aborted, c_drop, c_pass, c_tx, c_redir;
    integer    burst1_tx, burst1_drop, burst2_tx, burst2_drop;
    reg [31:0] flow_ip_be, flow_ip_le;
    reg [31:0] fh;
    reg [1:0]  fb;
    reg [7:0]  fs;
    reg        found_in_hw;
    integer    fw;

    // ========================================================================
    // Main Test Sequence
    // ========================================================================
    initial begin
        err_cnt = 0;
        do_reset();
        gm_reset();

        // ====================================================================
        // PHASE 1: Comprehensive eBPF ISA Unit Test
        // ====================================================================
        p = 0;
        // Test ALU64: 64-bit MUL crossing 32-bit boundary + ADD/SUB/LSH/RSH/ARSH/NEG/XOR/OR/AND
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd4, 4'd0, 16'd0, 32'h0000_0001); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_LSH_K,  4'd4, 4'd0, 16'd0, 32'd32);        p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,   4'd4, 4'd0, 16'd0, 32'h2345_6789); p = p + 1; // R4 = 0x1_2345_6789
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd5, 4'd0, 16'd0, 32'h1876_5432); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MUL_X,  4'd4, 4'd5, 16'd0, 32'd0);         p = p + 1; // R4 = R4 * R5 (64x64)
        sw_prog[p] = insn(OP_STX_DW,       4'd1, 4'd4, 16'd0, 32'd0);         p = p + 1; // pkt[0..7] = 64-bit product

        // Test ALU64 negative sign-extended imm, ARSH, RSH, AND, SUB, XOR, NEG
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd6, 4'd0, 16'd0, 32'hFFFF_FF00); p = p + 1; // R6 = -256 (64-bit)
        sw_prog[p] = insn(OP_ALU64_ARSH_K, 4'd6, 4'd0, 16'd0, 32'd4);         p = p + 1; // R6 = -16
        sw_prog[p] = insn(OP_ALU64_RSH_K,  4'd6, 4'd0, 16'd0, 32'd2);         p = p + 1; // logical shift right
        sw_prog[p] = insn(OP_ALU64_AND_K,  4'd6, 4'd0, 16'd0, 32'h7FFF_FFFE); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_SUB_K,  4'd6, 4'd0, 16'd0, 32'h0000_0015); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_XOR_K,  4'd6, 4'd0, 16'd0, 32'h0000_00AA); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_NEG,    4'd6, 4'd0, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,       4'd1, 4'd6, 16'd8, 32'd0);         p = p + 1; // pkt[8..15]

        // Test ALU32 zero-extension, ARSH32, ADD32, NEG32, MUL32, SUB32, BSWAP
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd7, 4'd0, 16'd0, 32'hFFFF_FF80); p = p + 1; // upper 32b = 0xFFFF_FFFF
        sw_prog[p] = insn(OP_ALU32_ARSH_K, 4'd7, 4'd0, 16'd0, 32'd3);         p = p + 1; // 32b ARSH -> 0x00000000_FFFFFFF0
        sw_prog[p] = insn(OP_ALU32_ADD_K,  4'd7, 4'd0, 16'd0, 32'h0000_0005); p = p + 1;
        sw_prog[p] = insn(OP_ALU32_NEG,    4'd7, 4'd0, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU32_MOV_K,  4'd8, 4'd0, 16'd0, 32'h0000_1234); p = p + 1;
        sw_prog[p] = insn(OP_ALU32_MUL_X,  4'd7, 4'd8, 16'd0, 32'd0);         p = p + 1; // ALU32 MUL (zero-ext)
        sw_prog[p] = insn(OP_ALU32_SUB_X,  4'd7, 4'd8, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_BE,       4'd7, 4'd0, 16'd0, 32'd32);        p = p + 1; // BSWAP32
        sw_prog[p] = insn(OP_STX_DW,       4'd1, 4'd7, 16'd16, 32'd0);        p = p + 1; // pkt[16..23]

        // Test Signed vs Unsigned JMP64: R8 = -5 (64-bit), R9 = +3
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd8, 4'd0, 16'd0, 32'hFFFF_FFFB); p = p + 1; // -5
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd9, 4'd0, 16'd0, 32'd3);         p = p + 1; // +3
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd0, 4'd0, 16'd0, 32'd0);         p = p + 1; // bitmask accumulator
        // Unsigned: R8 > R9 should be TAKEN (skip +1 -> set bit 0)
        sw_prog[p] = insn(OP_JMP_JGT_X,    4'd8, 4'd9, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,       4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,   4'd0, 4'd0, 16'd0, 32'h01);        p = p + 1;
        // Signed: R8 < R9 should be TAKEN (skip +1 -> set bit 1)
        sw_prog[p] = insn(OP_JMP_JSLT_X,   4'd8, 4'd9, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,       4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,   4'd0, 4'd0, 16'd0, 32'h02);        p = p + 1;
        // Signed: R8 > R9 should NOT be taken (fall through -> set bit 2)
        sw_prog[p] = insn(OP_JMP_JSGT_X,   4'd8, 4'd9, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,   4'd0, 4'd0, 16'd0, 32'h04);        p = p + 1;
        // JSET: (R9 & 2) != 0 should be TAKEN
        sw_prog[p] = insn(OP_JMP_JSET_K,   4'd9, 4'd0, 16'd1, 32'd2);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,       4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,   4'd0, 4'd0, 16'd0, 32'h08);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,       4'd1, 4'd0, 16'd24, 32'd0);        p = p + 1; // pkt[24..31] = 0x0F

        // Test R10 read-only guard + Unaligned 8B-boundary-crossing Stack Spill/Reload
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd10, 4'd0, 16'd0, 32'h1234);     p = p + 1; // MUST be ignored!
        sw_prog[p] = insn(OP_STX_DW,       4'd10, 4'd4, 16'hFFF5, 32'd0);     p = p + 1; // [R10 - 11] crosses 8B!
        sw_prog[p] = insn(OP_LDX_DW,       4'd5,  4'd10, 16'hFFF5, 32'd0);    p = p + 1; // reload unaligned DW
        sw_prog[p] = insn(OP_STX_W,        4'd1,  4'd5, 16'd30, 32'd0);       p = p + 1; // unaligned W at pkt[30..33]
        sw_prog[p] = insn(OP_LDX_W,        4'd6,  4'd1, 16'd30, 32'd0);       p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,       4'd1,  4'd6, 16'd40, 32'd0);       p = p + 1; // pkt[40..47]

        // Test ST immediate (B/H/W) & HELPER_CSUM_FOLD
        sw_prog[p] = insn(OP_ST_B,         4'd1,  4'd0, 16'd48, 32'h0000_00A5); p = p + 1;
        sw_prog[p] = insn(OP_ST_H,         4'd1,  4'd0, 16'd49, 32'h0000_BEEF); p = p + 1;
        sw_prog[p] = insn(OP_ST_W,         4'd1,  4'd0, 16'd51, 32'hCAFE_BABE); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MOV_X,  4'd6,  4'd1, 16'd0,  32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd1,  4'd0, 16'd0,  32'h0002_FFFE); p = p + 1;
        sw_prog[p] = insn(OP_JMP_CALL,     4'd0,  4'd0, 16'd0,  32'd4);         p = p + 1; // CSUM_FOLD
        sw_prog[p] = insn(OP_STX_DW,       4'd6,  4'd0, 16'd56, 32'd0);         p = p + 1; // pkt[56..63]
        sw_prog[p] = insn(OP_ALU64_MOV_K,  4'd0,  4'd0, 16'd0,  32'd2);         p = p + 1; // XDP_PASS
        sw_prog[p] = insn(OP_JMP_EXIT,     4'd0,  4'd0, 16'd0,  32'd0);         p = p + 1;

        load_program(p);

        for (wi = 0; wi < 8; wi = wi + 1) rx_buf[wi] = 64'h1122334455667788 ^ wi;
        for (wi = 0; wi < 8; wi = wi + 1)
            for (bi = 0; bi < 8; bi = bi + 1)
                sw_pkt[wi*8 + bi] = rx_buf[wi][bi*8 +: 8];

        send_and_recv_single(8, act_dut, cid_dut);
        sw_ebpf_run(32'd64, cid_dut, act_sw);

        if (act_dut !== act_sw) begin
            $display("FAIL [Phase1]: action DUT=%0d SW=%0d", act_dut, act_sw);
            err_cnt = err_cnt + 1;
        end
        for (wi = 0; wi < 8; wi = wi + 1) begin
            exp_w = {sw_pkt[wi*8+7], sw_pkt[wi*8+6], sw_pkt[wi*8+5], sw_pkt[wi*8+4],
                     sw_pkt[wi*8+3], sw_pkt[wi*8+2], sw_pkt[wi*8+1], sw_pkt[wi*8+0]};
            if (tx_buf[wi] !== exp_w) begin
                $display("FAIL [Phase1]: word %0d DUT=%016h SW=%016h", wi, tx_buf[wi], exp_w);
                err_cnt = err_cnt + 1;
            end
        end

        // ====================================================================
        // PHASE 1b: Explicit BPF_JSGE (signed >=) & BPF_END (TO_LE / TO_BE)
        // ====================================================================
        do_reset();
        p = 0;
        // R6 = 0x0123_4567_89AB_CDEF
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd6, 4'd0, 16'd0, 32'h0123_4567); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_LSH_K, 4'd6, 4'd0, 16'd0, 32'd32);        p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd7, 4'd0, 16'd0, 32'h89AB_CDEF); p = p + 1;
        sw_prog[p] = insn(OP_ALU32_MOV_X, 4'd7, 4'd7, 16'd0, 32'd0);         p = p + 1; // zero-ext low 32b
        sw_prog[p] = insn(OP_ALU64_OR_X,  4'd6, 4'd7, 16'd0, 32'd0);         p = p + 1; // R6 = 0123456789ABCDEF

        // BPF_END TO_LE (16/32/64) and TO_BE (16/32/64) stored to pkt words 0..5
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_LE,      4'd7, 4'd0, 16'd0, 32'd16);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd0, 32'd0);         p = p + 1; // word 0: 0000_0000_0000_CDEF

        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_BE,      4'd7, 4'd0, 16'd0, 32'd16);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd8, 32'd0);         p = p + 1; // word 1: 0000_0000_0000_EFCD

        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_LE,      4'd7, 4'd0, 16'd0, 32'd32);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd16, 32'd0);        p = p + 1; // word 2: 0000_0000_89AB_CDEF

        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_BE,      4'd7, 4'd0, 16'd0, 32'd32);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd24, 32'd0);        p = p + 1; // word 3: 0000_0000_EFCD_AB89

        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_LE,      4'd7, 4'd0, 16'd0, 32'd64);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd32, 32'd0);        p = p + 1; // word 4: 0123_4567_89AB_CDEF

        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd6, 16'd0, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_END_BE,      4'd7, 4'd0, 16'd0, 32'd64);        p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd7, 16'd40, 32'd0);        p = p + 1; // word 5: EFCD_AB89_6745_2301

        // BPF_JSGE (signed >=) exhaustive sign & equality matrix in word 6 (expected mask = 0x1F)
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0, 32'd0);         p = p + 1; // bitmask R0 = 0
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd4, 4'd0, 16'd0, 32'hFFFF_FFFF); p = p + 1; // R4 = -1
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd5, 4'd0, 16'd0, 32'd0);         p = p + 1; // R5 = 0
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd8, 4'd0, 16'd0, 32'hFFFF_FFFB); p = p + 1; // R8 = -5
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd9, 4'd0, 16'd0, 32'hFFFF_FFFB); p = p + 1; // R9 = -5

        // Case 0: -1 >= 0 is FALSE -> fall through sets bit 0
        sw_prog[p] = insn(OP_JMP_JSGE_K,  4'd4, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd0, 4'd0, 16'd0, 32'h01);        p = p + 1;
        // Case 1: 0 >= -1 is TRUE -> branch taken skips JA -> sets bit 1
        sw_prog[p] = insn(OP_JMP_JSGE_X,  4'd5, 4'd4, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd0, 4'd0, 16'd0, 32'h02);        p = p + 1;
        // Case 2: -5 >= -5 is TRUE -> branch taken skips JA -> sets bit 2
        sw_prog[p] = insn(OP_JMP_JSGE_X,  4'd8, 4'd9, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd0, 4'd0, 16'd0, 32'h04);        p = p + 1;
        // Case 3: -5 >= -2 is FALSE -> fall through sets bit 3
        sw_prog[p] = insn(OP_JMP_JSGE_K,  4'd8, 4'd0, 16'd1, 32'hFFFF_FFFE); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd0, 4'd0, 16'd0, 32'h08);        p = p + 1;
        // Case 4: +3 >= +3 is TRUE -> branch taken skips JA -> sets bit 4
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd5, 4'd0, 16'd0, 32'd3);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JSGE_K,  4'd5, 4'd0, 16'd1, 32'd3);         p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd1, 32'd0);         p = p + 1;
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd0, 4'd0, 16'd0, 32'h10);        p = p + 1;

        sw_prog[p] = insn(OP_STX_DW,      4'd1, 4'd0, 16'd48, 32'd0);        p = p + 1; // word 6: 0x1F
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd2);        p = p + 1; // XDP_PASS
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);        p = p + 1;

        load_program(p);
        for (wi = 0; wi < 8; wi = wi + 1) rx_buf[wi] = 64'd0;
        for (bi = 0; bi < 64; bi = bi + 1) sw_pkt[bi] = 8'd0;

        send_and_recv_single(8, act_dut, cid_dut);
        sw_ebpf_run(32'd64, cid_dut, act_sw);

        if (act_dut !== XDP_PASS || act_dut !== act_sw) begin
            $display("FAIL [Phase1b]: action DUT=%0d SW=%0d", act_dut, act_sw);
            err_cnt = err_cnt + 1;
        end
        if (tx_buf[0] !== 64'h0000_0000_0000_CDEF ||
            tx_buf[1] !== 64'h0000_0000_0000_EFCD ||
            tx_buf[2] !== 64'h0000_0000_89AB_CDEF ||
            tx_buf[3] !== 64'h0000_0000_EFCD_AB89 ||
            tx_buf[4] !== 64'h0123_4567_89AB_CDEF ||
            tx_buf[5] !== 64'hEFCD_AB89_6745_2301 ||
            tx_buf[6] !== 64'h0000_0000_0000_001F) begin
            $display("FAIL [Phase1b]: BPF_END / BPF_JSGE mismatch:");
            $display("  TO_LE16=%016h TO_BE16=%016h", tx_buf[0], tx_buf[1]);
            $display("  TO_LE32=%016h TO_BE32=%016h", tx_buf[2], tx_buf[3]);
            $display("  TO_LE64=%016h TO_BE64=%016h", tx_buf[4], tx_buf[5]);
            $display("  JSGE_MASK=%016h (exp 1F)", tx_buf[6]);
            err_cnt = err_cnt + 1;
        end
        for (wi = 0; wi < 8; wi = wi + 1) begin
            exp_w = {sw_pkt[wi*8+7], sw_pkt[wi*8+6], sw_pkt[wi*8+5], sw_pkt[wi*8+4],
                     sw_pkt[wi*8+3], sw_pkt[wi*8+2], sw_pkt[wi*8+1], sw_pkt[wi*8+0]};
            if (tx_buf[wi] !== exp_w) begin
                $display("FAIL [Phase1b vs SW]: word %0d DUT=%016h SW=%016h", wi, tx_buf[wi], exp_w);
                err_cnt = err_cnt + 1;
            end
        end

        // ====================================================================
        // PHASE 2: Full 4-Way Left & Right Tree-pLRU Eviction Test (8 Colliding Keys)
        // ====================================================================
        do_reset();
        gm_reset();

        // Find 8 distinct keys hashing to the exact same (bank, set)
        target_bs = sw_hash32(32'h0A00_0001) & 32'h3FF;
        coll_keys[0] = 32'h0A00_0001;
        found_cnt = 1;
        k_cand = 32'h0A00_0002;
        while (found_cnt < 8) begin
            h_tmp = sw_hash32(k_cand);
            if ((h_tmp & 32'h3FF) == target_bs) begin
                coll_keys[found_cnt] = k_cand;
                found_cnt = found_cnt + 1;
            end
            k_cand = k_cand + 1;
        end

        // Program: pkt[0..3]=op (1=lookup,2=update,3=atomic_add), pkt[4..7]=key, pkt[8..15]=val
        // Writes R0 -> pkt[16..23], R1 -> pkt[24..31], returns XDP_PASS
        p = 0;
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd6, 4'd1, 16'd0, 32'd0); p = p + 1; // R6 = pkt
        sw_prog[p] = insn(OP_LDX_W,       4'd5, 4'd6, 16'd0, 32'd0); p = p + 1; // R5 = op
        sw_prog[p] = insn(OP_LDX_W,       4'd1, 4'd6, 16'd4, 32'd0); p = p + 1; // R1 = key
        sw_prog[p] = insn(OP_LDX_DW,      4'd2, 4'd6, 16'd8, 32'd0); p = p + 1; // R2 = val
        sw_prog[p] = insn(OP_JMP_JEQ_K,   4'd5, 4'd0, 16'd2, 32'd1); p = p + 1; // if op==1 -> pc+3
        sw_prog[p] = insn(OP_JMP_JEQ_K,   4'd5, 4'd0, 16'd3, 32'd2); p = p + 1; // if op==2 -> pc+4
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd4, 32'd0); p = p + 1; // else op==3 -> pc+5
        // pc=7: LOOKUP
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0, 32'd1); p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd3, 32'd0); p = p + 1;
        // pc=9: UPDATE
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0, 32'd2); p = p + 1;
        sw_prog[p] = insn(OP_JMP_JA,      4'd0, 4'd0, 16'd1, 32'd0); p = p + 1;
        // pc=11: ATOMIC_ADD
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0, 32'd3); p = p + 1;
        // pc=12: store R0, R1
        sw_prog[p] = insn(OP_STX_DW,      4'd6, 4'd0, 16'd16, 32'd0); p = p + 1;
        sw_prog[p] = insn(OP_STX_DW,      4'd6, 4'd1, 16'd24, 32'd0); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd2); p = p + 1;
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0); p = p + 1;
        load_program(p);

        // Execute 21-step sequence verifying ALL 4 pLRU eviction paths (right & left subtrees!):
        //   0..3:  Fill w0=K0, w1=K1, w2=K2, w3=K3 (plru: b0=0,b1=0,b2=0)
        //   4:     LOOKUP K0 (w0) -> b0=1,b1=1,b2=0 (victim=w2, right subtree b2=0)
        //   5:     UPDATE K4 -> evicts w2 (K2)! w2=K4, b0=0,b1=1,b2=1
        //   6:     LOOKUP K2 -> MISS
        //   7:     LOOKUP K1 (w1) -> b0=1,b1=0,b2=1 (victim=w3, right subtree b2=1!)
        //   8:     UPDATE K5 -> evicts w3 (K3)! w3=K5, b0=0,b1=0,b2=0
        //   9:     LOOKUP K3 -> MISS
        //  10:     LOOKUP K4 (w2) -> HIT 0x500, b0=0,b1=0,b2=1 (victim=w0, left subtree b1=0)
        //  11:     UPDATE K6 -> evicts w0 (K0)! w0=K6, b0=1,b1=1,b2=1
        //  12:     LOOKUP K0 -> MISS
        //  13:     LOOKUP K5 (w3) -> HIT 0x600, b0=0,b1=1,b2=0 (victim=w1, left subtree b1=1)
        //  14:     UPDATE K7 -> evicts w1 (K1)! w1=K7, b0=1,b1=0,b2=0
        //  15:     LOOKUP K1 -> MISS
        //  16..19: LOOKUP K4, K5, K6, K7 -> ALL HIT!
        for (k_idx = 0; k_idx < 20; k_idx = k_idx + 1) begin
            rx_buf[2] = 64'd0;
            rx_buf[3] = 64'd0;
            case (k_idx)
                0:  begin rx_buf[0] = {coll_keys[0], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0100; end
                1:  begin rx_buf[0] = {coll_keys[1], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0200; end
                2:  begin rx_buf[0] = {coll_keys[2], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0300; end
                3:  begin rx_buf[0] = {coll_keys[3], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0400; end
                4:  begin rx_buf[0] = {coll_keys[0], 32'd1}; rx_buf[1] = 64'd0;                   end
                5:  begin rx_buf[0] = {coll_keys[4], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0500; end // evicts w2 (K2)
                6:  begin rx_buf[0] = {coll_keys[2], 32'd1}; rx_buf[1] = 64'd0;                   end // K2 MISS
                7:  begin rx_buf[0] = {coll_keys[1], 32'd1}; rx_buf[1] = 64'd0;                   end // touch w1 -> b0=1,b2=1
                8:  begin rx_buf[0] = {coll_keys[5], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0600; end // evicts w3 (K3)!
                9:  begin rx_buf[0] = {coll_keys[3], 32'd1}; rx_buf[1] = 64'd0;                   end // K3 MISS
                10: begin rx_buf[0] = {coll_keys[4], 32'd1}; rx_buf[1] = 64'd0;                   end // touch w2 -> b0=0,b1=0
                11: begin rx_buf[0] = {coll_keys[6], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0700; end // evicts w0 (K0)
                12: begin rx_buf[0] = {coll_keys[0], 32'd1}; rx_buf[1] = 64'd0;                   end // K0 MISS
                13: begin rx_buf[0] = {coll_keys[5], 32'd1}; rx_buf[1] = 64'd0;                   end // touch w3 -> b0=0,b1=1
                14: begin rx_buf[0] = {coll_keys[7], 32'd2}; rx_buf[1] = 64'h0000_0000_0000_0800; end // evicts w1 (K1)
                15: begin rx_buf[0] = {coll_keys[1], 32'd1}; rx_buf[1] = 64'd0;                   end // K1 MISS
                16: begin rx_buf[0] = {coll_keys[4], 32'd1}; rx_buf[1] = 64'd0;                   end // K4 HIT 0x500
                17: begin rx_buf[0] = {coll_keys[5], 32'd1}; rx_buf[1] = 64'd0;                   end // K5 HIT 0x600
                18: begin rx_buf[0] = {coll_keys[6], 32'd1}; rx_buf[1] = 64'd0;                   end // K6 HIT 0x700
                19: begin rx_buf[0] = {coll_keys[7], 32'd1}; rx_buf[1] = 64'd0;                   end // K7 HIT 0x800
            endcase
            for (wi = 0; wi < 4; wi = wi + 1)
                for (bi = 0; bi < 8; bi = bi + 1)
                    sw_pkt[wi*8 + bi] = rx_buf[wi][bi*8 +: 8];

            send_and_recv_single(4, act_dut, cid_dut);
            sw_ebpf_run(32'd32, cid_dut, act_sw);

            exp_r0 = {sw_pkt[23], sw_pkt[22], sw_pkt[21], sw_pkt[20],
                      sw_pkt[19], sw_pkt[18], sw_pkt[17], sw_pkt[16]};
            exp_r1 = {sw_pkt[31], sw_pkt[30], sw_pkt[29], sw_pkt[28],
                      sw_pkt[27], sw_pkt[26], sw_pkt[25], sw_pkt[24]};
            if (tx_buf[2] !== exp_r0 || tx_buf[3] !== exp_r1) begin
                $display("FAIL [Phase2 step %0d]: R0 DUT=%016h SW=%016h, R1 DUT=%016h SW=%016h",
                         k_idx, tx_buf[2], exp_r0, tx_buf[3], exp_r1);
                err_cnt = err_cnt + 1;
            end
        end

        // Verify exact host map readout on all 4 ways of the colliding (bank, set)
        fb = target_bs[1:0];
        fs = target_bs[9:2];
        for (fw = 0; fw < 4; fw = fw + 1) begin
            read_map_entry(fb, fs, fw[1:0], m_ev, m_plru, m_key, m_val);
            idx = (fb * MAP_SETS + fs) * MAP_WAYS + fw;
            if (m_ev !== gm_valid[idx] || m_key !== gm_key[idx] ||
                m_val !== gm_val[idx]  || m_plru !== gm_plru[fb*MAP_SETS + fs]) begin
                $display("FAIL [Phase2 host_rd way %0d]: ev=%b/%b key=%08h/%08h val=%016h/%016h plru=%0d/%0d",
                         fw, m_ev, gm_valid[idx], m_key, gm_key[idx], m_val, gm_val[idx],
                         m_plru, gm_plru[fb*MAP_SETS + fs]);
                err_cnt = err_cnt + 1;
            end
        end

        // Verify eviction counter == 4 (all 4 ways w2, w3, w0, w1 evicted!)
        read_stat32(3'd7, stat_v);
        if (stat_v !== 32'd4) begin
            $display("FAIL [Phase2]: cnt_map_evicts=%0d expected 4", stat_v);
            err_cnt = err_cnt + 1;
        end

        // ====================================================================
        // PHASE 3: Real eBPF XDP DDoS / Firewall / Flow-Accounting / Header-
        //          Rewrite Program — 48 Concurrent Packets Across All 16 Cores
        // ====================================================================
        do_reset();
        gm_reset();

        // First install dynamic firewall blocklist entry in the shared 4-bank BPF
        // Hash Map via a 1-packet control-plane MAP_UPDATE:
        //   key = (0x630200C0 ^ 0x5A5A0000) [tagged blocklist namespace for 192.0.2.99]
        //   val = 1
        p = 0;
        sw_prog[p] = insn(OP_LDX_W,       4'd1, 4'd1, 16'd0, 32'd0); p = p + 1;
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd2, 4'd0, 16'd0, 32'd1); p = p + 1;
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0, 32'd2); p = p + 1; // MAP_UPDATE
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0, 32'd2); p = p + 1; // XDP_PASS
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0, 32'd0); p = p + 1;
        load_program(p);
        rx_buf[0] = {32'd0, 32'h6302_00C0 ^ 32'h5A5A_0000};
        send_and_recv_single(1, act_dut, cid_dut);

        // Now load the real 49-instruction Linux eBPF XDP Program (uses BOTH
        // HELPER_MAP_LOOKUP for dynamic blocklist AND HELPER_MAP_ATOMIC_ADD
        // for concurrent cross-core flow accounting & rate-limiting!):
        //   0: R6 = R1 (pkt base)
        //   1: R7 = R2 (pkt len bytes)
        //   2: if R7 < 42 -> ABORT (pc 47)
        //   3: R3 = *(u16*)(R6 + 12) (EtherType)
        //   4: if R3 != 0x0008 (IPv4) -> PASS (pc 45)
        //   5: R8 = *(u32*)(R6 + 26) (IPv4 src_ip, 2B aligned)
        //   6: R9 = *(u32*)(R6 + 30) (IPv4 dst_ip, crosses 8B word boundary!)
        //   7: R1 = R8
        //   8: R1 ^= 0x5A5A0000       (blocklist map namespace key)
        //   9: CALL HELPER_MAP_LOOKUP (imm=1) -> R1=found, R0=val
        //  10: if R1 != 0 -> DROP (pc 43) [Dynamic BPF Map Firewall Blocklist!]
        //  11: R1 = R8 (flow key = src_ip)
        //  12: R2 = R7 << 32 (byte count in hi32)
        //  13: R2 |= 1       (pkt count = 1 in lo32)
        //  14: CALL HELPER_MAP_ATOMIC_ADD (imm=3) -> R0 = {total_bytes, total_pkts}
        //  15: R4 = (u32)R0  (ALU32 MOV -> atomic packet count)
        //  16: if R4 > 4     -> DROP (pc 43)  [DDoS rate limit: max 4 pkts/flow!]
        //  17: R3 = *(u8*)(R6 + 22) (IPv4 TTL)
        //  18: if R3 <= 1    -> DROP (pc 43)  [Expired TTL]
        //  19: R3 -= 1
        //  20: *(u8*)(R6 + 22) = R3           [Header Rewrite: TTL--]
        //  21: *(u16*)(R6 + 24) = 0           [Zero IPv4 checksum]
        //  22: *(u64*)(R10 - 8) = R9          [Stack spill dst_ip]
        //  23: R1 = 0                         [IPv4 checksum 32-bit accumulator]
        //  24: R4 = 14                        [Offset = 14]
        //  25: R5 = R6 + R4                   [Loop head]
        //  26: R5 += R4 (split: 25=MOV, 26=ADD)
        //  27: R2 = *(u16*)(R5 + 0)
        //  28: R1 += R2
        //  29: R4 += 2
        //  30: if R4 < 34 -> goto pc 25
        //  31: CALL HELPER_CSUM_FOLD (imm=4)
        //  32: *(u16*)(R6 + 24) = R0
        //  33: R9 = *(u64*)(R10 - 8)
        //  34: R3 = *(u8*)(R6 + 23)
        //  35: if R3 != 17 -> TX (pc 40)
        //  36: R4 = *(u16*)(R6 + 36)
        //  37: if R4 != 0x2823 -> TX (pc 40)
        //  38: R0 = 4 (XDP_REDIRECT)
        //  39: EXIT
        //  40: R0 = 3 (XDP_TX)
        //  41: EXIT
        //  42: R0 = 1 (XDP_DROP)
        //  43: EXIT
        //  44: R0 = 2 (XDP_PASS)
        //  45: EXIT
        //  46: R0 = 0 (XDP_ABORTED)
        //  47: EXIT

        p = 0;
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd6, 4'd1, 16'd0,  32'd0);          p = p + 1; // 0
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd7, 4'd2, 16'd0,  32'd0);          p = p + 1; // 1
        sw_prog[p] = insn(OP_JMP_JLT_K,   4'd7, 4'd0, 16'd44, 32'd42);         p = p + 1; // 2 -> 2+1+44 = 47? wait below
        sw_prog[p] = insn(OP_LDX_H,       4'd3, 4'd6, 16'd12, 32'd0);          p = p + 1; // 3
        sw_prog[p] = insn(OP_JMP_JNE_K,   4'd3, 4'd0, 16'd40, 32'h0000_0008);  p = p + 1; // 4 -> 45
        sw_prog[p] = insn(OP_LDX_W,       4'd8, 4'd6, 16'd26, 32'd0);          p = p + 1; // 5
        sw_prog[p] = insn(OP_LDX_W,       4'd9, 4'd6, 16'd30, 32'd0);          p = p + 1; // 6
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd1, 4'd8, 16'd0,  32'd0);          p = p + 1; // 7
        sw_prog[p] = insn(OP_ALU64_XOR_K, 4'd1, 4'd0, 16'd0,  32'h5A5A_0000);  p = p + 1; // 8
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0,  32'd1);          p = p + 1; // 9 MAP_LOOKUP
        sw_prog[p] = insn(OP_JMP_JNE_K,   4'd1, 4'd0, 16'd32, 32'd0);          p = p + 1; // 10 -> 43 (DROP)
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd1, 4'd8, 16'd0,  32'd0);          p = p + 1; // 11
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd2, 4'd7, 16'd0,  32'd0);          p = p + 1; // 12
        sw_prog[p] = insn(OP_ALU64_LSH_K, 4'd2, 4'd0, 16'd0,  32'd32);         p = p + 1; // 13
        sw_prog[p] = insn(OP_ALU64_OR_K,  4'd2, 4'd0, 16'd0,  32'd1);          p = p + 1; // 14
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0,  32'd3);          p = p + 1; // 15 ATOMIC_ADD
        sw_prog[p] = insn(OP_ALU32_MOV_X, 4'd4, 4'd0, 16'd0,  32'd0);          p = p + 1; // 16
        sw_prog[p] = insn(OP_JMP_JGT_K,   4'd4, 4'd0, 16'd25, 32'd4);          p = p + 1; // 17 -> 43 (DROP)
        sw_prog[p] = insn(OP_LDX_B,       4'd3, 4'd6, 16'd22, 32'd0);          p = p + 1; // 18
        sw_prog[p] = insn(OP_JMP_JLE_K,   4'd3, 4'd0, 16'd23, 32'd1);          p = p + 1; // 19 -> 43 (DROP)
        sw_prog[p] = insn(OP_ALU64_SUB_K, 4'd3, 4'd0, 16'd0,  32'd1);          p = p + 1; // 20
        sw_prog[p] = insn(OP_STX_B,       4'd6, 4'd3, 16'd22, 32'd0);          p = p + 1; // 21
        sw_prog[p] = insn(OP_ST_H,        4'd6, 4'd0, 16'd24, 32'd0);          p = p + 1; // 22
        sw_prog[p] = insn(OP_STX_DW,      4'd10,4'd9, 16'hFFF8, 32'd0);        p = p + 1; // 23
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd1, 4'd0, 16'd0,  32'd0);          p = p + 1; // 24
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd4, 4'd0, 16'd0,  32'd14);         p = p + 1; // 25
        sw_prog[p] = insn(OP_ALU64_MOV_X, 4'd5, 4'd6, 16'd0,  32'd0);          p = p + 1; // 26 loop head
        sw_prog[p] = insn(OP_ALU64_ADD_X, 4'd5, 4'd4, 16'd0,  32'd0);          p = p + 1; // 27
        sw_prog[p] = insn(OP_LDX_H,       4'd2, 4'd5, 16'd0,  32'd0);          p = p + 1; // 28
        sw_prog[p] = insn(OP_ALU64_ADD_X, 4'd1, 4'd2, 16'd0,  32'd0);          p = p + 1; // 29
        sw_prog[p] = insn(OP_ALU64_ADD_K, 4'd4, 4'd0, 16'd0,  32'd2);          p = p + 1; // 30
        sw_prog[p] = insn(OP_JMP_JLT_K,   4'd4, 4'd0, 16'hFFFA, 32'd34);       p = p + 1; // 31 -> 31+1-6 = 26
        sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0,  32'd4);          p = p + 1; // 32 CSUM_FOLD
        sw_prog[p] = insn(OP_STX_H,       4'd6, 4'd0, 16'd24, 32'd0);          p = p + 1; // 33
        sw_prog[p] = insn(OP_LDX_DW,      4'd9, 4'd10,16'hFFF8, 32'd0);        p = p + 1; // 34
        sw_prog[p] = insn(OP_LDX_B,       4'd3, 4'd6, 16'd23, 32'd0);          p = p + 1; // 35
        sw_prog[p] = insn(OP_JMP_JNE_K,   4'd3, 4'd0, 16'd4,  32'd17);         p = p + 1; // 36 -> 41 (TX)
        sw_prog[p] = insn(OP_LDX_H,       4'd4, 4'd6, 16'd36, 32'd0);          p = p + 1; // 37
        sw_prog[p] = insn(OP_JMP_JNE_K,   4'd4, 4'd0, 16'd2,  32'h0000_2823);  p = p + 1; // 38 -> 41 (TX)
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd4);          p = p + 1; // 39 REDIRECT
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 40
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd3);          p = p + 1; // 41 TX
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 42
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd1);          p = p + 1; // 43 DROP
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 44
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd2);          p = p + 1; // 45 PASS
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 46
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 47 ABORTED
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0,  32'd0);          p = p + 1; // 48

        load_program(p);

        // Build 48 diverse packets:
        //   0..11:  12 colliding burst packets from 10.1.2.3 (expect 4 TX + 8 DROP)
        //   12..19:  8 colliding burst packets from 10.1.2.4 (expect 4 TX + 4 DROP)
        //   20..23:  4 blocked IP packets from 192.0.2.99    (expect 4 DROP, not inserted in map)
        //   24..27:  4 non-IPv4 ARP packets (0x0806)         (expect 4 PASS)
        //   28..31:  4 expired TTL=1 packets from 10.2.0.1..4(expect 4 DROP, inserted in map)
        //   32..35:  4 UDP port 9000 packets from 10.3.0.1..4(expect 4 REDIRECT + TTL-1 + csum)
        //   36..47: 12 normal distinct IPv4 packets 10.4.0.1..12 (expect 12 TX + TTL-1 + csum)
        // Interleave them so colliding bursts hit many cores simultaneously!
        for (idx = 0; idx < 48; idx = idx + 1) begin
            if (idx < 12) begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd64;
                p3_proto[idx]  = 8'd17;
                p3_src_ip[idx] = 32'h0A01_0203; // 10.1.2.3
                p3_dport[idx]  = 16'd8080;
            end else if (idx < 20) begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd32;
                p3_proto[idx]  = 8'd6;
                p3_src_ip[idx] = 32'h0A01_0204; // 10.1.2.4
                p3_dport[idx]  = 16'd443;
            end else if (idx < 24) begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd64;
                p3_proto[idx]  = 8'd17;
                p3_src_ip[idx] = 32'hC000_0263; // 192.0.2.99 (blocked!)
                p3_dport[idx]  = 16'd53;
            end else if (idx < 28) begin
                p3_eth[idx]    = 16'h0806; // ARP
                p3_ttl[idx]    = 8'd64;
                p3_proto[idx]  = 8'd0;
                p3_src_ip[idx] = 32'h0A09_0000 + idx;
                p3_dport[idx]  = 16'd0;
            end else if (idx < 32) begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd1; // TTL expired!
                p3_proto[idx]  = 8'd17;
                p3_src_ip[idx] = 32'h0A02_0001 + (idx - 28);
                p3_dport[idx]  = 16'd80;
            end else if (idx < 36) begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd48;
                p3_proto[idx]  = 8'd17;
                p3_src_ip[idx] = 32'h0A03_0001 + (idx - 32);
                p3_dport[idx]  = 16'd9000; // Redirect port!
            end else begin
                p3_eth[idx]    = 16'h0800;
                p3_ttl[idx]    = 8'd64;
                p3_proto[idx]  = 8'd6;
                p3_src_ip[idx] = 32'h0A04_0001 + (idx - 36);
                p3_dport[idx]  = 16'd80;
            end

            build_eth_ipv4_pkt(p3_eth[idx], p3_ttl[idx], p3_proto[idx],
                               p3_src_ip[idx], 32'hAC10_0001 + idx, p3_dport[idx], idx);
            for (wi = 0; wi < 8; wi = wi + 1)
                p3_in_pkts[idx][wi] = rx_buf[wi];
        end

        // Stream all 48 packets concurrently while simultaneously draining TX
        // with pseudo-random backpressure so all 16 cores stay heavily loaded!
        rx_pkt_idx     = 0;
        rx_beat_idx    = 0;
        tx_pkt_idx     = 0;
        tx_beat_idx    = 0;
        core_used_mask = 16'd0;
        lfsr           = 16'hACE1;
        cyc            = 0;

        while ((tx_pkt_idx < 48) && (cyc < 20000)) begin
            @(negedge clk);
            // Drive RX if packets remain
            if (rx_pkt_idx < 48) begin
                rx_tvalid = 1'b1;
                rx_tdata  = p3_in_pkts[rx_pkt_idx][rx_beat_idx];
                rx_tlast  = (rx_beat_idx == 7);
            end else begin
                rx_tvalid = 1'b0;
                rx_tlast  = 1'b0;
            end

            // Randomized TX backpressure (~75% ready) to keep cores busy concurrently
            lfsr      = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
            tx_tready = (lfsr[1:0] != 2'b00);

            @(posedge clk);
            cyc = cyc + 1;

            if (rx_tvalid && rx_tready) begin
                if (rx_beat_idx == 7) begin
                    rx_beat_idx = 0;
                    rx_pkt_idx  = rx_pkt_idx + 1;
                end else begin
                    rx_beat_idx = rx_beat_idx + 1;
                end
            end

            if (tx_tvalid && tx_tready) begin
                p3_out_pkts[tx_pkt_idx][tx_beat_idx] = tx_tdata;
                p3_out_act[tx_pkt_idx]               = tx_xdp_action;
                p3_out_cid[tx_pkt_idx]               = tx_core_id;
                core_used_mask[tx_core_id]           = 1'b1;
                if (tx_tlast) begin
                    if (tx_beat_idx != 7) begin
                        $display("FAIL [Phase3]: pkt %0d unexpected tlast at beat %0d",
                                 tx_pkt_idx, tx_beat_idx);
                        err_cnt = err_cnt + 1;
                    end
                    tx_beat_idx = 0;
                    tx_pkt_idx  = tx_pkt_idx + 1;
                end else begin
                    tx_beat_idx = tx_beat_idx + 1;
                end
            end
        end

        @(negedge clk);
        rx_tvalid = 1'b0;
        rx_tlast  = 1'b0;
        tx_tready = 1'b1;

        if (tx_pkt_idx != 48) begin
            $display("FAIL [Phase3]: timeout! received only %0d / 48 packets", tx_pkt_idx);
            err_cnt = err_cnt + 1;
        end

        // Verify ALL 16 cores participated concurrently!
        if (core_used_mask !== 16'hFFFF) begin
            $display("FAIL [Phase3]: expected all 16 cores used, mask=%04h", core_used_mask);
            err_cnt = err_cnt + 1;
        end

        // Verify EVERY egress packet's action, payload rewrite, and independent RFC 1071 checksum!
        c_aborted   = 0;
        c_drop      = 0;
        c_pass      = 0;
        c_tx        = 0;
        c_redir     = 0;
        burst1_tx   = 0;
        burst1_drop = 0;
        burst2_tx   = 0;
        burst2_drop = 0;

        for (idx = 0; idx < 48; idx = idx + 1) begin
            // Recover original packet index from payload bytes 48..51 (word 6, low 32b)
            tag_rec = p3_out_pkts[idx][6][31:0];
            if (tag_rec >= 48) begin
                $display("FAIL [Phase3]: corrupt pkt tag %0d at egress %0d", tag_rec, idx);
                err_cnt = err_cnt + 1;
            end else begin
                case (p3_out_act[idx])
                    XDP_ABORTED:  c_aborted = c_aborted + 1;
                    XDP_DROP:     c_drop    = c_drop + 1;
                    XDP_PASS:     c_pass    = c_pass + 1;
                    XDP_TX:       c_tx      = c_tx + 1;
                    XDP_REDIRECT: c_redir   = c_redir + 1;
                    default:      err_cnt   = err_cnt + 1;
                endcase

                // Check category-specific action
                if (tag_rec < 12) begin
                    if (p3_out_act[idx] == XDP_TX)        burst1_tx   = burst1_tx + 1;
                    else if (p3_out_act[idx] == XDP_DROP) burst1_drop = burst1_drop + 1;
                    else begin
                        $display("FAIL [Phase3]: burst1 pkt %0d unexpected act %0d", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else if (tag_rec < 20) begin
                    if (p3_out_act[idx] == XDP_TX)        burst2_tx   = burst2_tx + 1;
                    else if (p3_out_act[idx] == XDP_DROP) burst2_drop = burst2_drop + 1;
                    else begin
                        $display("FAIL [Phase3]: burst2 pkt %0d unexpected act %0d", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else if (tag_rec < 24) begin
                    if (p3_out_act[idx] != XDP_DROP) begin
                        $display("FAIL [Phase3]: blocked pkt %0d act=%0d exp DROP", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else if (tag_rec < 28) begin
                    if (p3_out_act[idx] != XDP_PASS) begin
                        $display("FAIL [Phase3]: ARP pkt %0d act=%0d exp PASS", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else if (tag_rec < 32) begin
                    if (p3_out_act[idx] != XDP_DROP) begin
                        $display("FAIL [Phase3]: TTL=1 pkt %0d act=%0d exp DROP", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else if (tag_rec < 36) begin
                    if (p3_out_act[idx] != XDP_REDIRECT) begin
                        $display("FAIL [Phase3]: UDP9000 pkt %0d act=%0d exp REDIRECT", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end else begin
                    if (p3_out_act[idx] != XDP_TX) begin
                        $display("FAIL [Phase3]: normal pkt %0d act=%0d exp TX", tag_rec, p3_out_act[idx]);
                        err_cnt = err_cnt + 1;
                    end
                end

                // Payload verification:
                // - For DROP/PASS: payload must be 100% identical to input
                // - For TX/REDIRECT: TTL byte 22 must be TTL-1, IPv4 checksum must fold to 0xFFFF,
                //   and all other 61 bytes must match input identically!
                if (p3_out_act[idx] == XDP_TX || p3_out_act[idx] == XDP_REDIRECT) begin
                    // Check words 0, 1, 4, 5, 6, 7 unchanged
                    if (p3_out_pkts[idx][0] !== p3_in_pkts[tag_rec][0] ||
                        p3_out_pkts[idx][1] !== p3_in_pkts[tag_rec][1] ||
                        p3_out_pkts[idx][4] !== p3_in_pkts[tag_rec][4] ||
                        p3_out_pkts[idx][5] !== p3_in_pkts[tag_rec][5] ||
                        p3_out_pkts[idx][6] !== p3_in_pkts[tag_rec][6] ||
                        p3_out_pkts[idx][7] !== p3_in_pkts[tag_rec][7]) begin
                        $display("FAIL [Phase3]: rewritten pkt %0d corrupted non-IPv4 words", tag_rec);
                        err_cnt = err_cnt + 1;
                    end
                    // Check TTL decremented by 1 (byte 22 = word 2, bits [55:48])
                    if (p3_out_pkts[idx][2][55:48] !== (p3_ttl[tag_rec] - 8'd1)) begin
                        $display("FAIL [Phase3]: pkt %0d TTL=%0d exp=%0d",
                                 tag_rec, p3_out_pkts[idx][2][55:48], p3_ttl[tag_rec] - 8'd1);
                        err_cnt = err_cnt + 1;
                    end
                    // Check independent RFC 1071 big-endian IPv4 header checksum == 16'hFFFF
                    chk_hdr[15:0]    = p3_out_pkts[idx][1][63:48]; // bytes 14..15
                    chk_hdr[79:16]   = p3_out_pkts[idx][2][63:0];  // bytes 16..23
                    chk_hdr[143:80]  = p3_out_pkts[idx][3][63:0];  // bytes 24..31
                    chk_hdr[159:144] = p3_out_pkts[idx][4][15:0];  // bytes 32..33
                    chk_sum = verify_ipv4_csum(chk_hdr);
                    if (chk_sum !== 16'hFFFF) begin
                        $display("FAIL [Phase3]: pkt %0d invalid IPv4 checksum fold=%04h", tag_rec, chk_sum);
                        err_cnt = err_cnt + 1;
                    end
                end else begin
                    for (wi = 0; wi < 8; wi = wi + 1) begin
                        if (p3_out_pkts[idx][wi] !== p3_in_pkts[tag_rec][wi]) begin
                            $display("FAIL [Phase3]: drop/pass pkt %0d word %0d modified", tag_rec, wi);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
        end

        // Verify exact atomic rate-limiting counts on colliding flows!
        if (burst1_tx != 4 || burst1_drop != 8) begin
            $display("FAIL [Phase3]: burst1 (12 pkts) got TX=%0d DROP=%0d (exp 4/8)",
                     burst1_tx, burst1_drop);
            err_cnt = err_cnt + 1;
        end
        if (burst2_tx != 4 || burst2_drop != 4) begin
            $display("FAIL [Phase3]: burst2 (8 pkts) got TX=%0d DROP=%0d (exp 4/4)",
                     burst2_tx, burst2_drop);
            err_cnt = err_cnt + 1;
        end

        // Verify exact global telemetry counters via host stat readout port!
        // Note: 1 setup packet (XDP_PASS) installed the dynamic blocklist entry before the 48 packets!
        read_stat32(3'd0, stat_v);
        if (stat_v !== 32'd0)  begin $display("FAIL: cnt_aborted=%0d exp 0", stat_v); err_cnt = err_cnt + 1; end
        read_stat32(3'd1, stat_v);
        if (stat_v !== 32'd20) begin $display("FAIL: cnt_drop=%0d exp 20", stat_v); err_cnt = err_cnt + 1; end
        read_stat32(3'd2, stat_v);
        if (stat_v !== 32'd5)  begin $display("FAIL: cnt_pass=%0d exp 5", stat_v); err_cnt = err_cnt + 1; end
        read_stat32(3'd3, stat_v);
        if (stat_v !== 32'd20) begin $display("FAIL: cnt_tx=%0d exp 20", stat_v); err_cnt = err_cnt + 1; end
        read_stat32(3'd4, stat_v);
        if (stat_v !== 32'd4)  begin $display("FAIL: cnt_redirect=%0d exp 4", stat_v); err_cnt = err_cnt + 1; end

        // Verify exact final shared BPF Hash Map entries via host readout port!
        // Flow 1: 10.1.2.3 (12 packets x 64 bytes = 768 bytes) -> val = {32'd768, 32'd12}
        // Flow 2: 10.1.2.4 ( 8 packets x 64 bytes = 512 bytes) -> val = {32'd512, 32'd8}
        // Plus all 20 single-packet flows (10.2.0.1..4, 10.3.0.1..4, 10.4.0.1..12) -> {32'd64, 32'd1}
        for (idx = 0; idx < 22; idx = idx + 1) begin
            if (idx == 0)      begin flow_ip_be = 32'h0A01_0203; exp_w = {32'd768, 32'd12}; end
            else if (idx == 1) begin flow_ip_be = 32'h0A01_0204; exp_w = {32'd512, 32'd8};  end
            else if (idx < 6)  begin flow_ip_be = 32'h0A02_0001 + (idx - 2);  exp_w = {32'd64, 32'd1}; end
            else if (idx < 10) begin flow_ip_be = 32'h0A03_0001 + (idx - 6);  exp_w = {32'd64, 32'd1}; end
            else               begin flow_ip_be = 32'h0A04_0001 + (idx - 10); exp_w = {32'd64, 32'd1}; end

            // Note: LDX_W reads IPv4 src_ip in little-endian word order
            flow_ip_le = {flow_ip_be[7:0], flow_ip_be[15:8], flow_ip_be[23:16], flow_ip_be[31:24]};
            fh = sw_hash32(flow_ip_le);
            fb = fh[1:0];
            fs = fh[9:2];
            found_in_hw = 1'b0;
            for (fw = 0; fw < 4; fw = fw + 1) begin
                read_map_entry(fb, fs, fw[1:0], m_ev, m_plru, m_key, m_val);
                if (m_ev && m_key == flow_ip_le) begin
                    found_in_hw = 1'b1;
                    if (m_val !== exp_w) begin
                        $display("FAIL [Phase3 map flow %0d key=%08h]: val=%016h exp=%016h",
                                 idx, flow_ip_le, m_val, exp_w);
                        err_cnt = err_cnt + 1;
                    end
                end
            end
            if (!found_in_hw) begin
                $display("FAIL [Phase3 map flow %0d key=%08h]: missing from bank %0d set %0d",
                         idx, flow_ip_le, fb, fs);
                err_cnt = err_cnt + 1;
            end
        end

        // ====================================================================
        // PHASE 4: Unsupported / Illegal Opcode Fault Tests (-> XDP_ABORTED)
        // ====================================================================
        do_reset();
        for (k_idx = 0; k_idx < 7; k_idx = k_idx + 1) begin
            p = 0;
            sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd4, 4'd0, 16'd0, 32'h0000_0042); p = p + 1;
            case (k_idx)
                0: sw_prog[p] = insn(OP_ALU64_DIV_K, 4'd4, 4'd0, 16'd0, 32'd2);  // DIV
                1: sw_prog[p] = insn(OP_ALU32_MOD_K, 4'd4, 4'd0, 16'd0, 32'd3);  // MOD
                2: sw_prog[p] = insn(OP_JMP32_JEQ_K, 4'd4, 4'd0, 16'd0, 32'd66); // JMP32
                3: sw_prog[p] = insn(OP_LD_IMM64,    4'd4, 4'd0, 16'd0, 32'h1234); // LD_IMM64
                4: sw_prog[p] = insn(OP_STX_ATOMIC,  4'd1, 4'd4, 16'd0, 32'd0);  // BPF_ATOMIC
                5: sw_prog[p] = insn(OP_END_BE,      4'd4, 4'd0, 16'd0, 32'd24); // invalid BPF_END width
                6: sw_prog[p] = insn(OP_JMP_CALL,    4'd0, 4'd0, 16'd0, 32'd99); // unknown helper
            endcase
            p = p + 1;
            // If core silently ignored the illegal opcode, it would reach XDP_PASS below!
            sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0, 32'd2); p = p + 1;
            sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0, 32'd0); p = p + 1;
            load_program(p);

            rx_buf[0] = 64'hDEAD_BEEF_CAFE_BABE;
            send_and_recv_single(1, act_dut, cid_dut);
            if (act_dut !== XDP_ABORTED) begin
                $display("FAIL [Phase4 illegal case %0d]: got action=%0d expected XDP_ABORTED (0)",
                         k_idx, act_dut);
                err_cnt = err_cnt + 1;
            end
            if (tx_buf[0] !== 64'hDEAD_BEEF_CAFE_BABE) begin
                $display("FAIL [Phase4 illegal case %0d]: packet modified on fault: %016h",
                         k_idx, tx_buf[0]);
                err_cnt = err_cnt + 1;
            end
        end

        // Verify cnt_aborted == 7 and core recovers cleanly for a subsequent valid XDP_PASS packet
        read_stat32(3'd0, stat_v);
        if (stat_v !== 32'd7) begin
            $display("FAIL [Phase4]: cnt_aborted=%0d expected 7", stat_v);
            err_cnt = err_cnt + 1;
        end
        p = 0;
        sw_prog[p] = insn(OP_ALU64_MOV_K, 4'd0, 4'd0, 16'd0, 32'd2); p = p + 1;
        sw_prog[p] = insn(OP_JMP_EXIT,    4'd0, 4'd0, 16'd0, 32'd0); p = p + 1;
        load_program(p);
        rx_buf[0] = 64'h0123_4567_89AB_CDEF;
        send_and_recv_single(1, act_dut, cid_dut);
        if (act_dut !== XDP_PASS) begin
            $display("FAIL [Phase4 recovery]: got action=%0d expected XDP_PASS (2)", act_dut);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL: %0d errors", err_cnt);
        $finish;
    end

endmodule
