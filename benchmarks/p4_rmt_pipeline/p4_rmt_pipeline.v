// ============================================================================
// P4 RMT (Reconfigurable Match-Action Table) Programmable Switch Pipeline
// Based on Bosshart et al., "Forwarding Metamorphosis: Fast Programmable
// Match-Action Processing in Hardware for SDN", ACM SIGCOMM 2013.
//
// Pure Verilog-2005, portable behavioral RTL, synchronous BRAMs, shallow LUT depth.
// 10-Stage Heterogeneous Switch Pipeline:
//   Stage 0    : Wire-speed 64-bit AXI-Stream Parser (Eth/VLAN/IPv4/TCP/UDP/VXLAN)
//   Stages 1..8: N_STAGES=8 Cascaded Reconfigurable Match-Action Stages
//                - Programmable 4x 16:1 PHV Key-Extract Crossbar + 128b Mask
//                - Parallel 2-Way Exact-Match Cuckoo Hash BRAM (512x2 sets/stage)
//                - Parallel 64-Entry 128-bit Ternary TCAM + 2-Stage Priority Enc
//                - 16-Slot Parallel 32-bit VLIW Action ALU + Action-Data BRAM
//                - Stateful RFC 2698 trTCM Meter + Per-Flow Pkt/Byte Counters
//   Stage 9    : RFC 1071 IPv4 Header Checksum Recalculator + Deparser +
//                Cut-Through Payload Delay FIFO BRAM
// ============================================================================

`timescale 1ns/1ps

// ----------------------------------------------------------------------------
// Synchronous BRAM FIFO with 4-entry FWFT register prefetch (zero-bubble)
// ----------------------------------------------------------------------------
module p4_rmt_sync_fifo_fwft #(
    parameter WIDTH      = 65,
    parameter DEPTH      = 2048,
    parameter ADDR_BITS  = 11
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 wr_en,
    input  wire [WIDTH-1:0]     wr_data,
    output wire                 full,
    output wire [ADDR_BITS:0]   free_space,
    input  wire                 rd_en,
    output wire [WIDTH-1:0]     rd_data,
    output wire                 empty
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [ADDR_BITS-1:0] wptr, rptr;
    reg [ADDR_BITS:0]   bram_cnt;
    reg                 bram_rd_v;
    reg [WIDTH-1:0]     bram_rdata;

    // 4-entry register prefetch/skid buffer (explicit regs, zero RAM inference)
    reg [WIDTH-1:0] skid0, skid1, skid2, skid3;
    reg [1:0]       skid_wptr, skid_rptr;
    reg [2:0]       skid_cnt;

    localparam [ADDR_BITS:0] DEPTH_U = DEPTH;
    wire [ADDR_BITS:0] total_used = bram_cnt + {{(ADDR_BITS-2){1'b0}}, skid_cnt} + {{ADDR_BITS{1'b0}}, bram_rd_v};
    assign full       = (bram_cnt >= (DEPTH_U - {{(ADDR_BITS-1){1'b0}}, 2'd2}));
    assign free_space = (total_used >= DEPTH_U) ? {(ADDR_BITS+1){1'b0}} : (DEPTH_U - total_used);
    assign empty      = (skid_cnt == 3'd0);

    reg [WIDTH-1:0] skid_dout;
    always @(*) begin
        case (skid_rptr)
            2'd0: skid_dout = skid0;
            2'd1: skid_dout = skid1;
            2'd2: skid_dout = skid2;
            default: skid_dout = skid3;
        endcase
    end
    assign rd_data = skid_dout;

    wire do_wr      = wr_en && !full;
    wire do_rd      = rd_en && !empty;
    wire [2:0] skid_inflight = skid_cnt + {2'd0, bram_rd_v};
    wire do_bram_rd = (bram_cnt != {(ADDR_BITS+1){1'b0}}) && (skid_inflight < 3'd3);

    // Synchronous BRAM write + read
    always @(posedge clk) begin
        if (do_wr) begin
            mem[wptr] <= wr_data;
        end
        if (do_bram_rd) begin
            bram_rdata <= mem[rptr];
        end
    end

    // Control + prefetch registers
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr      <= {ADDR_BITS{1'b0}};
            rptr      <= {ADDR_BITS{1'b0}};
            bram_cnt  <= {(ADDR_BITS+1){1'b0}};
            bram_rd_v <= 1'b0;
            skid_wptr <= 2'd0;
            skid_rptr <= 2'd0;
            skid_cnt  <= 3'd0;
            skid0     <= {WIDTH{1'b0}};
            skid1     <= {WIDTH{1'b0}};
            skid2     <= {WIDTH{1'b0}};
            skid3     <= {WIDTH{1'b0}};
        end else begin
            if (do_wr)      wptr <= wptr + {{(ADDR_BITS-1){1'b0}}, 1'b1};
            if (do_bram_rd) rptr <= rptr + {{(ADDR_BITS-1){1'b0}}, 1'b1};

            case ({do_wr, do_bram_rd})
                2'b10:   bram_cnt <= bram_cnt + {{ADDR_BITS{1'b0}}, 1'b1};
                2'b01:   bram_cnt <= bram_cnt - {{ADDR_BITS{1'b0}}, 1'b1};
                default: bram_cnt <= bram_cnt;
            endcase

            bram_rd_v <= do_bram_rd;

            if (bram_rd_v) begin
                case (skid_wptr)
                    2'd0: skid0 <= bram_rdata;
                    2'd1: skid1 <= bram_rdata;
                    2'd2: skid2 <= bram_rdata;
                    default: skid3 <= bram_rdata;
                endcase
                skid_wptr <= skid_wptr + 2'd1;
            end

            if (do_rd) begin
                skid_rptr <= skid_rptr + 2'd1;
            end

            case ({bram_rd_v, do_rd})
                2'b10:   skid_cnt <= skid_cnt + 3'd1;
                2'b01:   skid_cnt <= skid_cnt - 3'd1;
                default: skid_cnt <= skid_cnt;
            endcase
        end
    end
endmodule

// ----------------------------------------------------------------------------
// 32-bit VLIW Action ALU (1 instance per PHV container, 16 parallel per stage)
// Instruction format (48 bits):
//   [47:44] op    [3:0] : Opcode (0..15)
//   [43:40] src_a [3:0] : PHV container selector A (0..15)
//   [39:36] src_b [3:0] : PHV container selector B (0..15)
//   [35:32] aux   [3:0] : Byte-enable mask (BYTE_MERGE), rot (ROTL_XOR), cond
//   [31:0]  imm   [31:0]: 32-bit immediate / bitmask
// ----------------------------------------------------------------------------
module p4_rmt_action_alu (
    input  wire [31:0] cur_val,
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    input  wire [47:0] inst,
    output reg  [31:0] result
);
    wire [3:0]  op  = inst[47:44];
    wire [3:0]  aux = inst[35:32];
    wire [31:0] imm = inst[31:0];

    wire [31:0] add_imm_r = op_a + imm;
    wire [31:0] sub_imm_r = op_a - imm;
    wire [31:0] add_phv_r = op_a + op_b;

    wire [31:0] byte_merge_r = {
        aux[3] ? imm[31:24] : op_a[31:24],
        aux[2] ? imm[23:16] : op_a[23:16],
        aux[1] ? imm[15:8]  : op_a[15:8],
        aux[0] ? imm[7:0]   : op_a[7:0]
    };

    wire [7:0] ttl_cur = op_a[31:24];
    wire [7:0] ttl_dec = (ttl_cur > 8'd1) ? (ttl_cur - 8'd1) : 8'd0;
    wire [31:0] dec_ttl_r = {ttl_dec, op_a[23:0]};

    // Conditional drop if aux[0]==1 (TTL in op_b[31:24] <= 1), else unconditional
    wire drop_cond = aux[0] ? (op_b[31:24] <= 8'd1) : 1'b1;
    wire [31:0] mark_drop_r = drop_cond ? (op_a | 32'h00000400) : op_a;

    // Even-bit barrel rotate-left (0, 2, 4, ..., 30) XOR op_b
    reg [31:0] rot_val;
    always @(*) begin
        case (aux)
            4'd0:  rot_val = op_a;
            4'd1:  rot_val = {op_a[29:0], op_a[31:30]};
            4'd2:  rot_val = {op_a[27:0], op_a[31:28]};
            4'd3:  rot_val = {op_a[25:0], op_a[31:26]};
            4'd4:  rot_val = {op_a[23:0], op_a[31:24]};
            4'd5:  rot_val = {op_a[21:0], op_a[31:22]};
            4'd6:  rot_val = {op_a[19:0], op_a[31:20]};
            4'd7:  rot_val = {op_a[17:0], op_a[31:18]};
            4'd8:  rot_val = {op_a[15:0], op_a[31:16]};
            4'd9:  rot_val = {op_a[13:0], op_a[31:14]};
            4'd10: rot_val = {op_a[11:0], op_a[31:12]};
            4'd11: rot_val = {op_a[9:0],  op_a[31:10]};
            4'd12: rot_val = {op_a[7:0],  op_a[31:8]};
            4'd13: rot_val = {op_a[5:0],  op_a[31:6]};
            4'd14: rot_val = {op_a[3:0],  op_a[31:4]};
            default: rot_val = {op_a[1:0], op_a[31:2]};
        endcase
    end

    always @(*) begin
        case (op)
            4'd0:  result = cur_val;                                         // NOP
            4'd1:  result = imm;                                             // SET_IMM
            4'd2:  result = op_a;                                            // COPY_PHV
            4'd3:  result = add_imm_r;                                       // ADD_IMM
            4'd4:  result = sub_imm_r;                                       // SUB_IMM
            4'd5:  result = add_phv_r;                                       // ADD_PHV
            4'd6:  result = op_a & imm;                                      // AND_MASK
            4'd7:  result = op_a | imm;                                      // OR_MASK
            4'd8:  result = op_a ^ imm;                                      // XOR_MASK
            4'd9:  result = byte_merge_r;                                    // BYTE_MERGE
            4'd10: result = {op_a[31:8], imm[7:0]};                          // SET_PORT
            4'd11: result = mark_drop_r;                                     // MARK_DROP
            4'd12: result = {op_a[31:24], imm[5:0], op_a[17:0]};             // SET_DSCP
            4'd13: result = dec_ttl_r;                                       // DEC_TTL
            4'd14: result = (op_a & ~op_b) | (imm & op_b);                   // BIT_DEPOSIT
            default: result = rot_val ^ op_b;                                // ROTL_XOR
        endcase
    end
endmodule

// ----------------------------------------------------------------------------
// Reconfigurable Match-Action Stage (5 cleanly pipelined substages)
// ----------------------------------------------------------------------------
module p4_rmt_stage #(
    parameter STAGE_ID     = 0,
    parameter N_PHV        = 16,
    parameter TCAM_ENTRIES = 64,
    parameter HASH_SETS    = 512,
    parameter HASH_BITS    = 9,
    parameter METER_FLOWS  = 256,
    parameter METER_BITS   = 8
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire [15:0]            global_tick,

    // Packet PHV stream in/out
    input  wire                   in_valid,
    input  wire [N_PHV*32-1:0]    in_phv,
    output reg                    out_valid,
    output reg  [N_PHV*32-1:0]    out_phv,

    // Stage config & telemetry bus
    input  wire                   cfg_we,
    input  wire [2:0]             cfg_target,
    input  wire [8:0]             cfg_addr,
    input  wire [15:0]            cfg_wdata,
    input  wire                   telem_re,
    input  wire [METER_BITS-1:0]  telem_flow,
    output wire [71:0]            telem_cnt_rdata,
    output wire [63:0]            telem_meter_rdata
);
    localparam N_GRPS = TCAM_ENTRIES / 8;

    // ------------------------------------------------------------------------
    // Stage Configuration Registers & 256-bit Staging Buffer
    // ------------------------------------------------------------------------
    reg         stage_en;
    reg         hash_over_tcam;
    reg         drop_bypass;
    reg         meter_use_phv_flow;
    reg [6:0]   default_act_ptr;
    reg [3:0]   key_sel0, key_sel1, key_sel2, key_sel3;
    reg [127:0] key_mask;
    reg [255:0] stg_buf;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stage_en           <= 1'b0;
            hash_over_tcam     <= 1'b1;
            drop_bypass        <= 1'b1;
            meter_use_phv_flow <= 1'b0;
            default_act_ptr    <= 7'd0;
            key_sel0           <= 4'd0;
            key_sel1           <= 4'd1;
            key_sel2           <= 4'd2;
            key_sel3           <= 4'd3;
            key_mask           <= {128{1'b1}};
            stg_buf            <= 256'd0;
        end else if (cfg_we && (cfg_target == 3'd0)) begin
            if (cfg_addr == 9'd0) begin
                stage_en           <= cfg_wdata[0];
                hash_over_tcam     <= cfg_wdata[1];
                drop_bypass        <= cfg_wdata[2];
                meter_use_phv_flow <= cfg_wdata[3];
                default_act_ptr    <= cfg_wdata[10:4];
            end else if (cfg_addr == 9'd1) begin
                key_sel0 <= cfg_wdata[3:0];
                key_sel1 <= cfg_wdata[7:4];
                key_sel2 <= cfg_wdata[11:8];
                key_sel3 <= cfg_wdata[15:12];
            end else if ((cfg_addr >= 9'd2) && (cfg_addr <= 9'd9)) begin
                case (cfg_addr[3:0] - 4'd2)
                    4'd0: key_mask[15:0]    <= cfg_wdata;
                    4'd1: key_mask[31:16]   <= cfg_wdata;
                    4'd2: key_mask[47:32]   <= cfg_wdata;
                    4'd3: key_mask[63:48]   <= cfg_wdata;
                    4'd4: key_mask[79:64]   <= cfg_wdata;
                    4'd5: key_mask[95:80]   <= cfg_wdata;
                    4'd6: key_mask[111:96]  <= cfg_wdata;
                    default: key_mask[127:112] <= cfg_wdata;
                endcase
            end else if ((cfg_addr >= 9'd16) && (cfg_addr <= 9'd31)) begin
                case (cfg_addr[3:0])
                    4'd0:  stg_buf[15:0]    <= cfg_wdata;
                    4'd1:  stg_buf[31:16]   <= cfg_wdata;
                    4'd2:  stg_buf[47:32]   <= cfg_wdata;
                    4'd3:  stg_buf[63:48]   <= cfg_wdata;
                    4'd4:  stg_buf[79:64]   <= cfg_wdata;
                    4'd5:  stg_buf[95:80]   <= cfg_wdata;
                    4'd6:  stg_buf[111:96]  <= cfg_wdata;
                    4'd7:  stg_buf[127:112] <= cfg_wdata;
                    4'd8:  stg_buf[143:128] <= cfg_wdata;
                    4'd9:  stg_buf[159:144] <= cfg_wdata;
                    4'd10: stg_buf[175:160] <= cfg_wdata;
                    4'd11: stg_buf[191:176] <= cfg_wdata;
                    4'd12: stg_buf[207:192] <= cfg_wdata;
                    4'd13: stg_buf[223:208] <= cfg_wdata;
                    4'd14: stg_buf[239:224] <= cfg_wdata;
                    default: stg_buf[255:240] <= cfg_wdata;
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // Substage 1: Programmable Key-Extract Crossbar + Mask + Dual Cuckoo Hash
    // ------------------------------------------------------------------------
    function [31:0] mux16_32;
        input [511:0] vec;
        input [3:0]   sel;
        begin
            case (sel)
                4'd0:  mux16_32 = vec[31:0];
                4'd1:  mux16_32 = vec[63:32];
                4'd2:  mux16_32 = vec[95:64];
                4'd3:  mux16_32 = vec[127:96];
                4'd4:  mux16_32 = vec[159:128];
                4'd5:  mux16_32 = vec[191:160];
                4'd6:  mux16_32 = vec[223:192];
                4'd7:  mux16_32 = vec[255:224];
                4'd8:  mux16_32 = vec[287:256];
                4'd9:  mux16_32 = vec[319:288];
                4'd10: mux16_32 = vec[351:320];
                4'd11: mux16_32 = vec[383:352];
                4'd12: mux16_32 = vec[415:384];
                4'd13: mux16_32 = vec[447:416];
                4'd14: mux16_32 = vec[479:448];
                default: mux16_32 = vec[511:480];
            endcase
        end
    endfunction

    wire [31:0] kw0 = mux16_32(in_phv, key_sel0);
    wire [31:0] kw1 = mux16_32(in_phv, key_sel1);
    wire [31:0] kw2 = mux16_32(in_phv, key_sel2);
    wire [31:0] kw3 = mux16_32(in_phv, key_sel3);
    wire [127:0] ext_key = {kw3, kw2, kw1, kw0} & key_mask;

    // Dual independent 9-bit Cuckoo hashes over 128-bit key
    wire [8:0] hc0  = ext_key[8:0];
    wire [8:0] hc1  = ext_key[17:9];
    wire [8:0] hc2  = ext_key[26:18];
    wire [8:0] hc3  = ext_key[35:27];
    wire [8:0] hc4  = ext_key[44:36];
    wire [8:0] hc5  = ext_key[53:45];
    wire [8:0] hc6  = ext_key[62:54];
    wire [8:0] hc7  = ext_key[71:63];
    wire [8:0] hc8  = ext_key[80:72];
    wire [8:0] hc9  = ext_key[89:81];
    wire [8:0] hc10 = ext_key[98:90];
    wire [8:0] hc11 = ext_key[107:99];
    wire [8:0] hc12 = ext_key[116:108];
    wire [8:0] hc13 = ext_key[125:117];
    wire [8:0] hc14 = {7'd0, ext_key[127:126]};

    wire [8:0] hash0_idx = hc0 ^ hc1 ^ hc2 ^ hc3 ^ hc4 ^ hc5 ^ hc6 ^ hc7 ^
                           hc8 ^ hc9 ^ hc10 ^ hc11 ^ hc12 ^ hc13 ^ hc14;
    wire [8:0] hash1_idx = 9'h15A ^ hc0 ^
                           {hc1[7:0],  hc1[8]}   ^ {hc2[6:0],  hc2[8:7]} ^
                           {hc3[5:0],  hc3[8:6]} ^ {hc4[4:0],  hc4[8:5]} ^
                           {hc5[3:0],  hc5[8:4]} ^ {hc6[2:0],  hc6[8:3]} ^
                           {hc7[1:0],  hc7[8:2]} ^ {hc8[0],    hc8[8:1]} ^
                           hc9 ^
                           {hc10[7:0], hc10[8]}  ^ {hc11[6:0], hc11[8:7]} ^
                           {hc12[5:0], hc12[8:6]}^ {hc13[4:0], hc13[8:5]} ^
                           {hc14[3:0], hc14[8:4]};

    reg                s1_valid;
    reg [N_PHV*32-1:0] s1_phv;
    reg [127:0]        s1_key;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_valid <= 1'b0;
            s1_phv   <= {(N_PHV*32){1'b0}};
            s1_key   <= 128'd0;
        end else begin
            s1_valid <= in_valid;
            s1_phv   <= in_phv;
            s1_key   <= ext_key;
        end
    end

    // ------------------------------------------------------------------------
    // Substage 2: 2-Way Exact-Match Hash BRAMs + 64-Entry Ternary TCAM Slice
    // ------------------------------------------------------------------------
    // Synchronous 2-way Exact-Match Hash BRAMs: {valid, act_ptr[6:0], key[127:0]}
    reg [135:0] hash_way0_mem [0:HASH_SETS-1];
    reg [135:0] hash_way1_mem [0:HASH_SETS-1];
    reg [135:0] way0_rdata, way1_rdata;

    initial begin : init_hash_mem
        integer hi;
        for (hi = 0; hi < HASH_SETS; hi = hi + 1) begin
            hash_way0_mem[hi] = 136'd0;
            hash_way1_mem[hi] = 136'd0;
        end
    end

    wire cfg_hash0_we = cfg_we && (cfg_target == 3'd2);
    wire cfg_hash1_we = cfg_we && (cfg_target == 3'd3);

    always @(posedge clk) begin
        if (cfg_hash0_we) begin
            hash_way0_mem[cfg_addr[HASH_BITS-1:0]] <= {cfg_wdata[7], cfg_wdata[6:0], stg_buf[127:0]};
        end
        if (cfg_hash1_we) begin
            hash_way1_mem[cfg_addr[HASH_BITS-1:0]] <= {cfg_wdata[7], cfg_wdata[6:0], stg_buf[127:0]};
        end
        way0_rdata <= hash_way0_mem[hash0_idx[HASH_BITS-1:0]];
        way1_rdata <= hash_way1_mem[hash1_idx[HASH_BITS-1:0]];
    end

    wire way0_hit = way0_rdata[135] && (way0_rdata[127:0] == s1_key);
    wire way1_hit = way1_rdata[135] && (way1_rdata[127:0] == s1_key);
    wire hash_hit_c = way0_hit | way1_hit;
    wire [6:0] hash_ptr_c = way0_hit ? way0_rdata[134:128] : way1_rdata[134:128];

    // 64-Entry 128-bit Ternary TCAM Slice (flat per-entry registers via generate)
    wire [TCAM_ENTRIES-1:0]   tcam_hit_vec;
    wire [TCAM_ENTRIES*7-1:0] tcam_ptr_vec;
    wire cfg_tcam_we = cfg_we && (cfg_target == 3'd1);

    genvar e;
    generate
        for (e = 0; e < TCAM_ENTRIES; e = e + 1) begin : gen_tcam_entry
            localparam [5:0] E_IDX = e;
            reg [127:0] val_r;
            reg [127:0] mask_r;
            reg [6:0]   ptr_r;
            reg         valid_r;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    val_r   <= 128'd0;
                    mask_r  <= 128'd0;
                    ptr_r   <= 7'd0;
                    valid_r <= 1'b0;
                end else if (cfg_tcam_we && (cfg_addr[5:0] == E_IDX)) begin
                    val_r   <= stg_buf[127:0];
                    mask_r  <= stg_buf[255:128];
                    ptr_r   <= cfg_wdata[6:0];
                    valid_r <= cfg_wdata[7];
                end
            end

            assign tcam_hit_vec[e] = valid_r && (((s1_key ^ val_r) & mask_r) == 128'd0);
            assign tcam_ptr_vec[e*7 +: 7] = ptr_r;
        end
    endgenerate

    // Level-1 Priority Encoder: N_GRPS=8 groups of 8 TCAM entries (lowest idx wins)
    wire [N_GRPS-1:0]   grp_hit_c;
    wire [N_GRPS*7-1:0] grp_ptr_c;

    genvar g;
    generate
        for (g = 0; g < N_GRPS; g = g + 1) begin : gen_tcam_grp
            wire [7:0] gh = tcam_hit_vec[g*8 +: 8];
            wire [6:0] gp0 = tcam_ptr_vec[(g*8+0)*7 +: 7];
            wire [6:0] gp1 = tcam_ptr_vec[(g*8+1)*7 +: 7];
            wire [6:0] gp2 = tcam_ptr_vec[(g*8+2)*7 +: 7];
            wire [6:0] gp3 = tcam_ptr_vec[(g*8+3)*7 +: 7];
            wire [6:0] gp4 = tcam_ptr_vec[(g*8+4)*7 +: 7];
            wire [6:0] gp5 = tcam_ptr_vec[(g*8+5)*7 +: 7];
            wire [6:0] gp6 = tcam_ptr_vec[(g*8+6)*7 +: 7];
            wire [6:0] gp7 = tcam_ptr_vec[(g*8+7)*7 +: 7];

            reg [6:0] win_ptr;
            always @(*) begin
                if      (gh[0]) win_ptr = gp0;
                else if (gh[1]) win_ptr = gp1;
                else if (gh[2]) win_ptr = gp2;
                else if (gh[3]) win_ptr = gp3;
                else if (gh[4]) win_ptr = gp4;
                else if (gh[5]) win_ptr = gp5;
                else if (gh[6]) win_ptr = gp6;
                else            win_ptr = gp7;
            end

            assign grp_hit_c[g] = |gh;
            assign grp_ptr_c[g*7 +: 7] = win_ptr;
        end
    endgenerate

    reg                s2_valid;
    reg [N_PHV*32-1:0] s2_phv;
    reg                s2_hash_hit;
    reg [6:0]          s2_hash_ptr;
    reg [N_GRPS-1:0]   s2_grp_hit;
    reg [N_GRPS*7-1:0] s2_grp_ptr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_valid    <= 1'b0;
            s2_phv      <= {(N_PHV*32){1'b0}};
            s2_hash_hit <= 1'b0;
            s2_hash_ptr <= 7'd0;
            s2_grp_hit  <= {N_GRPS{1'b0}};
            s2_grp_ptr  <= {(N_GRPS*7){1'b0}};
        end else begin
            s2_valid    <= s1_valid;
            s2_phv      <= s1_phv;
            s2_hash_hit <= hash_hit_c;
            s2_hash_ptr <= hash_ptr_c;
            s2_grp_hit  <= grp_hit_c;
            s2_grp_ptr  <= grp_ptr_c;
        end
    end

    // ------------------------------------------------------------------------
    // Substage 3: Level-2 8:1 Priority Encoder + Arbitration + Action BRAM Rd
    // ------------------------------------------------------------------------
    reg       tcam_hit_c;
    reg [6:0] tcam_ptr_c;
    integer gi;
    always @(*) begin
        tcam_hit_c = 1'b0;
        tcam_ptr_c = 7'd0;
        for (gi = N_GRPS - 1; gi >= 0; gi = gi - 1) begin
            if (s2_grp_hit[gi]) begin
                tcam_hit_c = 1'b1;
                tcam_ptr_c = s2_grp_ptr[gi*7 +: 7];
            end
        end
    end

    wire s2_pkt_dropped = s2_phv[15*32 + 10];
    wire stage_active   = stage_en && !(drop_bypass && s2_pkt_dropped);
    wire any_match      = stage_active && (s2_hash_hit || tcam_hit_c);

    reg [6:0] eff_act_ptr;
    always @(*) begin
        if (!stage_active) begin
            eff_act_ptr = 7'd0;
        end else if (hash_over_tcam) begin
            if (s2_hash_hit)      eff_act_ptr = s2_hash_ptr;
            else if (tcam_hit_c)  eff_act_ptr = tcam_ptr_c;
            else                  eff_act_ptr = default_act_ptr;
        end else begin
            if (tcam_hit_c)       eff_act_ptr = tcam_ptr_c;
            else if (s2_hash_hit) eff_act_ptr = s2_hash_ptr;
            else                  eff_act_ptr = default_act_ptr;
        end
    end

    // Mark stage_hit_mask[STAGE_ID] in PHV[15][24 + STAGE_ID]
    wire [N_PHV*32-1:0] s2_phv_marked;
    wire [31:0] s2_meta15 = s2_phv[15*32 +: 32];
    wire [31:0] s2_meta15_upd = any_match ? (s2_meta15 | (32'd1 << (24 + STAGE_ID))) : s2_meta15;
    assign s2_phv_marked = {s2_meta15_upd, s2_phv[15*32-1:0]};

    reg                s3_valid;
    reg [N_PHV*32-1:0] s3_phv;
    reg                s3_stage_hit;
    reg                s3_stage_active;
    reg [6:0]          s3_act_ptr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s3_valid        <= 1'b0;
            s3_phv          <= {(N_PHV*32){1'b0}};
            s3_stage_hit    <= 1'b0;
            s3_stage_active <= 1'b0;
            s3_act_ptr      <= 7'd0;
        end else begin
            s3_valid        <= s2_valid;
            s3_phv          <= s2_phv_marked;
            s3_stage_hit    <= any_match;
            s3_stage_active <= stage_active;
            s3_act_ptr      <= eff_act_ptr;
        end
    end

    // ------------------------------------------------------------------------
    // Substage 4: 16-Slot Action-Data BRAMs + 16 Parallel 32-bit VLIW ALUs
    // ------------------------------------------------------------------------
    wire [N_PHV*48-1:0] act_inst_bus;
    wire [N_PHV*32-1:0] alu_out_phv;
    wire cfg_act_we = cfg_we && (cfg_target == 3'd4);

    genvar s;
    generate
        for (s = 0; s < N_PHV; s = s + 1) begin : gen_vliw_slot
            localparam [3:0] S_IDX = s;
            reg [47:0] act_slot_mem [0:127];
            reg [47:0] act_slot_rdata;

            initial begin : init_act_slot
                integer ai;
                for (ai = 0; ai < 128; ai = ai + 1) begin
                    act_slot_mem[ai] = 48'd0;
                end
            end

            always @(posedge clk) begin
                if (cfg_act_we && (cfg_wdata[3:0] == S_IDX)) begin
                    act_slot_mem[cfg_addr[6:0]] <= stg_buf[47:0];
                end
                act_slot_rdata <= act_slot_mem[eff_act_ptr];
            end

            assign act_inst_bus[s*48 +: 48] = act_slot_rdata;

            wire [31:0] op_a_s = mux16_32(s3_phv, act_slot_rdata[43:40]);
            wire [31:0] op_b_s = mux16_32(s3_phv, act_slot_rdata[39:36]);
            wire [31:0] alu_res_s;

            p4_rmt_action_alu u_alu (
                .cur_val(s3_phv[s*32 +: 32]),
                .op_a   (op_a_s),
                .op_b   (op_b_s),
                .inst   (act_slot_rdata),
                .result (alu_res_s)
            );

            assign alu_out_phv[s*32 +: 32] = s3_stage_active ? alu_res_s : s3_phv[s*32 +: 32];
        end
    endgenerate

    wire [7:0] next_flow_id = meter_use_phv_flow ? alu_out_phv[15*32 + 16 +: 8]
                                                 : {1'b0, s3_act_ptr};
    wire [15:0] next_pkt_bytes = alu_out_phv[14*32 + 16 +: 16];

    reg                s4_valid;
    reg [N_PHV*32-1:0] s4_phv;
    reg                s4_stage_hit;
    reg                s4_stage_active;
    reg [7:0]          s4_flow_id;
    reg [15:0]         s4_pkt_bytes;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s4_valid        <= 1'b0;
            s4_phv          <= {(N_PHV*32){1'b0}};
            s4_stage_hit    <= 1'b0;
            s4_stage_active <= 1'b0;
            s4_flow_id      <= 8'd0;
            s4_pkt_bytes    <= 16'd0;
        end else begin
            s4_valid        <= s3_valid;
            s4_phv          <= alu_out_phv;
            s4_stage_hit    <= s3_stage_hit;
            s4_stage_active <= s3_stage_active;
            s4_flow_id      <= next_flow_id;
            s4_pkt_bytes    <= next_pkt_bytes;
        end
    end

    // ------------------------------------------------------------------------
    // Substage 5: Stateful RFC 2698 trTCM Meter & Per-Flow Pkt/Byte Counters
    // ------------------------------------------------------------------------
    // Meter Config BRAM (82b): {meter_en, drop_on_red, cir_rate[15:0], pir_rate[15:0], cbs[23:0], pbs[23:0]}
    // Meter State  BRAM (64b): {cir_tokens[23:0], pir_tokens[23:0], last_tick[15:0]}
    // Counter      BRAM (72b): {pkt_cnt[31:0], byte_cnt[39:0]}
    reg [81:0] meter_cfg_mem   [0:METER_FLOWS-1];
    reg [63:0] meter_state_mem [0:METER_FLOWS-1];
    reg [71:0] counter_mem     [0:METER_FLOWS-1];

    initial begin : init_meter_cnt_mem
        integer mi;
        for (mi = 0; mi < METER_FLOWS; mi = mi + 1) begin
            meter_cfg_mem[mi]   = 82'd0;
            meter_state_mem[mi] = 64'd0;
            counter_mem[mi]     = 72'd0;
        end
    end

    reg [81:0] m_cfg_rdata;
    reg [63:0] m_state_rdata;
    reg [71:0] cnt_rdata;
    reg [63:0] telem_m_rdata_r;
    reg [71:0] telem_c_rdata_r;

    assign telem_cnt_rdata   = telem_c_rdata_r;
    assign telem_meter_rdata = telem_m_rdata_r;

    // 1-cycle RMW forwarding registers for back-to-back same-flow hits
    reg        fwd_state_v;
    reg [7:0]  fwd_state_flow;
    reg [63:0] fwd_state_data;
    reg        fwd_cnt_v;
    reg [7:0]  fwd_cnt_flow;
    reg [71:0] fwd_cnt_data;

    wire [63:0] cur_m_state = (fwd_state_v && (fwd_state_flow == s4_flow_id)) ? fwd_state_data : m_state_rdata;
    wire [71:0] cur_cnt     = (fwd_cnt_v   && (fwd_cnt_flow   == s4_flow_id)) ? fwd_cnt_data   : cnt_rdata;

    wire        m_en          = m_cfg_rdata[81];
    wire        m_drop_on_red = m_cfg_rdata[80];
    wire [15:0] m_cir_rate    = m_cfg_rdata[79:64];
    wire [15:0] m_pir_rate    = m_cfg_rdata[63:48];
    wire [23:0] m_cbs         = m_cfg_rdata[47:24];
    wire [23:0] m_pbs         = m_cfg_rdata[23:0];

    wire [23:0] cur_tc        = cur_m_state[63:40];
    wire [23:0] cur_tp        = cur_m_state[39:16];
    wire [15:0] cur_last_tick = cur_m_state[15:0];

    // Elapsed ticks & exact 16x16 token-bucket refill (clamped to CBS/PBS)
    wire [15:0] dt = global_tick - cur_last_tick;
    wire [31:0] cir_refill = dt * m_cir_rate;
    wire [31:0] pir_refill = dt * m_pir_rate;

    wire [32:0] tc_sum = {9'd0, cur_tc} + {1'b0, cir_refill};
    wire [32:0] tp_sum = {9'd0, cur_tp} + {1'b0, pir_refill};

    wire [23:0] tc_refilled = (tc_sum >= {9'd0, m_cbs}) ? m_cbs : tc_sum[23:0];
    wire [23:0] tp_refilled = (tp_sum >= {9'd0, m_pbs}) ? m_pbs : tp_sum[23:0];

    // RFC 2698 Two-Rate Three-Color Marker evaluation
    wire [23:0] pkt_b24 = {8'd0, (s4_pkt_bytes == 16'd0) ? 16'd64 : s4_pkt_bytes};
    wire        meter_run = s4_valid && s4_stage_active && m_en;
    wire        tp_ge_b   = (tp_refilled >= pkt_b24);
    wire        tc_ge_b   = (tc_refilled >= pkt_b24);

    reg [1:0]  tr_color;
    reg [23:0] tc_next, tp_next;
    always @(*) begin
        if (!tp_ge_b) begin
            tr_color = 2'd2; // Red
            tp_next  = tp_refilled;
            tc_next  = tc_refilled;
        end else if (!tc_ge_b) begin
            tr_color = 2'd1; // Yellow
            tp_next  = tp_refilled - pkt_b24;
            tc_next  = tc_refilled;
        end else begin
            tr_color = 2'd0; // Green
            tp_next  = tp_refilled - pkt_b24;
            tc_next  = tc_refilled - pkt_b24;
        end
    end

    wire [1:0] prev_color  = s4_phv[15*32 + 8 +: 2];
    wire [1:0] final_color = meter_run ? ((tr_color > prev_color) ? tr_color : prev_color) : prev_color;
    wire       prev_drop   = s4_phv[15*32 + 10];
    wire       final_drop  = prev_drop || (meter_run && m_drop_on_red && (final_color == 2'd2));

    wire [63:0] next_m_state = {tc_next, tp_next, global_tick};

    // Counter update: count when packet hits this stage or runs an enabled meter
    wire        cnt_run      = s4_valid && s4_stage_active && (s4_stage_hit || m_en);
    wire [31:0] next_pkt_cnt = cur_cnt[71:40] + 32'd1;
    wire [39:0] next_byt_cnt = cur_cnt[39:0]  + {16'd0, pkt_b24};
    wire [71:0] next_cnt     = {next_pkt_cnt, next_byt_cnt};

    wire cfg_meter_we = cfg_we && (cfg_target == 3'd5);

    wire        m_state_wr_en   = cfg_meter_we || meter_run;
    wire [7:0]  m_state_wr_addr = cfg_meter_we ? cfg_addr[METER_BITS-1:0] : s4_flow_id;
    wire [63:0] m_state_wr_data = cfg_meter_we ? {stg_buf[55:32], stg_buf[79:56], global_tick} : next_m_state;

    wire        cnt_wr_en       = (cfg_meter_we && cfg_wdata[2]) || cnt_run;
    wire [7:0]  cnt_wr_addr     = (cfg_meter_we && cfg_wdata[2]) ? cfg_addr[METER_BITS-1:0] : s4_flow_id;
    wire [71:0] cnt_wr_data     = (cfg_meter_we && cfg_wdata[2]) ? 72'd0 : next_cnt;

    always @(posedge clk) begin
        if (cfg_meter_we) begin
            meter_cfg_mem[cfg_addr[METER_BITS-1:0]] <= {cfg_wdata[0], cfg_wdata[1],
                                                        stg_buf[15:0], stg_buf[31:16],
                                                        stg_buf[55:32], stg_buf[79:56]};
        end
        if (m_state_wr_en) begin
            meter_state_mem[m_state_wr_addr] <= m_state_wr_data;
        end
        if (cnt_wr_en) begin
            counter_mem[cnt_wr_addr] <= cnt_wr_data;
        end

        m_cfg_rdata   <= meter_cfg_mem[next_flow_id];
        m_state_rdata <= meter_state_mem[next_flow_id];
        cnt_rdata     <= counter_mem[next_flow_id];

        if (telem_re) begin
            telem_m_rdata_r <= meter_state_mem[telem_flow];
            telem_c_rdata_r <= counter_mem[telem_flow];
        end
    end

    wire [31:0] s4_meta15 = s4_phv[15*32 +: 32];
    wire [31:0] out_meta15 = {s4_meta15[31:11], final_drop, final_color, s4_meta15[7:0]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid      <= 1'b0;
            out_phv        <= {(N_PHV*32){1'b0}};
            fwd_state_v    <= 1'b0;
            fwd_state_flow <= 8'd0;
            fwd_state_data <= 64'd0;
            fwd_cnt_v      <= 1'b0;
            fwd_cnt_flow   <= 8'd0;
            fwd_cnt_data   <= 72'd0;
        end else begin
            out_valid      <= s4_valid;
            out_phv        <= {out_meta15, s4_phv[15*32-1:0]};
            fwd_state_v    <= m_state_wr_en;
            fwd_state_flow <= m_state_wr_addr;
            fwd_state_data <= m_state_wr_data;
            fwd_cnt_v      <= cnt_wr_en;
            fwd_cnt_flow   <= cnt_wr_addr;
            fwd_cnt_data   <= cnt_wr_data;
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Stage 0: Wire-Speed 64-bit AXI-Stream Header Parser
// Extracts Ethernet, optional 802.1Q VLAN, IPv4, TCP/UDP, and VXLAN VNI into
// 16 x 32-bit PHV while forwarding every beat verbatim to Payload Delay FIFO.
// ----------------------------------------------------------------------------
module p4_rmt_parser (
    input  wire          clk,
    input  wire          rst_n,

    input  wire [63:0]   rx_tdata,
    input  wire          rx_tvalid,
    output wire          rx_tready,
    input  wire          rx_tlast,

    input  wire          credit_ok,
    input  wire          fifo_ready,

    output wire          fifo_wr_en,
    output wire [64:0]   fifo_wr_data,

    output reg           phv_valid,
    output reg  [511:0]  phv_out,
    output reg           pkt_accepted,
    output reg  [31:0]   rx_pkt_cnt,
    output reg  [15:0]   vlan_pkt_cnt,
    output reg  [15:0]   vxlan_pkt_cnt
);
    reg [3:0]  beat_idx;
    reg        in_pkt;
    reg        phv_emitted;

    // Parsed fields accumulated across header beats (beats 0..9 for IHL up to 15)
    reg [31:0] p0_dmac_hi;
    reg [31:0] p1_dmac_smac;
    reg [31:0] p2_smac_lo;
    reg [15:0] p3_etype;
    reg [15:0] p3_vlan_tci;
    reg [31:0] p4_vihl_tos_len;
    reg [31:0] p5_id_frag;
    reg [31:0] p6_ttl_proto_csum;
    reg [31:0] p7_src_ip;
    reg [31:0] p8_dst_ip;
    reg [31:0] p9_l4_ports;
    reg [31:0] p10_l4_word1;
    reg [23:0] p11_vxlan_vni;
    reg [15:0] p14_opt_csum;
    reg        f_vlan_v;
    reg        f_ipv4_v;
    reg        f_l4_v;
    reg        f_tcp_v;
    reg        f_vxlan_v;

    // Accept beat 0 only when both credit_ok and fifo_ready; subsequent beats whenever fifo_ready
    assign rx_tready    = in_pkt ? fifo_ready : (credit_ok && fifo_ready);
    wire   beat_fire    = rx_tvalid && rx_tready;
    assign fifo_wr_en   = beat_fire;
    assign fifo_wr_data = {rx_tlast, rx_tdata};

    // IPv4 option halfword 1's-complement accumulator (supports IHL 5..15, 0..40 option bytes)
    wire [3:0]  ip_ihl       = p4_vihl_tos_len[27:24];
    wire        has_ip_opts  = f_ipv4_v && (ip_ihl > 4'd5);
    wire [5:0]  opt_start_hw = f_vlan_v ? 6'd19 : 6'd17;
    wire [5:0]  opt_nhw      = has_ip_opts ? {1'b0, (ip_ihl - 4'd5), 1'b0} : 6'd0;
    wire [5:0]  opt_end_hw   = opt_start_hw + opt_nhw;
    wire [5:0]  opt_last_hw  = opt_end_hw - 6'd1;
    wire [3:0]  opt_last_bt  = opt_last_hw[5:2];
    wire [3:0]  launch_beat  = (has_ip_opts && (opt_last_bt > 4'd6)) ? opt_last_bt : 4'd6;

    wire [5:0]  hw0_idx = {beat_idx, 2'd0};
    wire [5:0]  hw1_idx = {beat_idx, 2'd1};
    wire [5:0]  hw2_idx = {beat_idx, 2'd2};
    wire [5:0]  hw3_idx = {beat_idx, 2'd3};

    wire [15:0] ow0 = (has_ip_opts && (hw0_idx >= opt_start_hw) && (hw0_idx < opt_end_hw)) ? rx_tdata[63:48] : 16'd0;
    wire [15:0] ow1 = (has_ip_opts && (hw1_idx >= opt_start_hw) && (hw1_idx < opt_end_hw)) ? rx_tdata[47:32] : 16'd0;
    wire [15:0] ow2 = (has_ip_opts && (hw2_idx >= opt_start_hw) && (hw2_idx < opt_end_hw)) ? rx_tdata[31:16] : 16'd0;
    wire [15:0] ow3 = (has_ip_opts && (hw3_idx >= opt_start_hw) && (hw3_idx < opt_end_hw)) ? rx_tdata[15:0]  : 16'd0;

    wire [18:0] opt_beat_sum = {3'd0, p14_opt_csum} + {3'd0, ow0} + {3'd0, ow1} + {3'd0, ow2} + {3'd0, ow3};
    wire [16:0] opt_fold1    = {1'b0, opt_beat_sum[15:0]} + {14'd0, opt_beat_sum[18:16]};
    wire [15:0] opt_fold2    = opt_fold1[15:0] + {15'd0, opt_fold1[16]};

    // Combinational next values so launch_beat (or early rx_tlast) launches complete PHV on that clock
    reg [31:0] n_p0, n_p1, n_p2, n_p4, n_p5, n_p6, n_p7, n_p8, n_p9, n_p10;
    reg [15:0] n_etype, n_vlan_tci, n_opt_csum;
    reg [23:0] n_vni;
    reg        n_vlan_v, n_ipv4_v, n_l4_v, n_tcp_v, n_vxlan_v;

    always @(*) begin
        n_p0       = p0_dmac_hi;
        n_p1       = p1_dmac_smac;
        n_p2       = p2_smac_lo;
        n_etype    = p3_etype;
        n_vlan_tci = p3_vlan_tci;
        n_p4       = p4_vihl_tos_len;
        n_p5       = p5_id_frag;
        n_p6       = p6_ttl_proto_csum;
        n_p7       = p7_src_ip;
        n_p8       = p8_dst_ip;
        n_p9       = p9_l4_ports;
        n_p10      = p10_l4_word1;
        n_vni      = p11_vxlan_vni;
        n_opt_csum = (beat_idx >= 4'd4) ? opt_fold2 : p14_opt_csum;
        n_vlan_v   = f_vlan_v;
        n_ipv4_v   = f_ipv4_v;
        n_l4_v     = f_l4_v;
        n_tcp_v    = f_tcp_v;
        n_vxlan_v  = f_vxlan_v;

        case (beat_idx)
            4'd0: begin
                n_p0       = rx_tdata[63:32];
                n_p1       = rx_tdata[31:0];
                n_p2       = 32'd0;
                n_etype    = 16'd0;
                n_vlan_tci = 16'd0;
                n_p4       = 32'd0;
                n_p5       = 32'd0;
                n_p6       = 32'd0;
                n_p7       = 32'd0;
                n_p8       = 32'd0;
                n_p9       = 32'd0;
                n_p10      = 32'd0;
                n_vni      = 24'd0;
                n_opt_csum = 16'd0;
                n_vlan_v   = 1'b0;
                n_ipv4_v   = 1'b0;
                n_l4_v     = 1'b0;
                n_tcp_v    = 1'b0;
                n_vxlan_v  = 1'b0;
            end
            4'd1: begin
                n_p2 = rx_tdata[63:32];
                if (rx_tdata[31:16] == 16'h8100) begin
                    n_vlan_v   = 1'b1;
                    n_vlan_tci = rx_tdata[15:0];
                end else begin
                    n_vlan_v   = 1'b0;
                    n_etype    = rx_tdata[31:16];
                    if (rx_tdata[31:16] == 16'h0800) begin
                        n_ipv4_v      = 1'b1;
                        n_p4[31:16]   = rx_tdata[15:0];
                    end
                end
            end
            4'd2: begin
                if (f_vlan_v) begin
                    n_etype = rx_tdata[63:48];
                    if (rx_tdata[63:48] == 16'h0800) begin
                        n_ipv4_v    = 1'b1;
                        n_p4        = rx_tdata[47:16];
                        n_p5[31:16] = rx_tdata[15:0];
                    end
                end else if (f_ipv4_v) begin
                    n_p4[15:0]  = rx_tdata[63:48];
                    n_p5        = rx_tdata[47:16];
                    n_p6[31:16] = rx_tdata[15:0];
                    n_l4_v      = (ip_ihl == 4'd5) && ((rx_tdata[7:0] == 8'd6) || (rx_tdata[7:0] == 8'd17));
                    n_tcp_v     = (ip_ihl == 4'd5) && (rx_tdata[7:0] == 8'd6);
                end
            end
            4'd3: begin
                if (f_vlan_v && f_ipv4_v) begin
                    n_p5[15:0]  = rx_tdata[63:48];
                    n_p6        = rx_tdata[47:16];
                    n_p7[31:16] = rx_tdata[15:0];
                    n_l4_v      = (ip_ihl == 4'd5) && ((rx_tdata[39:32] == 8'd6) || (rx_tdata[39:32] == 8'd17));
                    n_tcp_v     = (ip_ihl == 4'd5) && (rx_tdata[39:32] == 8'd6);
                end else if (!f_vlan_v && f_ipv4_v) begin
                    n_p6[15:0]  = rx_tdata[63:48];
                    n_p7        = rx_tdata[47:16];
                    n_p8[31:16] = rx_tdata[15:0];
                end
            end
            4'd4: begin
                if (f_vlan_v && f_ipv4_v) begin
                    n_p7[15:0] = rx_tdata[63:48];
                    n_p8       = rx_tdata[47:16];
                    if (f_l4_v) begin
                        n_p9[31:16] = rx_tdata[15:0];
                    end
                end else if (!f_vlan_v && f_ipv4_v) begin
                    n_p8[15:0] = rx_tdata[63:48];
                    if (f_l4_v) begin
                        n_p9        = rx_tdata[47:16];
                        n_p10[31:16]= rx_tdata[15:0];
                        n_vxlan_v   = (!f_tcp_v) && (rx_tdata[31:16] == 16'd4789);
                    end
                end
            end
            4'd5: begin
                if (f_vlan_v && f_l4_v) begin
                    n_p9[15:0] = rx_tdata[63:48];
                    n_p10      = rx_tdata[47:16];
                    n_vxlan_v  = (!f_tcp_v) && (rx_tdata[63:48] == 16'd4789);
                end else if (!f_vlan_v && f_l4_v) begin
                    n_p10[15:0] = rx_tdata[63:48];
                    if (f_vxlan_v) begin
                        n_vni[23:8] = rx_tdata[15:0];
                    end
                end
            end
            4'd6: begin
                if (f_vlan_v && f_vxlan_v) begin
                    n_vni = rx_tdata[47:24];
                end else if (!f_vlan_v && f_vxlan_v) begin
                    n_vni[7:0] = rx_tdata[63:56];
                end
            end
            default: begin
            end
        endcase
    end

    wire [15:0] calc_pkt_bytes = n_ipv4_v ? (n_p4[15:0] + (n_vlan_v ? 16'd18 : 16'd14)) : 16'd64;
    wire [31:0] init_meta14    = {calc_pkt_bytes, n_opt_csum};
    wire [31:0] init_meta15    = {8'd0, 8'd0, n_tcp_v, n_vxlan_v, n_l4_v, n_ipv4_v, n_vlan_v, 1'b0, 2'd0, 8'd0};

    wire launch_now = beat_fire && !phv_emitted && ((beat_idx == launch_beat) || rx_tlast);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            beat_idx          <= 4'd0;
            in_pkt            <= 1'b0;
            phv_emitted       <= 1'b0;
            p0_dmac_hi        <= 32'd0;
            p1_dmac_smac      <= 32'd0;
            p2_smac_lo        <= 32'd0;
            p3_etype          <= 16'd0;
            p3_vlan_tci       <= 16'd0;
            p4_vihl_tos_len   <= 32'd0;
            p5_id_frag        <= 32'd0;
            p6_ttl_proto_csum <= 32'd0;
            p7_src_ip         <= 32'd0;
            p8_dst_ip         <= 32'd0;
            p9_l4_ports       <= 32'd0;
            p10_l4_word1      <= 32'd0;
            p11_vxlan_vni     <= 24'd0;
            p14_opt_csum      <= 16'd0;
            f_vlan_v          <= 1'b0;
            f_ipv4_v          <= 1'b0;
            f_l4_v            <= 1'b0;
            f_tcp_v           <= 1'b0;
            f_vxlan_v         <= 1'b0;
            phv_valid         <= 1'b0;
            phv_out           <= 512'd0;
            pkt_accepted      <= 1'b0;
            rx_pkt_cnt        <= 32'd0;
            vlan_pkt_cnt      <= 16'd0;
            vxlan_pkt_cnt     <= 16'd0;
        end else begin
            phv_valid    <= 1'b0;
            pkt_accepted <= 1'b0;

            if (beat_fire) begin
                p0_dmac_hi        <= n_p0;
                p1_dmac_smac      <= n_p1;
                p2_smac_lo        <= n_p2;
                p3_etype          <= n_etype;
                p3_vlan_tci       <= n_vlan_tci;
                p4_vihl_tos_len   <= n_p4;
                p5_id_frag        <= n_p5;
                p6_ttl_proto_csum <= n_p6;
                p7_src_ip         <= n_p7;
                p8_dst_ip         <= n_p8;
                p9_l4_ports       <= n_p9;
                p10_l4_word1      <= n_p10;
                p11_vxlan_vni     <= n_vni;
                p14_opt_csum      <= n_opt_csum;
                f_vlan_v          <= n_vlan_v;
                f_ipv4_v          <= n_ipv4_v;
                f_l4_v            <= n_l4_v;
                f_tcp_v           <= n_tcp_v;
                f_vxlan_v         <= n_vxlan_v;

                if (!in_pkt) begin
                    pkt_accepted <= 1'b1;
                    rx_pkt_cnt   <= rx_pkt_cnt + 32'd1;
                end

                if (launch_now) begin
                    phv_valid <= 1'b1;
                    phv_out   <= {
                        init_meta15,
                        init_meta14,
                        32'd0,
                        32'd0,
                        {8'd0, n_vni},
                        n_p10,
                        n_p9,
                        n_p8,
                        n_p7,
                        n_p6,
                        n_p5,
                        n_p4,
                        {n_etype, n_vlan_tci},
                        n_p2,
                        n_p1,
                        n_p0
                    };
                    if (n_vlan_v)  vlan_pkt_cnt  <= vlan_pkt_cnt  + 16'd1;
                    if (n_vxlan_v) vxlan_pkt_cnt <= vxlan_pkt_cnt + 16'd1;
                end

                if (rx_tlast) begin
                    in_pkt      <= 1'b0;
                    beat_idx    <= 4'd0;
                    phv_emitted <= 1'b0;
                end else begin
                    in_pkt      <= 1'b1;
                    phv_emitted <= phv_emitted || launch_now;
                    if (beat_idx != 4'd15) beat_idx <= beat_idx + 4'd1;
                end
            end
        end
    end
endmodule

// ----------------------------------------------------------------------------
// RFC 1071 16-bit IPv4 Header Checksum Recalculator (1-cycle pipeline stage)
// ----------------------------------------------------------------------------
module p4_rmt_ipv4_csum (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         in_valid,
    input  wire [511:0] in_phv,
    output reg          out_valid,
    output reg  [511:0] out_phv
);
    wire        ipv4_v = in_phv[15*32 + 12];
    wire [15:0] w0    = in_phv[4*32 + 16 +: 16];
    wire [15:0] w1    = in_phv[4*32 +  0 +: 16];
    wire [15:0] w2    = in_phv[5*32 + 16 +: 16];
    wire [15:0] w3    = in_phv[5*32 +  0 +: 16];
    wire [15:0] w4    = in_phv[6*32 + 16 +: 16];
    wire [15:0] w6    = in_phv[7*32 + 16 +: 16];
    wire [15:0] w7    = in_phv[7*32 +  0 +: 16];
    wire [15:0] w8    = in_phv[8*32 + 16 +: 16];
    wire [15:0] w9    = in_phv[8*32 +  0 +: 16];
    wire [15:0] w_opt = in_phv[14*32 + 0 +: 16];

    wire [17:0] sum_a = {2'd0, w0} + {2'd0, w1} + {2'd0, w2} + {2'd0, w_opt};
    wire [17:0] sum_b = {2'd0, w3} + {2'd0, w4} + {2'd0, w6};
    wire [17:0] sum_c = {2'd0, w7} + {2'd0, w8} + {2'd0, w9};
    wire [19:0] sum20 = {2'd0, sum_a} + {2'd0, sum_b} + {2'd0, sum_c};

    wire [16:0] fold1 = {1'b0, sum20[15:0]} + {13'd0, sum20[19:16]};
    wire [15:0] fold2 = fold1[15:0] + {15'd0, fold1[16]};
    wire [15:0] new_csum = ~fold2;

    wire [31:0] new_phv6 = ipv4_v ? {in_phv[6*32 + 16 +: 16], new_csum} : in_phv[6*32 +: 32];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            out_phv   <= 512'd0;
        end else begin
            out_valid <= in_valid;
            out_phv   <= {in_phv[511:7*32], new_phv6, in_phv[6*32-1:0]};
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Stage 9: Programmable Deparser & Drop Engine
// ----------------------------------------------------------------------------
module p4_rmt_deparser (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         phv_fifo_empty,
    input  wire [511:0] phv_fifo_data,
    output reg          phv_fifo_rd,

    input  wire         pay_fifo_empty,
    input  wire [64:0]  pay_fifo_data,
    output reg          pay_fifo_rd,

    output reg  [63:0]  tx_tdata,
    output reg          tx_tvalid,
    input  wire         tx_tready,
    output reg          tx_tlast,
    output reg  [7:0]   tx_egress_port,
    output reg  [1:0]   tx_meter_color,

    output reg          pkt_retired,
    output reg  [31:0]  tx_pkt_cnt,
    output reg  [31:0]  drop_cnt
);
    localparam ST_IDLE   = 2'd0;
    localparam ST_STREAM = 2'd1;
    localparam ST_DROP   = 2'd2;

    reg [1:0]   state;
    reg [2:0]   beat_idx;
    reg [511:0] active_phv;

    wire [31:0] p0  = active_phv[0*32  +: 32];
    wire [31:0] p1  = active_phv[1*32  +: 32];
    wire [31:0] p2  = active_phv[2*32  +: 32];
    wire [31:0] p3  = active_phv[3*32  +: 32];
    wire [31:0] p4  = active_phv[4*32  +: 32];
    wire [31:0] p5  = active_phv[5*32  +: 32];
    wire [31:0] p6  = active_phv[6*32  +: 32];
    wire [31:0] p7  = active_phv[7*32  +: 32];
    wire [31:0] p8  = active_phv[8*32  +: 32];
    wire [31:0] p9  = active_phv[9*32  +: 32];
    wire [31:0] p10 = active_phv[10*32 +: 32];
    wire [23:0] vni = active_phv[11*32 +: 24];
    wire [31:0] m15 = active_phv[15*32 +: 32];

    wire vlan_v  = m15[11];
    wire ipv4_v  = m15[12];
    wire l4_v    = m15[13];
    wire vxlan_v = m15[14];

    wire [63:0] fd = pay_fifo_data[63:0];
    wire        fl = pay_fifo_data[64];

    reg [63:0] reassembled;
    always @(*) begin
        case (beat_idx)
            3'd0: reassembled = {p0, p1};
            3'd1: begin
                if (vlan_v)      reassembled = {p2, 16'h8100, p3[15:0]};
                else if (ipv4_v) reassembled = {p2, p3[31:16], p4[31:16]};
                else             reassembled = {p2, p3[31:16], fd[15:0]};
            end
            3'd2: begin
                if (vlan_v && ipv4_v)  reassembled = {p3[31:16], p4, p5[31:16]};
                else if (vlan_v)       reassembled = {p3[31:16], fd[47:0]};
                else if (ipv4_v)       reassembled = {p4[15:0], p5, p6[31:16]};
                else                   reassembled = fd;
            end
            3'd3: begin
                if (vlan_v && ipv4_v)       reassembled = {p5[15:0], p6, p7[31:16]};
                else if (!vlan_v && ipv4_v) reassembled = {p6[15:0], p7, p8[31:16]};
                else                        reassembled = fd;
            end
            3'd4: begin
                if (vlan_v && ipv4_v && l4_v)        reassembled = {p7[15:0], p8, p9[31:16]};
                else if (vlan_v && ipv4_v)           reassembled = {p7[15:0], p8, fd[15:0]};
                else if (!vlan_v && ipv4_v && l4_v)  reassembled = {p8[15:0], p9, p10[31:16]};
                else if (!vlan_v && ipv4_v)          reassembled = {p8[15:0], fd[47:0]};
                else                                 reassembled = fd;
            end
            3'd5: begin
                if (vlan_v && l4_v)                       reassembled = {p9[15:0], p10, fd[15:0]};
                else if (!vlan_v && l4_v && vxlan_v)      reassembled = {p10[15:0], fd[47:16], vni[23:8]};
                else if (!vlan_v && l4_v)                 reassembled = {p10[15:0], fd[47:0]};
                else                                      reassembled = fd;
            end
            3'd6: begin
                if (vlan_v && vxlan_v)       reassembled = {fd[63:48], vni, fd[23:0]};
                else if (!vlan_v && vxlan_v) reassembled = {vni[7:0], fd[55:0]};
                else                         reassembled = fd;
            end
            default: reassembled = fd;
        endcase
    end

    always @(*) begin
        phv_fifo_rd    = 1'b0;
        pay_fifo_rd    = 1'b0;
        tx_tvalid      = 1'b0;
        tx_tdata       = reassembled;
        tx_tlast       = fl;
        tx_egress_port = m15[7:0];
        tx_meter_color = m15[9:8];

        case (state)
            ST_IDLE: begin
                if (!phv_fifo_empty && !pay_fifo_empty) begin
                    phv_fifo_rd = 1'b1;
                end
            end
            ST_STREAM: begin
                if (!pay_fifo_empty) begin
                    tx_tvalid   = 1'b1;
                    pay_fifo_rd = tx_tready;
                end
            end
            ST_DROP: begin
                if (!pay_fifo_empty) begin
                    pay_fifo_rd = 1'b1;
                end
            end
            default: begin
            end
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            beat_idx    <= 3'd0;
            active_phv  <= 512'd0;
            pkt_retired <= 1'b0;
            tx_pkt_cnt  <= 32'd0;
            drop_cnt    <= 32'd0;
        end else begin
            pkt_retired <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (!phv_fifo_empty && !pay_fifo_empty) begin
                        active_phv <= phv_fifo_data;
                        beat_idx   <= 3'd0;
                        if (phv_fifo_data[15*32 + 10]) begin
                            state    <= ST_DROP;
                            drop_cnt <= drop_cnt + 32'd1;
                        end else begin
                            state <= ST_STREAM;
                        end
                    end
                end
                ST_STREAM: begin
                    if (!pay_fifo_empty && tx_tready) begin
                        if (fl) begin
                            state       <= ST_IDLE;
                            beat_idx    <= 3'd0;
                            pkt_retired <= 1'b1;
                            tx_pkt_cnt  <= tx_pkt_cnt + 32'd1;
                        end else begin
                            if (beat_idx != 3'd7) beat_idx <= beat_idx + 3'd1;
                        end
                    end
                end
                ST_DROP: begin
                    if (!pay_fifo_empty && fl) begin
                        state       <= ST_IDLE;
                        beat_idx    <= 3'd0;
                        pkt_retired <= 1'b1;
                    end
                end
                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule

// ----------------------------------------------------------------------------
// Top-Level Module: p4_rmt_pipeline (Total top-level I/O: 189 pins < 190)
// ----------------------------------------------------------------------------
module p4_rmt_pipeline #(
    parameter N_STAGES     = 8,
    parameter N_PHV        = 16,
    parameter TCAM_ENTRIES = 64,
    parameter HASH_SETS    = 512,
    parameter METER_FLOWS  = 256
)(
    input  wire        clk,
    input  wire        rst_n,

    // 64-bit AXI-Stream Ethernet Ingress
    input  wire [63:0] rx_tdata,
    input  wire        rx_tvalid,
    output wire        rx_tready,
    input  wire        rx_tlast,

    // 64-bit AXI-Stream Ethernet Egress + Metadata
    output wire [63:0] tx_tdata,
    output wire        tx_tvalid,
    input  wire        tx_tready,
    output wire        tx_tlast,
    output wire [7:0]  tx_egress_port,
    output wire [1:0]  tx_meter_color,

    // Narrow Control-Plane Config & Telemetry Port + Global Meter Tick
    input  wire        tick_pulse,
    input  wire        cfg_we,
    input  wire        cfg_re,
    input  wire [2:0]  cfg_stage,
    input  wire [2:0]  cfg_target,
    input  wire [8:0]  cfg_addr,
    input  wire [15:0] cfg_wdata,
    output reg  [7:0]  cfg_rdata,
    output reg         cfg_rvalid
);
    localparam HASH_BITS  = (HASH_SETS   <= 2)   ? 1 :
                            (HASH_SETS   <= 4)   ? 2 :
                            (HASH_SETS   <= 8)   ? 3 :
                            (HASH_SETS   <= 16)  ? 4 :
                            (HASH_SETS   <= 32)  ? 5 :
                            (HASH_SETS   <= 64)  ? 6 :
                            (HASH_SETS   <= 128) ? 7 :
                            (HASH_SETS   <= 256) ? 8 : 9;
    localparam METER_BITS = (METER_FLOWS <= 2)   ? 1 :
                            (METER_FLOWS <= 4)   ? 2 :
                            (METER_FLOWS <= 8)   ? 3 :
                            (METER_FLOWS <= 16)  ? 4 :
                            (METER_FLOWS <= 32)  ? 5 :
                            (METER_FLOWS <= 64)  ? 6 :
                            (METER_FLOWS <= 128) ? 7 : 8;

    // Global 16-bit tick counter for trTCM meters
    reg [15:0] global_tick;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)         global_tick <= 16'd0;
        else if (tick_pulse) global_tick <= global_tick + 16'd1;
    end

    // In-flight packet credit counter (max 48 packets in flight; PHV FIFO holds 64)
    reg [6:0] inflight_pkts;
    wire      pkt_accepted;
    wire      pkt_retired;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            inflight_pkts <= 7'd0;
        end else begin
            case ({pkt_accepted, pkt_retired})
                2'b10:   inflight_pkts <= inflight_pkts + 7'd1;
                2'b01:   inflight_pkts <= inflight_pkts - 7'd1;
                default: inflight_pkts <= inflight_pkts;
            endcase
        end
    end

    // Stage 0: Wire-Speed Header Parser + Cut-Through Payload Delay FIFO
    wire        pay_wr_en, pay_full, pay_rd_en, pay_empty;
    wire [64:0] pay_wr_data, pay_rd_data;
    wire [11:0] pay_free_space;
    wire        parser_phv_valid;
    wire [511:0] parser_phv_out;
    wire [31:0] rx_pkt_cnt;
    wire [15:0] vlan_pkt_cnt;
    wire [15:0] vxlan_pkt_cnt;

    wire credit_ok  = (inflight_pkts < 7'd48) && (pay_free_space >= 12'd32);
    wire fifo_ready = !pay_full;

    p4_rmt_parser u_parser (
        .clk           (clk),
        .rst_n         (rst_n),
        .rx_tdata      (rx_tdata),
        .rx_tvalid     (rx_tvalid),
        .rx_tready     (rx_tready),
        .rx_tlast      (rx_tlast),
        .credit_ok     (credit_ok),
        .fifo_ready    (fifo_ready),
        .fifo_wr_en    (pay_wr_en),
        .fifo_wr_data  (pay_wr_data),
        .phv_valid     (parser_phv_valid),
        .phv_out       (parser_phv_out),
        .pkt_accepted  (pkt_accepted),
        .rx_pkt_cnt    (rx_pkt_cnt),
        .vlan_pkt_cnt  (vlan_pkt_cnt),
        .vxlan_pkt_cnt (vxlan_pkt_cnt)
    );

    p4_rmt_sync_fifo_fwft #(
        .WIDTH     (65),
        .DEPTH     (2048),
        .ADDR_BITS (11)
    ) u_payload_fifo (
        .clk        (clk),
        .rst_n      (rst_n),
        .wr_en      (pay_wr_en),
        .wr_data    (pay_wr_data),
        .full       (pay_full),
        .free_space (pay_free_space),
        .rd_en      (pay_rd_en),
        .rd_data    (pay_rd_data),
        .empty      (pay_empty)
    );

    // Stages 1..N_STAGES: Cascaded Reconfigurable Match-Action Pipeline
    wire [N_STAGES:0]           stage_v;
    wire [(N_STAGES+1)*512-1:0] stage_phv;
    wire [N_STAGES*72-1:0]      stage_telem_cnt;
    wire [N_STAGES*64-1:0]      stage_telem_meter;

    assign stage_v[0]       = parser_phv_valid;
    assign stage_phv[511:0] = parser_phv_out;

    wire telem_flow_re = cfg_re && (cfg_target == 3'd6);

    genvar st;
    generate
        for (st = 0; st < N_STAGES; st = st + 1) begin : gen_rmt_stage
            localparam [2:0] ST_IDX = st;
            p4_rmt_stage #(
                .STAGE_ID     (st),
                .N_PHV        (N_PHV),
                .TCAM_ENTRIES (TCAM_ENTRIES),
                .HASH_SETS    (HASH_SETS),
                .HASH_BITS    (HASH_BITS),
                .METER_FLOWS  (METER_FLOWS),
                .METER_BITS   (METER_BITS)
            ) u_stage (
                .clk               (clk),
                .rst_n             (rst_n),
                .global_tick       (global_tick),
                .in_valid          (stage_v[st]),
                .in_phv            (stage_phv[st*512 +: 512]),
                .out_valid         (stage_v[st+1]),
                .out_phv           (stage_phv[(st+1)*512 +: 512]),
                .cfg_we            (cfg_we && (cfg_stage == ST_IDX)),
                .cfg_target        (cfg_target),
                .cfg_addr          (cfg_addr),
                .cfg_wdata         (cfg_wdata),
                .telem_re          (telem_flow_re && (cfg_stage == ST_IDX)),
                .telem_flow        (cfg_addr[METER_BITS-1:0]),
                .telem_cnt_rdata   (stage_telem_cnt[st*72 +: 72]),
                .telem_meter_rdata (stage_telem_meter[st*64 +: 64])
            );
        end
    endgenerate

    // Stage 9a: RFC 1071 IPv4 Header Checksum Recalculator
    wire         csum_valid;
    wire [511:0] csum_phv;

    p4_rmt_ipv4_csum u_ipv4_csum (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (stage_v[N_STAGES]),
        .in_phv    (stage_phv[N_STAGES*512 +: 512]),
        .out_valid (csum_valid),
        .out_phv   (csum_phv)
    );

    // PHV Output FIFO (decouples 8-stage pipeline from AXI-Stream backpressure)
    wire         phv_fifo_full, phv_fifo_rd, phv_fifo_empty;
    wire [511:0] phv_fifo_data;
    wire [6:0]   phv_fifo_free_unused;

    p4_rmt_sync_fifo_fwft #(
        .WIDTH     (512),
        .DEPTH     (64),
        .ADDR_BITS (6)
    ) u_phv_fifo (
        .clk        (clk),
        .rst_n      (rst_n),
        .wr_en      (csum_valid),
        .wr_data    (csum_phv),
        .full       (phv_fifo_full),
        .free_space (phv_fifo_free_unused),
        .rd_en      (phv_fifo_rd),
        .rd_data    (phv_fifo_data),
        .empty      (phv_fifo_empty)
    );

    // Stage 9b: Programmable Deparser & Drop Engine
    wire [31:0] tx_pkt_cnt;
    wire [31:0] drop_cnt;

    p4_rmt_deparser u_deparser (
        .clk            (clk),
        .rst_n          (rst_n),
        .phv_fifo_empty (phv_fifo_empty),
        .phv_fifo_data  (phv_fifo_data),
        .phv_fifo_rd    (phv_fifo_rd),
        .pay_fifo_empty (pay_empty),
        .pay_fifo_data  (pay_rd_data),
        .pay_fifo_rd    (pay_rd_en),
        .tx_tdata       (tx_tdata),
        .tx_tvalid      (tx_tvalid),
        .tx_tready      (tx_tready),
        .tx_tlast       (tx_tlast),
        .tx_egress_port (tx_egress_port),
        .tx_meter_color (tx_meter_color),
        .pkt_retired    (pkt_retired),
        .tx_pkt_cnt     (tx_pkt_cnt),
        .drop_cnt       (drop_cnt)
    );

    // Telemetry Readback Controller (target 6 latches stage flow; target 7 reads bytes)
    reg         telem_d1;
    reg [2:0]   telem_stage_d1;
    reg [71:0]  telem_cnt_latch;
    reg [63:0]  telem_meter_latch;

    reg [71:0]  sel_cnt_bus;
    reg [63:0]  sel_meter_bus;
    integer ti;
    always @(*) begin
        sel_cnt_bus   = 72'd0;
        sel_meter_bus = 64'd0;
        for (ti = 0; ti < N_STAGES; ti = ti + 1) begin
            if (telem_stage_d1 == ti[2:0]) begin
                sel_cnt_bus   = stage_telem_cnt[ti*72 +: 72];
                sel_meter_bus = stage_telem_meter[ti*64 +: 64];
            end
        end
    end

    reg [7:0] telem_byte_mux;
    always @(*) begin
        case (cfg_addr[4:0])
            5'd0:  telem_byte_mux = telem_cnt_latch[47:40];   // pkt_cnt[7:0]
            5'd1:  telem_byte_mux = telem_cnt_latch[55:48];   // pkt_cnt[15:8]
            5'd2:  telem_byte_mux = telem_cnt_latch[63:56];   // pkt_cnt[23:16]
            5'd3:  telem_byte_mux = telem_cnt_latch[71:64];   // pkt_cnt[31:24]
            5'd4:  telem_byte_mux = telem_cnt_latch[7:0];     // byte_cnt[7:0]
            5'd5:  telem_byte_mux = telem_cnt_latch[15:8];    // byte_cnt[15:8]
            5'd6:  telem_byte_mux = telem_cnt_latch[23:16];   // byte_cnt[23:16]
            5'd7:  telem_byte_mux = telem_cnt_latch[31:24];   // byte_cnt[31:24]
            5'd8:  telem_byte_mux = telem_cnt_latch[39:32];   // byte_cnt[39:32]
            5'd9:  telem_byte_mux = telem_meter_latch[47:40]; // cir_tokens[7:0]
            5'd10: telem_byte_mux = telem_meter_latch[55:48]; // cir_tokens[15:8]
            5'd11: telem_byte_mux = telem_meter_latch[63:56]; // cir_tokens[23:16]
            5'd12: telem_byte_mux = telem_meter_latch[23:16]; // pir_tokens[7:0]
            5'd13: telem_byte_mux = telem_meter_latch[31:24]; // pir_tokens[15:8]
            5'd14: telem_byte_mux = telem_meter_latch[39:32]; // pir_tokens[23:16]
            5'd16: telem_byte_mux = rx_pkt_cnt[7:0];
            5'd17: telem_byte_mux = rx_pkt_cnt[15:8];
            5'd18: telem_byte_mux = rx_pkt_cnt[23:16];
            5'd19: telem_byte_mux = rx_pkt_cnt[31:24];
            5'd20: telem_byte_mux = tx_pkt_cnt[7:0];
            5'd21: telem_byte_mux = tx_pkt_cnt[15:8];
            5'd22: telem_byte_mux = tx_pkt_cnt[23:16];
            5'd23: telem_byte_mux = tx_pkt_cnt[31:24];
            5'd24: telem_byte_mux = drop_cnt[7:0];
            5'd25: telem_byte_mux = drop_cnt[15:8];
            5'd26: telem_byte_mux = drop_cnt[23:16];
            5'd27: telem_byte_mux = drop_cnt[31:24];
            5'd28: telem_byte_mux = vxlan_pkt_cnt[7:0];
            5'd29: telem_byte_mux = vxlan_pkt_cnt[15:8];
            5'd30: telem_byte_mux = vlan_pkt_cnt[7:0];
            default: telem_byte_mux = vlan_pkt_cnt[15:8];
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            telem_d1          <= 1'b0;
            telem_stage_d1    <= 3'd0;
            telem_cnt_latch   <= 72'd0;
            telem_meter_latch <= 64'd0;
            cfg_rdata         <= 8'd0;
            cfg_rvalid        <= 1'b0;
        end else begin
            telem_d1       <= telem_flow_re;
            telem_stage_d1 <= cfg_stage;
            cfg_rvalid     <= 1'b0;

            if (telem_d1) begin
                telem_cnt_latch   <= sel_cnt_bus;
                telem_meter_latch <= sel_meter_bus;
                cfg_rdata         <= sel_cnt_bus[47:40];
                cfg_rvalid        <= 1'b1;
            end else if (cfg_re && (cfg_target == 3'd7)) begin
                cfg_rdata  <= telem_byte_mux;
                cfg_rvalid <= 1'b1;
            end
        end
    end
endmodule
