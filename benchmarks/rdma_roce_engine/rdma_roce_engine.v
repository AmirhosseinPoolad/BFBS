// ============================================================================
// rdma_roce_engine.v
// Hardware RoCEv2 (InfiniBand-over-UDP/IPv4) RDMA Transport Offload Engine
// Pure Verilog-2005, portable synchronous-BRAM architecture, zero multipliers.
//
// Subsystems:
//   1. 1024-Entry QP Context Table (split BRAM banks) + 16-entry L1 QP Cache
//   2. 1024-Entry 4-Way Set-Associative MR Protection Table + 16-entry MR Cache
//   3. 512 KB Host DMA Buffer (8 byte-wide BRAM banks) + 512 KB Retransmit
//      Payload Buffer + 8192-entry In-Flight SQ Descriptor Table
//   4. Full-Duplex 64-bit AXI-Stream TX Packetizer & Exact RoCEv2 ICRC-32 Gen
//      with RFC 1071 IPv4 Checksum & Unaligned Payload Realigner
//   5. 64-bit AXI-Stream RX Parser, Exact RoCEv2 ICRC-32 Verifier, Payload
//      Staging Buffer, 24-bit Wrap-Safe PSN Checker & Atomic DMA Commit
//   6. 256-Slot Doubly-Linked-List Retransmission Timer Wheel & Go-Back-N
//      Replay Controller + Strict-Priority TX Scheduler
// ============================================================================

`timescale 1ns/1ps

// ----------------------------------------------------------------------------
// Parallel 1..8-byte IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320)
// Used for both TX and RX RoCEv2 ICRC-32 computation.
// ----------------------------------------------------------------------------
module roce_crc32_8b (
    input  wire [31:0] crc_in,
    input  wire [63:0] data_in,
    input  wire [3:0]  nbytes,
    output reg  [31:0] crc_out
);
    function [31:0] crc32_1b;
        input [31:0] c;
        input [7:0]  d;
        reg   [31:0] tmp;
        integer k;
        begin
            tmp = c ^ {24'd0, d};
            for (k = 0; k < 8; k = k + 1) begin
                if (tmp[0])
                    tmp = (tmp >> 1) ^ 32'hEDB88320;
                else
                    tmp = (tmp >> 1);
            end
            crc32_1b = tmp;
        end
    endfunction

    wire [31:0] c1 = crc32_1b(crc_in, data_in[7:0]);
    wire [31:0] c2 = crc32_1b(c1,     data_in[15:8]);
    wire [31:0] c3 = crc32_1b(c2,     data_in[23:16]);
    wire [31:0] c4 = crc32_1b(c3,     data_in[31:24]);
    wire [31:0] c5 = crc32_1b(c4,     data_in[39:32]);
    wire [31:0] c6 = crc32_1b(c5,     data_in[47:40]);
    wire [31:0] c7 = crc32_1b(c6,     data_in[55:48]);
    wire [31:0] c8 = crc32_1b(c7,     data_in[63:56]);

    always @(*) begin
        case (nbytes)
            4'd0:    crc_out = crc_in;
            4'd1:    crc_out = c1;
            4'd2:    crc_out = c2;
            4'd3:    crc_out = c3;
            4'd4:    crc_out = c4;
            4'd5:    crc_out = c5;
            4'd6:    crc_out = c6;
            4'd7:    crc_out = c7;
            default: crc_out = c8;
        endcase
    end
endmodule

// ----------------------------------------------------------------------------
// RFC 1071 IPv4 Header Checksum Generator (fixed Ver/IHL=0x45, ToS=0x00,
// Flags/Frag=0x4000, TTL=0x40, Proto=0x11)
// ----------------------------------------------------------------------------
module roce_ipv4_csum (
    input  wire [15:0] ip_tot_len,
    input  wire [15:0] ip_id,
    input  wire [31:0] src_ip,
    input  wire [31:0] dst_ip,
    output wire [15:0] csum
);
    // Constant words: 0x4500 + 0x4000 + 0x4011 = 0xC511
    wire [19:0] s0 = 20'h0C511 + {4'd0, ip_tot_len} + {4'd0, ip_id}
                   + {4'd0, src_ip[31:16]} + {4'd0, src_ip[15:0]}
                   + {4'd0, dst_ip[31:16]} + {4'd0, dst_ip[15:0]};
    wire [16:0] s1 = {1'b0, s0[15:0]} + {13'd0, s0[19:16]};
    wire [15:0] s2 = s1[15:0] + {15'd0, s1[16]};
    assign csum = ~s2;
endmodule

// ----------------------------------------------------------------------------
// Parameterized Synchronous-Read BRAM FIFO (single write port, single read port)
// ----------------------------------------------------------------------------
module roce_sync_fifo #(
    parameter WIDTH   = 64,
    parameter DEPTH_B = 8
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    output wire             full,
    input  wire             rd_en,
    output reg  [WIDTH-1:0] rd_data,
    output wire             empty,
    output wire [DEPTH_B:0] count
);
    localparam DEPTH = (1 << DEPTH_B);

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [DEPTH_B:0] wr_ptr;
    reg [DEPTH_B:0] rd_ptr;

    wire do_wr = wr_en && !full;
    wire do_rd = rd_en && !empty;

    assign count = wr_ptr - rd_ptr;
    assign empty = (wr_ptr == rd_ptr);
    assign full  = (count == DEPTH[DEPTH_B:0]);

    wire [DEPTH_B-1:0] wr_addr = wr_ptr[DEPTH_B-1:0];
    wire [DEPTH_B-1:0] rd_addr = do_rd ? (rd_ptr[DEPTH_B-1:0] + {{(DEPTH_B-1){1'b0}}, 1'b1})
                                       : rd_ptr[DEPTH_B-1:0];

    // Bypass register when FIFO was empty and a write occurs (FWFT semantics)
    reg             byp_valid;
    reg [WIDTH-1:0] byp_data;
    reg [WIDTH-1:0] mem_rdata;

    always @(posedge clk) begin
        if (do_wr) begin
            mem[wr_addr] <= wr_data;
        end
        mem_rdata <= mem[rd_addr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr    <= {(DEPTH_B+1){1'b0}};
            rd_ptr    <= {(DEPTH_B+1){1'b0}};
            byp_valid <= 1'b0;
            byp_data  <= {WIDTH{1'b0}};
        end else begin
            if (do_wr)
                wr_ptr <= wr_ptr + {{DEPTH_B{1'b0}}, 1'b1};
            if (do_rd)
                rd_ptr <= rd_ptr + {{DEPTH_B{1'b0}}, 1'b1};

            // If reading the exact entry being written on this cycle
            if (do_wr && (empty || (do_rd && (count == {{DEPTH_B{1'b0}}, 1'b1})))) begin
                byp_valid <= 1'b1;
                byp_data  <= wr_data;
            end else begin
                byp_valid <= 1'b0;
            end
        end
    end

    always @(*) begin
        rd_data = byp_valid ? byp_data : mem_rdata;
    end
endmodule

// ----------------------------------------------------------------------------
// 256-Slot Doubly-Linked-List Retransmission Timer Wheel in BRAM
// Supports O(1) arm/re-arm, O(1) cancel, and tick-driven multi-QP expiration.
// ----------------------------------------------------------------------------
module roce_timer_wheel #(
    parameter QP_BITS = 10,
    parameter TW_BITS = 8
) (
    input  wire               clk,
    input  wire               rst_n,
    output reg                init_done,

    // Tick input
    input  wire               timer_tick,

    // Command interface (arm or cancel a QP)
    input  wire               cmd_valid,
    input  wire               cmd_arm,      // 1 = arm/re-arm, 0 = cancel
    input  wire [QP_BITS-1:0] cmd_qp,
    input  wire [TW_BITS-1:0] cmd_delay,
    output wire               cmd_ready,

    // Expiration output (to Retransmit Trigger FIFO)
    output reg                exp_valid,
    output reg  [QP_BITS-1:0] exp_qp,
    input  wire               exp_ready,

    // Query port (synchronous read for CSR inspection)
    input  wire [QP_BITS-1:0] qry_qp,
    output reg                qry_active,
    output reg  [TW_BITS-1:0] qry_slot
);
    localparam QP_NUM   = (1 << QP_BITS);
    localparam TW_SLOTS = (1 << TW_BITS);
    localparam PTR_W    = QP_BITS + 1; // {valid, qp}
    localparam INFO_W   = TW_BITS + 1; // {active, slot}

    // Synchronous BRAM banks
    reg [PTR_W-1:0]  tw_head [0:TW_SLOTS-1];
    reg [PTR_W-1:0]  tw_tail [0:TW_SLOTS-1];
    reg [PTR_W-1:0]  tw_next [0:QP_NUM-1];
    reg [PTR_W-1:0]  tw_prev [0:QP_NUM-1];
    reg [INFO_W-1:0] tw_info [0:QP_NUM-1];

    reg [TW_BITS-1:0] cur_slot;
    reg [7:0]         pending_ticks;

    localparam [3:0]
        S_INIT        = 4'd0,
        S_IDLE        = 4'd1,
        S_UNLINK_RD   = 4'd2,
        S_UNLINK_WR   = 4'd3,
        S_APPEND_RD   = 4'd4,
        S_APPEND_WR1  = 4'd5,
        S_APPEND_WR2  = 4'd6,
        S_TICK_RD     = 4'd7,
        S_TICK_POP    = 4'd8,
        S_TICK_NEXT   = 4'd9,
        S_TICK_EMIT   = 4'd10;

    reg [3:0]         state;
    reg [QP_BITS-1:0] init_idx;

    reg               lat_arm;
    reg [QP_BITS-1:0] lat_qp;
    reg [TW_BITS-1:0] lat_target_slot;
    reg [PTR_W-1:0]   lat_tail;
    reg [QP_BITS-1:0] pop_qp;

    // BRAM read outputs
    reg [PTR_W-1:0]  head_rd_q;
    reg [PTR_W-1:0]  tail_rd_q;
    reg [PTR_W-1:0]  next_rd_q;
    reg [PTR_W-1:0]  prev_rd_q;
    reg [INFO_W-1:0] info_rd_q;
    reg [INFO_W-1:0] qry_rd_q;

    // BRAM write controls (single write port per BRAM)
    reg               head_we, tail_we, next_we, prev_we, info_we;
    reg [TW_BITS-1:0] head_waddr, tail_waddr;
    reg [QP_BITS-1:0] next_waddr, prev_waddr, info_waddr;
    reg [PTR_W-1:0]   head_wdata, tail_wdata, next_wdata, prev_wdata;
    reg [INFO_W-1:0]  info_wdata;

    // BRAM read addresses
    reg [TW_BITS-1:0] head_raddr, tail_raddr;
    reg [QP_BITS-1:0] next_raddr, prev_raddr, info_raddr;

    assign cmd_ready = (state == S_IDLE) && (pending_ticks == 8'd0);

    always @(*) begin
        head_we    = 1'b0; head_waddr = {TW_BITS{1'b0}}; head_wdata = {PTR_W{1'b0}};
        tail_we    = 1'b0; tail_waddr = {TW_BITS{1'b0}}; tail_wdata = {PTR_W{1'b0}};
        next_we    = 1'b0; next_waddr = {QP_BITS{1'b0}}; next_wdata = {PTR_W{1'b0}};
        prev_we    = 1'b0; prev_waddr = {QP_BITS{1'b0}}; prev_wdata = {PTR_W{1'b0}};
        info_we    = 1'b0; info_waddr = {QP_BITS{1'b0}}; info_wdata = {INFO_W{1'b0}};

        head_raddr = cur_slot;
        tail_raddr = lat_target_slot;
        next_raddr = lat_qp;
        prev_raddr = lat_qp;
        info_raddr = lat_qp;

        case (state)
            S_INIT: begin
                if (init_idx < TW_SLOTS[QP_BITS-1:0]) begin
                    head_we    = 1'b1; head_waddr = init_idx[TW_BITS-1:0]; head_wdata = {PTR_W{1'b0}};
                    tail_we    = 1'b1; tail_waddr = init_idx[TW_BITS-1:0]; tail_wdata = {PTR_W{1'b0}};
                end
                next_we = 1'b1; next_waddr = init_idx; next_wdata = {PTR_W{1'b0}};
                prev_we = 1'b1; prev_waddr = init_idx; prev_wdata = {PTR_W{1'b0}};
                info_we = 1'b1; info_waddr = init_idx; info_wdata = {INFO_W{1'b0}};
            end

            S_IDLE: begin
                if (cmd_valid && pending_ticks == 8'd0) begin
                    info_raddr = cmd_qp;
                    prev_raddr = cmd_qp;
                    next_raddr = cmd_qp;
                end
            end

            S_UNLINK_RD: begin
                info_raddr = lat_qp;
                prev_raddr = lat_qp;
                next_raddr = lat_qp;
            end

            S_UNLINK_WR: begin
                if (info_rd_q[TW_BITS]) begin
                    info_we    = 1'b1;
                    info_waddr = lat_qp;
                    info_wdata = {INFO_W{1'b0}};
                    if (prev_rd_q[QP_BITS]) begin
                        next_we    = 1'b1;
                        next_waddr = prev_rd_q[QP_BITS-1:0];
                        next_wdata = next_rd_q;
                    end else begin
                        head_we    = 1'b1;
                        head_waddr = info_rd_q[TW_BITS-1:0];
                        head_wdata = next_rd_q;
                    end
                    if (next_rd_q[QP_BITS]) begin
                        prev_we    = 1'b1;
                        prev_waddr = next_rd_q[QP_BITS-1:0];
                        prev_wdata = prev_rd_q;
                    end else begin
                        tail_we    = 1'b1;
                        tail_waddr = info_rd_q[TW_BITS-1:0];
                        tail_wdata = prev_rd_q;
                    end
                end
                tail_raddr = lat_target_slot;
            end

            S_APPEND_RD: begin
                tail_raddr = lat_target_slot;
            end

            S_APPEND_WR1: begin
                info_we    = 1'b1; info_waddr = lat_qp;          info_wdata = {1'b1, lat_target_slot};
                next_we    = 1'b1; next_waddr = lat_qp;          next_wdata = {PTR_W{1'b0}};
                prev_we    = 1'b1; prev_waddr = lat_qp;          prev_wdata = tail_rd_q;
                tail_we    = 1'b1; tail_waddr = lat_target_slot; tail_wdata = {1'b1, lat_qp};
                if (!tail_rd_q[QP_BITS]) begin
                    head_we    = 1'b1;
                    head_waddr = lat_target_slot;
                    head_wdata = {1'b1, lat_qp};
                end
            end

            S_APPEND_WR2: begin
                next_we    = 1'b1;
                next_waddr = lat_tail[QP_BITS-1:0];
                next_wdata = {1'b1, lat_qp};
            end

            S_TICK_RD: begin
                head_raddr = cur_slot;
            end

            S_TICK_POP: begin
                if (head_rd_q[QP_BITS]) begin
                    next_raddr = head_rd_q[QP_BITS-1:0];
                end
            end

            S_TICK_NEXT: begin
                // Unlink pop_qp from head of cur_slot
                info_we    = 1'b1; info_waddr = pop_qp;   info_wdata = {INFO_W{1'b0}};
                head_we    = 1'b1; head_waddr = cur_slot; head_wdata = next_rd_q;
                if (next_rd_q[QP_BITS]) begin
                    prev_we    = 1'b1;
                    prev_waddr = next_rd_q[QP_BITS-1:0];
                    prev_wdata = {PTR_W{1'b0}};
                end else begin
                    tail_we    = 1'b1;
                    tail_waddr = cur_slot;
                    tail_wdata = {PTR_W{1'b0}};
                end
            end

            S_TICK_EMIT: begin
                head_raddr = cur_slot;
            end

            default: ;
        endcase
    end

    always @(posedge clk) begin
        if (head_we) tw_head[head_waddr] <= head_wdata;
        if (tail_we) tw_tail[tail_waddr] <= tail_wdata;
        if (next_we) tw_next[next_waddr] <= next_wdata;
        if (prev_we) tw_prev[prev_waddr] <= prev_wdata;
        if (info_we) tw_info[info_waddr] <= info_wdata;

        head_rd_q <= tw_head[head_raddr];
        tail_rd_q <= tw_tail[tail_raddr];
        next_rd_q <= tw_next[next_raddr];
        prev_rd_q <= tw_prev[prev_raddr];
        info_rd_q <= tw_info[info_raddr];
        qry_rd_q  <= tw_info[qry_qp];
    end

    always @(*) begin
        qry_active = qry_rd_q[TW_BITS];
        qry_slot   = qry_rd_q[TW_BITS-1:0];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= S_INIT;
            init_idx        <= {QP_BITS{1'b0}};
            init_done       <= 1'b0;
            cur_slot        <= {TW_BITS{1'b0}};
            pending_ticks   <= 8'd0;
            lat_arm         <= 1'b0;
            lat_qp          <= {QP_BITS{1'b0}};
            lat_target_slot <= {TW_BITS{1'b0}};
            lat_tail        <= {PTR_W{1'b0}};
            pop_qp          <= {QP_BITS{1'b0}};
            exp_valid       <= 1'b0;
            exp_qp          <= {QP_BITS{1'b0}};
        end else begin
            // Accumulate incoming ticks unless consuming one right now
            if (timer_tick && !(state == S_IDLE && pending_ticks != 8'd0)) begin
                if (pending_ticks != 8'hFF)
                    pending_ticks <= pending_ticks + 8'd1;
            end else if (!timer_tick && (state == S_IDLE && pending_ticks != 8'd0)) begin
                pending_ticks <= pending_ticks - 8'd1;
            end

            case (state)
                S_INIT: begin
                    if (init_idx == (QP_NUM - 1)) begin
                        init_done <= 1'b1;
                        state     <= S_IDLE;
                    end else begin
                        init_idx <= init_idx + {{(QP_BITS-1){1'b0}}, 1'b1};
                    end
                end

                S_IDLE: begin
                    exp_valid <= 1'b0;
                    if (pending_ticks != 8'd0) begin
                        cur_slot <= cur_slot + {{(TW_BITS-1){1'b0}}, 1'b1};
                        state    <= S_TICK_RD;
                    end else if (cmd_valid) begin
                        lat_arm         <= cmd_arm;
                        lat_qp          <= cmd_qp;
                        lat_target_slot <= cur_slot + ((cmd_delay == {TW_BITS{1'b0}})
                                           ? {{(TW_BITS-1){1'b0}}, 1'b1} : cmd_delay);
                        state           <= S_UNLINK_WR;
                    end
                end

                S_UNLINK_RD: begin
                    state <= S_UNLINK_WR;
                end

                S_UNLINK_WR: begin
                    if (lat_arm)
                        state <= S_APPEND_RD;
                    else
                        state <= S_IDLE;
                end

                S_APPEND_RD: begin
                    state <= S_APPEND_WR1;
                end

                S_APPEND_WR1: begin
                    lat_tail <= tail_rd_q;
                    if (tail_rd_q[QP_BITS])
                        state <= S_APPEND_WR2;
                    else
                        state <= S_IDLE;
                end

                S_APPEND_WR2: begin
                    state <= S_IDLE;
                end

                S_TICK_RD: begin
                    state <= S_TICK_POP;
                end

                S_TICK_POP: begin
                    if (head_rd_q[QP_BITS]) begin
                        pop_qp <= head_rd_q[QP_BITS-1:0];
                        state  <= S_TICK_NEXT;
                    end else begin
                        state  <= S_IDLE;
                    end
                end

                S_TICK_NEXT: begin
                    exp_valid <= 1'b1;
                    exp_qp    <= pop_qp;
                    state     <= S_TICK_EMIT;
                end

                S_TICK_EMIT: begin
                    if (exp_ready) begin
                        exp_valid <= 1'b0;
                        state     <= S_TICK_RD;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

// ----------------------------------------------------------------------------
// 16-Entry Fully-Associative L1 QP Context Hot Cache (write-through coherent)
// Caches static/routing QP fields (128 bits) for fast TX/RX lookup.
// ----------------------------------------------------------------------------
module roce_qp_cache #(
    parameter QP_BITS = 10,
    parameter ENTRIES = 16
) (
    input  wire               clk,
    input  wire               rst_n,

    // Lookup port A (TX)
    input  wire [QP_BITS-1:0] lkp_a_qp,
    output reg                lkp_a_hit,
    output reg  [63:0]        lkp_a_cfg0,
    output reg  [63:0]        lkp_a_cfg1,

    // Lookup port B (RX)
    input  wire [QP_BITS-1:0] lkp_b_qp,
    output reg                lkp_b_hit,
    output reg  [63:0]        lkp_b_cfg0,
    output reg  [63:0]        lkp_b_cfg1,

    // Fill / Coherent update port
    input  wire               upd_en,
    input  wire               upd_inval_only,
    input  wire [QP_BITS-1:0] upd_qp,
    input  wire [63:0]        upd_cfg0,
    input  wire [63:0]        upd_cfg1
);
    reg [ENTRIES-1:0]         c_valid;
    reg [ENTRIES*QP_BITS-1:0] c_tag;
    reg [ENTRIES*64-1:0]      c_cfg0;
    reg [ENTRIES*64-1:0]      c_cfg1;
    reg [3:0]                 repl_ptr;

    integer ia, ib, iu, iw;
    reg               upd_hit;
    reg [3:0]         upd_hit_idx;

    always @(*) begin
        lkp_a_hit  = 1'b0;
        lkp_a_cfg0 = 64'd0;
        lkp_a_cfg1 = 64'd0;
        for (ia = 0; ia < ENTRIES; ia = ia + 1) begin
            if (c_valid[ia] && (c_tag[ia*QP_BITS +: QP_BITS] == lkp_a_qp)) begin
                lkp_a_hit  = 1'b1;
                lkp_a_cfg0 = c_cfg0[ia*64 +: 64];
                lkp_a_cfg1 = c_cfg1[ia*64 +: 64];
            end
        end
    end

    always @(*) begin
        lkp_b_hit  = 1'b0;
        lkp_b_cfg0 = 64'd0;
        lkp_b_cfg1 = 64'd0;
        for (ib = 0; ib < ENTRIES; ib = ib + 1) begin
            if (c_valid[ib] && (c_tag[ib*QP_BITS +: QP_BITS] == lkp_b_qp)) begin
                lkp_b_hit  = 1'b1;
                lkp_b_cfg0 = c_cfg0[ib*64 +: 64];
                lkp_b_cfg1 = c_cfg1[ib*64 +: 64];
            end
        end
    end

    always @(*) begin
        upd_hit     = 1'b0;
        upd_hit_idx = 4'd0;
        for (iu = 0; iu < ENTRIES; iu = iu + 1) begin
            if (c_valid[iu] && (c_tag[iu*QP_BITS +: QP_BITS] == upd_qp)) begin
                upd_hit     = 1'b1;
                upd_hit_idx = iu[3:0];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            repl_ptr <= 4'd0;
            c_valid  <= {ENTRIES{1'b0}};
            c_tag    <= {(ENTRIES*QP_BITS){1'b0}};
            c_cfg0   <= {(ENTRIES*64){1'b0}};
            c_cfg1   <= {(ENTRIES*64){1'b0}};
        end else if (upd_en) begin
            if (upd_inval_only) begin
                if (upd_hit) begin
                    for (iw = 0; iw < ENTRIES; iw = iw + 1) begin
                        if (iw[3:0] == upd_hit_idx)
                            c_valid[iw] <= 1'b0;
                    end
                end
            end else if (upd_hit) begin
                for (iw = 0; iw < ENTRIES; iw = iw + 1) begin
                    if (iw[3:0] == upd_hit_idx) begin
                        c_cfg0[iw*64 +: 64] <= upd_cfg0;
                        c_cfg1[iw*64 +: 64] <= upd_cfg1;
                    end
                end
            end else begin
                for (iw = 0; iw < ENTRIES; iw = iw + 1) begin
                    if (iw[3:0] == repl_ptr) begin
                        c_valid[iw]                  <= 1'b1;
                        c_tag[iw*QP_BITS +: QP_BITS] <= upd_qp;
                        c_cfg0[iw*64 +: 64]          <= upd_cfg0;
                        c_cfg1[iw*64 +: 64]          <= upd_cfg1;
                    end
                end
                repl_ptr <= repl_ptr + 4'd1;
            end
        end
    end
endmodule

// ----------------------------------------------------------------------------
// 1024-Entry 4-Way Set-Associative Memory Region (MR) Protection Table
// + 16-Entry L1 MR Translation Cache + Wrap-Safe 48-bit VA Bounds Checker
// Entry width: 149 bits = {valid[0], perm[3:0], pd[15:0], rkey[31:0],
//                          base_va[47:0], length[31:0], dma_base[15:0]}
// ----------------------------------------------------------------------------
module roce_mr_table #(
    parameter MR_SET_BITS = 8,
    parameter CACHE_NUM   = 16
) (
    input  wire        clk,
    input  wire        rst_n,
    output reg         init_done,

    // CSR write port
    input  wire        wr_en,
    input  wire [1:0]  wr_way,
    input  wire        wr_valid,
    input  wire [3:0]  wr_perm,
    input  wire [15:0] wr_pd,
    input  wire [31:0] wr_rkey,
    input  wire [47:0] wr_base_va,
    input  wire [31:0] wr_length,
    input  wire [15:0] wr_dma_base,

    // Lookup request (2-cycle pipelined: cycle 0 req -> cycle 2 result)
    input  wire        lkp_req,
    input  wire [31:0] lkp_rkey,
    input  wire [15:0] lkp_pd,
    input  wire [3:0]  lkp_perm_mask,
    input  wire [63:0] lkp_va,
    input  wire [31:0] lkp_dmalen,

    output reg         lkp_done,
    output reg         lkp_ok,
    output reg  [15:0] lkp_dma_addr
);
    localparam MR_SETS = (1 << MR_SET_BITS);
    localparam ENTRY_W = 149;

    // 4-way BRAM banks
    reg [ENTRY_W-1:0] way0_mem [0:MR_SETS-1];
    reg [ENTRY_W-1:0] way1_mem [0:MR_SETS-1];
    reg [ENTRY_W-1:0] way2_mem [0:MR_SETS-1];
    reg [ENTRY_W-1:0] way3_mem [0:MR_SETS-1];

    // 16-entry L1 MR translation cache (flattened packed vectors for clean FF synthesis)
    reg [CACHE_NUM-1:0]         mc_valid;
    reg [CACHE_NUM*32-1:0]      mc_rkey;
    reg [CACHE_NUM*ENTRY_W-1:0] mc_entry;
    reg [3:0]                   mc_repl_ptr;

    function [MR_SET_BITS-1:0] rkey_hash;
        input [31:0] k;
        begin
            rkey_hash = k[7:0] ^ k[15:8] ^ k[23:16] ^ k[31:24];
        end
    endfunction

    reg [MR_SET_BITS-1:0] init_idx;
    wire [MR_SET_BITS-1:0] wr_set  = rkey_hash(wr_rkey);
    wire [MR_SET_BITS-1:0] lkp_set = rkey_hash(lkp_rkey);
    wire [ENTRY_W-1:0]     wr_pack = {wr_valid, wr_perm, wr_pd, wr_rkey,
                                      wr_base_va, wr_length, wr_dma_base};

    reg [ENTRY_W-1:0] w0_q, w1_q, w2_q, w3_q;

    // BRAM write + sync read
    wire w0_we = (!init_done) || (wr_en && (wr_way == 2'd0));
    wire w1_we = (!init_done) || (wr_en && (wr_way == 2'd1));
    wire w2_we = (!init_done) || (wr_en && (wr_way == 2'd2));
    wire w3_we = (!init_done) || (wr_en && (wr_way == 2'd3));
    wire [MR_SET_BITS-1:0] w_addr = (!init_done) ? init_idx : wr_set;
    wire [ENTRY_W-1:0]     w_data = (!init_done) ? {ENTRY_W{1'b0}} : wr_pack;

    always @(posedge clk) begin
        if (w0_we) way0_mem[w_addr] <= w_data;
        if (w1_we) way1_mem[w_addr] <= w_data;
        if (w2_we) way2_mem[w_addr] <= w_data;
        if (w3_we) way3_mem[w_addr] <= w_data;

        w0_q <= way0_mem[lkp_set];
        w1_q <= way1_mem[lkp_set];
        w2_q <= way2_mem[lkp_set];
        w3_q <= way3_mem[lkp_set];
    end

    // Pipeline stage 1 registers
    reg        s1_valid;
    reg [31:0] s1_rkey;
    reg [15:0] s1_pd;
    reg [3:0]  s1_perm_mask;
    reg [63:0] s1_va;
    reg [31:0] s1_dmalen;
    reg        s1_cache_hit;
    reg [ENTRY_W-1:0] s1_cache_entry;

    integer j;
    reg        mc_hit_comb;
    reg [ENTRY_W-1:0] mc_entry_comb;

    always @(*) begin
        mc_hit_comb   = 1'b0;
        mc_entry_comb = {ENTRY_W{1'b0}};
        for (j = 0; j < CACHE_NUM; j = j + 1) begin
            if (mc_valid[j] && (mc_rkey[j*32 +: 32] == lkp_rkey)) begin
                mc_hit_comb   = 1'b1;
                mc_entry_comb = mc_entry[j*ENTRY_W +: ENTRY_W];
            end
        end
    end

    // Stage 1 -> Stage 2: 4-way tag compare & selection
    wire m0_hit = w0_q[148] && (w0_q[127:96] == s1_rkey);
    wire m1_hit = w1_q[148] && (w1_q[127:96] == s1_rkey);
    wire m2_hit = w2_q[148] && (w2_q[127:96] == s1_rkey);
    wire m3_hit = w3_q[148] && (w3_q[127:96] == s1_rkey);

    wire any_way_hit = s1_cache_hit || m0_hit || m1_hit || m2_hit || m3_hit;
    wire [ENTRY_W-1:0] sel_entry = s1_cache_hit ? s1_cache_entry :
                                   m0_hit ? w0_q :
                                   m1_hit ? w1_q :
                                   m2_hit ? w2_q : w3_q;

    wire        sel_valid    = sel_entry[148];
    wire [3:0]  sel_perm     = sel_entry[147:144];
    wire [15:0] sel_pd       = sel_entry[143:128];
    wire [47:0] sel_base_va  = sel_entry[95:48];
    wire [31:0] sel_length   = sel_entry[47:16];
    wire [15:0] sel_dma_base = sel_entry[15:0];

    // Wrap-safe 48-bit VA bounds & 8-byte DMA word alignment check
    wire        va_canonical = (s1_va[63:48] == 16'd0);
    wire        va_ge_base   = (s1_va[47:0] >= sel_base_va);
    wire [47:0] va_offset    = s1_va[47:0] - sel_base_va;
    wire        va_aligned   = (va_offset[2:0] == 3'd0);
    wire [48:0] va_end_off   = {1'b0, va_offset} + {17'd0, s1_dmalen};
    wire        bounds_ok    = va_canonical && va_ge_base && va_aligned && (va_end_off <= {17'd0, sel_length});
    wire        pd_ok        = (sel_pd == s1_pd);
    wire        perm_ok      = ((sel_perm & s1_perm_mask) == s1_perm_mask);
    wire        all_ok       = any_way_hit && sel_valid && pd_ok && perm_ok && bounds_ok;
    wire [15:0] calc_dma     = sel_dma_base + va_offset[18:3];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init_idx       <= {MR_SET_BITS{1'b0}};
            init_done      <= 1'b0;
            s1_valid       <= 1'b0;
            s1_rkey        <= 32'd0;
            s1_pd          <= 16'd0;
            s1_perm_mask   <= 4'd0;
            s1_va          <= 64'd0;
            s1_dmalen      <= 32'd0;
            s1_cache_hit   <= 1'b0;
            s1_cache_entry <= {ENTRY_W{1'b0}};
            lkp_done       <= 1'b0;
            lkp_ok         <= 1'b0;
            lkp_dma_addr   <= 16'd0;
            mc_repl_ptr    <= 4'd0;
            mc_valid       <= {CACHE_NUM{1'b0}};
            mc_rkey        <= {(CACHE_NUM*32){1'b0}};
            mc_entry       <= {(CACHE_NUM*ENTRY_W){1'b0}};
        end else begin
            if (!init_done) begin
                if (init_idx == (MR_SETS - 1))
                    init_done <= 1'b1;
                else
                    init_idx <= init_idx + {{(MR_SET_BITS-1){1'b0}}, 1'b1};
            end

            // Coherent L1 MR cache update/invalidate on CSR write (also invalidates evicted set entries)
            if (wr_en) begin
                for (j = 0; j < CACHE_NUM; j = j + 1) begin
                    if (mc_valid[j] && (mc_rkey[j*32 +: 32] == wr_rkey)) begin
                        mc_valid[j]                      <= wr_valid;
                        mc_entry[j*ENTRY_W +: ENTRY_W]   <= wr_pack;
                    end else if (mc_valid[j] && (rkey_hash(mc_rkey[j*32 +: 32]) == wr_set)) begin
                        mc_valid[j]                      <= 1'b0;
                    end
                end
            end else if (s1_valid && !s1_cache_hit && (m0_hit || m1_hit || m2_hit || m3_hit)) begin
                mc_valid[mc_repl_ptr]                        <= 1'b1;
                mc_rkey[mc_repl_ptr*32 +: 32]                <= s1_rkey;
                mc_entry[mc_repl_ptr*ENTRY_W +: ENTRY_W]     <= sel_entry;
                mc_repl_ptr                                  <= mc_repl_ptr + 4'd1;
            end

            // Stage 1 latch
            s1_valid       <= lkp_req;
            s1_rkey        <= lkp_rkey;
            s1_pd          <= lkp_pd;
            s1_perm_mask   <= lkp_perm_mask;
            s1_va          <= lkp_va;
            s1_dmalen      <= lkp_dmalen;
            s1_cache_hit   <= mc_hit_comb;
            s1_cache_entry <= mc_entry_comb;

            // Stage 2 output
            lkp_done       <= s1_valid;
            lkp_ok         <= all_ok;
            lkp_dma_addr   <= calc_dma;
        end
    end
endmodule

// ============================================================================
// TOP MODULE: rdma_roce_engine
// ============================================================================
module rdma_roce_engine #(
    parameter QP_BITS      = 10,   // 1024 Queue Pairs
    parameter MR_SET_BITS  = 8,    // 256 sets x 4 ways = 1024 Memory Regions
    parameter DMA_ADDR_W   = 16,   // 65536 x 64b = 512 KB Host DMA Buffer
    parameter RTX_ADDR_W   = 16,   // 65536 x 64b = 512 KB Retransmit Payload Buffer
    parameter WIN_BITS     = 3,    // 8 in-flight packets per QP (8192 descriptors)
    parameter TW_BITS      = 8,    // 256-slot Retransmission Timer Wheel
    parameter QP_CACHE_NUM = 16    // 16-entry L1 QP Context Hot Cache
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        timer_tick,

    // 64-bit AXI-Stream Network TX (RoCEv2 frames out)
    output wire [63:0] tx_tdata,
    output wire [7:0]  tx_tkeep,
    output wire        tx_tvalid,
    input  wire        tx_tready,
    output wire        tx_tlast,

    // 64-bit AXI-Stream Network RX (RoCEv2 frames in)
    input  wire [63:0] rx_tdata,
    input  wire [7:0]  rx_tkeep,
    input  wire        rx_tvalid,
    output wire        rx_tready,
    input  wire        rx_tlast,

    // 16-bit Host CSR / Config / WQE / CQE / DMA Control Bus
    input  wire        cfg_wr,
    input  wire        cfg_rd,
    input  wire [5:0]  cfg_addr,
    input  wire [15:0] cfg_wdata,
    output reg  [15:0] cfg_rdata,
    output reg         cfg_rvalid,
    output wire        cqe_avail
);
    // ------------------------------------------------------------------------
    // Constants & Protocol Definitions (InfiniBand RoCEv2 RC)
    // ------------------------------------------------------------------------
    localparam QP_NUM    = (1 << QP_BITS);
    localparam DMA_DEPTH = (1 << DMA_ADDR_W);
    localparam RTX_DEPTH = (1 << RTX_ADDR_W);
    localparam DESC_BITS = QP_BITS + WIN_BITS;
    localparam DESC_NUM  = (1 << DESC_BITS);

    // IB RC OpCodes
    localparam [7:0]
        OP_RDMA_WRITE_ONLY = 8'h0A,
        OP_RDMA_READ_REQ   = 8'h0C,
        OP_RDMA_READ_RESP  = 8'h10,
        OP_ACK             = 8'h11;

    // AETH Syndromes
    localparam [7:0]
        SYN_ACK_UNLIM = 8'h1F,
        SYN_NAK_SEQ   = 8'h60,
        SYN_NAK_INV   = 8'h61,
        SYN_NAK_ACC   = 8'h62,
        SYN_NAK_OP    = 8'h63;

    // QP States
    localparam [2:0]
        QP_RESET = 3'd0,
        QP_INIT  = 3'd1,
        QP_RTR   = 3'd2,
        QP_RTS   = 3'd3,
        QP_ERR   = 3'd4;

    // CQE Status Codes
    localparam [5:0]
        CQE_OK        = 6'd0,
        CQE_REM_ACC   = 6'd1,
        CQE_RETRY_EXC = 6'd2,
        CQE_REM_OP    = 6'd3;

    // RoCEv2 ICRC-32 state after 8 virtual 0xFF bytes fed into 0xFFFFFFFF
    localparam [31:0] ICRC_INIT_8XFF = 32'hDEBB20E3;
    localparam [31:0] ICRC_RESIDUE   = 32'hDEBB20E3;

    // ------------------------------------------------------------------------
    // Global Configuration & Staging Registers
    // ------------------------------------------------------------------------
    reg [47:0] local_mac;
    reg [31:0] local_ip;
    reg [7:0]  rtx_timeout_ticks;
    reg [3:0]  default_max_retry;
    reg        rnr_mode_en;

    reg [9:0]  stg_qp_idx;
    reg [1:0]  stg_mr_way;
    reg [2:0]  stg_qp_state;
    reg [3:0]  stg_max_retry;
    reg        stg_ack_req_en;
    reg [7:0]  stg_credit_win;
    reg [15:0] stg_pd;
    reg [23:0] stg_rem_qpn;
    reg [7:0]  stg_opcode;
    reg [31:0] stg_rem_ip;
    reg [47:0] stg_rem_mac;
    reg [23:0] stg_sq_psn;
    reg [23:0] stg_rq_epsn;
    reg [63:0] stg_va;
    reg [31:0] stg_rkey;
    reg [31:0] stg_len;
    reg [15:0] stg_dma_addr;
    reg        stg_mr_valid;
    reg [3:0]  stg_mr_perm;
    reg [23:0] stg_wr_id;
    reg [63:0] stg_dma_wdata;
    reg [63:0] stg_dma_rdata;

    // QP Readback Registers
    reg [23:0] qp_rd_sq_psn;
    reg [23:0] qp_rd_sq_una;
    reg [23:0] qp_rd_rq_epsn;
    reg [23:0] qp_rd_rq_msn;
    reg [2:0]  qp_rd_state;
    reg [3:0]  qp_rd_retry_cnt;
    reg        qp_rd_tmr_act;
    reg [7:0]  qp_rd_tmr_slot;

    // CQE Readback Registers
    reg [9:0]  cqe_rd_qp;
    reg [5:0]  cqe_rd_status;
    reg [7:0]  cqe_rd_opcode;
    reg [7:0]  cqe_rd_syndrome;
    reg [23:0] cqe_rd_psn;
    reg [23:0] cqe_rd_wr_id;
    reg [15:0] cqe_rd_dmalen;

    // Telemetry / Error Counters
    reg [15:0] cnt_tx_pkts;
    reg [15:0] cnt_rx_pkts;
    reg [15:0] cnt_icrc_err;
    reg [15:0] cnt_seq_err;
    reg [15:0] cnt_mr_err;
    reg [15:0] cnt_rtx_pkts;
    reg [15:0] cnt_ack_tx;
    reg [15:0] cnt_dup_pkts;
    reg [15:0] cnt_qp_cache_hits;
    reg [15:0] cnt_qp_err;

    // ------------------------------------------------------------------------
    // Doorbell Pulses & Pending Flags
    // ------------------------------------------------------------------------
    wire db_write     = cfg_wr && (cfg_addr == 6'h07);
    wire db_qp_cfg    = db_write && (cfg_wdata == 16'h0001);
    wire db_qp_read   = db_write && (cfg_wdata == 16'h0002);
    wire db_mr_commit = db_write && (cfg_wdata == 16'h0003);
    wire db_push_wqe  = db_write && (cfg_wdata == 16'h0004);
    wire db_dma_wr    = db_write && (cfg_wdata == 16'h0005);
    wire db_dma_rd    = db_write && (cfg_wdata == 16'h0006);
    wire db_pop_cqe   = db_write && (cfg_wdata == 16'h0007);

    reg        pend_csr_qp_rd;
    reg [1:0]  pend_csr_qp_rd_d;
    reg        pend_csr_dma_wr;
    reg        pend_csr_dma_rd;
    reg        pend_csr_dma_rd_d;
    reg [15:0] csr_dma_op_addr;
    reg [63:0] csr_dma_op_data;

    // ------------------------------------------------------------------------
    // Synchronous BRAM Memories
    // ------------------------------------------------------------------------
    // 1. QP Context BRAM Banks (1024 entries each)
    //    qp_cfg_0:      {remote_mac[47:0], pd[15:0]}
    //    qp_cfg_1:      {remote_ip[31:0], remote_qpn[23:0], qp_state[2:0], max_retry[3:0], ack_req_en[0]}
    //    qp_sq_tx_ram:  {sq_psn[23:0], credit_win[7:0]} (32b) - TX-owned (+ CSR init), never written by RX
    //    qp_sq_una_ram: sq_una_psn[23:0]                (24b) - RX-owned (+ CSR init), never written by TX
    //    qp_retry_ram:  retry_cnt[3:0]                  (4b)  - arbitrated RX/TX (+ CSR init)
    //    qp_rq_ram:     {rq_epsn[23:0], rq_msn[23:0], rq_rnr_flag[0], rq_credits[4:0], rq_pad[9:0]} (64b)
    reg [63:0] qp_cfg_0      [0:QP_NUM-1];
    reg [63:0] qp_cfg_1      [0:QP_NUM-1];
    reg [31:0] qp_sq_tx_ram  [0:QP_NUM-1];
    reg [23:0] qp_sq_una_ram [0:QP_NUM-1];
    reg [3:0]  qp_retry_ram  [0:QP_NUM-1];
    reg [63:0] qp_rq_ram     [0:QP_NUM-1];

    // 2. Host DMA Buffer: 8 byte-wide synchronous BRAM banks (65536 x 64b = 512 KB)
    reg [7:0] host_dma_b0 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b1 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b2 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b3 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b4 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b5 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b6 [0:DMA_DEPTH-1];
    reg [7:0] host_dma_b7 [0:DMA_DEPTH-1];

    // 3. Retransmit Payload Buffer (65536 x 64b = 512 KB)
    reg [63:0] rtx_pay_mem [0:RTX_DEPTH-1];

    // 4. In-Flight SQ Descriptor Table (8192 x 192b = 1024 QPs x 8 window slots)
    //    {valid[0], opcode[7:0], psn[23:0], local_dma_addr[15:0], rtx_buf_ptr[15:0],
    //     dmalen[15:0], rkey[31:0], remote_va[47:0], wr_id[23:0], pad[6:0]}
    reg [191:0] rtx_desc_mem [0:DESC_NUM-1];

    // 5. RX Payload Staging Buffer (512 x 64b = 4 KB)
    reg [63:0] rx_stage_mem [0:511];

    // ------------------------------------------------------------------------
    // Submodule Instantiations
    // ------------------------------------------------------------------------
    // Timer Wheel
    wire               tw_init_done;
    reg                tw_cmd_valid;
    reg                tw_cmd_arm;
    reg  [QP_BITS-1:0] tw_cmd_qp;
    reg  [TW_BITS-1:0] tw_cmd_delay;
    wire               tw_cmd_ready;
    wire               tw_exp_valid;
    wire [QP_BITS-1:0] tw_exp_qp;
    wire               tw_exp_ready;
    wire               tw_qry_active;
    wire [TW_BITS-1:0] tw_qry_slot;

    roce_timer_wheel #(
        .QP_BITS(QP_BITS),
        .TW_BITS(TW_BITS)
    ) u_timer_wheel (
        .clk        (clk),
        .rst_n      (rst_n),
        .init_done  (tw_init_done),
        .timer_tick (timer_tick),
        .cmd_valid  (tw_cmd_valid),
        .cmd_arm    (tw_cmd_arm),
        .cmd_qp     (tw_cmd_qp),
        .cmd_delay  (tw_cmd_delay),
        .cmd_ready  (tw_cmd_ready),
        .exp_valid  (tw_exp_valid),
        .exp_qp     (tw_exp_qp),
        .exp_ready  (tw_exp_ready),
        .qry_qp     (stg_qp_idx),
        .qry_active (tw_qry_active),
        .qry_slot   (tw_qry_slot)
    );

    // 4-Way MR Protection Table + L1 MR Cache
    wire        mr_init_done;
    reg         mr_lkp_req;
    reg  [31:0] mr_lkp_rkey;
    reg  [15:0] mr_lkp_pd;
    reg  [3:0]  mr_lkp_perm;
    reg  [63:0] mr_lkp_va;
    reg  [31:0] mr_lkp_len;
    wire        mr_lkp_done;
    wire        mr_lkp_ok;
    wire [15:0] mr_lkp_dma_addr;

    roce_mr_table #(
        .MR_SET_BITS(MR_SET_BITS),
        .CACHE_NUM  (16)
    ) u_mr_table (
        .clk           (clk),
        .rst_n         (rst_n),
        .init_done     (mr_init_done),
        .wr_en         (db_mr_commit),
        .wr_way        (stg_mr_way),
        .wr_valid      (stg_mr_valid),
        .wr_perm       (stg_mr_perm),
        .wr_pd         (stg_pd),
        .wr_rkey       (stg_rkey),
        .wr_base_va    (stg_va[47:0]),
        .wr_length     (stg_len),
        .wr_dma_base   (stg_dma_addr),
        .lkp_req       (mr_lkp_req),
        .lkp_rkey      (mr_lkp_rkey),
        .lkp_pd        (mr_lkp_pd),
        .lkp_perm_mask (mr_lkp_perm),
        .lkp_va        (mr_lkp_va),
        .lkp_dmalen    (mr_lkp_len),
        .lkp_done      (mr_lkp_done),
        .lkp_ok        (mr_lkp_ok),
        .lkp_dma_addr  (mr_lkp_dma_addr)
    );

    // 16-Entry L1 QP Context Hot Cache
    wire [QP_BITS-1:0] qpc_a_qp;
    wire               qpc_a_hit;
    wire [63:0]        qpc_a_cfg0;
    wire [63:0]        qpc_a_cfg1;
    wire [QP_BITS-1:0] qpc_b_qp;
    wire               qpc_b_hit;
    wire [63:0]        qpc_b_cfg0;
    wire [63:0]        qpc_b_cfg1;
    reg                qpc_upd_en;
    reg                qpc_upd_inval;
    reg  [QP_BITS-1:0] qpc_upd_qp;
    reg  [63:0]        qpc_upd_cfg0;
    reg  [63:0]        qpc_upd_cfg1;

    roce_qp_cache #(
        .QP_BITS(QP_BITS),
        .ENTRIES(QP_CACHE_NUM)
    ) u_qp_cache (
        .clk           (clk),
        .rst_n         (rst_n),
        .lkp_a_qp      (qpc_a_qp),
        .lkp_a_hit     (qpc_a_hit),
        .lkp_a_cfg0    (qpc_a_cfg0),
        .lkp_a_cfg1    (qpc_a_cfg1),
        .lkp_b_qp      (qpc_b_qp),
        .lkp_b_hit     (qpc_b_hit),
        .lkp_b_cfg0    (qpc_b_cfg0),
        .lkp_b_cfg1    (qpc_b_cfg1),
        .upd_en        (qpc_upd_en),
        .upd_inval_only(qpc_upd_inval),
        .upd_qp        (qpc_upd_qp),
        .upd_cfg0      (qpc_upd_cfg0),
        .upd_cfg1      (qpc_upd_cfg1)
    );

    // FIFOs
    // 1. WQE FIFO: 512 x 160b
    //    {qp_idx[9:0], opcode[7:0], local_dma_addr[15:0], remote_va[47:0],
    //     rkey[31:0], dmalen[15:0], wr_id[23:0], pad[5:0]} = 160 bits
    wire [159:0] wqe_wr_data = {stg_qp_idx, stg_opcode, stg_dma_addr, stg_va[47:0],
                                stg_rkey, stg_len[15:0], stg_wr_id, 6'd0};
    wire         wqe_full, wqe_empty;
    wire [159:0] wqe_rd_data;
    reg          wqe_rd_en;
    wire [9:0]   wqe_count;

    roce_sync_fifo #(.WIDTH(160), .DEPTH_B(9)) u_wqe_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(db_push_wqe), .wr_data(wqe_wr_data), .full(wqe_full),
        .rd_en(wqe_rd_en),   .rd_data(wqe_rd_data), .empty(wqe_empty),
        .count(wqe_count)
    );

    // 2. CQE FIFO: 512 x 96b
    //    {qp_idx[9:0], status[5:0], opcode[7:0], syndrome[7:0], psn[23:0],
    //     wr_id[23:0], dmalen[15:0]} = 96 bits
    reg          cqe_wr_en;
    reg  [95:0]  cqe_wr_data;
    wire         cqe_full, cqe_empty;
    wire [95:0]  cqe_rd_data;
    wire [9:0]   cqe_count;

    roce_sync_fifo #(.WIDTH(96), .DEPTH_B(9)) u_cqe_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(cqe_wr_en),  .wr_data(cqe_wr_data), .full(cqe_full),
        .rd_en(db_pop_cqe), .rd_data(cqe_rd_data), .empty(cqe_empty),
        .count(cqe_count)
    );
    assign cqe_avail = !cqe_empty;

    // 3. ACK/NAK Response FIFO: 256 x 74b
    //    {qp_idx[9:0], opcode[7:0], syndrome[7:0], psn[23:0], msn[23:0]} = 74 bits
    reg          resp_wr_en;
    reg  [73:0]  resp_wr_data;
    wire         resp_full, resp_empty;
    wire [73:0]  resp_rd_data;
    reg          resp_rd_en;
    wire [8:0]   resp_count;

    roce_sync_fifo #(.WIDTH(74), .DEPTH_B(8)) u_resp_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(resp_wr_en), .wr_data(resp_wr_data), .full(resp_full),
        .rd_en(resp_rd_en), .rd_data(resp_rd_data), .empty(resp_empty),
        .count(resp_count)
    );

    // 4. RDMA Read Response FIFO: 256 x 90b
    //    {qp_idx[9:0], psn[23:0], msn[23:0], dma_addr[15:0], dmalen[15:0]} = 90 bits
    reg          rresp_wr_en;
    reg  [89:0]  rresp_wr_data;
    wire         rresp_full, rresp_empty;
    wire [89:0]  rresp_rd_data;
    reg          rresp_rd_en;
    wire [8:0]   rresp_count;

    roce_sync_fifo #(.WIDTH(90), .DEPTH_B(8)) u_rresp_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(rresp_wr_en), .wr_data(rresp_wr_data), .full(rresp_full),
        .rd_en(rresp_rd_en), .rd_data(rresp_rd_data), .empty(rresp_empty),
        .count(rresp_count)
    );

    // 5. Retransmit Trigger FIFO: 256 x 35b
    //    {is_nak[0], qp_idx[9:0], start_psn[23:0]} = 35 bits
    reg          rtx_trig_wr_en;
    reg  [34:0]  rtx_trig_wr_data;
    wire         rtx_trig_full, rtx_trig_empty;
    wire [34:0]  rtx_trig_rd_data;
    reg          rtx_trig_rd_en;
    wire [8:0]   rtx_trig_count;

    roce_sync_fifo #(.WIDTH(35), .DEPTH_B(8)) u_rtx_trig_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(rtx_trig_wr_en), .wr_data(rtx_trig_wr_data), .full(rtx_trig_full),
        .rd_en(rtx_trig_rd_en), .rd_data(rtx_trig_rd_data), .empty(rtx_trig_empty),
        .count(rtx_trig_count)
    );

    // 6. Timer Command FIFO: 128 x 19b ({arm[0], qp[9:0], delay[7:0]})
    reg          tmr_q_wr_en;
    reg  [18:0]  tmr_q_wr_data;
    wire         tmr_q_full, tmr_q_empty;
    wire [18:0]  tmr_q_rd_data;
    wire         tmr_q_rd_en = !tmr_q_empty && tw_cmd_ready;
    wire [7:0]   tmr_q_count;

    roce_sync_fifo #(.WIDTH(19), .DEPTH_B(7)) u_tmr_cmd_fifo (
        .clk(clk), .rst_n(rst_n),
        .wr_en(tmr_q_wr_en), .wr_data(tmr_q_wr_data), .full(tmr_q_full),
        .rd_en(tmr_q_rd_en), .rd_data(tmr_q_rd_data), .empty(tmr_q_empty),
        .count(tmr_q_count)
    );

    always @(*) begin
        tw_cmd_valid = !tmr_q_empty;
        tw_cmd_arm   = tmr_q_rd_data[18];
        tw_cmd_qp    = tmr_q_rd_data[17:8];
        tw_cmd_delay = tmr_q_rd_data[7:0];
    end

    wire init_done = tw_init_done && mr_init_done;

    // ------------------------------------------------------------------------
    // TX & RX State Machine Declarations
    // ------------------------------------------------------------------------
    localparam [3:0]
        TX_IDLE        = 4'd0,
        TX_FETCH_QP    = 4'd1,
        TX_FETCH_QP2   = 4'd2,
        TX_RTX_CHECK   = 4'd3,
        TX_RTX_DESC    = 4'd4,
        TX_PREP        = 4'd5,
        TX_SEND_HDR    = 4'd6,
        TX_SEND_PAY    = 4'd7,
        TX_SEND_ICRC2  = 4'd8,
        TX_COMMIT_SQ   = 4'd9;

    reg [3:0] tx_state;

    localparam [3:0]
        RX_IDLE        = 4'd0,
        RX_RECV        = 4'd1,
        RX_LKP_QP      = 4'd2,
        RX_LKP_QP2     = 4'd3,
        RX_WAIT_MR     = 4'd4,
        RX_COMMIT_DMA  = 4'd5,
        RX_RD_DESC     = 4'd6,
        RX_RD_DESC2    = 4'd7,
        RX_ACK_DONE    = 4'd8,
        RX_DROP        = 4'd9;

    reg [3:0] rx_state;

    // ------------------------------------------------------------------------
    // Shared Memory Port Arbitration & Synchronous BRAM Accesses
    // ------------------------------------------------------------------------
    // TX job registers
    reg [1:0]  tx_src;          // 0=ACK/NAK, 1=RRESP, 2=RTX, 3=WQE
    reg [9:0]  tx_qp_idx;
    reg [7:0]  tx_opcode;
    reg [7:0]  tx_syndrome;
    reg [23:0] tx_psn;
    reg [23:0] tx_msn;
    reg [15:0] tx_dma_base;
    reg [47:0] tx_rem_va;
    reg [31:0] tx_rkey;
    reg [15:0] tx_dmalen;
    reg [23:0] tx_wr_id;
    reg [15:0] tx_rtx_ptr;
    reg [15:0] tx_rtx_alloc_ptr;
    reg        tx_is_rtx_nak;
    reg [23:0] tx_rtx_cur_psn;
    reg [23:0] tx_rtx_end_psn;
    reg        tx_rtx_first;

    // Latched TX QP Context
    reg [47:0] tx_rem_mac;
    reg [31:0] tx_rem_ip;
    reg [23:0] tx_rem_qpn;
    reg [2:0]  tx_qp_state;
    reg [3:0]  tx_qp_max_retry;
    reg        tx_ack_req_en;
    reg [23:0] tx_sq_psn;
    reg [23:0] tx_sq_una_psn;
    reg [7:0]  tx_credit_win;
    reg [3:0]  tx_retry_cnt;
    reg [15:0] tx_ip_id;

    // Latched RX Packet Fields
    reg [15:0] rx_ethertype;
    reg [7:0]  rx_ip_ver_ihl;
    reg [15:0] rx_ip_tot_len;
    reg [7:0]  rx_ip_proto;
    reg [15:0] rx_udp_dport;
    reg [15:0] rx_udp_len;
    reg [7:0]  rx_bth_opcode;
    reg [1:0]  rx_bth_padcnt;
    reg [15:0] rx_bth_pkey;
    reg [23:0] rx_bth_dst_qp;
    reg        rx_bth_ack_req;
    reg [23:0] rx_bth_psn;
    reg [63:0] rx_reth_va;
    reg [31:0] rx_reth_rkey;
    reg [31:0] rx_reth_dmalen;
    reg [7:0]  rx_aeth_syndrome;
    reg [23:0] rx_aeth_msn;
    reg [31:0] rx_crc_reg;
    reg [19:0] rx_ip_csum_acc;
    reg [9:0]  rx_beat_cnt;
    reg [15:0] rx_byte_cnt;
    reg        rx_hdr_ok;
    reg        rx_icrc_ok;
    reg        rx_is_dup_read;
    reg [15:0] rx_eff_dmalen;
    reg [9:0]  rx_words_needed;
    reg [9:0]  rx_words_written;
    reg [23:0] rx_scan_psn;
    reg [23:0] rx_ack_clr_psn;
    reg [23:0] rx_ack_end_psn;
    reg [23:0] rx_ack_ok_wr_id;
    reg [15:0] rx_ack_ok_len;
    reg        rx_ack_ok_valid;
    reg [47:0] rx_pay_hold;
    reg [15:0] rx_commit_dma_addr;
    reg [8:0]  rx_commit_word_idx;
    reg [15:0] rx_commit_rem_bytes;
    reg        rx_commit_is_rresp;
    reg [23:0] rx_commit_wr_id;

    // Latched RX QP Context
    reg [15:0] rx_qp_pd;
    reg [2:0]  rx_qp_state;
    reg [3:0]  rx_qp_max_retry;
    reg [23:0] rx_sq_una_psn;
    reg [3:0]  rx_retry_cnt;
    reg [23:0] rx_rq_epsn;
    reg [23:0] rx_rq_msn;
    reg        rx_qp_cfg1_err_wr;
    reg [63:0] rx_qp_cfg0_lat;
    reg [63:0] rx_qp_cfg1_lat;

    // QP BRAM read/write signals
    reg        qp_cfg0_we, qp_cfg1_we, qp_sq_tx_we, qp_sq_una_we, qp_retry_we, qp_rq_we;
    reg [9:0]  qp_cfg0_waddr, qp_cfg1_waddr, qp_sq_tx_waddr, qp_sq_una_waddr, qp_retry_waddr, qp_rq_waddr;
    reg [63:0] qp_cfg0_wdata, qp_cfg1_wdata, qp_rq_wdata;
    reg [31:0] qp_sq_tx_wdata;
    reg [23:0] qp_sq_una_wdata;
    reg [3:0]  qp_retry_wdata;

    reg [9:0]  qp_tx_raddr, qp_rx_raddr;
    reg [63:0] qp_cfg0_tx_q, qp_cfg1_tx_q;
    reg [31:0] qp_sq_tx_tx_q;
    reg [23:0] qp_sq_una_tx_q;
    reg [3:0]  qp_retry_tx_q;
    reg [63:0] qp_cfg0_rx_q, qp_cfg1_rx_q, qp_rq_rx_q;
    reg [31:0] qp_sq_tx_rx_q;
    reg [23:0] qp_sq_una_rx_q;
    reg [3:0]  qp_retry_rx_q;

    // TX/RX QP state update requests (split by field ownership to prevent RMW clobbering)
    reg        tx_psn_upd_req;
    reg [9:0]  tx_psn_upd_qp;
    reg [31:0] tx_psn_upd_data;
    reg        tx_psn_upd_req_d1;
    reg [9:0]  tx_psn_upd_qp_d1;
    reg [23:0] tx_psn_upd_psn_d1;
    reg        tx_retry_upd_req;
    reg [9:0]  tx_retry_upd_qp;
    reg [3:0]  tx_retry_upd_val;
    reg        tx_cfg1_err_req;
    reg [9:0]  tx_cfg1_err_qp;
    reg [63:0] tx_cfg1_err_data;

    reg        rx_una_upd_req;
    reg [9:0]  rx_una_upd_qp;
    reg [23:0] rx_una_upd_psn;
    reg        rx_una_upd_req_d1;
    reg [9:0]  rx_una_upd_qp_d1;
    reg [23:0] rx_una_upd_psn_d1;
    reg        rx_retry_upd_req;
    reg [9:0]  rx_retry_upd_qp;
    reg [3:0]  rx_retry_upd_val;
    reg        rx_rq_upd_req;
    reg [9:0]  rx_rq_upd_qp;
    reg [63:0] rx_rq_upd_data;

    // Host DMA BRAM read/write signals
    reg [7:0]           dma_bwe;
    reg [DMA_ADDR_W-1:0] dma_waddr;
    reg [63:0]          dma_wdata;
    reg [DMA_ADDR_W-1:0] dma_raddr;
    reg [63:0]          dma_rdata;

    // Retransmit Payload BRAM signals
    reg                  rtx_pay_we;
    reg [RTX_ADDR_W-1:0] rtx_pay_waddr;
    reg [63:0]           rtx_pay_wdata;
    reg [RTX_ADDR_W-1:0] rtx_pay_raddr;
    reg [63:0]           rtx_pay_rdata;

    // In-Flight Descriptor BRAM signals
    reg                 desc_we;
    reg [DESC_BITS-1:0] desc_waddr;
    reg [191:0]         desc_wdata;
    reg [DESC_BITS-1:0] desc_raddr;
    reg [191:0]         desc_rdata;

    // RX Stage BRAM signals
    reg        stage_we;
    reg [8:0]  stage_waddr;
    reg [63:0] stage_wdata;
    reg [8:0]  stage_raddr;
    reg [63:0] stage_rdata;

    // Synchronous BRAM blocks (single write port per array!)
    always @(posedge clk) begin
        if (qp_cfg0_we)   qp_cfg_0[qp_cfg0_waddr]      <= qp_cfg0_wdata;
        if (qp_cfg1_we)   qp_cfg_1[qp_cfg1_waddr]      <= qp_cfg1_wdata;
        if (qp_sq_tx_we)  qp_sq_tx_ram[qp_sq_tx_waddr] <= qp_sq_tx_wdata;
        if (qp_sq_una_we) qp_sq_una_ram[qp_sq_una_waddr] <= qp_sq_una_wdata;
        if (qp_retry_we)  qp_retry_ram[qp_retry_waddr] <= qp_retry_wdata;
        if (qp_rq_we)     qp_rq_ram[qp_rq_waddr]       <= qp_rq_wdata;

        qp_cfg0_tx_q   <= qp_cfg_0[qp_tx_raddr];
        qp_cfg1_tx_q   <= qp_cfg_1[qp_tx_raddr];
        qp_sq_tx_tx_q  <= qp_sq_tx_ram[qp_tx_raddr];
        qp_sq_una_tx_q <= qp_sq_una_ram[qp_tx_raddr];
        qp_retry_tx_q  <= qp_retry_ram[qp_tx_raddr];

        qp_cfg0_rx_q   <= qp_cfg_0[qp_rx_raddr];
        qp_cfg1_rx_q   <= qp_cfg_1[qp_rx_raddr];
        qp_sq_tx_rx_q  <= qp_sq_tx_ram[qp_rx_raddr];
        qp_sq_una_rx_q <= qp_sq_una_ram[qp_rx_raddr];
        qp_retry_rx_q  <= qp_retry_ram[qp_rx_raddr];
        qp_rq_rx_q     <= qp_rq_ram[qp_rx_raddr];
    end

    always @(posedge clk) begin
        if (dma_bwe[0]) host_dma_b0[dma_waddr] <= dma_wdata[7:0];
        if (dma_bwe[1]) host_dma_b1[dma_waddr] <= dma_wdata[15:8];
        if (dma_bwe[2]) host_dma_b2[dma_waddr] <= dma_wdata[23:16];
        if (dma_bwe[3]) host_dma_b3[dma_waddr] <= dma_wdata[31:24];
        if (dma_bwe[4]) host_dma_b4[dma_waddr] <= dma_wdata[39:32];
        if (dma_bwe[5]) host_dma_b5[dma_waddr] <= dma_wdata[47:40];
        if (dma_bwe[6]) host_dma_b6[dma_waddr] <= dma_wdata[55:48];
        if (dma_bwe[7]) host_dma_b7[dma_waddr] <= dma_wdata[63:56];

        dma_rdata[7:0]   <= host_dma_b0[dma_raddr];
        dma_rdata[15:8]  <= host_dma_b1[dma_raddr];
        dma_rdata[23:16] <= host_dma_b2[dma_raddr];
        dma_rdata[31:24] <= host_dma_b3[dma_raddr];
        dma_rdata[39:32] <= host_dma_b4[dma_raddr];
        dma_rdata[47:40] <= host_dma_b5[dma_raddr];
        dma_rdata[55:48] <= host_dma_b6[dma_raddr];
        dma_rdata[63:56] <= host_dma_b7[dma_raddr];
    end

    always @(posedge clk) begin
        if (rtx_pay_we) rtx_pay_mem[rtx_pay_waddr] <= rtx_pay_wdata;
        rtx_pay_rdata <= rtx_pay_mem[rtx_pay_raddr];
    end

    always @(posedge clk) begin
        if (desc_we) rtx_desc_mem[desc_waddr] <= desc_wdata;
        desc_rdata <= rtx_desc_mem[desc_raddr];
    end

    always @(posedge clk) begin
        if (stage_we) rx_stage_mem[stage_waddr] <= stage_wdata;
        stage_rdata <= rx_stage_mem[stage_raddr];
    end

    // ------------------------------------------------------------------------
    // TX Output Stage, Header Checksum & Parallel RoCEv2 ICRC-32 Generator
    // ------------------------------------------------------------------------
    reg [63:0] tx_tdata_r;
    reg [7:0]  tx_tkeep_r;
    reg        tx_tvalid_r;
    reg        tx_tlast_r;

    assign tx_tdata  = tx_tdata_r;
    assign tx_tkeep  = tx_tkeep_r;
    assign tx_tvalid = tx_tvalid_r;
    assign tx_tlast  = tx_tlast_r;

    wire tx_advance = !tx_tvalid_r || tx_tready;

    reg [31:0] tx_crc_r;
    reg [63:0] tx_crc_din;
    reg [3:0]  tx_crc_nbytes;
    wire [31:0] tx_crc_next;
    wire [31:0] tx_icrc_val = tx_crc_next ^ 32'hFFFFFFFF;

    roce_crc32_8b u_tx_crc (
        .crc_in  (tx_crc_r),
        .data_in (tx_crc_din),
        .nbytes  (tx_crc_nbytes),
        .crc_out (tx_crc_next)
    );

    // TX Packet Length & IPv4 Checksum calculation
    wire        tx_has_reth   = (tx_opcode == OP_RDMA_WRITE_ONLY) || (tx_opcode == OP_RDMA_READ_REQ);
    wire        tx_has_pay    = (tx_opcode == OP_RDMA_WRITE_ONLY) || (tx_opcode == OP_RDMA_READ_RESP);
    wire [15:0] tx_eff_dmalen = tx_has_pay ? tx_dmalen : 16'd0;
    wire [1:0]  tx_padcnt     = (2'd0 - tx_eff_dmalen[1:0]);
    wire [15:0] tx_padded_len = tx_eff_dmalen + {14'd0, tx_padcnt};
    wire [15:0] tx_ext_len    = tx_has_reth ? 16'd16 : 16'd4;
    wire [15:0] tx_udp_len    = 16'd8 + 16'd12 + tx_ext_len + tx_padded_len + 16'd4;
    wire [15:0] tx_ip_tot_len = 16'd20 + tx_udp_len;

    wire [15:0] tx_ip_csum;
    roce_ipv4_csum u_tx_ip_csum (
        .ip_tot_len (tx_ip_tot_len),
        .ip_id      (tx_ip_id),
        .src_ip     (local_ip),
        .dst_ip     (tx_rem_ip),
        .csum       (tx_ip_csum)
    );

    // TX Beat Counter & Payload Shifter Registers
    reg [3:0]            tx_hdr_beat;
    reg [15:0]           tx_rem_pay;       // remaining padded payload bytes
    reg [15:0]           tx_rem_unpad;     // remaining actual (unpadded) payload bytes
    reg [47:0]           tx_pay_hold;
    reg [15:0]           tx_icrc_hi_hold;
    reg [DMA_ADDR_W-1:0] tx_pay_rd_ptr;
    reg [RTX_ADDR_W-1:0] tx_rtx_wr_ptr;
    reg                  tx_read_from_rtx;
    reg                  tx_save_to_rtx;
    reg                  tx_desc_wait;
    wire [63:0]          tx_pay_src_word = tx_read_from_rtx ? rtx_pay_rdata : dma_rdata;

    // Mask payload bytes past tx_rem_unpad to 0x00 (IB pad bytes MUST be zero!)
    function [63:0] mask_pay_bytes;
        input [63:0] w;
        input [15:0] rem_u;
        reg   [63:0] m;
        begin
            m[7:0]   = (rem_u > 16'd0) ? w[7:0]   : 8'h00;
            m[15:8]  = (rem_u > 16'd1) ? w[15:8]  : 8'h00;
            m[23:16] = (rem_u > 16'd2) ? w[23:16] : 8'h00;
            m[31:24] = (rem_u > 16'd3) ? w[31:24] : 8'h00;
            m[39:32] = (rem_u > 16'd4) ? w[39:32] : 8'h00;
            m[47:40] = (rem_u > 16'd5) ? w[47:40] : 8'h00;
            m[55:48] = (rem_u > 16'd6) ? w[55:48] : 8'h00;
            m[63:56] = (rem_u > 16'd7) ? w[63:56] : 8'h00;
            mask_pay_bytes = m;
        end
    endfunction

    // Combinational next TX beat & CRC feeder (split into 2 DAG stages so
    // tx_crc_din never shares an always@(*) block with tx_icrc_val!)
    reg [63:0] tx_raw_data;
    reg [63:0] tx_beat_data;
    reg [7:0]  tx_beat_keep;
    reg        tx_beat_last;
    reg        tx_beat_valid;
    reg        tx_consume_word;
    reg [1:0]  tx_icrc_ins_mode; // 0=none, 1=bytes[5:2]=icrc[31:0], 2=bytes[7:6]=icrc[15:0]
    wire [63:0] tx_masked_w = mask_pay_bytes(tx_pay_src_word, tx_rem_unpad);

    // Stage A: compute raw header/payload data and CRC feeder (independent of tx_icrc_val)
    always @(*) begin
        tx_raw_data      = 64'd0;
        tx_beat_keep     = 8'hFF;
        tx_beat_last     = 1'b0;
        tx_beat_valid    = 1'b0;
        tx_crc_din       = 64'd0;
        tx_crc_nbytes    = 4'd0;
        tx_consume_word  = 1'b0;
        tx_icrc_ins_mode = 2'd0;

        if (tx_state == TX_SEND_HDR) begin
            tx_beat_valid = 1'b1;
            case (tx_hdr_beat)
                4'd0: begin
                    tx_raw_data = {local_mac[39:32], local_mac[47:40],
                                   tx_rem_mac[7:0],  tx_rem_mac[15:8],
                                   tx_rem_mac[23:16],tx_rem_mac[31:24],
                                   tx_rem_mac[39:32],tx_rem_mac[47:40]};
                    tx_crc_nbytes = 4'd0;
                end
                4'd1: begin
                    tx_raw_data = {8'h00, 8'h45, 8'h00, 8'h08,
                                   local_mac[7:0], local_mac[15:8],
                                   local_mac[23:16], local_mac[31:24]};
                    tx_crc_din    = {48'd0, 8'hFF, 8'h45};
                    tx_crc_nbytes = 4'd2;
                end
                4'd2: begin
                    tx_raw_data = {8'h11, 8'h40, 8'h00, 8'h40,
                                   tx_ip_id[7:0], tx_ip_id[15:8],
                                   tx_ip_tot_len[7:0], tx_ip_tot_len[15:8]};
                    tx_crc_din    = {8'h11, 8'hFF, 8'h00, 8'h40,
                                     tx_ip_id[7:0], tx_ip_id[15:8],
                                     tx_ip_tot_len[7:0], tx_ip_tot_len[15:8]};
                    tx_crc_nbytes = 4'd8;
                end
                4'd3: begin
                    tx_raw_data = {tx_rem_ip[23:16], tx_rem_ip[31:24],
                                   local_ip[7:0], local_ip[15:8],
                                   local_ip[23:16], local_ip[31:24],
                                   tx_ip_csum[7:0], tx_ip_csum[15:8]};
                    tx_crc_din    = {tx_rem_ip[23:16], tx_rem_ip[31:24],
                                     local_ip[7:0], local_ip[15:8],
                                     local_ip[23:16], local_ip[31:24],
                                     16'hFFFF};
                    tx_crc_nbytes = 4'd8;
                end
                4'd4: begin
                    tx_raw_data = {tx_udp_len[7:0], tx_udp_len[15:8],
                                   8'hB7, 8'h12,
                                   tx_qp_idx[7:0], {6'b110000, tx_qp_idx[9:8]},
                                   tx_rem_ip[7:0], tx_rem_ip[15:8]};
                    tx_crc_din    = {tx_udp_len[7:0], tx_udp_len[15:8],
                                     8'hB7, 8'h12,
                                     tx_qp_idx[7:0], {6'b110000, tx_qp_idx[9:8]},
                                     tx_rem_ip[7:0], tx_rem_ip[15:8]};
                    tx_crc_nbytes = 4'd8;
                end
                4'd5: begin
                    tx_raw_data = {tx_rem_qpn[23:16], 8'h00,
                                   8'hFF, 8'hFF,
                                   {2'b00, tx_padcnt, 4'b0000}, tx_opcode,
                                   8'h00, 8'h00};
                    tx_crc_din    = {tx_rem_qpn[23:16], 8'hFF,
                                     8'hFF, 8'hFF,
                                     {2'b00, tx_padcnt, 4'b0000}, tx_opcode,
                                     16'hFFFF};
                    tx_crc_nbytes = 4'd8;
                end
                4'd6: begin
                    tx_raw_data[47:0] = {tx_psn[7:0], tx_psn[15:8], tx_psn[23:16],
                                         {((tx_opcode == OP_RDMA_WRITE_ONLY) ? tx_ack_req_en : 1'b0), 7'd0},
                                         tx_rem_qpn[7:0], tx_rem_qpn[15:8]};
                    if (tx_has_reth)
                        tx_raw_data[63:48] = 16'h0000;
                    else
                        tx_raw_data[63:48] = {tx_msn[23:16], tx_syndrome};
                    tx_crc_din    = tx_raw_data;
                    tx_crc_nbytes = 4'd8;
                end
                4'd7: begin
                    if (tx_has_reth) begin
                        tx_raw_data = {tx_rkey[23:16], tx_rkey[31:24],
                                       tx_rem_va[7:0], tx_rem_va[15:8],
                                       tx_rem_va[23:16], tx_rem_va[31:24],
                                       tx_rem_va[39:32], tx_rem_va[47:40]};
                        tx_crc_din    = tx_raw_data;
                        tx_crc_nbytes = 4'd8;
                    end else begin
                        if (tx_padded_len == 16'd0) begin
                            tx_crc_din       = {48'd0, tx_msn[7:0], tx_msn[15:8]};
                            tx_crc_nbytes    = 4'd2;
                            tx_raw_data      = {48'd0, tx_msn[7:0], tx_msn[15:8]};
                            tx_icrc_ins_mode = 2'd1;
                            tx_beat_keep     = 8'b0011_1111;
                            tx_beat_last     = 1'b1;
                        end else if (tx_padded_len == 16'd4) begin
                            tx_crc_din       = {16'd0, tx_masked_w[31:0], tx_msn[7:0], tx_msn[15:8]};
                            tx_crc_nbytes    = 4'd6;
                            tx_raw_data      = {16'd0, tx_masked_w[31:0], tx_msn[7:0], tx_msn[15:8]};
                            tx_icrc_ins_mode = 2'd2;
                            tx_beat_keep     = 8'hFF;
                            tx_beat_last     = 1'b0;
                            tx_consume_word  = 1'b1;
                        end else begin
                            tx_raw_data      = {tx_masked_w[47:0], tx_msn[7:0], tx_msn[15:8]};
                            tx_crc_din       = tx_raw_data;
                            tx_crc_nbytes    = 4'd8;
                            tx_consume_word  = 1'b1;
                        end
                    end
                end
                4'd8: begin
                    if (tx_padded_len == 16'd0) begin
                        tx_crc_din       = {16'd0, tx_dmalen[7:0], tx_dmalen[15:8], 8'h00, 8'h00,
                                            tx_rkey[7:0], tx_rkey[15:8]};
                        tx_crc_nbytes    = 4'd6;
                        tx_raw_data      = {16'd0, tx_dmalen[7:0], tx_dmalen[15:8], 8'h00, 8'h00,
                                            tx_rkey[7:0], tx_rkey[15:8]};
                        tx_icrc_ins_mode = 2'd2;
                        tx_beat_keep     = 8'hFF;
                        tx_beat_last     = 1'b0;
                    end else begin
                        tx_raw_data      = {tx_masked_w[15:0],
                                            tx_dmalen[7:0], tx_dmalen[15:8], 8'h00, 8'h00,
                                            tx_rkey[7:0], tx_rkey[15:8]};
                        tx_crc_din       = tx_raw_data;
                        tx_crc_nbytes    = 4'd8;
                        tx_consume_word  = 1'b1;
                    end
                end
                default: ;
            endcase
        end else if (tx_state == TX_SEND_PAY) begin
            tx_beat_valid = 1'b1;
            if (tx_has_reth) begin
                if (tx_rem_pay == 16'd2) begin
                    tx_crc_din       = {48'd0, tx_pay_hold[15:0]};
                    tx_crc_nbytes    = 4'd2;
                    tx_raw_data      = {48'd0, tx_pay_hold[15:0]};
                    tx_icrc_ins_mode = 2'd1;
                    tx_beat_keep     = 8'b0011_1111;
                    tx_beat_last     = 1'b1;
                end else if (tx_rem_pay == 16'd6) begin
                    tx_crc_din       = {16'd0, tx_pay_hold[47:0]};
                    tx_crc_nbytes    = 4'd6;
                    tx_raw_data      = {16'd0, tx_pay_hold[47:0]};
                    tx_icrc_ins_mode = 2'd2;
                    tx_beat_keep     = 8'hFF;
                    tx_beat_last     = 1'b0;
                end else begin
                    tx_raw_data      = {tx_masked_w[15:0], tx_pay_hold[47:0]};
                    tx_crc_din       = tx_raw_data;
                    tx_crc_nbytes    = 4'd8;
                    tx_consume_word  = 1'b1;
                end
            end else begin
                if (tx_rem_pay == 16'd2) begin
                    tx_crc_din       = {48'd0, tx_pay_hold[15:0]};
                    tx_crc_nbytes    = 4'd2;
                    tx_raw_data      = {48'd0, tx_pay_hold[15:0]};
                    tx_icrc_ins_mode = 2'd1;
                    tx_beat_keep     = 8'b0011_1111;
                    tx_beat_last     = 1'b1;
                end else if (tx_rem_pay == 16'd6) begin
                    tx_crc_din       = {16'd0, tx_masked_w[31:0], tx_pay_hold[15:0]};
                    tx_crc_nbytes    = 4'd6;
                    tx_raw_data      = {16'd0, tx_masked_w[31:0], tx_pay_hold[15:0]};
                    tx_icrc_ins_mode = 2'd2;
                    tx_beat_keep     = 8'hFF;
                    tx_beat_last     = 1'b0;
                    tx_consume_word  = 1'b1;
                end else begin
                    tx_raw_data      = {tx_masked_w[47:0], tx_pay_hold[15:0]};
                    tx_crc_din       = tx_raw_data;
                    tx_crc_nbytes    = 4'd8;
                    tx_consume_word  = 1'b1;
                end
            end
        end else if (tx_state == TX_SEND_ICRC2) begin
            tx_beat_valid = 1'b1;
            tx_raw_data   = {48'd0, tx_icrc_hi_hold[15:8], tx_icrc_hi_hold[7:0]};
            tx_beat_keep  = 8'b0000_0011;
            tx_beat_last  = 1'b1;
            tx_crc_nbytes = 4'd0;
        end
    end

    // Stage B: splice computed tx_icrc_val into final TX beat (purely downstream of u_tx_crc)
    always @(*) begin
        case (tx_icrc_ins_mode)
            2'd1: tx_beat_data = {16'd0, tx_icrc_val[31:24], tx_icrc_val[23:16],
                                  tx_icrc_val[15:8], tx_icrc_val[7:0], tx_raw_data[15:0]};
            2'd2: tx_beat_data = {tx_icrc_val[15:8], tx_icrc_val[7:0], tx_raw_data[47:0]};
            default: tx_beat_data = tx_raw_data;
        endcase
    end

    // ------------------------------------------------------------------------
    // RX Parallel RoCEv2 ICRC-32 Verifier & IPv4 Checksum Accumulator
    // ------------------------------------------------------------------------
    wire rx_fire = rx_tvalid && rx_tready;
    assign rx_tready = init_done && ((rx_state == RX_IDLE) || (rx_state == RX_RECV));

    reg [63:0] rx_crc_din;
    reg [3:0]  rx_crc_nbytes;
    wire [31:0] rx_crc_next;
    wire [31:0] rx_crc_in_mux = (rx_beat_cnt == 10'd1) ? ICRC_INIT_8XFF : rx_crc_reg;

    roce_crc32_8b u_rx_crc (
        .crc_in  (rx_crc_in_mux),
        .data_in (rx_crc_din),
        .nbytes  (rx_crc_nbytes),
        .crc_out (rx_crc_next)
    );

    function [3:0] keep_to_nbytes;
        input [7:0] k;
        begin
            case (k)
                8'b0000_0001: keep_to_nbytes = 4'd1;
                8'b0000_0011: keep_to_nbytes = 4'd2;
                8'b0000_0111: keep_to_nbytes = 4'd3;
                8'b0000_1111: keep_to_nbytes = 4'd4;
                8'b0001_1111: keep_to_nbytes = 4'd5;
                8'b0011_1111: keep_to_nbytes = 4'd6;
                8'b0111_1111: keep_to_nbytes = 4'd7;
                8'b1111_1111: keep_to_nbytes = 4'd8;
                default:      keep_to_nbytes = 4'd0;
            endcase
        end
    endfunction

    wire [3:0] rx_beat_nbytes = keep_to_nbytes(rx_tkeep);

    always @(*) begin
        rx_crc_din    = rx_tdata;
        rx_crc_nbytes = rx_beat_nbytes;
        if (rx_beat_cnt == 10'd0) begin
            rx_crc_nbytes = 4'd0;
        end else if (rx_beat_cnt == 10'd1) begin
            rx_crc_din    = {48'd0, 8'hFF, rx_tdata[55:48]};
            rx_crc_nbytes = (rx_beat_nbytes == 4'd8) ? 4'd2 : 4'd0;
        end else if (rx_beat_cnt == 10'd2) begin
            rx_crc_din    = {rx_tdata[63:56], 8'hFF, rx_tdata[47:0]};
        end else if (rx_beat_cnt == 10'd3) begin
            rx_crc_din    = {rx_tdata[63:16], 16'hFFFF};
        end else if (rx_beat_cnt == 10'd5) begin
            rx_crc_din    = {rx_tdata[63:56], 8'hFF, rx_tdata[47:16], 16'hFFFF};
        end
    end

    // IPv4 checksum fold verification after beat 4
    wire [19:0] rx_ip_sum_b4 = rx_ip_csum_acc + {4'd0, rx_tdata[7:0], rx_tdata[15:8]};
    wire [16:0] rx_ip_fold1  = {1'b0, rx_ip_sum_b4[15:0]} + {13'd0, rx_ip_sum_b4[19:16]};
    wire [15:0] rx_ip_fold2  = rx_ip_fold1[15:0] + {15'd0, rx_ip_fold1[16]};
    wire        rx_ip_csum_ok_b4 = (rx_ip_fold2 == 16'hFFFF);

    // ------------------------------------------------------------------------
    // Shared Memory Port Muxing (strictly 1 write port per BRAM)
    // ------------------------------------------------------------------------
    wire tx_pay_advance_rd = tx_advance && tx_consume_word;
    assign qpc_a_qp = tx_qp_idx;
    assign qpc_b_qp = rx_bth_dst_qp[9:0];

    always @(*) begin
        // --- QP BRAM Write Arbitration (CSR > RX > TX; split tables prevent RMW races) ---
        qp_cfg0_we    = 1'b0; qp_cfg0_waddr   = 10'd0; qp_cfg0_wdata   = 64'd0;
        qp_cfg1_we    = 1'b0; qp_cfg1_waddr   = 10'd0; qp_cfg1_wdata   = 64'd0;
        qp_sq_tx_we   = 1'b0; qp_sq_tx_waddr  = 10'd0; qp_sq_tx_wdata  = 32'd0;
        qp_sq_una_we  = 1'b0; qp_sq_una_waddr = 10'd0; qp_sq_una_wdata = 24'd0;
        qp_retry_we   = 1'b0; qp_retry_waddr  = 10'd0; qp_retry_wdata  = 4'd0;
        qp_rq_we      = 1'b0; qp_rq_waddr     = 10'd0; qp_rq_wdata     = 64'd0;

        qpc_upd_en    = 1'b0; qpc_upd_inval = 1'b0;  qpc_upd_qp    = 10'd0;
        qpc_upd_cfg0  = 64'd0; qpc_upd_cfg1 = 64'd0;

        if (db_qp_cfg) begin
            qp_cfg0_we      = 1'b1; qp_cfg0_waddr   = stg_qp_idx;
            qp_cfg0_wdata   = {stg_rem_mac, stg_pd};
            qp_cfg1_we      = 1'b1; qp_cfg1_waddr   = stg_qp_idx;
            qp_cfg1_wdata   = {stg_rem_ip, stg_rem_qpn, stg_qp_state, stg_max_retry, stg_ack_req_en};
            qp_sq_tx_we     = 1'b1; qp_sq_tx_waddr  = stg_qp_idx;
            qp_sq_tx_wdata  = {stg_sq_psn, stg_credit_win};
            qp_sq_una_we    = 1'b1; qp_sq_una_waddr = stg_qp_idx;
            qp_sq_una_wdata = stg_sq_psn;
            qp_retry_we     = 1'b1; qp_retry_waddr  = stg_qp_idx;
            qp_retry_wdata  = 4'd0;
            qp_rq_we        = 1'b1; qp_rq_waddr     = stg_qp_idx;
            qp_rq_wdata     = {stg_rq_epsn, 24'd0, 1'b0, 5'd31, 10'd0};
            qpc_upd_en      = 1'b1; qpc_upd_inval   = 1'b0; qpc_upd_qp = stg_qp_idx;
            qpc_upd_cfg0    = {stg_rem_mac, stg_pd};
            qpc_upd_cfg1    = {stg_rem_ip, stg_rem_qpn, stg_qp_state, stg_max_retry, stg_ack_req_en};
        end else begin
            if (rx_qp_cfg1_err_wr) begin
                qp_cfg1_we    = 1'b1; qp_cfg1_waddr = rx_bth_dst_qp[9:0];
                qp_cfg1_wdata = {rx_qp_cfg1_lat[63:8], QP_ERR, rx_qp_cfg1_lat[4:0]};
                qpc_upd_en    = 1'b1; qpc_upd_inval = 1'b0; qpc_upd_qp = rx_bth_dst_qp[9:0];
                qpc_upd_cfg0  = rx_qp_cfg0_lat;
                qpc_upd_cfg1  = {rx_qp_cfg1_lat[63:8], QP_ERR, rx_qp_cfg1_lat[4:0]};
            end else if (tx_cfg1_err_req) begin
                qp_cfg1_we    = 1'b1; qp_cfg1_waddr = tx_cfg1_err_qp;
                qp_cfg1_wdata = tx_cfg1_err_data;
                qpc_upd_en    = 1'b1; qpc_upd_inval = 1'b1; qpc_upd_qp = tx_cfg1_err_qp;
            end else if ((tx_state == TX_FETCH_QP2) && !qpc_a_hit) begin
                qpc_upd_en    = 1'b1; qpc_upd_inval = 1'b0; qpc_upd_qp = tx_qp_idx;
                qpc_upd_cfg0  = qp_cfg0_tx_q;
                qpc_upd_cfg1  = qp_cfg1_tx_q;
            end else if ((rx_state == RX_LKP_QP2) && !qpc_b_hit) begin
                qpc_upd_en    = 1'b1; qpc_upd_inval = 1'b0; qpc_upd_qp = rx_bth_dst_qp[9:0];
                qpc_upd_cfg0  = qp_cfg0_rx_q;
                qpc_upd_cfg1  = qp_cfg1_rx_q;
            end

            if (tx_psn_upd_req) begin
                qp_sq_tx_we    = 1'b1;
                qp_sq_tx_waddr = tx_psn_upd_qp;
                qp_sq_tx_wdata = tx_psn_upd_data;
            end

            if (rx_una_upd_req) begin
                qp_sq_una_we    = 1'b1;
                qp_sq_una_waddr = rx_una_upd_qp;
                qp_sq_una_wdata = rx_una_upd_psn;
            end

            if (rx_retry_upd_req) begin
                qp_retry_we    = 1'b1;
                qp_retry_waddr = rx_retry_upd_qp;
                qp_retry_wdata = rx_retry_upd_val;
            end else if (tx_retry_upd_req) begin
                qp_retry_we    = 1'b1;
                qp_retry_waddr = tx_retry_upd_qp;
                qp_retry_wdata = tx_retry_upd_val;
            end

            if (rx_rq_upd_req) begin
                qp_rq_we    = 1'b1;
                qp_rq_waddr = rx_rq_upd_qp;
                qp_rq_wdata = rx_rq_upd_data;
            end
        end

        // --- QP BRAM Read Addresses ---
        qp_tx_raddr = tx_qp_idx;
        qp_rx_raddr = (pend_csr_qp_rd && (rx_state == RX_IDLE)) ? stg_qp_idx : rx_bth_dst_qp[9:0];

        // --- Host DMA BRAM Write Port (RX Commit > CSR DMA Write) ---
        dma_bwe   = 8'h00;
        dma_waddr = csr_dma_op_addr;
        dma_wdata = csr_dma_op_data;
        if (rx_state == RX_COMMIT_DMA && (rx_commit_rem_bytes != 16'd0)) begin
            dma_waddr = rx_commit_dma_addr;
            dma_wdata = stage_rdata;
            dma_bwe[0] = (rx_commit_rem_bytes > 16'd0);
            dma_bwe[1] = (rx_commit_rem_bytes > 16'd1);
            dma_bwe[2] = (rx_commit_rem_bytes > 16'd2);
            dma_bwe[3] = (rx_commit_rem_bytes > 16'd3);
            dma_bwe[4] = (rx_commit_rem_bytes > 16'd4);
            dma_bwe[5] = (rx_commit_rem_bytes > 16'd5);
            dma_bwe[6] = (rx_commit_rem_bytes > 16'd6);
            dma_bwe[7] = (rx_commit_rem_bytes > 16'd7);
        end else if (pend_csr_dma_wr) begin
            dma_bwe   = 8'hFF;
            dma_waddr = csr_dma_op_addr;
            dma_wdata = csr_dma_op_data;
        end

        // --- Host DMA BRAM Read Port (TX Payload > CSR DMA Read) ---
        if ((tx_state == TX_PREP) || (tx_state == TX_SEND_HDR) || (tx_state == TX_SEND_PAY)) begin
            dma_raddr = tx_pay_advance_rd ? (tx_pay_rd_ptr + 16'd1) : tx_pay_rd_ptr;
        end else begin
            dma_raddr = csr_dma_op_addr;
        end

        // --- Retransmit Payload BRAM ---
        rtx_pay_we    = tx_pay_advance_rd && tx_save_to_rtx;
        rtx_pay_waddr = tx_rtx_wr_ptr;
        rtx_pay_wdata = dma_rdata;
        rtx_pay_raddr = tx_pay_advance_rd ? (tx_pay_rd_ptr + 16'd1) : tx_pay_rd_ptr;

        // --- In-Flight Descriptor BRAM (TX > RX) ---
        desc_we    = 1'b0;
        desc_waddr = {DESC_BITS{1'b0}};
        desc_wdata = 192'd0;
        if ((tx_state == TX_PREP) && (tx_src == 2'd3)) begin
            desc_we    = 1'b1;
            desc_waddr = {tx_qp_idx, tx_psn[WIN_BITS-1:0]};
            desc_wdata = {1'b1, tx_opcode, tx_psn, tx_dma_base, tx_rtx_alloc_ptr,
                          tx_dmalen, tx_rkey, tx_rem_va, tx_wr_id, 7'd0};
        end else if (rx_state == RX_ACK_DONE) begin
            // Clear valid bit on each completed/ACKed descriptor (cumulative ACK safe)
            desc_we    = 1'b1;
            desc_waddr = {rx_bth_dst_qp[9:0], rx_ack_clr_psn[WIN_BITS-1:0]};
            desc_wdata = 192'd0;
        end

        if ((tx_state == TX_RTX_CHECK) || (tx_state == TX_RTX_DESC))
            desc_raddr = {tx_qp_idx, tx_rtx_cur_psn[WIN_BITS-1:0]};
        else if ((rx_bth_opcode == OP_ACK) && (rx_aeth_syndrome[6:5] == 2'b00))
            desc_raddr = {rx_bth_dst_qp[9:0], rx_scan_psn[WIN_BITS-1:0]};
        else
            desc_raddr = {rx_bth_dst_qp[9:0], rx_bth_psn[WIN_BITS-1:0]};

        // --- RX Stage Buffer Read Address (stall-safe 1-cycle lookahead) ---
        if (rx_state == RX_COMMIT_DMA)
            stage_raddr = rx_commit_word_idx + 9'd1;
        else
            stage_raddr = 9'd0;
    end

    // ------------------------------------------------------------------------
    // CSR & Host Bus Logic
    // ------------------------------------------------------------------------
    wire tx_busy = (tx_state != TX_IDLE) || tx_tvalid_r;
    wire rx_busy = (rx_state != RX_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            local_mac         <= 48'h0200_0000_0001;
            local_ip          <= 32'h0A00_0001;
            rtx_timeout_ticks <= 8'd8;
            default_max_retry <= 4'd3;
            rnr_mode_en       <= 1'b0;
            stg_qp_idx        <= 10'd0;
            stg_mr_way        <= 2'd0;
            stg_qp_state      <= QP_RESET;
            stg_max_retry     <= 4'd3;
            stg_ack_req_en    <= 1'b1;
            stg_credit_win    <= 8'd8;
            stg_pd            <= 16'd0;
            stg_rem_qpn       <= 24'd0;
            stg_opcode        <= OP_RDMA_WRITE_ONLY;
            stg_rem_ip        <= 32'd0;
            stg_rem_mac       <= 48'd0;
            stg_sq_psn        <= 24'd0;
            stg_rq_epsn       <= 24'd0;
            stg_va            <= 64'd0;
            stg_rkey          <= 32'd0;
            stg_len           <= 32'd0;
            stg_dma_addr      <= 16'd0;
            stg_mr_valid      <= 1'b0;
            stg_mr_perm       <= 4'd0;
            stg_wr_id         <= 24'd0;
            stg_dma_wdata     <= 64'd0;
            stg_dma_rdata     <= 64'd0;
            pend_csr_qp_rd    <= 1'b0;
            pend_csr_qp_rd_d  <= 2'd0;
            pend_csr_dma_wr   <= 1'b0;
            pend_csr_dma_rd   <= 1'b0;
            pend_csr_dma_rd_d <= 1'b0;
            csr_dma_op_addr   <= 16'd0;
            csr_dma_op_data   <= 64'd0;
            qp_rd_sq_psn      <= 24'd0;
            qp_rd_sq_una      <= 24'd0;
            qp_rd_rq_epsn     <= 24'd0;
            qp_rd_rq_msn      <= 24'd0;
            qp_rd_state       <= 3'd0;
            qp_rd_retry_cnt   <= 4'd0;
            qp_rd_tmr_act     <= 1'b0;
            qp_rd_tmr_slot    <= 8'd0;
            cqe_rd_qp         <= 10'd0;
            cqe_rd_status     <= 6'd0;
            cqe_rd_opcode     <= 8'd0;
            cqe_rd_syndrome   <= 8'd0;
            cqe_rd_psn        <= 24'd0;
            cqe_rd_wr_id      <= 24'd0;
            cqe_rd_dmalen     <= 16'd0;
            cfg_rdata         <= 16'd0;
            cfg_rvalid        <= 1'b0;
        end else begin
            // Capture pending CSR DMA read/write
            if (db_dma_wr) begin
                pend_csr_dma_wr <= 1'b1;
                csr_dma_op_addr <= stg_dma_addr;
                csr_dma_op_data <= stg_dma_wdata;
                stg_dma_addr    <= stg_dma_addr + 16'd1;
            end else if (pend_csr_dma_wr && !(rx_state == RX_COMMIT_DMA && (rx_commit_rem_bytes != 16'd0))) begin
                pend_csr_dma_wr <= 1'b0;
            end

            if (db_dma_rd) begin
                pend_csr_dma_rd <= 1'b1;
                csr_dma_op_addr <= stg_dma_addr;
                stg_dma_addr    <= stg_dma_addr + 16'd1;
            end else if (pend_csr_dma_rd && !((tx_state == TX_PREP) || (tx_state == TX_SEND_HDR) || (tx_state == TX_SEND_PAY))) begin
                pend_csr_dma_rd   <= 1'b0;
                pend_csr_dma_rd_d <= 1'b1;
            end else begin
                pend_csr_dma_rd_d <= 1'b0;
            end

            if (pend_csr_dma_rd_d) begin
                stg_dma_rdata <= dma_rdata;
            end

            // Capture QP state readback (takes 2 cycles after db_qp_read)
            if (db_qp_read) begin
                pend_csr_qp_rd <= 1'b1;
            end else if (pend_csr_qp_rd && (rx_state == RX_IDLE)) begin
                pend_csr_qp_rd   <= 1'b0;
                pend_csr_qp_rd_d <= 2'b01;
            end else begin
                pend_csr_qp_rd_d <= {pend_csr_qp_rd_d[0], 1'b0};
            end

            if (pend_csr_qp_rd_d[0]) begin
                qp_rd_sq_psn    <= qp_sq_tx_rx_q[31:8];
                qp_rd_sq_una    <= qp_sq_una_rx_q;
                qp_rd_retry_cnt <= qp_retry_rx_q;
                qp_rd_rq_epsn   <= qp_rq_rx_q[63:40];
                qp_rd_rq_msn    <= qp_rq_rx_q[39:16];
                qp_rd_state     <= qp_cfg1_rx_q[7:5];
                qp_rd_tmr_act   <= tw_qry_active;
                qp_rd_tmr_slot  <= tw_qry_slot;
            end

            // Capture CQE pop
            if (db_pop_cqe && !cqe_empty) begin
                cqe_rd_qp       <= cqe_rd_data[95:86];
                cqe_rd_status   <= cqe_rd_data[85:80];
                cqe_rd_opcode   <= cqe_rd_data[79:72];
                cqe_rd_syndrome <= cqe_rd_data[71:64];
                cqe_rd_psn      <= cqe_rd_data[63:40];
                cqe_rd_wr_id    <= cqe_rd_data[39:16];
                cqe_rd_dmalen   <= cqe_rd_data[15:0];
            end

            // CSR Writes
            if (cfg_wr) begin
                case (cfg_addr)
                    6'h00: local_mac[15:0]      <= cfg_wdata;
                    6'h01: local_mac[31:16]     <= cfg_wdata;
                    6'h02: local_mac[47:32]     <= cfg_wdata;
                    6'h03: local_ip[15:0]       <= cfg_wdata;
                    6'h04: local_ip[31:16]      <= cfg_wdata;
                    6'h05: begin
                        rtx_timeout_ticks <= cfg_wdata[7:0];
                        default_max_retry <= cfg_wdata[11:8];
                        rnr_mode_en       <= cfg_wdata[12];
                    end
                    6'h08: begin
                        stg_qp_idx <= cfg_wdata[9:0];
                        stg_mr_way <= cfg_wdata[11:10];
                    end
                    6'h09: begin
                        stg_qp_state   <= cfg_wdata[2:0];
                        stg_max_retry  <= cfg_wdata[6:3];
                        stg_ack_req_en <= cfg_wdata[7];
                        stg_credit_win <= cfg_wdata[15:8];
                    end
                    6'h0A: stg_pd               <= cfg_wdata;
                    6'h0B: stg_rem_qpn[15:0]    <= cfg_wdata;
                    6'h0C: begin
                        stg_rem_qpn[23:16] <= cfg_wdata[7:0];
                        stg_opcode         <= cfg_wdata[15:8];
                    end
                    6'h0D: stg_rem_ip[15:0]     <= cfg_wdata;
                    6'h0E: stg_rem_ip[31:16]    <= cfg_wdata;
                    6'h0F: stg_rem_mac[15:0]    <= cfg_wdata;
                    6'h10: stg_rem_mac[31:16]   <= cfg_wdata;
                    6'h11: stg_rem_mac[47:32]   <= cfg_wdata;
                    6'h12: stg_sq_psn[15:0]     <= cfg_wdata;
                    6'h13: begin
                        stg_sq_psn[23:16]  <= cfg_wdata[7:0];
                        stg_rq_epsn[23:16] <= cfg_wdata[15:8];
                    end
                    6'h14: stg_rq_epsn[15:0]    <= cfg_wdata;
                    6'h15: stg_va[15:0]         <= cfg_wdata;
                    6'h16: stg_va[31:16]        <= cfg_wdata;
                    6'h17: stg_va[47:32]        <= cfg_wdata;
                    6'h18: stg_va[63:48]        <= cfg_wdata;
                    6'h19: stg_rkey[15:0]       <= cfg_wdata;
                    6'h1A: stg_rkey[31:16]      <= cfg_wdata;
                    6'h1B: stg_len[15:0]        <= cfg_wdata;
                    6'h1C: stg_len[31:16]       <= cfg_wdata;
                    6'h1D: stg_dma_addr         <= cfg_wdata;
                    6'h1E: begin
                        stg_mr_valid   <= cfg_wdata[0];
                        stg_mr_perm    <= cfg_wdata[4:1];
                        stg_wr_id[7:0] <= cfg_wdata[15:8];
                    end
                    6'h1F: stg_wr_id[23:8]      <= cfg_wdata;
                    6'h20: stg_dma_wdata[15:0]  <= cfg_wdata;
                    6'h21: stg_dma_wdata[31:16] <= cfg_wdata;
                    6'h22: stg_dma_wdata[47:32] <= cfg_wdata;
                    6'h23: stg_dma_wdata[63:48] <= cfg_wdata;
                    default: ;
                endcase
            end

            // CSR Reads
            cfg_rvalid <= cfg_rd;
            if (cfg_rd) begin
                case (cfg_addr)
                    6'h00: cfg_rdata <= local_mac[15:0];
                    6'h01: cfg_rdata <= local_mac[31:16];
                    6'h02: cfg_rdata <= local_mac[47:32];
                    6'h03: cfg_rdata <= local_ip[15:0];
                    6'h04: cfg_rdata <= local_ip[31:16];
                    6'h05: cfg_rdata <= {3'd0, rnr_mode_en, default_max_retry, rtx_timeout_ticks};
                    6'h06: cfg_rdata <= {1'b0, cqe_count, init_done, rx_busy, tx_busy, wqe_full, cqe_avail};
                    6'h20: cfg_rdata <= stg_dma_rdata[15:0];
                    6'h21: cfg_rdata <= stg_dma_rdata[31:16];
                    6'h22: cfg_rdata <= stg_dma_rdata[47:32];
                    6'h23: cfg_rdata <= stg_dma_rdata[63:48];
                    6'h28: cfg_rdata <= qp_rd_sq_psn[15:0];
                    6'h29: cfg_rdata <= {qp_rd_sq_una[23:16], qp_rd_sq_psn[23:16]};
                    6'h2A: cfg_rdata <= qp_rd_sq_una[15:0];
                    6'h2B: cfg_rdata <= qp_rd_rq_epsn[15:0];
                    6'h2C: cfg_rdata <= {qp_rd_rq_msn[23:16], qp_rd_rq_epsn[23:16]};
                    6'h2D: cfg_rdata <= qp_rd_rq_msn[15:0];
                    6'h2E: cfg_rdata <= {qp_rd_tmr_slot, qp_rd_tmr_act, qp_rd_retry_cnt, qp_rd_state};
                    6'h30: cfg_rdata <= {cqe_rd_status, cqe_rd_qp};
                    6'h31: cfg_rdata <= {cqe_rd_syndrome, cqe_rd_opcode};
                    6'h32: cfg_rdata <= cqe_rd_psn[15:0];
                    6'h33: cfg_rdata <= {cqe_rd_wr_id[7:0], cqe_rd_psn[23:16]};
                    6'h34: cfg_rdata <= cqe_rd_wr_id[23:8];
                    6'h35: cfg_rdata <= cqe_rd_dmalen;
                    6'h36: cfg_rdata <= cnt_tx_pkts;
                    6'h37: cfg_rdata <= cnt_rx_pkts;
                    6'h38: cfg_rdata <= cnt_icrc_err;
                    6'h39: cfg_rdata <= cnt_seq_err;
                    6'h3A: cfg_rdata <= cnt_mr_err;
                    6'h3B: cfg_rdata <= cnt_rtx_pkts;
                    6'h3C: cfg_rdata <= cnt_ack_tx;
                    6'h3D: cfg_rdata <= cnt_dup_pkts;
                    6'h3E: cfg_rdata <= cnt_qp_cache_hits;
                    6'h3F: cfg_rdata <= cnt_qp_err;
                    default: cfg_rdata <= 16'd0;
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // Unified Event Queues Arbitration (CQE, Timer Cmd, RTX Trigger)
    // ------------------------------------------------------------------------
    // Multiple producers: RX Engine vs TX Engine vs Timer Wheel expiration
    reg        rx_cqe_req, tx_cqe_req;
    reg [95:0] rx_cqe_data, tx_cqe_data;

    reg        rx_tmr_req, tx_tmr_req;
    reg [18:0] rx_tmr_data, tx_tmr_data;

    reg        rx_rtx_trig_req;
    reg [34:0] rx_rtx_trig_data;

    // Timer wheel expiration feeds rtx_trig_fifo directly when RX isn't writing it
    assign tw_exp_ready = !rx_rtx_trig_req && !rtx_trig_full;

    always @(*) begin
        if (rx_cqe_req) begin
            cqe_wr_en   = 1'b1;
            cqe_wr_data = rx_cqe_data;
        end else if (tx_cqe_req) begin
            cqe_wr_en   = 1'b1;
            cqe_wr_data = tx_cqe_data;
        end else begin
            cqe_wr_en   = 1'b0;
            cqe_wr_data = 96'd0;
        end

        if (rx_tmr_req) begin
            tmr_q_wr_en   = 1'b1;
            tmr_q_wr_data = rx_tmr_data;
        end else if (tx_tmr_req) begin
            tmr_q_wr_en   = 1'b1;
            tmr_q_wr_data = tx_tmr_data;
        end else begin
            tmr_q_wr_en   = 1'b0;
            tmr_q_wr_data = 19'd0;
        end

        if (rx_rtx_trig_req) begin
            rtx_trig_wr_en   = 1'b1;
            rtx_trig_wr_data = rx_rtx_trig_data;
        end else if (tw_exp_valid && !rtx_trig_full) begin
            rtx_trig_wr_en   = 1'b1;
            rtx_trig_wr_data = {1'b0, tw_exp_qp, 24'd0}; // is_nak=0 -> timer timeout
        end else begin
            rtx_trig_wr_en   = 1'b0;
            rtx_trig_wr_data = 35'd0;
        end
    end

    // ------------------------------------------------------------------------
    // TX Engine FSM (Strict-Priority Arbiter + RoCEv2 Packetizer + Go-Back-N)
    // Priority: 1. ACK/NAK (resp_fifo) > 2. Read Resp (rresp_fifo)
    //         > 3. Retransmit (rtx_trig_fifo) > 4. New SQ WQE (wqe_fifo)
    // ------------------------------------------------------------------------
    wire [23:0] tx_live_una_psn   =
        (rx_una_upd_req    && (rx_una_upd_qp    == tx_qp_idx)) ? rx_una_upd_psn    :
        (rx_una_upd_req_d1 && (rx_una_upd_qp_d1 == tx_qp_idx)) ? rx_una_upd_psn_d1 :
                                                                 qp_sq_una_tx_q;
    wire [23:0] tx_inflight_live  = tx_sq_psn - tx_live_una_psn;
    wire [23:0] tx_fetch_inflight = qp_sq_tx_tx_q[31:8] - tx_live_una_psn;
    wire [23:0] tx_fetch_win_lim  = ((qp_sq_tx_tx_q[7:0] == 8'd0) || (qp_sq_tx_tx_q[7:0] > 8'd8))
                                    ? 24'd8 : {16'd0, qp_sq_tx_tx_q[7:0]};
    wire [23:0] tx_rtx_diff       = tx_rtx_cur_psn - tx_sq_una_psn;
    wire [15:0] tx_words_alloc    = (tx_eff_dmalen + 16'd7) >> 3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state          <= TX_IDLE;
            tx_src            <= 2'd0;
            tx_qp_idx         <= 10'd0;
            tx_opcode         <= OP_ACK;
            tx_syndrome       <= SYN_ACK_UNLIM;
            tx_psn            <= 24'd0;
            tx_msn            <= 24'd0;
            tx_dma_base       <= 16'd0;
            tx_rem_va         <= 48'd0;
            tx_rkey           <= 32'd0;
            tx_dmalen         <= 16'd0;
            tx_wr_id          <= 24'd0;
            tx_rtx_ptr        <= 16'd0;
            tx_rtx_alloc_ptr  <= 16'd0;
            tx_is_rtx_nak     <= 1'b0;
            tx_rtx_cur_psn    <= 24'd0;
            tx_rtx_end_psn    <= 24'd0;
            tx_rtx_first      <= 1'b0;
            tx_rem_mac        <= 48'd0;
            tx_rem_ip         <= 32'd0;
            tx_rem_qpn        <= 24'd0;
            tx_qp_state       <= QP_RESET;
            tx_qp_max_retry   <= 4'd3;
            tx_ack_req_en     <= 1'b1;
            tx_sq_psn         <= 24'd0;
            tx_sq_una_psn     <= 24'd0;
            tx_credit_win     <= 8'd8;
            tx_retry_cnt      <= 4'd0;
            tx_ip_id          <= 16'h1000;
            tx_hdr_beat       <= 4'd0;
            tx_rem_pay        <= 16'd0;
            tx_rem_unpad      <= 16'd0;
            tx_pay_hold       <= 48'd0;
            tx_icrc_hi_hold   <= 16'd0;
            tx_pay_rd_ptr     <= 16'd0;
            tx_rtx_wr_ptr     <= 16'd0;
            tx_read_from_rtx  <= 1'b0;
            tx_save_to_rtx    <= 1'b0;
            tx_desc_wait      <= 1'b0;
            tx_tdata_r        <= 64'd0;
            tx_tkeep_r        <= 8'd0;
            tx_tvalid_r       <= 1'b0;
            tx_tlast_r        <= 1'b0;
            tx_crc_r          <= ICRC_INIT_8XFF;
            resp_rd_en        <= 1'b0;
            rresp_rd_en       <= 1'b0;
            rtx_trig_rd_en    <= 1'b0;
            wqe_rd_en         <= 1'b0;
            tx_psn_upd_req    <= 1'b0;
            tx_psn_upd_qp     <= 10'd0;
            tx_psn_upd_data   <= 32'd0;
            tx_psn_upd_req_d1 <= 1'b0;
            tx_psn_upd_qp_d1  <= 10'd0;
            tx_psn_upd_psn_d1 <= 24'd0;
            tx_retry_upd_req  <= 1'b0;
            tx_retry_upd_qp   <= 10'd0;
            tx_retry_upd_val  <= 4'd0;
            tx_cfg1_err_req   <= 1'b0;
            tx_cfg1_err_qp    <= 10'd0;
            tx_cfg1_err_data  <= 64'd0;
            tx_cqe_req        <= 1'b0;
            tx_cqe_data       <= 96'd0;
            tx_tmr_req        <= 1'b0;
            tx_tmr_data       <= 19'd0;
            cnt_tx_pkts       <= 16'd0;
            cnt_rtx_pkts      <= 16'd0;
            cnt_ack_tx        <= 16'd0;
            cnt_qp_cache_hits <= 16'd0;
        end else begin
            // Default 1-cycle FIFO pop clears
            resp_rd_en     <= 1'b0;
            rresp_rd_en    <= 1'b0;
            rtx_trig_rd_en <= 1'b0;
            wqe_rd_en      <= 1'b0;

            // Track 1-cycle delayed PSN write for RX live-forwarding while BRAM read settles
            tx_psn_upd_req_d1 <= tx_psn_upd_req && !db_qp_cfg;
            tx_psn_upd_qp_d1  <= tx_psn_upd_qp;
            tx_psn_upd_psn_d1 <= tx_psn_upd_data[31:8];

            // Lossless sticky-request clears (only clear once arbiter grants write)
            if (tx_psn_upd_req && !db_qp_cfg)
                tx_psn_upd_req <= 1'b0;
            if (tx_retry_upd_req && !rx_retry_upd_req && !db_qp_cfg)
                tx_retry_upd_req <= 1'b0;
            if (tx_cfg1_err_req && !rx_qp_cfg1_err_wr && !db_qp_cfg)
                tx_cfg1_err_req <= 1'b0;
            if (tx_cqe_req && !rx_cqe_req)
                tx_cqe_req <= 1'b0;
            if (tx_tmr_req && !rx_tmr_req)
                tx_tmr_req <= 1'b0;

            // Optional counter reset
            if (cfg_wr && (cfg_addr == 6'h05) && cfg_wdata[15]) begin
                cnt_tx_pkts       <= 16'd0;
                cnt_rtx_pkts      <= 16'd0;
                cnt_ack_tx        <= 16'd0;
                cnt_qp_cache_hits <= 16'd0;
            end

            // Clear tx_tvalid_r when downstream accepts last beat and no new beat driven
            if (tx_advance) begin
                if (tx_beat_valid) begin
                    tx_tdata_r  <= tx_beat_data;
                    tx_tkeep_r  <= tx_beat_keep;
                    tx_tvalid_r <= 1'b1;
                    tx_tlast_r  <= tx_beat_last;
                    if (tx_crc_nbytes != 4'd0)
                        tx_crc_r <= tx_crc_next;
                end else begin
                    tx_tvalid_r <= 1'b0;
                    tx_tlast_r  <= 1'b0;
                end
            end

            case (tx_state)
                TX_IDLE: begin
                    if (init_done && !pend_csr_dma_rd && !db_dma_rd &&
                        !tx_psn_upd_req && !tx_retry_upd_req && !tx_cfg1_err_req &&
                        !tx_cqe_req && !tx_tmr_req) begin
                        if (!resp_empty) begin
                            // Priority 1: ACK / NAK
                            tx_src      <= 2'd0;
                            tx_qp_idx   <= resp_rd_data[73:64];
                            tx_opcode   <= resp_rd_data[63:56];
                            tx_syndrome <= resp_rd_data[55:48];
                            tx_psn      <= resp_rd_data[47:24];
                            tx_msn      <= resp_rd_data[23:0];
                            tx_dmalen   <= 16'd0;
                            resp_rd_en  <= 1'b1;
                            tx_state    <= TX_FETCH_QP;
                        end else if (!rresp_empty) begin
                            // Priority 2: RDMA Read Response
                            tx_src      <= 2'd1;
                            tx_qp_idx   <= rresp_rd_data[89:80];
                            tx_opcode   <= OP_RDMA_READ_RESP;
                            tx_syndrome <= SYN_ACK_UNLIM;
                            tx_psn      <= rresp_rd_data[79:56];
                            tx_msn      <= rresp_rd_data[55:32];
                            tx_dma_base <= rresp_rd_data[31:16];
                            tx_dmalen   <= rresp_rd_data[15:0];
                            rresp_rd_en <= 1'b1;
                            tx_state    <= TX_FETCH_QP;
                        end else if (!rtx_trig_empty) begin
                            // Priority 3: Go-Back-N Retransmission
                            tx_src         <= 2'd2;
                            tx_is_rtx_nak  <= rtx_trig_rd_data[34];
                            tx_qp_idx      <= rtx_trig_rd_data[33:24];
                            tx_rtx_cur_psn <= rtx_trig_rd_data[23:0];
                            tx_rtx_first   <= 1'b1;
                            rtx_trig_rd_en <= 1'b1;
                            tx_state       <= TX_FETCH_QP;
                        end else if (!wqe_empty && !wqe_rd_en) begin
                            // Priority 4: Peek New SQ WQE (popped in TX_FETCH_QP2 once window space is verified)
                            tx_src      <= 2'd3;
                            tx_qp_idx   <= wqe_rd_data[159:150];
                            tx_opcode   <= wqe_rd_data[149:142];
                            tx_dma_base <= wqe_rd_data[141:126];
                            tx_rem_va   <= wqe_rd_data[125:78];
                            tx_rkey     <= wqe_rd_data[77:46];
                            tx_dmalen   <= wqe_rd_data[45:30];
                            tx_wr_id    <= wqe_rd_data[29:6];
                            tx_state    <= TX_FETCH_QP;
                        end
                    end
                end

                TX_FETCH_QP: begin
                    // Wait 1 cycle for BRAM read (and stall if a concurrent write hits this QP)
                    if (!((rx_una_upd_req   && (rx_una_upd_qp   == tx_qp_idx)) ||
                          (rx_retry_upd_req && (rx_retry_upd_qp == tx_qp_idx)) ||
                          (tx_retry_upd_req && (tx_retry_upd_qp == tx_qp_idx)) ||
                          (tx_psn_upd_req   && (tx_psn_upd_qp   == tx_qp_idx))))
                        tx_state <= TX_FETCH_QP2;
                end

                TX_FETCH_QP2: begin
                    if (qpc_a_hit) begin
                        tx_rem_mac      <= qpc_a_cfg0[63:16];
                        tx_rem_ip       <= qpc_a_cfg1[63:32];
                        tx_rem_qpn      <= qpc_a_cfg1[31:8];
                        tx_qp_state     <= qpc_a_cfg1[7:5];
                        tx_qp_max_retry <= qpc_a_cfg1[4:1];
                        tx_ack_req_en   <= qpc_a_cfg1[0];
                        if (!((tx_src == 2'd3) && (tx_fetch_inflight >= tx_fetch_win_lim)))
                            cnt_qp_cache_hits <= cnt_qp_cache_hits + 16'd1;
                    end else begin
                        tx_rem_mac      <= qp_cfg0_tx_q[63:16];
                        tx_rem_ip       <= qp_cfg1_tx_q[63:32];
                        tx_rem_qpn      <= qp_cfg1_tx_q[31:8];
                        tx_qp_state     <= qp_cfg1_tx_q[7:5];
                        tx_qp_max_retry <= qp_cfg1_tx_q[4:1];
                        tx_ack_req_en   <= qp_cfg1_tx_q[0];
                    end

                    tx_sq_psn     <= qp_sq_tx_tx_q[31:8];
                    tx_credit_win <= qp_sq_tx_tx_q[7:0];
                    tx_sq_una_psn <= tx_live_una_psn;
                    tx_retry_cnt  <= qp_retry_tx_q;

                    if (tx_src == 2'd2) begin
                        // Retransmit check
                        tx_state <= TX_RTX_CHECK;
                    end else if (tx_src == 2'd3) begin
                        // New SQ WQE: validate RTS state & in-flight window/credit space
                        if ((qpc_a_hit ? qpc_a_cfg1[7:5] : qp_cfg1_tx_q[7:5]) != QP_RTS) begin
                            wqe_rd_en <= 1'b1; // discard WQE for non-RTS QP
                            tx_state  <= TX_IDLE;
                        end else if (tx_fetch_inflight >= tx_fetch_win_lim) begin
                            // SQ window full: keep WQE queued so ACKs/ReadResps/RTX can drain
                            tx_state  <= TX_IDLE;
                        end else begin
                            wqe_rd_en <= 1'b1;
                            tx_psn    <= qp_sq_tx_tx_q[31:8];
                            tx_state  <= TX_PREP;
                        end
                    end else begin
                        // ACK/NAK or Read Response
                        tx_state <= TX_PREP;
                    end
                end

                TX_RTX_CHECK: begin
                    // If RX just updated sq_una_psn or retry_cnt for this QP, re-fetch fresh state
                    if ((rx_una_upd_req   && (rx_una_upd_qp   == tx_qp_idx)) ||
                        (rx_retry_upd_req && (rx_retry_upd_qp == tx_qp_idx))) begin
                        tx_state <= TX_FETCH_QP;
                    end else if ((tx_qp_state != QP_RTS) || (tx_sq_una_psn == tx_sq_psn)) begin
                        tx_state <= TX_IDLE;
                    end else if (tx_rtx_first && !tx_is_rtx_nak && (tx_retry_cnt >= tx_qp_max_retry)) begin
                        // Retry limit exceeded -> transition QP to ERR and post error CQE
                        tx_cfg1_err_req  <= 1'b1;
                        tx_cfg1_err_qp   <= tx_qp_idx;
                        tx_cfg1_err_data <= {tx_rem_ip, tx_rem_qpn, QP_ERR, tx_qp_max_retry, tx_ack_req_en};
                        tx_cqe_req       <= 1'b1;
                        tx_cqe_data      <= {tx_qp_idx, CQE_RETRY_EXC, 8'hFF, 8'd0, tx_sq_una_psn, 24'd0, 16'd0};
                        tx_state         <= TX_IDLE;
                    end else begin
                        if (tx_rtx_first) begin
                            tx_rtx_first   <= 1'b0;
                            tx_rtx_end_psn <= tx_sq_psn;
                            if (!tx_is_rtx_nak) begin
                                tx_rtx_cur_psn   <= tx_sq_una_psn;
                                // Increment retry count & re-arm timer (without touching sq_psn or sq_una_psn)
                                tx_retry_upd_req <= 1'b1;
                                tx_retry_upd_qp  <= tx_qp_idx;
                                tx_retry_upd_val <= tx_retry_cnt + 4'd1;
                                tx_tmr_req       <= 1'b1;
                                tx_tmr_data      <= {1'b1, tx_qp_idx, rtx_timeout_ticks};
                            end else if (tx_rtx_diff[23]) begin
                                tx_rtx_cur_psn <= tx_sq_una_psn;
                            end
                            // Wait 1 extra cycle if we just updated tx_rtx_cur_psn so desc_raddr settles
                            tx_state <= TX_RTX_DESC;
                        end else if (tx_rtx_cur_psn == tx_rtx_end_psn) begin
                            tx_state <= TX_IDLE;
                        end else begin
                            tx_state <= TX_RTX_DESC;
                        end
                    end
                end

                TX_RTX_DESC: begin
                    // 1-cycle synchronous BRAM read wait after tx_rtx_cur_psn settles
                    if (!tx_desc_wait) begin
                        tx_desc_wait <= 1'b1;
                    end else begin
                        tx_desc_wait <= 1'b0;
                        if (desc_rdata[191] && (desc_rdata[182:159] == tx_rtx_cur_psn)) begin
                            tx_opcode  <= desc_rdata[190:183];
                            tx_psn     <= desc_rdata[182:159];
                            tx_rtx_ptr <= desc_rdata[142:127];
                            tx_dmalen  <= desc_rdata[126:111];
                            tx_rkey    <= desc_rdata[110:79];
                            tx_rem_va  <= desc_rdata[78:31];
                            tx_wr_id   <= desc_rdata[30:7];
                            tx_state   <= TX_PREP;
                        end else begin
                            // Slot already freed or mismatch -> advance
                            tx_rtx_cur_psn <= tx_rtx_cur_psn + 24'd1;
                            tx_state       <= TX_RTX_CHECK;
                        end
                    end
                end

                TX_PREP: begin
                    // Prepare pointers, CRC, and counters before Beat 0
                    tx_hdr_beat      <= 4'd0;
                    tx_crc_r         <= ICRC_INIT_8XFF;
                    tx_rem_pay       <= tx_padded_len;
                    tx_rem_unpad     <= tx_eff_dmalen;
                    tx_read_from_rtx <= (tx_src == 2'd2);
                    tx_save_to_rtx   <= (tx_src == 2'd3) && (tx_opcode == OP_RDMA_WRITE_ONLY);
                    tx_pay_rd_ptr    <= (tx_src == 2'd2) ? tx_rtx_ptr : tx_dma_base;
                    tx_rtx_wr_ptr    <= tx_rtx_alloc_ptr;
                    if ((tx_src == 2'd3) && (tx_opcode == OP_RDMA_WRITE_ONLY))
                        tx_rtx_alloc_ptr <= tx_rtx_alloc_ptr + tx_words_alloc;
                    tx_state         <= TX_SEND_HDR;
                end

                TX_SEND_HDR: begin
                    if (tx_advance) begin
                        if (tx_consume_word) begin
                            tx_pay_rd_ptr <= tx_pay_rd_ptr + 16'd1;
                            if (tx_save_to_rtx)
                                tx_rtx_wr_ptr <= tx_rtx_wr_ptr + 16'd1;
                        end

                        if (tx_hdr_beat < 4'd7) begin
                            tx_hdr_beat <= tx_hdr_beat + 4'd1;
                        end else if (tx_hdr_beat == 4'd7) begin
                            if (tx_has_reth) begin
                                tx_hdr_beat <= 4'd8;
                            end else begin
                                // AETH packet (ACK/NAK or Read Resp)
                                if (tx_padded_len == 16'd0) begin
                                    tx_state <= TX_COMMIT_SQ;
                                end else if (tx_padded_len == 16'd4) begin
                                    tx_icrc_hi_hold <= tx_icrc_val[31:16];
                                    tx_state        <= TX_SEND_ICRC2;
                                end else begin
                                    // >= 8B AETH Read Resp: consumed 6 bytes from Word 0, keep top 2 bytes
                                    tx_pay_hold  <= {32'd0, tx_masked_w[63:48]};
                                    tx_rem_pay   <= tx_padded_len - 16'd6;
                                    tx_rem_unpad <= (tx_rem_unpad > 16'd8) ? (tx_rem_unpad - 16'd8) : 16'd0;
                                    tx_state     <= TX_SEND_PAY;
                                end
                            end
                        end else begin
                            // Beat 8: RETH tail
                            if (tx_padded_len == 16'd0) begin
                                tx_icrc_hi_hold <= tx_icrc_val[31:16];
                                tx_state        <= TX_SEND_ICRC2;
                            end else begin
                                // >= 4B RETH Write: consumed 2 bytes from Word 0, keep top 6 bytes
                                tx_pay_hold  <= tx_masked_w[63:16];
                                tx_rem_pay   <= tx_padded_len - 16'd2;
                                tx_rem_unpad <= (tx_rem_unpad > 16'd8) ? (tx_rem_unpad - 16'd8) : 16'd0;
                                tx_state     <= TX_SEND_PAY;
                            end
                        end
                    end
                end

                TX_SEND_PAY: begin
                    if (tx_advance) begin
                        if (tx_consume_word) begin
                            tx_pay_rd_ptr <= tx_pay_rd_ptr + 16'd1;
                            if (tx_save_to_rtx)
                                tx_rtx_wr_ptr <= tx_rtx_wr_ptr + 16'd1;
                        end

                        if (tx_rem_pay == 16'd2) begin
                            // Done in this beat!
                            tx_state <= TX_COMMIT_SQ;
                        end else if (tx_rem_pay == 16'd6) begin
                            tx_icrc_hi_hold <= tx_icrc_val[31:16];
                            tx_state        <= TX_SEND_ICRC2;
                        end else begin
                            // >= 10 remaining -> emitted 8 bytes
                            if (tx_has_reth)
                                tx_pay_hold <= tx_masked_w[63:16];
                            else
                                tx_pay_hold <= {32'd0, tx_masked_w[63:48]};
                            tx_rem_pay   <= tx_rem_pay - 16'd8;
                            tx_rem_unpad <= (tx_rem_unpad > 16'd8) ? (tx_rem_unpad - 16'd8) : 16'd0;
                        end
                    end
                end

                TX_SEND_ICRC2: begin
                    if (tx_advance) begin
                        tx_state <= TX_COMMIT_SQ;
                    end
                end

                TX_COMMIT_SQ: begin
                    tx_ip_id    <= tx_ip_id + 16'd1;
                    cnt_tx_pkts <= cnt_tx_pkts + 16'd1;

                    if (tx_src == 2'd0) begin
                        cnt_ack_tx <= cnt_ack_tx + 16'd1;
                        tx_state   <= TX_IDLE;
                    end else if (tx_src == 2'd1) begin
                        tx_state   <= TX_IDLE;
                    end else if (tx_src == 2'd2) begin
                        cnt_rtx_pkts   <= cnt_rtx_pkts + 16'd1;
                        tx_rtx_cur_psn <= tx_rtx_cur_psn + 24'd1;
                        tx_state       <= TX_RTX_CHECK;
                    end else begin
                        // New SQ WQE: advance TX-owned sq_psn only (never touches RX-owned sq_una_psn!)
                        tx_psn_upd_req  <= 1'b1;
                        tx_psn_upd_qp   <= tx_qp_idx;
                        tx_psn_upd_data <= {(tx_sq_psn + 24'd1), tx_credit_win};
                        if (tx_inflight_live == 24'd0) begin
                            tx_tmr_req  <= 1'b1;
                            tx_tmr_data <= {1'b1, tx_qp_idx, rtx_timeout_ticks};
                        end
                        tx_state <= TX_IDLE;
                    end
                end

                default: tx_state <= TX_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // RX Engine FSM (Streaming Parser + ICRC Verifier + PSN/MR Check + Commit)
    // ------------------------------------------------------------------------
    // Live TX-owned sq_psn with cycle-exact forwarding (prevents stale timer cancellation)
    wire [23:0] rx_live_sq_psn =
        ((tx_state == TX_COMMIT_SQ) && (tx_src == 2'd3) && (tx_qp_idx == rx_bth_dst_qp[9:0]))
            ? (tx_sq_psn + 24'd1) :
        (tx_psn_upd_req && (tx_psn_upd_qp == rx_bth_dst_qp[9:0]))
            ? tx_psn_upd_data[31:8] :
        (tx_psn_upd_req_d1 && (tx_psn_upd_qp_d1 == rx_bth_dst_qp[9:0]))
            ? tx_psn_upd_psn_d1 :
            qp_sq_tx_rx_q[31:8];

    wire [23:0] rx_ack_diff       = rx_bth_psn - rx_sq_una_psn;
    wire [23:0] rx_sq_inflight    = rx_live_sq_psn - rx_sq_una_psn;
    wire [23:0] rx_new_una_psn    = rx_bth_psn + 24'd1;
    wire [23:0] rx_new_rq_epsn    = rx_rq_epsn + 24'd1;
    wire [23:0] rx_new_rq_msn     = rx_rq_msn + 24'd1;

    // Frame / Payload length validation against IP, UDP, BTH padcnt, and RETH dmalen
    wire [15:0] rx_total_bytes_next = rx_byte_cnt + {12'd0, rx_beat_nbytes};
    wire        rx_ip_udp_len_ok    = (rx_ip_tot_len == (16'd20 + rx_udp_len)) &&
                                      (rx_total_bytes_next == (16'd34 + rx_udp_len));

    wire        rx_reth_frame_ok  = (rx_byte_cnt >= 16'd74);
    wire [15:0] rx_reth_pad_bytes = rx_byte_cnt - 16'd74;
    wire [15:0] rx_reth_pay_bytes = rx_reth_pad_bytes - {14'd0, rx_bth_padcnt};
    wire        rx_write_len_ok   = (rx_reth_dmalen <= 32'd4096) &&
                                    rx_reth_frame_ok &&
                                    (rx_reth_pad_bytes[1:0] == 2'b00) &&
                                    (rx_reth_pad_bytes >= {14'd0, rx_bth_padcnt}) &&
                                    ({16'd0, rx_reth_pay_bytes} == rx_reth_dmalen);
    wire        rx_rreq_len_ok    = (rx_reth_dmalen <= 32'd4096) &&
                                    (rx_byte_cnt == 16'd74) &&
                                    (rx_bth_padcnt == 2'd0);
    wire        rx_req_len_ok     = (rx_bth_opcode == OP_RDMA_WRITE_ONLY) ? rx_write_len_ok : rx_rreq_len_ok;

    wire        rx_aeth_frame_ok  = (rx_byte_cnt >= 16'd62);
    wire [15:0] rx_aeth_pad_bytes = rx_byte_cnt - 16'd62;
    wire        rx_ack_len_ok     = (rx_byte_cnt == 16'd62) && (rx_bth_padcnt == 2'd0);
    wire        rx_rresp_len_ok   = rx_aeth_frame_ok &&
                                    (rx_aeth_pad_bytes[1:0] == 2'b00) &&
                                    (rx_aeth_pad_bytes >= {14'd0, rx_bth_padcnt}) &&
                                    ((rx_aeth_pad_bytes - {14'd0, rx_bth_padcnt}) == rx_eff_dmalen);

    wire        rx_desc_is_valid_write = desc_rdata[191] &&
                                         (desc_rdata[182:159] == rx_scan_psn) &&
                                         (desc_rdata[190:183] == OP_RDMA_WRITE_ONLY);

    // RX Stage write controls (combinational during RX_RECV)
    wire rx_is_write_op = (rx_bth_opcode == OP_RDMA_WRITE_ONLY);
    wire rx_is_rresp_op = (rx_bth_opcode == OP_RDMA_READ_RESP);
    wire [63:0] rx_aligned_write_w = {rx_tdata[47:0], rx_pay_hold[15:0]};
    wire [63:0] rx_aligned_rresp_w = {rx_tdata[15:0], rx_pay_hold[47:0]};

    always @(*) begin
        stage_we    = 1'b0;
        stage_waddr = rx_words_written[8:0];
        stage_wdata = 64'd0;
        if (rx_fire && (rx_state == RX_RECV)) begin
            if (rx_is_write_op && (rx_beat_cnt >= 10'd9) && (rx_words_written < rx_words_needed)) begin
                stage_we    = 1'b1;
                stage_wdata = rx_aligned_write_w;
            end else if (rx_is_rresp_op && (rx_beat_cnt >= 10'd8) && (rx_words_written < rx_words_needed)) begin
                stage_we    = 1'b1;
                stage_wdata = rx_aligned_rresp_w;
            end
        end
    end

    // Helper for computing words needed from byte length (clamped to stage buffer 512 words = 4KB)
    wire [15:0] rx_rresp_len_calc = (rx_udp_len >= (16'd28 + {14'd0, rx_bth_padcnt}))
                                    ? (rx_udp_len - 16'd28 - {14'd0, rx_bth_padcnt}) : 16'd0;
    wire [15:0] rx_reth_len_b8    = {rx_tdata[39:32], rx_tdata[47:40]};
    wire [15:0] rx_reth_len_hi_b8 = {rx_tdata[23:16], rx_tdata[31:24]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_state            <= RX_IDLE;
            rx_ethertype        <= 16'd0;
            rx_ip_ver_ihl       <= 8'd0;
            rx_ip_tot_len       <= 16'd0;
            rx_ip_proto         <= 8'd0;
            rx_udp_dport        <= 16'd0;
            rx_udp_len          <= 16'd0;
            rx_bth_opcode       <= 8'd0;
            rx_bth_padcnt       <= 2'd0;
            rx_bth_pkey         <= 16'd0;
            rx_bth_dst_qp       <= 24'd0;
            rx_bth_ack_req      <= 1'b0;
            rx_bth_psn          <= 24'd0;
            rx_reth_va          <= 64'd0;
            rx_reth_rkey        <= 32'd0;
            rx_reth_dmalen      <= 32'd0;
            rx_aeth_syndrome    <= 8'd0;
            rx_aeth_msn         <= 24'd0;
            rx_crc_reg          <= ICRC_INIT_8XFF;
            rx_ip_csum_acc      <= 20'd0;
            rx_beat_cnt         <= 10'd0;
            rx_byte_cnt         <= 16'd0;
            rx_hdr_ok           <= 1'b1;
            rx_icrc_ok          <= 1'b0;
            rx_is_dup_read      <= 1'b0;
            rx_eff_dmalen       <= 16'd0;
            rx_words_needed     <= 10'd0;
            rx_words_written    <= 10'd0;
            rx_scan_psn         <= 24'd0;
            rx_ack_clr_psn      <= 24'd0;
            rx_ack_end_psn      <= 24'd0;
            rx_ack_ok_wr_id     <= 24'd0;
            rx_ack_ok_len       <= 16'd0;
            rx_ack_ok_valid     <= 1'b0;
            rx_pay_hold         <= 48'd0;
            rx_commit_dma_addr  <= 16'd0;
            rx_commit_word_idx  <= 9'd0;
            rx_commit_rem_bytes <= 16'd0;
            rx_commit_is_rresp  <= 1'b0;
            rx_commit_wr_id     <= 24'd0;
            rx_qp_pd            <= 16'd0;
            rx_qp_state         <= QP_RESET;
            rx_qp_max_retry     <= 4'd3;
            rx_sq_una_psn       <= 24'd0;
            rx_retry_cnt        <= 4'd0;
            rx_rq_epsn          <= 24'd0;
            rx_rq_msn           <= 24'd0;
            rx_qp_cfg1_err_wr   <= 1'b0;
            rx_qp_cfg0_lat      <= 64'd0;
            rx_qp_cfg1_lat      <= 64'd0;
            rx_una_upd_req      <= 1'b0;
            rx_una_upd_qp       <= 10'd0;
            rx_una_upd_psn      <= 24'd0;
            rx_una_upd_req_d1   <= 1'b0;
            rx_una_upd_qp_d1    <= 10'd0;
            rx_una_upd_psn_d1   <= 24'd0;
            rx_retry_upd_req    <= 1'b0;
            rx_retry_upd_qp     <= 10'd0;
            rx_retry_upd_val    <= 4'd0;
            rx_rq_upd_req       <= 1'b0;
            rx_rq_upd_qp        <= 10'd0;
            rx_rq_upd_data      <= 64'd0;
            mr_lkp_req          <= 1'b0;
            mr_lkp_rkey         <= 32'd0;
            mr_lkp_pd           <= 16'd0;
            mr_lkp_perm         <= 4'd0;
            mr_lkp_va           <= 64'd0;
            mr_lkp_len          <= 32'd0;
            resp_wr_en          <= 1'b0;
            resp_wr_data        <= 74'd0;
            rresp_wr_en         <= 1'b0;
            rresp_wr_data       <= 90'd0;
            rx_cqe_req          <= 1'b0;
            rx_cqe_data         <= 96'd0;
            rx_tmr_req          <= 1'b0;
            rx_tmr_data         <= 19'd0;
            rx_rtx_trig_req     <= 1'b0;
            rx_rtx_trig_data    <= 35'd0;
            cnt_rx_pkts         <= 16'd0;
            cnt_icrc_err        <= 16'd0;
            cnt_seq_err         <= 16'd0;
            cnt_mr_err          <= 16'd0;
            cnt_dup_pkts        <= 16'd0;
            cnt_qp_err          <= 16'd0;
        end else begin
            // Track 1-cycle delayed UNA write for TX live-forwarding
            rx_una_upd_req_d1 <= rx_una_upd_req && !db_qp_cfg;
            rx_una_upd_qp_d1  <= rx_una_upd_qp;
            rx_una_upd_psn_d1 <= rx_una_upd_psn;

            // Default 1-cycle pulses
            rx_qp_cfg1_err_wr <= 1'b0;
            rx_una_upd_req    <= 1'b0;
            rx_retry_upd_req  <= 1'b0;
            rx_rq_upd_req     <= 1'b0;
            mr_lkp_req        <= 1'b0;
            resp_wr_en        <= 1'b0;
            rresp_wr_en       <= 1'b0;
            rx_cqe_req        <= 1'b0;
            rx_tmr_req        <= 1'b0;
            rx_rtx_trig_req   <= 1'b0;

            if (cfg_wr && (cfg_addr == 6'h05) && cfg_wdata[15]) begin
                cnt_rx_pkts  <= 16'd0;
                cnt_icrc_err <= 16'd0;
                cnt_seq_err  <= 16'd0;
                cnt_mr_err   <= 16'd0;
                cnt_dup_pkts <= 16'd0;
                cnt_qp_err   <= 16'd0;
            end

            case (rx_state)
                RX_IDLE: begin
                    if (rx_fire) begin
                        // Beat 0 received
                        rx_beat_cnt      <= 10'd1;
                        rx_byte_cnt      <= {12'd0, rx_beat_nbytes};
                        rx_crc_reg       <= ICRC_INIT_8XFF;
                        rx_ip_csum_acc   <= 20'd0;
                        rx_hdr_ok        <= 1'b1;
                        rx_icrc_ok       <= 1'b0;
                        rx_is_dup_read   <= 1'b0;
                        rx_words_needed  <= 10'd0;
                        rx_words_written <= 10'd0;
                        rx_eff_dmalen    <= 16'd0;
                        if (rx_tlast) begin
                            // Truncated frame (1 beat)
                            cnt_qp_err <= cnt_qp_err + 16'd1;
                            rx_state   <= RX_IDLE;
                        end else begin
                            rx_state <= RX_RECV;
                        end
                    end
                end

                RX_RECV: begin
                    if (rx_fire) begin
                        if (rx_crc_nbytes != 4'd0)
                            rx_crc_reg <= rx_crc_next;
                        rx_beat_cnt <= rx_beat_cnt + 10'd1;
                        rx_byte_cnt <= rx_total_bytes_next;

                        case (rx_beat_cnt)
                            10'd1: begin
                                rx_ethertype  <= {rx_tdata[39:32], rx_tdata[47:40]};
                                rx_ip_ver_ihl <= rx_tdata[55:48];
                                rx_ip_csum_acc <= {4'd0, rx_tdata[55:48], rx_tdata[63:56]};
                                if (({rx_tdata[39:32], rx_tdata[47:40]} != 16'h0800) ||
                                    (rx_tdata[55:48] != 8'h45))
                                    rx_hdr_ok <= 1'b0;
                            end
                            10'd2: begin
                                rx_ip_tot_len  <= {rx_tdata[7:0], rx_tdata[15:8]};
                                rx_ip_proto    <= rx_tdata[63:56];
                                rx_ip_csum_acc <= rx_ip_csum_acc
                                                + {4'd0, rx_tdata[7:0],   rx_tdata[15:8]}
                                                + {4'd0, rx_tdata[23:16], rx_tdata[31:24]}
                                                + {4'd0, rx_tdata[39:32], rx_tdata[47:40]}
                                                + {4'd0, rx_tdata[55:48], rx_tdata[63:56]};
                                if (rx_tdata[63:56] != 8'h11)
                                    rx_hdr_ok <= 1'b0;
                            end
                            10'd3: begin
                                rx_ip_csum_acc <= rx_ip_csum_acc
                                                + {4'd0, rx_tdata[7:0],   rx_tdata[15:8]}
                                                + {4'd0, rx_tdata[23:16], rx_tdata[31:24]}
                                                + {4'd0, rx_tdata[39:32], rx_tdata[47:40]}
                                                + {4'd0, rx_tdata[55:48], rx_tdata[63:56]};
                            end
                            10'd4: begin
                                rx_udp_dport <= {rx_tdata[39:32], rx_tdata[47:40]};
                                rx_udp_len   <= {rx_tdata[55:48], rx_tdata[63:56]};
                                if (({rx_tdata[39:32], rx_tdata[47:40]} != 16'd4791) || !rx_ip_csum_ok_b4)
                                    rx_hdr_ok <= 1'b0;
                            end
                            10'd5: begin
                                rx_bth_opcode       <= rx_tdata[23:16];
                                rx_bth_padcnt       <= rx_tdata[29:28];
                                rx_bth_pkey         <= {rx_tdata[39:32], rx_tdata[47:40]};
                                rx_bth_dst_qp[23:16]<= rx_tdata[63:56];
                            end
                            10'd6: begin
                                rx_bth_dst_qp[15:0] <= {rx_tdata[7:0], rx_tdata[15:8]};
                                rx_bth_ack_req      <= rx_tdata[23];
                                rx_bth_psn          <= {rx_tdata[31:24], rx_tdata[39:32], rx_tdata[47:40]};
                                rx_reth_va[63:48]   <= {rx_tdata[55:48], rx_tdata[63:56]};
                                rx_aeth_syndrome    <= rx_tdata[55:48];
                                rx_aeth_msn[23:16]  <= rx_tdata[63:56];
                            end
                            10'd7: begin
                                rx_reth_va[47:0]   <= {rx_tdata[7:0],   rx_tdata[15:8],
                                                       rx_tdata[23:16], rx_tdata[31:24],
                                                       rx_tdata[39:32], rx_tdata[47:40]};
                                rx_reth_rkey[31:16]<= {rx_tdata[55:48], rx_tdata[63:56]};
                                rx_aeth_msn[15:0]  <= {rx_tdata[7:0],   rx_tdata[15:8]};
                                if (rx_bth_opcode == OP_RDMA_READ_RESP) begin
                                    if (rx_rresp_len_calc > 16'd4096) begin
                                        rx_hdr_ok       <= 1'b0;
                                        rx_eff_dmalen   <= 16'd0;
                                        rx_words_needed <= 10'd0;
                                    end else begin
                                        rx_eff_dmalen   <= rx_rresp_len_calc;
                                        rx_words_needed <= (rx_rresp_len_calc + 16'd7) >> 3;
                                    end
                                    rx_pay_hold     <= rx_tdata[63:16];
                                end
                            end
                            10'd8: begin
                                if ((rx_bth_opcode == OP_RDMA_WRITE_ONLY) || (rx_bth_opcode == OP_RDMA_READ_REQ)) begin
                                    rx_reth_rkey[15:0] <= {rx_tdata[7:0], rx_tdata[15:8]};
                                    rx_reth_dmalen     <= {rx_reth_len_hi_b8, rx_reth_len_b8};
                                    if (rx_bth_opcode == OP_RDMA_WRITE_ONLY) begin
                                        if ({rx_reth_len_hi_b8, rx_reth_len_b8} <= 32'd4096) begin
                                            rx_eff_dmalen   <= rx_reth_len_b8;
                                            rx_words_needed <= (rx_reth_len_b8 + 16'd7) >> 3;
                                        end else begin
                                            rx_eff_dmalen   <= 16'd0;
                                            rx_words_needed <= 10'd0;
                                        end
                                        rx_pay_hold     <= {32'd0, rx_tdata[63:48]};
                                    end
                                end else if (rx_bth_opcode == OP_RDMA_READ_RESP) begin
                                    if (rx_words_written < rx_words_needed)
                                        rx_words_written <= rx_words_written + 10'd1;
                                    rx_pay_hold <= rx_tdata[63:16];
                                end
                            end
                            default: begin
                                if (rx_is_write_op) begin
                                    if (rx_words_written < rx_words_needed)
                                        rx_words_written <= rx_words_written + 10'd1;
                                    rx_pay_hold <= {32'd0, rx_tdata[63:48]};
                                end else if (rx_is_rresp_op) begin
                                    if (rx_words_written < rx_words_needed)
                                        rx_words_written <= rx_words_written + 10'd1;
                                    rx_pay_hold <= rx_tdata[63:16];
                                end
                            end
                        endcase

                        if (rx_tlast) begin
                            if (rx_beat_cnt < 10'd7) begin
                                // Too short to even contain BTH+AETH+ICRC
                                cnt_icrc_err <= cnt_icrc_err + 16'd1;
                                rx_state     <= RX_IDLE;
                            end else if (!rx_hdr_ok || !rx_ip_udp_len_ok || (rx_crc_next != ICRC_RESIDUE)) begin
                                // Failed IPv4 checksum, IP/UDP framing length, non-RoCEv2, or ICRC-32 mismatch -> drop silently!
                                cnt_icrc_err <= cnt_icrc_err + 16'd1;
                                rx_state     <= RX_IDLE;
                            end else begin
                                rx_icrc_ok <= 1'b1;
                                rx_state   <= RX_LKP_QP;
                            end
                        end
                    end
                end

                RX_LKP_QP: begin
                    // Wait 1 cycle for QP BRAM synchronous read (and stall if TX is updating this QP)
                    if (!((tx_psn_upd_req   && (tx_psn_upd_qp   == rx_bth_dst_qp[9:0])) ||
                          (tx_retry_upd_req && (tx_retry_upd_qp == rx_bth_dst_qp[9:0]))))
                        rx_state <= RX_LKP_QP2;
                end

                RX_LKP_QP2: begin
                    // Latch QP context (preferring L1 QP cache on hit)
                    if (qpc_b_hit) begin
                        rx_qp_pd        <= qpc_b_cfg0[15:0];
                        rx_qp_state     <= qpc_b_cfg1[7:5];
                        rx_qp_max_retry <= qpc_b_cfg1[4:1];
                        rx_qp_cfg0_lat  <= qpc_b_cfg0;
                        rx_qp_cfg1_lat  <= qpc_b_cfg1;
                    end else begin
                        rx_qp_pd        <= qp_cfg0_rx_q[15:0];
                        rx_qp_state     <= qp_cfg1_rx_q[7:5];
                        rx_qp_max_retry <= qp_cfg1_rx_q[4:1];
                        rx_qp_cfg0_lat  <= qp_cfg0_rx_q;
                        rx_qp_cfg1_lat  <= qp_cfg1_rx_q;
                    end

                    rx_sq_una_psn <= qp_sq_una_rx_q;
                    rx_retry_cnt  <= qp_retry_rx_q;
                    rx_rq_epsn    <= qp_rq_rx_q[63:40];
                    rx_rq_msn     <= qp_rq_rx_q[39:16];

                    // Validate dst_qp range & QP state (must be RTR or RTS)
                    if ((rx_bth_dst_qp[23:QP_BITS] != {(24-QP_BITS){1'b0}}) ||
                        ((qpc_b_hit ? qpc_b_cfg1[7:5] : qp_cfg1_rx_q[7:5]) != QP_RTS &&
                         (qpc_b_hit ? qpc_b_cfg1[7:5] : qp_cfg1_rx_q[7:5]) != QP_RTR)) begin
                        cnt_qp_err <= cnt_qp_err + 16'd1;
                        rx_state   <= RX_IDLE;
                    end else begin
                        cnt_rx_pkts <= cnt_rx_pkts + 16'd1;
                        case (rx_bth_opcode)
                            OP_RDMA_WRITE_ONLY, OP_RDMA_READ_REQ: begin
                                // Check 24-bit wrap-safe PSN against rq_epsn
                                if ((rx_bth_psn - qp_rq_rx_q[63:40]) == 24'd0) begin
                                    if (!rx_req_len_ok) begin
                                        // DMALen > 4KB MTU, payload != DMALen, bad padcnt, or unexpected READ payload -> NAK Invalid Request
                                        cnt_mr_err   <= cnt_mr_err + 16'd1;
                                        resp_wr_en   <= 1'b1;
                                        resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_NAK_INV,
                                                         qp_rq_rx_q[63:40], qp_rq_rx_q[39:16]};
                                        rx_state     <= RX_IDLE;
                                    end else begin
                                        // Exact PSN match! Launch 4-way MR Protection lookup
                                        rx_is_dup_read <= 1'b0;
                                        mr_lkp_req     <= 1'b1;
                                        mr_lkp_rkey    <= rx_reth_rkey;
                                        mr_lkp_pd      <= qpc_b_hit ? qpc_b_cfg0[15:0] : qp_cfg0_rx_q[15:0];
                                        mr_lkp_perm    <= (rx_bth_opcode == OP_RDMA_WRITE_ONLY) ? 4'b1000 : 4'b0100;
                                        mr_lkp_va      <= rx_reth_va;
                                        mr_lkp_len     <= rx_reth_dmalen;
                                        rx_state       <= RX_WAIT_MR;
                                    end
                                end else if ((rx_bth_psn[23:0] - qp_rq_rx_q[63:40]) >= 24'h800000) begin
                                    // Duplicate PSN (< rq_epsn mod 2^24)
                                    cnt_dup_pkts <= cnt_dup_pkts + 16'd1;
                                    if (rx_bth_opcode == OP_RDMA_READ_REQ) begin
                                        if (!rx_rreq_len_ok) begin
                                            cnt_mr_err   <= cnt_mr_err + 16'd1;
                                            resp_wr_en   <= 1'b1;
                                            resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_NAK_INV,
                                                             qp_rq_rx_q[63:40], qp_rq_rx_q[39:16]};
                                            rx_state     <= RX_IDLE;
                                        end else begin
                                            // Duplicate RDMA_READ_REQ: re-read from MR and re-send RDMA_READ_RESP with original PSN!
                                            rx_is_dup_read <= 1'b1;
                                            mr_lkp_req     <= 1'b1;
                                            mr_lkp_rkey    <= rx_reth_rkey;
                                            mr_lkp_pd      <= qpc_b_hit ? qpc_b_cfg0[15:0] : qp_cfg0_rx_q[15:0];
                                            mr_lkp_perm    <= 4'b0100;
                                            mr_lkp_va      <= rx_reth_va;
                                            mr_lkp_len     <= rx_reth_dmalen;
                                            rx_state       <= RX_WAIT_MR;
                                        end
                                    end else begin
                                        if (!rx_write_len_ok) begin
                                            cnt_mr_err   <= cnt_mr_err + 16'd1;
                                            resp_wr_en   <= 1'b1;
                                            resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_NAK_INV,
                                                             qp_rq_rx_q[63:40], qp_rq_rx_q[39:16]};
                                            rx_state     <= RX_IDLE;
                                        end else begin
                                            // Duplicate RDMA_WRITE_ONLY: do not re-commit, re-send ACK
                                            resp_wr_en   <= 1'b1;
                                            resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_ACK_UNLIM,
                                                             (qp_rq_rx_q[63:40] - 24'd1), qp_rq_rx_q[39:16]};
                                            rx_state     <= RX_IDLE;
                                        end
                                    end
                                end else begin
                                    // Out-of-sequence PSN (> rq_epsn mod 2^24): send NAK_SEQ with rq_epsn!
                                    cnt_seq_err  <= cnt_seq_err + 16'd1;
                                    resp_wr_en   <= 1'b1;
                                    resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_NAK_SEQ,
                                                     qp_rq_rx_q[63:40], qp_rq_rx_q[39:16]};
                                    rx_state     <= RX_IDLE;
                                end
                            end

                            OP_ACK: begin
                                if (!rx_ack_len_ok) begin
                                    cnt_qp_err <= cnt_qp_err + 16'd1;
                                    rx_state   <= RX_IDLE;
                                end else begin
                                    rx_scan_psn     <= qp_sq_una_rx_q;
                                    rx_ack_end_psn  <= qp_sq_una_rx_q;
                                    rx_ack_ok_wr_id <= 24'd0;
                                    rx_ack_ok_len   <= 16'd0;
                                    rx_ack_ok_valid <= 1'b0;
                                    rx_state        <= RX_RD_DESC;
                                end
                            end

                            OP_RDMA_READ_RESP: begin
                                if (!rx_rresp_len_ok) begin
                                    cnt_qp_err <= cnt_qp_err + 16'd1;
                                    rx_state   <= RX_IDLE;
                                end else begin
                                    rx_state <= RX_RD_DESC;
                                end
                            end

                            default: begin
                                cnt_qp_err <= cnt_qp_err + 16'd1;
                                rx_state   <= RX_IDLE;
                            end
                        endcase
                    end
                end

                RX_WAIT_MR: begin
                    if (mr_lkp_done) begin
                        if (!mr_lkp_ok) begin
                            // MR protection violation (bad rkey, PD, perm, or VA bounds)
                            cnt_mr_err   <= cnt_mr_err + 16'd1;
                            resp_wr_en   <= 1'b1;
                            resp_wr_data <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_NAK_ACC,
                                             rx_rq_epsn, rx_rq_msn};
                            rx_state     <= RX_IDLE;
                        end else if (rx_bth_opcode == OP_RDMA_READ_REQ) begin
                            if (rx_is_dup_read) begin
                                // Duplicate/retried Read Request: re-send Read Response with original PSN
                                // without advancing rq_epsn or rq_msn
                                rresp_wr_en   <= 1'b1;
                                rresp_wr_data <= {rx_bth_dst_qp[9:0], rx_bth_psn, rx_rq_msn,
                                                  mr_lkp_dma_addr, rx_reth_dmalen[15:0]};
                            end else begin
                                // New Read Request -> advance rq_epsn & msn, enqueue Read Response
                                rx_rq_upd_req  <= 1'b1;
                                rx_rq_upd_qp   <= rx_bth_dst_qp[9:0];
                                rx_rq_upd_data <= {rx_new_rq_epsn, rx_new_rq_msn, 1'b0, 5'd31, 10'd0};
                                rresp_wr_en    <= 1'b1;
                                rresp_wr_data  <= {rx_bth_dst_qp[9:0], rx_bth_psn, rx_new_rq_msn,
                                                   mr_lkp_dma_addr, rx_reth_dmalen[15:0]};
                            end
                            rx_state <= RX_IDLE;
                        end else begin
                            // Valid RDMA_WRITE_ONLY -> burst-commit staged payload into Host DMA BRAM!
                            rx_commit_dma_addr  <= mr_lkp_dma_addr;
                            rx_commit_word_idx  <= 9'd0;
                            rx_commit_rem_bytes <= rx_eff_dmalen;
                            rx_commit_is_rresp  <= 1'b0;
                            rx_commit_wr_id     <= 24'd0;
                            rx_state            <= RX_COMMIT_DMA;
                        end
                    end
                end

                RX_COMMIT_DMA: begin
                    if (rx_commit_rem_bytes == 16'd0) begin
                        if (!rx_commit_is_rresp) begin
                            // Finished RDMA_WRITE_ONLY commit -> update RQ state, push CQE, enqueue ACK
                            rx_rq_upd_req  <= 1'b1;
                            rx_rq_upd_qp   <= rx_bth_dst_qp[9:0];
                            rx_rq_upd_data <= {rx_new_rq_epsn, rx_new_rq_msn, 1'b0, 5'd31, 10'd0};
                            rx_cqe_req     <= 1'b1;
                            rx_cqe_data    <= {rx_bth_dst_qp[9:0], CQE_OK, OP_RDMA_WRITE_ONLY,
                                               SYN_ACK_UNLIM, rx_bth_psn, 24'd0, rx_eff_dmalen};
                            resp_wr_en     <= 1'b1;
                            resp_wr_data   <= {rx_bth_dst_qp[9:0], OP_ACK, SYN_ACK_UNLIM,
                                               rx_bth_psn, rx_new_rq_msn};
                            rx_state       <= RX_IDLE;
                        end else begin
                            // Finished RDMA_READ_RESP commit -> advance RX-owned SQ UNA & reset retry_cnt
                            // (never touches TX-owned sq_psn; uses live sq_psn for timer cancel/rearm!)
                            rx_una_upd_req   <= 1'b1;
                            rx_una_upd_qp    <= rx_bth_dst_qp[9:0];
                            rx_una_upd_psn   <= rx_new_una_psn;
                            rx_retry_upd_req <= 1'b1;
                            rx_retry_upd_qp  <= rx_bth_dst_qp[9:0];
                            rx_retry_upd_val <= 4'd0;
                            rx_tmr_req       <= 1'b1;
                            if (rx_new_una_psn == rx_live_sq_psn)
                                rx_tmr_data <= {1'b0, rx_bth_dst_qp[9:0], 8'd0}; // cancel timer
                            else
                                rx_tmr_data <= {1'b1, rx_bth_dst_qp[9:0], rtx_timeout_ticks};
                            rx_cqe_req     <= 1'b1;
                            rx_cqe_data    <= {rx_bth_dst_qp[9:0], CQE_OK, OP_RDMA_READ_REQ,
                                               rx_aeth_syndrome, rx_bth_psn, rx_commit_wr_id, rx_eff_dmalen};
                            rx_ack_clr_psn <= rx_bth_psn;
                            rx_ack_end_psn <= rx_bth_psn;
                            rx_state       <= RX_ACK_DONE;
                        end
                    end else begin
                        rx_commit_dma_addr <= rx_commit_dma_addr + 16'd1;
                        rx_commit_word_idx <= rx_commit_word_idx + 9'd1;
                        if (rx_commit_rem_bytes >= 16'd8)
                            rx_commit_rem_bytes <= rx_commit_rem_bytes - 16'd8;
                        else
                            rx_commit_rem_bytes <= 16'd0;
                    end
                end

                RX_RD_DESC: begin
                    // Wait if TX is using desc_raddr
                    if ((tx_state != TX_RTX_CHECK) && (tx_state != TX_RTX_DESC))
                        rx_state <= RX_RD_DESC2;
                end

                RX_RD_DESC2: begin
                    // Validate in-flight PSN window: Read Resp must match oldest unacked READ_REQ & length
                    if (rx_bth_opcode == OP_RDMA_READ_RESP) begin
                        if ((rx_sq_inflight != 24'd0) && (rx_ack_diff == 24'd0) &&
                            desc_rdata[191] && (desc_rdata[182:159] == rx_bth_psn) &&
                            (desc_rdata[190:183] == OP_RDMA_READ_REQ) &&
                            (rx_eff_dmalen == desc_rdata[126:111])) begin
                            rx_commit_dma_addr  <= desc_rdata[158:143];
                            rx_commit_word_idx  <= 9'd0;
                            rx_commit_rem_bytes <= rx_eff_dmalen;
                            rx_commit_is_rresp  <= 1'b1;
                            rx_commit_wr_id     <= desc_rdata[30:7];
                            rx_state            <= RX_COMMIT_DMA;
                        end else begin
                            rx_state <= RX_IDLE;
                        end
                    end else begin
                        // OP_ACK: decode AETH syndrome[6:5]
                        if (rx_aeth_syndrome[6:5] == 2'b00) begin
                            // Positive (possibly cumulative) ACK: may ONLY complete RDMA_WRITE_ONLY WQEs!
                            // Never complete an OP_RDMA_READ_REQ on a plain ACK.
                            if ((rx_sq_inflight != 24'd0) && !rx_ack_diff[23] && (rx_ack_diff < rx_sq_inflight)) begin
                                if (rx_desc_is_valid_write) begin
                                    if (rx_scan_psn == rx_bth_psn) begin
                                        rx_una_upd_req   <= 1'b1;
                                        rx_una_upd_qp    <= rx_bth_dst_qp[9:0];
                                        rx_una_upd_psn   <= rx_new_una_psn;
                                        rx_retry_upd_req <= 1'b1;
                                        rx_retry_upd_qp  <= rx_bth_dst_qp[9:0];
                                        rx_retry_upd_val <= 4'd0;
                                        rx_tmr_req       <= 1'b1;
                                        if (rx_new_una_psn == rx_live_sq_psn)
                                            rx_tmr_data <= {1'b0, rx_bth_dst_qp[9:0], 8'd0}; // cancel timer!
                                        else
                                            rx_tmr_data <= {1'b1, rx_bth_dst_qp[9:0], rtx_timeout_ticks};
                                        rx_cqe_req     <= 1'b1;
                                        rx_cqe_data    <= {rx_bth_dst_qp[9:0], CQE_OK, OP_RDMA_WRITE_ONLY,
                                                           rx_aeth_syndrome, rx_bth_psn, desc_rdata[30:7],
                                                           desc_rdata[126:111]};
                                        rx_ack_clr_psn <= rx_sq_una_psn;
                                        rx_ack_end_psn <= rx_bth_psn;
                                        rx_state       <= RX_ACK_DONE;
                                    end else begin
                                        // Advance scan to verify remaining descriptors up to rx_bth_psn
                                        rx_ack_ok_valid <= 1'b1;
                                        rx_ack_end_psn  <= rx_scan_psn;
                                        rx_ack_ok_wr_id <= desc_rdata[30:7];
                                        rx_ack_ok_len   <= desc_rdata[126:111];
                                        rx_scan_psn     <= rx_scan_psn + 24'd1;
                                        rx_state        <= RX_RD_DESC;
                                    end
                                end else if (rx_ack_ok_valid) begin
                                    // Stopped before an OP_RDMA_READ_REQ: acknowledge only preceding writes!
                                    rx_una_upd_req   <= 1'b1;
                                    rx_una_upd_qp    <= rx_bth_dst_qp[9:0];
                                    rx_una_upd_psn   <= rx_ack_end_psn + 24'd1;
                                    rx_retry_upd_req <= 1'b1;
                                    rx_retry_upd_qp  <= rx_bth_dst_qp[9:0];
                                    rx_retry_upd_val <= 4'd0;
                                    rx_tmr_req       <= 1'b1;
                                    rx_tmr_data      <= {1'b1, rx_bth_dst_qp[9:0], rtx_timeout_ticks};
                                    rx_cqe_req       <= 1'b1;
                                    rx_cqe_data      <= {rx_bth_dst_qp[9:0], CQE_OK, OP_RDMA_WRITE_ONLY,
                                                         rx_aeth_syndrome, rx_ack_end_psn, rx_ack_ok_wr_id,
                                                         rx_ack_ok_len};
                                    rx_ack_clr_psn   <= rx_sq_una_psn;
                                    rx_state         <= RX_ACK_DONE;
                                end else begin
                                    // Oldest unacked WQE is an RDMA_READ_REQ (not a write): ignore plain ACK!
                                    rx_state <= RX_IDLE;
                                end
                            end else begin
                                rx_state <= RX_IDLE;
                            end
                        end else if (rx_aeth_syndrome == SYN_NAK_SEQ) begin
                            // PSN Sequence Error NAK -> Go-Back-N retransmit from rx_bth_psn
                            if ((rx_sq_inflight != 24'd0) && !rx_ack_diff[23] && (rx_ack_diff < rx_sq_inflight)) begin
                                if (rx_retry_cnt >= rx_qp_max_retry) begin
                                    rx_qp_cfg1_err_wr <= 1'b1;
                                    rx_cqe_req        <= 1'b1;
                                    rx_cqe_data       <= {rx_bth_dst_qp[9:0], CQE_RETRY_EXC, OP_ACK,
                                                          rx_aeth_syndrome, rx_bth_psn, desc_rdata[30:7], 16'd0};
                                end else begin
                                    rx_una_upd_req   <= 1'b1;
                                    rx_una_upd_qp    <= rx_bth_dst_qp[9:0];
                                    rx_una_upd_psn   <= rx_bth_psn;
                                    rx_retry_upd_req <= 1'b1;
                                    rx_retry_upd_qp  <= rx_bth_dst_qp[9:0];
                                    rx_retry_upd_val <= rx_retry_cnt + 4'd1;
                                    rx_tmr_req       <= 1'b1;
                                    rx_tmr_data      <= {1'b1, rx_bth_dst_qp[9:0], rtx_timeout_ticks};
                                    rx_rtx_trig_req  <= 1'b1;
                                    rx_rtx_trig_data <= {1'b1, rx_bth_dst_qp[9:0], rx_bth_psn};
                                end
                            end
                            rx_state <= RX_IDLE;
                        end else if (rx_aeth_syndrome[6:5] == 2'b01) begin
                            // RNR NAK -> re-arm timer for delayed retry
                            rx_tmr_req  <= 1'b1;
                            rx_tmr_data <= {1'b1, rx_bth_dst_qp[9:0], rtx_timeout_ticks};
                            rx_state    <= RX_IDLE;
                        end else begin
                            // Fatal NAK (Remote Access / Invalid Req / Remote Op) -> QP ERR + CQE
                            rx_qp_cfg1_err_wr <= 1'b1;
                            rx_tmr_req        <= 1'b1;
                            rx_tmr_data       <= {1'b0, rx_bth_dst_qp[9:0], 8'd0};
                            rx_cqe_req        <= 1'b1;
                            rx_cqe_data       <= {rx_bth_dst_qp[9:0],
                                                  ((rx_aeth_syndrome == SYN_NAK_ACC) ? CQE_REM_ACC : CQE_REM_OP),
                                                  OP_ACK, rx_aeth_syndrome, rx_bth_psn, desc_rdata[30:7], 16'd0};
                            rx_state          <= RX_IDLE;
                        end
                    end
                end

                RX_ACK_DONE: begin
                    // Clear all descriptors in [rx_sq_una_psn .. rx_ack_end_psn] without colliding with TX
                    if (!((tx_state == TX_PREP) && (tx_src == 2'd3))) begin
                        if (rx_ack_clr_psn == rx_ack_end_psn)
                            rx_state <= RX_IDLE;
                        else
                            rx_ack_clr_psn <= rx_ack_clr_psn + 24'd1;
                    end
                end

                default: rx_state <= RX_IDLE;
            endcase
        end
    end

endmodule
