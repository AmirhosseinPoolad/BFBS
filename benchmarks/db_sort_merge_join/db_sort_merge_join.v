`timescale 1ns/1ps

// Hardware Sort-Merge Join & SQL Sliding-Window Analytics Accelerator
// Pure Verilog-2005, portable synchronous BRAM inference, 0 multipliers.
//
// Subsystems:
//   1. Dual 64-way pipelined binary merge trees (R-Merger & S-Merger) backed by
//      128 banked synchronous run BRAMs (64 runs x 512 tuples x 64b per relation).
//   2. Two-pointer streaming Sort-Merge Join FSM (INNER & LEFT OUTER) with a
//      REPLAY_DEPTH x 64b (default 1024) synchronous duplicate-key Replay BRAM
//      for m x n bursts (exact for any 1 x n or m x (<=REPLAY_DEPTH) burst,
//      with latched replay_overflow error detection when m >= 2 and n > REPLAY_DEPTH).
//   3. Pipelined SQL Sliding-Window Aggregator:
//        OVER (PARTITION BY key ROWS BETWEEN W-1 PRECEDING AND CURRENT ROW)
//      computing exact 40b win_sum, 16b win_cnt, and 33b win_min/win_max of
//      metric = val_r + val_s via a 4-stage 16-to-1 reduction tree, followed by
//      a 4-beat 64-bit streaming output serializer.
//
// Output beat layout (out_beat[1:0], 4 beats per joined tuple, zero truncation):
//   Beat 0: {key[31:0], val_r[31:0]}
//   Beat 1: {val_s[31:0], 15'd0, s_null, win_cnt[15:0]}
//   Beat 2: {22'd0, win_max[32], win_min[32], win_sum[39:0]}
//   Beat 3: {win_max[31:0], win_min[31:0]}

module smj_run_reader #(
    parameter RUN_DEPTH = 512,
    parameter IDX_AW    = 9
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              wr_en,
    input  wire [IDX_AW-1:0] wr_addr,
    input  wire [63:0]       wr_data,
    input  wire              len_we,
    input  wire [IDX_AW:0]   len_in,
    input  wire              start,
    output wire              out_valid,
    output wire              out_eos,
    output wire [63:0]       out_data,
    input  wire              out_ready
);
    reg [63:0]       mem [0:RUN_DEPTH-1];
    reg [63:0]       bram_q;
    reg [IDX_AW:0]   run_len;
    reg [IDX_AW:0]   rd_ptr;
    reg              active;
    reg              bram_vld;
    reg              eos_vld;

    wire can_advance = !bram_vld || out_ready;
    wire has_more    = (rd_ptr < run_len);
    wire rd_en       = active && can_advance && has_more;
    wire [IDX_AW-1:0] rd_addr = rd_ptr[IDX_AW-1:0];

    // Synchronous BRAM write & read (no reset on bram_q for clean $mem_v2 inference)
    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
    end

    always @(posedge clk) begin
        if (rd_en)
            bram_q <= mem[rd_addr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run_len  <= {(IDX_AW+1){1'b0}};
            rd_ptr   <= {(IDX_AW+1){1'b0}};
            active   <= 1'b0;
            bram_vld <= 1'b0;
            eos_vld  <= 1'b0;
        end else begin
            if (len_we)
                run_len <= len_in;

            if (start) begin
                rd_ptr   <= {(IDX_AW+1){1'b0}};
                active   <= 1'b1;
                bram_vld <= 1'b0;
                eos_vld  <= 1'b0;
            end else if (active) begin
                if (can_advance) begin
                    if (has_more) begin
                        rd_ptr   <= rd_ptr + {{IDX_AW{1'b0}}, 1'b1};
                        bram_vld <= 1'b1;
                    end else begin
                        bram_vld <= 1'b0;
                        eos_vld  <= 1'b1;
                        active   <= 1'b0;
                    end
                end
            end else if (eos_vld && out_ready) begin
                eos_vld <= 1'b0;
            end
        end
    end

    assign out_valid = bram_vld | eos_vld;
    assign out_eos   = eos_vld;
    assign out_data  = bram_q;
endmodule

module smj_merge_node (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        a_valid,
    input  wire        a_eos,
    input  wire [63:0] a_data,
    output wire        a_ready,
    input  wire        b_valid,
    input  wire        b_eos,
    input  wire [63:0] b_data,
    output wire        b_ready,
    output wire        out_valid,
    output wire        out_eos,
    output wire [63:0] out_data,
    input  wire        out_ready
);
    // 2-entry shift-down output skid buffer (breaks combinational ready path)
    reg [64:0] slot0;
    reg [64:0] slot1;
    reg [1:0]  cnt;

    wire [31:0] a_key = a_data[63:32];
    wire [31:0] b_key = b_data[63:32];

    wire can_push  = (cnt != 2'd2);
    wire both_vld  = a_valid && b_valid && can_push;
    wire both_eos  = a_eos && b_eos;
    // Favor left (A) on equal keys for deterministic stable run-order tie-breaking
    wire pick_a    = !a_eos && (b_eos || (a_key <= b_key));
    wire pick_b    = !b_eos && (a_eos || (a_key > b_key));

    wire        do_push   = both_vld;
    wire [64:0] push_item = both_eos ? {1'b1, 64'd0} :
                            pick_a   ? {1'b0, a_data} :
                                       {1'b0, b_data};

    assign a_ready = both_vld && (both_eos || pick_a);
    assign b_ready = both_vld && (both_eos || pick_b);

    assign out_valid = (cnt != 2'd0);
    assign out_eos   = slot0[64];
    assign out_data  = slot0[63:0];

    wire do_pop = out_valid && out_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            slot0 <= 65'd0;
            slot1 <= 65'd0;
            cnt   <= 2'd0;
        end else if (start) begin
            cnt   <= 2'd0;
        end else begin
            case ({do_push, do_pop})
                2'b01: begin
                    slot0 <= slot1;
                    cnt   <= cnt - 2'd1;
                end
                2'b10: begin
                    if (cnt == 2'd0)
                        slot0 <= push_item;
                    else
                        slot1 <= push_item;
                    cnt <= cnt + 2'd1;
                end
                2'b11: begin
                    // Guaranteed cnt == 1 when both push and pop occur
                    slot0 <= push_item;
                    cnt   <= 2'd1;
                end
                default: begin
                    // 2'b00: hold
                end
            endcase
        end
    end
endmodule

module smj_merge_tree #(
    parameter N_RUNS    = 64,
    parameter RUN_AW    = 6,
    parameter RUN_DEPTH = 512,
    parameter IDX_AW    = 9
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              load_we,
    input  wire              load_len_we,
    input  wire [RUN_AW-1:0] load_run,
    input  wire [IDX_AW-1:0] load_idx,
    input  wire [IDX_AW:0]   load_len,
    input  wire [63:0]       load_data,
    input  wire              start,
    output wire              out_valid,
    output wire              out_eos,
    output wire [63:0]       out_data,
    input  wire              out_ready
);
    // 1-based heap indexing: node 1 is root, nodes 1..N_RUNS-1 are merge nodes,
    // nodes N_RUNS..2*N_RUNS-1 are leaf run readers (run i at node N_RUNS + i).
    wire [2*N_RUNS-1:0]      node_valid;
    wire [2*N_RUNS-1:0]      node_eos;
    wire [2*N_RUNS-1:0]      node_ready;
    wire [64*2*N_RUNS-1:0]   node_data;

    // Tie off unused index 0 cleanly
    assign node_valid[0]   = 1'b0;
    assign node_eos[0]     = 1'b0;
    assign node_ready[0]   = 1'b0;
    assign node_data[63:0] = 64'd0;

    genvar i;
    generate
        for (i = 0; i < N_RUNS; i = i + 1) begin : gen_leaf
            wire leaf_we     = load_we     && (load_run == i[RUN_AW-1:0]);
            wire leaf_len_we = load_len_we && (load_run == i[RUN_AW-1:0]);

            smj_run_reader #(
                .RUN_DEPTH (RUN_DEPTH),
                .IDX_AW    (IDX_AW)
            ) u_reader (
                .clk       (clk),
                .rst_n     (rst_n),
                .wr_en     (leaf_we),
                .wr_addr   (load_idx),
                .wr_data   (load_data),
                .len_we    (leaf_len_we),
                .len_in    (load_len),
                .start     (start),
                .out_valid (node_valid[N_RUNS + i]),
                .out_eos   (node_eos[N_RUNS + i]),
                .out_data  (node_data[64*(N_RUNS + i) +: 64]),
                .out_ready (node_ready[N_RUNS + i])
            );
        end
    endgenerate

    genvar k;
    generate
        for (k = 1; k < N_RUNS; k = k + 1) begin : gen_node
            smj_merge_node u_merge (
                .clk       (clk),
                .rst_n     (rst_n),
                .start     (start),
                .a_valid   (node_valid[2*k]),
                .a_eos     (node_eos[2*k]),
                .a_data    (node_data[64*(2*k) +: 64]),
                .a_ready   (node_ready[2*k]),
                .b_valid   (node_valid[2*k + 1]),
                .b_eos     (node_eos[2*k + 1]),
                .b_data    (node_data[64*(2*k + 1) +: 64]),
                .b_ready   (node_ready[2*k + 1]),
                .out_valid (node_valid[k]),
                .out_eos   (node_eos[k]),
                .out_data  (node_data[64*k +: 64]),
                .out_ready (node_ready[k])
            );
        end
    endgenerate

    assign out_valid     = node_valid[1];
    assign out_eos       = node_eos[1];
    assign out_data      = node_data[64 +: 64];
    assign node_ready[1] = out_ready;
endmodule

module smj_join_fsm #(
    parameter REPLAY_DEPTH = 1024,
    parameter REPLAY_AW    = 10
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        cfg_left_outer,
    input  wire        r_valid,
    input  wire        r_eos,
    input  wire [63:0] r_data,
    output reg         r_ready,
    input  wire        s_valid,
    input  wire        s_eos,
    input  wire [63:0] s_data,
    output reg         s_ready,
    output reg         j_valid,
    output reg         j_eos,
    output reg  [31:0] j_key,
    output reg  [31:0] j_val_r,
    output reg  [31:0] j_val_s,
    output reg         j_s_null,
    input  wire        j_ready,
    output reg         replay_overflow
);
    localparam [2:0] J_IDLE        = 3'd0;
    localparam [2:0] J_COMPARE     = 3'd1;
    localparam [2:0] J_MATCH_SCAN  = 3'd2;
    localparam [2:0] J_REPLAY_EMIT = 3'd3;
    localparam [2:0] J_DRAIN_S     = 3'd4;
    localparam [2:0] J_EMIT_EOS    = 3'd5;

    // Synchronous duplicate-key S-group Replay BRAM (1024 x 64b)
    reg [63:0] replay_mem [0:REPLAY_DEPTH-1];
    reg [63:0] replay_q;

    reg [2:0]         state;
    reg               left_outer_r;
    reg [31:0]        cur_r_key;
    reg [31:0]        cur_r_val;
    reg [31:0]        grp_key;
    reg               grp_valid;
    reg               grp_truncated;
    reg [REPLAY_AW:0] grp_len;
    reg [REPLAY_AW-1:0] replay_idx;

    wire [31:0] r_key = r_data[63:32];
    wire [31:0] r_val = r_data[31:0];
    wire [31:0] s_key = s_data[63:32];
    wire [31:0] s_val = s_data[31:0];

    wire [REPLAY_AW:0] replay_next_idx = {1'b0, replay_idx} + {{REPLAY_AW{1'b0}}, 1'b1};
    wire               replay_last     = (replay_next_idx == grp_len);

    reg                 replay_we;
    reg [REPLAY_AW-1:0] replay_waddr;
    reg [63:0]          replay_wdata;
    reg                 replay_re;
    reg [REPLAY_AW-1:0] replay_raddr;

    always @(posedge clk) begin
        if (replay_we)
            replay_mem[replay_waddr] <= replay_wdata;
    end

    always @(posedge clk) begin
        if (replay_re)
            replay_q <= replay_mem[replay_raddr];
    end

    // Combinational handshake & BRAM control
    always @(*) begin
        r_ready      = 1'b0;
        s_ready      = 1'b0;
        j_valid      = 1'b0;
        j_eos        = 1'b0;
        j_key        = 32'd0;
        j_val_r      = 32'd0;
        j_val_s      = 32'd0;
        j_s_null     = 1'b0;
        replay_we    = 1'b0;
        replay_waddr = grp_len[REPLAY_AW-1:0];
        replay_wdata = s_data;
        replay_re    = 1'b0;
        replay_raddr = {REPLAY_AW{1'b0}};

        case (state)
            J_COMPARE: begin
                if (r_valid && s_valid) begin
                    if (r_eos) begin
                        r_ready = 1'b1;
                        if (s_eos)
                            s_ready = 1'b1;
                    end else if (grp_valid && (r_key == grp_key)) begin
                        // Duplicate R key matching buffered S-group in Replay BRAM
                        r_ready      = 1'b1;
                        replay_re    = 1'b1;
                        replay_raddr = {REPLAY_AW{1'b0}};
                    end else if (s_eos) begin
                        if (left_outer_r) begin
                            j_valid  = 1'b1;
                            j_key    = r_key;
                            j_val_r  = r_val;
                            j_val_s  = 32'd0;
                            j_s_null = 1'b1;
                            r_ready  = j_ready;
                        end else begin
                            r_ready  = 1'b1;
                        end
                    end else if (r_key < s_key) begin
                        if (left_outer_r) begin
                            j_valid  = 1'b1;
                            j_key    = r_key;
                            j_val_r  = r_val;
                            j_val_s  = 32'd0;
                            j_s_null = 1'b1;
                            r_ready  = j_ready;
                        end else begin
                            r_ready  = 1'b1;
                        end
                    end else if (r_key > s_key) begin
                        s_ready = 1'b1;
                    end else begin
                        // r_key == s_key: first R tuple of a new matching key group
                        r_ready = 1'b1;
                    end
                end
            end

            J_MATCH_SCAN: begin
                if (s_valid && !s_eos && (s_key == cur_r_key)) begin
                    j_valid  = 1'b1;
                    j_key    = s_key;
                    j_val_r  = cur_r_val;
                    j_val_s  = s_val;
                    j_s_null = 1'b0;
                    s_ready  = j_ready;
                    if (j_ready && (grp_len < REPLAY_DEPTH[REPLAY_AW:0])) begin
                        replay_we    = 1'b1;
                        replay_waddr = grp_len[REPLAY_AW-1:0];
                        replay_wdata = s_data;
                    end
                end
            end

            J_REPLAY_EMIT: begin
                j_valid  = 1'b1;
                j_key    = replay_q[63:32];
                j_val_r  = cur_r_val;
                j_val_s  = replay_q[31:0];
                j_s_null = 1'b0;
                if (j_ready && !replay_last) begin
                    replay_re    = 1'b1;
                    replay_raddr = replay_next_idx[REPLAY_AW-1:0];
                end
            end

            J_DRAIN_S: begin
                s_ready = s_valid;
            end

            J_EMIT_EOS: begin
                j_valid = 1'b1;
                j_eos   = 1'b1;
            end

            default: begin
                // J_IDLE
            end
        endcase
    end

    // Sequential FSM transitions
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= J_IDLE;
            left_outer_r    <= 1'b0;
            cur_r_key       <= 32'd0;
            cur_r_val       <= 32'd0;
            grp_key         <= 32'd0;
            grp_valid       <= 1'b0;
            grp_truncated   <= 1'b0;
            grp_len         <= {(REPLAY_AW+1){1'b0}};
            replay_idx      <= {REPLAY_AW{1'b0}};
            replay_overflow <= 1'b0;
        end else if (start) begin
            state           <= J_COMPARE;
            left_outer_r    <= cfg_left_outer;
            cur_r_key       <= 32'd0;
            cur_r_val       <= 32'd0;
            grp_key         <= 32'd0;
            grp_valid       <= 1'b0;
            grp_truncated   <= 1'b0;
            grp_len         <= {(REPLAY_AW+1){1'b0}};
            replay_idx      <= {REPLAY_AW{1'b0}};
            replay_overflow <= 1'b0;
        end else begin
            case (state)
                J_COMPARE: begin
                    if (r_valid && s_valid) begin
                        if (r_eos) begin
                            grp_valid     <= 1'b0;
                            grp_truncated <= 1'b0;
                            if (s_eos)
                                state <= J_EMIT_EOS;
                            else
                                state <= J_DRAIN_S;
                        end else if (grp_valid && (r_key == grp_key)) begin
                            cur_r_key  <= r_key;
                            cur_r_val  <= r_val;
                            replay_idx <= {REPLAY_AW{1'b0}};
                            if (grp_truncated)
                                replay_overflow <= 1'b1;
                            state      <= J_REPLAY_EMIT;
                        end else if (s_eos) begin
                            if (!left_outer_r || j_ready) begin
                                grp_valid     <= 1'b0;
                                grp_truncated <= 1'b0;
                            end
                        end else if (r_key < s_key) begin
                            if (!left_outer_r || j_ready) begin
                                grp_valid     <= 1'b0;
                                grp_truncated <= 1'b0;
                            end
                        end else if (r_key > s_key) begin
                            grp_valid     <= 1'b0;
                            grp_truncated <= 1'b0;
                        end else begin
                            cur_r_key     <= r_key;
                            cur_r_val     <= r_val;
                            grp_key       <= r_key;
                            grp_valid     <= 1'b1;
                            grp_truncated <= 1'b0;
                            grp_len       <= {(REPLAY_AW+1){1'b0}};
                            state         <= J_MATCH_SCAN;
                        end
                    end
                end

                J_MATCH_SCAN: begin
                    if (s_valid) begin
                        if (!s_eos && (s_key == cur_r_key)) begin
                            if (j_ready) begin
                                if (grp_len < REPLAY_DEPTH[REPLAY_AW:0])
                                    grp_len <= grp_len + {{REPLAY_AW{1'b0}}, 1'b1};
                                else
                                    grp_truncated <= 1'b1;
                            end
                        end else begin
                            state <= J_COMPARE;
                        end
                    end
                end

                J_REPLAY_EMIT: begin
                    if (j_ready) begin
                        if (replay_last)
                            state <= J_COMPARE;
                        else
                            replay_idx <= replay_next_idx[REPLAY_AW-1:0];
                    end
                end

                J_DRAIN_S: begin
                    if (s_valid && s_eos)
                        state <= J_EMIT_EOS;
                end

                J_EMIT_EOS: begin
                    if (j_ready)
                        state <= J_IDLE;
                end

                default: begin
                    state <= J_IDLE;
                end
            endcase
        end
    end
endmodule

module smj_window_agg (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [4:0]  cfg_win_size,
    input  wire        in_valid,
    input  wire        in_eos,
    input  wire [31:0] in_key,
    input  wire [31:0] in_val_r,
    input  wire [31:0] in_val_s,
    input  wire        in_s_null,
    output wire        in_ready,
    output wire        out_valid,
    input  wire        out_ready,
    output wire [1:0]  out_beat,
    output wire [63:0] out_word,
    output reg  [19:0] emit_cnt,
    output wire        done_pulse
);
    localparam [32:0] MIN_ID = 33'h1_FFFF_FFFF;
    localparam [32:0] MAX_ID = 33'h0_0000_0000;

    // Clamped window size in 1..16
    reg [4:0]  win_size_r;
    wire [4:0] win_size_clamped = (cfg_win_size == 5'd0)  ? 5'd1 :
                                  (cfg_win_size > 5'd16)  ? 5'd16 :
                                                            cfg_win_size;
    wire [3:0]  win_size_m1 = win_size_r[3:0] - 4'd1;
    wire [16:0] win_mask_17 = (17'd1 << win_size_r) - 17'd1;
    wire [15:0] win_mask    = win_mask_17[15:0];

    // Stage 0: Partition shift register + running sum/count
    reg [16*33-1:0] win_buf;
    reg [15:0]      win_vld;
    reg             have_prev;
    reg [31:0]      prev_key;

    reg        s0_valid, s0_eos, s0_s_null;
    reg [31:0] s0_key, s0_val_r, s0_val_s;
    reg [15:0] s0_win_cnt;
    reg [39:0] s0_win_sum;

    wire [32:0] metric      = {1'b0, in_val_r} + {1'b0, in_val_s};
    wire        same_part   = have_prev && (in_key == prev_key);
    wire        evict_en    = same_part && win_vld[win_size_m1];

    reg [32:0] evicted_val;
    always @(*) begin
        case (win_size_m1)
            4'd0:  evicted_val = win_buf[0*33  +: 33];
            4'd1:  evicted_val = win_buf[1*33  +: 33];
            4'd2:  evicted_val = win_buf[2*33  +: 33];
            4'd3:  evicted_val = win_buf[3*33  +: 33];
            4'd4:  evicted_val = win_buf[4*33  +: 33];
            4'd5:  evicted_val = win_buf[5*33  +: 33];
            4'd6:  evicted_val = win_buf[6*33  +: 33];
            4'd7:  evicted_val = win_buf[7*33  +: 33];
            4'd8:  evicted_val = win_buf[8*33  +: 33];
            4'd9:  evicted_val = win_buf[9*33  +: 33];
            4'd10: evicted_val = win_buf[10*33 +: 33];
            4'd11: evicted_val = win_buf[11*33 +: 33];
            4'd12: evicted_val = win_buf[12*33 +: 33];
            4'd13: evicted_val = win_buf[13*33 +: 33];
            4'd14: evicted_val = win_buf[14*33 +: 33];
            default: evicted_val = win_buf[15*33 +: 33];
        endcase
    end

    wire [39:0] sum_minus_evict = evict_en ? (s0_win_sum - {7'd0, evicted_val}) : s0_win_sum;
    wire [39:0] next_win_sum    = same_part ? (sum_minus_evict + {7'd0, metric}) : {7'd0, metric};
    wire [15:0] next_win_cnt    = !same_part ? 16'd1 :
                                  evict_en   ? {11'd0, win_size_r} :
                                               (s0_win_cnt + 16'd1);

    // Stages 1..4: Pipelined 16-to-1 min/max reduction tree
    // Metadata sideband: {eos(1), s_null(1), key(32), val_r(32), val_s(32), win_cnt(16), win_sum(40)} = 154 bits
    localparam META_W = 154;

    wire [META_W-1:0] s0_meta = {s0_eos, s0_s_null, s0_key, s0_val_r, s0_val_s, s0_win_cnt, s0_win_sum};

    reg               s1_valid, s2_valid, s3_valid, s4_valid;
    reg [META_W-1:0]  s1_meta,  s2_meta,  s3_meta,  s4_meta;
    reg [8*33-1:0]    s1_min,   s1_max;
    reg [4*33-1:0]    s2_min,   s2_max;
    reg [2*33-1:0]    s3_min,   s3_max;
    reg [32:0]        s4_min,   s4_max;

    // Output 2-entry tuple FIFO (holds {meta(154), win_max(33), win_min(33)} = 220 bits)
    localparam OUT_W = META_W + 66;
    reg [OUT_W-1:0] out_slot0;
    reg [OUT_W-1:0] out_slot1;
    reg [1:0]       out_fifo_cnt;
    reg [1:0]       beat_cnt;

    wire fifo_can_push = (out_fifo_cnt != 2'd2);
    wire pipe_en       = !s4_valid || fifo_can_push;
    assign in_ready    = pipe_en;

    // Mask invalid lanes with min/max identities
    wire [16*33-1:0] lane_min_in;
    wire [16*33-1:0] lane_max_in;
    genvar g0;
    generate
        for (g0 = 0; g0 < 16; g0 = g0 + 1) begin : gen_lane_mask
            assign lane_min_in[g0*33 +: 33] = win_vld[g0] ? win_buf[g0*33 +: 33] : MIN_ID;
            assign lane_max_in[g0*33 +: 33] = win_vld[g0] ? win_buf[g0*33 +: 33] : MAX_ID;
        end
    endgenerate

    // Stage 1 combinational (16 -> 8)
    wire [8*33-1:0] s1_min_nxt, s1_max_nxt;
    genvar g1;
    generate
        for (g1 = 0; g1 < 8; g1 = g1 + 1) begin : gen_s1
            wire [32:0] a_mn = lane_min_in[(2*g1)*33 +: 33];
            wire [32:0] b_mn = lane_min_in[(2*g1+1)*33 +: 33];
            wire [32:0] a_mx = lane_max_in[(2*g1)*33 +: 33];
            wire [32:0] b_mx = lane_max_in[(2*g1+1)*33 +: 33];
            assign s1_min_nxt[g1*33 +: 33] = (a_mn <= b_mn) ? a_mn : b_mn;
            assign s1_max_nxt[g1*33 +: 33] = (a_mx >= b_mx) ? a_mx : b_mx;
        end
    endgenerate

    // Stage 2 combinational (8 -> 4)
    wire [4*33-1:0] s2_min_nxt, s2_max_nxt;
    genvar g2;
    generate
        for (g2 = 0; g2 < 4; g2 = g2 + 1) begin : gen_s2
            wire [32:0] a_mn = s1_min[(2*g2)*33 +: 33];
            wire [32:0] b_mn = s1_min[(2*g2+1)*33 +: 33];
            wire [32:0] a_mx = s1_max[(2*g2)*33 +: 33];
            wire [32:0] b_mx = s1_max[(2*g2+1)*33 +: 33];
            assign s2_min_nxt[g2*33 +: 33] = (a_mn <= b_mn) ? a_mn : b_mn;
            assign s2_max_nxt[g2*33 +: 33] = (a_mx >= b_mx) ? a_mx : b_mx;
        end
    endgenerate

    // Stage 3 combinational (4 -> 2)
    wire [2*33-1:0] s3_min_nxt, s3_max_nxt;
    genvar g3;
    generate
        for (g3 = 0; g3 < 2; g3 = g3 + 1) begin : gen_s3
            wire [32:0] a_mn = s2_min[(2*g3)*33 +: 33];
            wire [32:0] b_mn = s2_min[(2*g3+1)*33 +: 33];
            wire [32:0] a_mx = s2_max[(2*g3)*33 +: 33];
            wire [32:0] b_mx = s2_max[(2*g3+1)*33 +: 33];
            assign s3_min_nxt[g3*33 +: 33] = (a_mn <= b_mn) ? a_mn : b_mn;
            assign s3_max_nxt[g3*33 +: 33] = (a_mx >= b_mx) ? a_mx : b_mx;
        end
    endgenerate

    // Stage 4 combinational (2 -> 1)
    wire [32:0] s4_min_nxt = (s3_min[32:0] <= s3_min[65:33]) ? s3_min[32:0] : s3_min[65:33];
    wire [32:0] s4_max_nxt = (s3_max[32:0] >= s3_max[65:33]) ? s3_max[32:0] : s3_max[65:33];

    // Output serializer decoding from out_slot0
    wire        head_valid   = (out_fifo_cnt != 2'd0);
    wire [32:0] head_min     = out_slot0[32:0];
    wire [32:0] head_max     = out_slot0[65:33];
    wire [39:0] head_sum     = out_slot0[66 +: 40];
    wire [15:0] head_cnt     = out_slot0[106 +: 16];
    wire [31:0] head_val_s   = out_slot0[122 +: 32];
    wire [31:0] head_val_r   = out_slot0[154 +: 32];
    wire [31:0] head_key     = out_slot0[186 +: 32];
    wire        head_s_null  = out_slot0[218];
    wire        head_eos     = out_slot0[219];

    assign out_valid  = head_valid && !head_eos;
    assign out_beat   = beat_cnt;
    assign done_pulse = head_valid && head_eos;

    reg [63:0] beat_word;
    always @(*) begin
        case (beat_cnt)
            2'd0:    beat_word = {head_key, head_val_r};
            2'd1:    beat_word = {head_val_s, 15'd0, head_s_null, head_cnt};
            2'd2:    beat_word = {22'd0, head_max[32], head_min[32], head_sum};
            default: beat_word = {head_max[31:0], head_min[31:0]};
        endcase
    end
    assign out_word = beat_word;

    wire fifo_push = s4_valid && fifo_can_push;
    wire tuple_done = out_valid && out_ready && (beat_cnt == 2'd3);
    wire fifo_pop  = done_pulse || tuple_done;
    wire [OUT_W-1:0] fifo_push_item = {s4_meta, s4_max, s4_min};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            win_size_r   <= 5'd1;
            win_buf      <= {(16*33){1'b0}};
            win_vld      <= 16'd0;
            have_prev    <= 1'b0;
            prev_key     <= 32'd0;
            s0_valid     <= 1'b0;
            s0_eos       <= 1'b0;
            s0_s_null    <= 1'b0;
            s0_key       <= 32'd0;
            s0_val_r     <= 32'd0;
            s0_val_s     <= 32'd0;
            s0_win_cnt   <= 16'd0;
            s0_win_sum   <= 40'd0;
            s1_valid     <= 1'b0;
            s2_valid     <= 1'b0;
            s3_valid     <= 1'b0;
            s4_valid     <= 1'b0;
            s1_meta      <= {META_W{1'b0}};
            s2_meta      <= {META_W{1'b0}};
            s3_meta      <= {META_W{1'b0}};
            s4_meta      <= {META_W{1'b0}};
            s1_min       <= {(8*33){1'b0}};
            s1_max       <= {(8*33){1'b0}};
            s2_min       <= {(4*33){1'b0}};
            s2_max       <= {(4*33){1'b0}};
            s3_min       <= {(2*33){1'b0}};
            s3_max       <= {(2*33){1'b0}};
            s4_min       <= 33'd0;
            s4_max       <= 33'd0;
            out_slot0    <= {OUT_W{1'b0}};
            out_slot1    <= {OUT_W{1'b0}};
            out_fifo_cnt <= 2'd0;
            beat_cnt     <= 2'd0;
            emit_cnt     <= 20'd0;
        end else if (start) begin
            win_size_r   <= win_size_clamped;
            win_vld      <= 16'd0;
            have_prev    <= 1'b0;
            prev_key     <= 32'd0;
            s0_valid     <= 1'b0;
            s0_eos       <= 1'b0;
            s0_win_cnt   <= 16'd0;
            s0_win_sum   <= 40'd0;
            s1_valid     <= 1'b0;
            s2_valid     <= 1'b0;
            s3_valid     <= 1'b0;
            s4_valid     <= 1'b0;
            out_fifo_cnt <= 2'd0;
            beat_cnt     <= 2'd0;
            emit_cnt     <= 20'd0;
        end else begin
            // Pipeline advance
            if (pipe_en) begin
                s0_valid <= in_valid;
                s0_eos   <= in_valid && in_eos;
                if (in_valid && !in_eos) begin
                    s0_key     <= in_key;
                    s0_val_r   <= in_val_r;
                    s0_val_s   <= in_val_s;
                    s0_s_null  <= in_s_null;
                    have_prev  <= 1'b1;
                    prev_key   <= in_key;
                    win_buf    <= {win_buf[15*33-1:0], metric};
                    win_vld    <= same_part ? ({win_vld[14:0], 1'b1} & win_mask) : 16'h0001;
                    s0_win_cnt <= next_win_cnt;
                    s0_win_sum <= next_win_sum;
                end

                s1_valid <= s0_valid;
                s1_meta  <= s0_meta;
                s1_min   <= s1_min_nxt;
                s1_max   <= s1_max_nxt;

                s2_valid <= s1_valid;
                s2_meta  <= s1_meta;
                s2_min   <= s2_min_nxt;
                s2_max   <= s2_max_nxt;

                s3_valid <= s2_valid;
                s3_meta  <= s2_meta;
                s3_min   <= s3_min_nxt;
                s3_max   <= s3_max_nxt;

                s4_valid <= s3_valid;
                s4_meta  <= s3_meta;
                s4_min   <= s4_min_nxt;
                s4_max   <= s4_max_nxt;
            end

            // Output 2-entry FIFO update
            case ({fifo_push, fifo_pop})
                2'b01: begin
                    out_slot0    <= out_slot1;
                    out_fifo_cnt <= out_fifo_cnt - 2'd1;
                end
                2'b10: begin
                    if (out_fifo_cnt == 2'd0)
                        out_slot0 <= fifo_push_item;
                    else
                        out_slot1 <= fifo_push_item;
                    out_fifo_cnt <= out_fifo_cnt + 2'd1;
                end
                2'b11: begin
                    out_slot0    <= fifo_push_item;
                    out_fifo_cnt <= 2'd1;
                end
                default: begin
                    // hold
                end
            endcase

            // Beat counter & emitted tuple count
            if (out_valid && out_ready) begin
                if (beat_cnt == 2'd3) begin
                    beat_cnt <= 2'd0;
                    emit_cnt <= emit_cnt + 20'd1;
                end else begin
                    beat_cnt <= beat_cnt + 2'd1;
                end
            end else if (done_pulse) begin
                beat_cnt <= 2'd0;
            end
        end
    end
endmodule

module db_sort_merge_join #(
    parameter N_RUNS       = 64,
    parameter RUN_AW       = 6,
    parameter RUN_DEPTH    = 512,
    parameter IDX_AW       = 9,
    parameter REPLAY_DEPTH = 1024,
    parameter REPLAY_AW    = 10
) (
    input  wire              clk,
    input  wire              rst_n,
    // Host run BRAM & run-length loader
    input  wire              load_we,
    input  wire              load_len_we,
    input  wire              load_rel,       // 0 = Relation R, 1 = Relation S
    input  wire [RUN_AW-1:0] load_run,
    input  wire [IDX_AW-1:0] load_idx,
    input  wire [IDX_AW:0]   load_len,
    input  wire [31:0]       load_key,
    input  wire [31:0]       load_val,
    // Query configuration & control
    input  wire              cfg_left_outer, // 0 = INNER, 1 = LEFT OUTER
    input  wire [4:0]        cfg_win_size,   // 1..16
    input  wire              start,
    output reg               busy,
    output reg               done,
    output wire              replay_overflow,
    output wire [19:0]       join_emit_cnt,
    // 4-beat 64-bit streaming output
    output wire              out_valid,
    input  wire              out_ready,
    output wire [1:0]        out_beat,
    output wire [63:0]       out_word
);
    wire start_pulse = start && !busy;
    wire agg_done_pulse;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            done <= 1'b0;
        end else if (start_pulse) begin
            busy <= 1'b1;
            done <= 1'b0;
        end else if (agg_done_pulse) begin
            busy <= 1'b0;
            done <= 1'b1;
        end
    end

    wire [63:0] load_tuple = {load_key, load_val};

    // Relation R 64-way merge tree
    wire        r_valid, r_eos, r_ready;
    wire [63:0] r_data;

    smj_merge_tree #(
        .N_RUNS    (N_RUNS),
        .RUN_AW    (RUN_AW),
        .RUN_DEPTH (RUN_DEPTH),
        .IDX_AW    (IDX_AW)
    ) u_r_tree (
        .clk         (clk),
        .rst_n       (rst_n),
        .load_we     (load_we && !load_rel),
        .load_len_we (load_len_we && !load_rel),
        .load_run    (load_run),
        .load_idx    (load_idx),
        .load_len    (load_len),
        .load_data   (load_tuple),
        .start       (start_pulse),
        .out_valid   (r_valid),
        .out_eos     (r_eos),
        .out_data    (r_data),
        .out_ready   (r_ready)
    );

    // Relation S 64-way merge tree
    wire        s_valid, s_eos, s_ready;
    wire [63:0] s_data;

    smj_merge_tree #(
        .N_RUNS    (N_RUNS),
        .RUN_AW    (RUN_AW),
        .RUN_DEPTH (RUN_DEPTH),
        .IDX_AW    (IDX_AW)
    ) u_s_tree (
        .clk         (clk),
        .rst_n       (rst_n),
        .load_we     (load_we && load_rel),
        .load_len_we (load_len_we && load_rel),
        .load_run    (load_run),
        .load_idx    (load_idx),
        .load_len    (load_len),
        .load_data   (load_tuple),
        .start       (start_pulse),
        .out_valid   (s_valid),
        .out_eos     (s_eos),
        .out_data    (s_data),
        .out_ready   (s_ready)
    );

    // Streaming Sort-Merge Join with Replay BRAM
    wire        j_valid, j_eos, j_s_null, j_ready;
    wire [31:0] j_key, j_val_r, j_val_s;

    smj_join_fsm #(
        .REPLAY_DEPTH (REPLAY_DEPTH),
        .REPLAY_AW    (REPLAY_AW)
    ) u_join (
        .clk            (clk),
        .rst_n          (rst_n),
        .start          (start_pulse),
        .cfg_left_outer (cfg_left_outer),
        .r_valid        (r_valid),
        .r_eos          (r_eos),
        .r_data         (r_data),
        .r_ready        (r_ready),
        .s_valid        (s_valid),
        .s_eos          (s_eos),
        .s_data         (s_data),
        .s_ready        (s_ready),
        .j_valid        (j_valid),
        .j_eos          (j_eos),
        .j_key          (j_key),
        .j_val_r        (j_val_r),
        .j_val_s        (j_val_s),
        .j_s_null        (j_s_null),
        .j_ready         (j_ready),
        .replay_overflow (replay_overflow)
    );

    // Pipelined SQL Sliding-Window Aggregator & 4-Beat Output Serializer
    smj_window_agg u_win_agg (
        .clk          (clk),
        .rst_n        (rst_n),
        .start        (start_pulse),
        .cfg_win_size (cfg_win_size),
        .in_valid     (j_valid),
        .in_eos       (j_eos),
        .in_key       (j_key),
        .in_val_r     (j_val_r),
        .in_val_s     (j_val_s),
        .in_s_null    (j_s_null),
        .in_ready     (j_ready),
        .out_valid    (out_valid),
        .out_ready    (out_ready),
        .out_beat     (out_beat),
        .out_word     (out_word),
        .emit_cnt     (join_emit_cnt),
        .done_pulse   (agg_done_pulse)
    );
endmodule
