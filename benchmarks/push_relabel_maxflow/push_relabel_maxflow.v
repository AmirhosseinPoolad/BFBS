// Goldberg-Tarjan Highest-Label Push-Relabel (HLPP) Maximum-Flow Graph Accelerator
// with 1-Cycle Hardware CAM Gap Relabeling, Periodic Backward-BFS Global Relabeling,
// 16-Way Parallel Banked Adjacency Scanner + Burst Push Planner, and 2-Phase Exact Flow Return.
// Pure Verilog-2005.

module push_relabel_maxflow #(
    parameter integer N_VERT    = 1024,
    parameter integer V_W       = 10,
    parameter integer M_EDGES   = 8192,
    parameter integer E_W       = 13,
    parameter integer PAR_LANES = 16,
    parameter integer LANE_W    = 4,
    parameter integer CAP_W     = 16,
    parameter integer EXC_W     = 24,
    parameter integer H_W       = 11
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         start,
    input  wire                         wr_en,
    input  wire [1:0]                   wr_mode,
    input  wire [E_W-1:0]               wr_addr,
    input  wire [CAP_W+E_W+V_W-1:0]     wr_data,
    input  wire [E_W-1:0]               rd_edge_idx,
    input  wire [1:0]                   stat_sel,
    output reg                          busy,
    output reg                          done,
    output reg  [EXC_W-1:0]             max_flow,
    output wire [CAP_W-1:0]             rd_cap,
    output reg  [31:0]                  stat_data
);

    localparam integer EP_W       = E_W + 1;                  // 14 bits: 0..8192
    localparam integer BANK_DEPTH = M_EDGES / PAR_LANES;      // 512
    localparam integer BROW_W     = E_W - LANE_W;             // 9 bits: 0..511
    localparam integer GAP_GRPS   = 32;
    localparam integer GAP_GSIZE  = N_VERT / GAP_GRPS;        // 32

    // -------------------------------------------------------------------------
    // Configuration registers & statistics counters
    // -------------------------------------------------------------------------
    reg [H_W-1:0]  cfg_n_vert;
    reg [V_W-1:0]  cfg_src;
    reg [V_W-1:0]  cfg_sink;
    reg [15:0]     cfg_gr_period;

    reg [31:0]     push_cnt;
    reg [31:0]     relabel_cnt;
    reg [15:0]     gr_cnt;
    reg [15:0]     gap_cnt;
    reg [15:0]     relabels_since_gr;

    always @(*) begin
        case (stat_sel)
            2'd0:    stat_data = push_cnt;
            2'd1:    stat_data = relabel_cnt;
            2'd2:    stat_data = {16'd0, gr_cnt};
            default: stat_data = {16'd0, gap_cnt};
        endcase
    end

    // -------------------------------------------------------------------------
    // FSM state encoding
    // -------------------------------------------------------------------------
    localparam [5:0]
        S_IDLE           = 6'd0,
        S_START_RD1      = 6'd1,
        S_START_RD2      = 6'd2,
        S_START_RD3      = 6'd3,
        S_INIT_VERTS     = 6'd4,
        S_INIT_REVNZ     = 6'd5,
        S_PRE_RD1        = 6'd6,
        S_PRE_RD2        = 6'd7,
        S_PRE_RD3        = 6'd8,
        S_PRE_WR1        = 6'd9,
        S_PRE_WR2        = 6'd10,
        S_GR_START       = 6'd11,
        S_GR_CLEAR       = 6'd12,
        S_GR_DEQ1        = 6'd13,
        S_GR_DEQ2        = 6'd14,
        S_GR_DEQ3        = 6'd15,
        S_GR_DEQ4        = 6'd16,
        S_GR_SCAN_ISSUE  = 6'd17,
        S_GR_SCAN_ROT    = 6'd18,
        S_GR_SCAN_EVAL   = 6'd19,
        S_GR_ENQUEUE     = 6'd20,
        S_SELECT_WAIT    = 6'd21,
        S_PHASE1_RD      = 6'd22,
        S_PHASE1_CHK     = 6'd23,
        S_FETCH_U1       = 6'd24,
        S_FETCH_U2       = 6'd25,
        S_FETCH_U3       = 6'd26,
        S_SCAN_ISSUE     = 6'd27,
        S_SCAN_HREAD     = 6'd28,
        S_SCAN_EVAL      = 6'd29,
        S_SCAN_PLAN      = 6'd30,
        S_PUSH_RD        = 6'd31,
        S_PUSH_WR1       = 6'd32,
        S_PUSH_WR2       = 6'd33,
        S_END_LIST       = 6'd34,
        S_GAP_CHK1       = 6'd35,
        S_GAP_CHK2       = 6'd36,
        S_RELABEL_DO     = 6'd37;

    reg [5:0]      state;
    reg            phase;          // 0: Phase 1 (max preflow to T), 1: Phase 2 (return excess to S)
    reg [3:0]      wait_cnt;

    wire [V_W-1:0] bfs_root = phase ? cfg_src  : cfg_sink;
    wire [V_W-1:0] bfs_excl = phase ? cfg_sink : cfg_src;

    // Graph-level registers
    reg [EP_W-1:0] total_edges;
    reg [EP_W-1:0] src_row_start;
    reg [EP_W-1:0] src_row_end;

    // Init & sweep counters
    reg [H_W-1:0]  init_v;
    reg            init_v_d1;
    reg [V_W-1:0]  init_v_addr_d1;
    reg            init_v_in_range_d1;

    reg [EP_W-1:0] revnz_e0;
    reg            revnz_v1;
    reg [E_W-1:0]  revnz_e1;
    reg            revnz_v2;
    reg [E_W-1:0]  revnz_e2;
    reg [LANE_W-1:0] revnz_rbank2;

    // Preflow init working regs
    reg [EP_W-1:0] pre_e;
    reg [V_W-1:0]  pre_dst;
    reg [E_W-1:0]  pre_rev;
    reg [CAP_W-1:0] pre_cap;
    reg [CAP_W-1:0] pre_rev_cap_new;
    reg [EXC_W-1:0] pre_dst_exc_new;

    // BFS Global Relabeling working regs
    reg [H_W-1:0]  gr_v;
    reg            gr_v_d1;
    reg [V_W-1:0]  gr_v_addr_d1;
    reg [H_W-1:0]  bfs_head;
    reg [H_W-1:0]  bfs_tail;
    reg [V_W-1:0]  bfs_w;
    reg [H_W-1:0]  bfs_next_h;
    reg [EP_W-1:0] w_row_end;
    reg [PAR_LANES-1:0] disc_mask;

    // Discharge / scan working regs
    reg [V_W-1:0]  cur_u;
    reg [H_W-1:0]  cur_u_h;
    reg [EXC_W-1:0] cur_u_exc;
    reg [EP_W-1:0] u_row_start;
    reg [EP_W-1:0] u_row_end;
    reg [EP_W-1:0] scan_ptr;
    reg            clean_full_scan;
    reg [H_W-1:0]  min_nbr_h;

    // Relabel / gap working regs
    reg [H_W-1:0]  relabel_new_h;
    reg [GAP_GRPS-1:0] gap_grp_any_r;
    reg            gap_detected;

    // -------------------------------------------------------------------------
    // Synchronous BRAM: CSR row_ptr[0..N_VERT]
    // -------------------------------------------------------------------------
    reg [EP_W-1:0] row_ptr_mem [0:N_VERT];
    reg [EP_W-1:0] row_ptr_q;
    reg [V_W:0]    row_ptr_raddr;

    wire           host_row_wen = wr_en && !busy && (wr_mode == 2'b00);
    wire [V_W:0]   host_row_waddr = wr_addr[V_W:0];
    wire [EP_W-1:0] host_row_wdata = wr_data[EP_W-1:0];

    always @(posedge clk) begin
        if (host_row_wen)
            row_ptr_mem[host_row_waddr] <= host_row_wdata;
        row_ptr_q <= row_ptr_mem[row_ptr_raddr];
    end

    // -------------------------------------------------------------------------
    // Synchronous BRAM: cur_arc[0..N_VERT-1]
    // -------------------------------------------------------------------------
    reg [EP_W-1:0] cur_arc_mem [0:N_VERT-1];
    reg [EP_W-1:0] cur_arc_q;
    reg            cur_arc_wen;
    reg [V_W-1:0]  cur_arc_waddr;
    reg [EP_W-1:0] cur_arc_wdata;
    reg [V_W-1:0]  cur_arc_raddr;

    always @(posedge clk) begin
        if (cur_arc_wen)
            cur_arc_mem[cur_arc_waddr] <= cur_arc_wdata;
        cur_arc_q <= cur_arc_mem[cur_arc_raddr];
    end

    // -------------------------------------------------------------------------
    // Synchronous BRAM: excess_mem[0..N_VERT-1]
    // -------------------------------------------------------------------------
    reg [EXC_W-1:0] excess_mem [0:N_VERT-1];
    reg [EXC_W-1:0] excess_q;
    reg             exc_wen;
    reg [V_W-1:0]   exc_waddr;
    reg [EXC_W-1:0] exc_wdata;
    reg [V_W-1:0]   exc_raddr;

    always @(posedge clk) begin
        if (exc_wen)
            excess_mem[exc_waddr] <= exc_wdata;
        excess_q <= excess_mem[exc_raddr];
    end

    // -------------------------------------------------------------------------
    // Synchronous BRAM: bfs_q_mem[0..N_VERT-1]
    // -------------------------------------------------------------------------
    reg [V_W-1:0] bfs_q_mem [0:N_VERT-1];
    reg [V_W-1:0] bfs_q_q;
    reg           bfs_q_wen;
    reg [V_W-1:0] bfs_q_waddr;
    reg [V_W-1:0] bfs_q_wdata;
    reg [V_W-1:0] bfs_q_raddr;

    always @(posedge clk) begin
        if (bfs_q_wen)
            bfs_q_mem[bfs_q_waddr] <= bfs_q_wdata;
        bfs_q_q <= bfs_q_mem[bfs_q_raddr];
    end

    // -------------------------------------------------------------------------
    // 16-Bank Interleaved Residual Edge BRAMs + 16 Replicated Height BRAMs
    // -------------------------------------------------------------------------
    wire [BROW_W-1:0] edge_bank_raddr [0:PAR_LANES-1];
    wire [BROW_W-1:0] cap_bank_raddr  [0:PAR_LANES-1];
    wire [V_W-1:0]    h_bank_raddr    [0:PAR_LANES-1];

    wire [V_W-1:0]    bank_dst_q [0:PAR_LANES-1];
    wire [E_W-1:0]    bank_rev_q [0:PAR_LANES-1];
    wire [CAP_W-1:0]  bank_cap_q [0:PAR_LANES-1];
    wire              bank_rnz_q [0:PAR_LANES-1];
    wire [H_W-1:0]    bank_h_q   [0:PAR_LANES-1];

    wire              host_edge_wen  = wr_en && !busy && (wr_mode == 2'b01);
    wire [LANE_W-1:0] host_edge_bank = wr_addr[LANE_W-1:0];
    wire [BROW_W-1:0] host_edge_row  = wr_addr[E_W-1:LANE_W];
    wire [V_W-1:0]    host_edge_dst  = wr_data[V_W-1:0];
    wire [E_W-1:0]    host_edge_rev  = wr_data[V_W+E_W-1:V_W];
    wire [CAP_W-1:0]  host_edge_cap  = wr_data[V_W+E_W+CAP_W-1:V_W+E_W];

    // Internal edge write controls (single bank active per cycle)
    reg               cap_int_wen;
    reg [E_W-1:0]     cap_int_waddr;
    reg [CAP_W-1:0]   cap_int_wdata;

    reg               rnz_int_wen;
    reg [E_W-1:0]     rnz_int_waddr;
    reg               rnz_int_wdata;

    // Broadcast height BRAM write control (all 16 banks in parallel)
    reg               h_bram_wen;
    reg [V_W-1:0]     h_bram_waddr;
    reg [H_W-1:0]     h_bram_wdata;

    genvar gb;
    generate
        for (gb = 0; gb < PAR_LANES; gb = gb + 1) begin : g_bank
            localparam [LANE_W-1:0] BANK_ID = gb;

            reg [V_W-1:0]   dst_mem [0:BANK_DEPTH-1];
            reg [E_W-1:0]   rev_mem [0:BANK_DEPTH-1];
            reg [CAP_W-1:0] cap_mem [0:BANK_DEPTH-1];
            reg             rnz_mem [0:BANK_DEPTH-1];
            reg [H_W-1:0]   h_mem   [0:N_VERT-1];

            reg [V_W-1:0]   dst_q_r;
            reg [E_W-1:0]   rev_q_r;
            reg [CAP_W-1:0] cap_q_r;
            reg             rnz_q_r;
            reg [H_W-1:0]   h_q_r;

            wire dst_we = host_edge_wen && (host_edge_bank == BANK_ID);
            wire cap_we = (host_edge_wen && (host_edge_bank == BANK_ID)) ||
                          (cap_int_wen   && (cap_int_waddr[LANE_W-1:0] == BANK_ID));
            wire [BROW_W-1:0] cap_wa = host_edge_wen ? host_edge_row : cap_int_waddr[E_W-1:LANE_W];
            wire [CAP_W-1:0]  cap_wd = host_edge_wen ? host_edge_cap : cap_int_wdata;

            wire rnz_we = rnz_int_wen && (rnz_int_waddr[LANE_W-1:0] == BANK_ID);
            wire [BROW_W-1:0] rnz_wa = rnz_int_waddr[E_W-1:LANE_W];

            always @(posedge clk) begin
                if (dst_we) begin
                    dst_mem[host_edge_row] <= host_edge_dst;
                    rev_mem[host_edge_row] <= host_edge_rev;
                end
                dst_q_r <= dst_mem[edge_bank_raddr[gb]];
                rev_q_r <= rev_mem[edge_bank_raddr[gb]];
            end

            always @(posedge clk) begin
                if (cap_we)
                    cap_mem[cap_wa] <= cap_wd;
                cap_q_r <= cap_mem[cap_bank_raddr[gb]];
            end

            always @(posedge clk) begin
                if (rnz_we)
                    rnz_mem[rnz_wa] <= rnz_int_wdata;
                rnz_q_r <= rnz_mem[edge_bank_raddr[gb]];
            end

            always @(posedge clk) begin
                if (h_bram_wen)
                    h_mem[h_bram_waddr] <= h_bram_wdata;
                h_q_r <= h_mem[h_bank_raddr[gb]];
            end

            assign bank_dst_q[gb] = dst_q_r;
            assign bank_rev_q[gb] = rev_q_r;
            assign bank_cap_q[gb] = cap_q_r;
            assign bank_rnz_q[gb] = rnz_q_r;
            assign bank_h_q  [gb] = h_q_r;
        end
    endgenerate

    // Host residual capacity readback (1-cycle registered read when idle)
    reg [LANE_W-1:0] rd_edge_bank_d;
    always @(posedge clk) begin
        if (!rst_n)
            rd_edge_bank_d <= {LANE_W{1'b0}};
        else
            rd_edge_bank_d <= rd_edge_idx[LANE_W-1:0];
    end
    assign rd_cap = bank_cap_q[rd_edge_bank_d];

    // -------------------------------------------------------------------------
    // Per-Vertex Distributed State (N_VERT=1024):
    //   height_reg, excess_reg, active_vec, gapped_vec, visited_vec, has_excess_vec
    // Supports:
    //   - Single-vertex updates (init, push, relabel, BFS)
    //   - 1-cycle Hardware CAM Gap Detection across all N_VERT vertices
    //   - 1-cycle Parallel Gap Relabeling across all N_VERT vertices
    // -------------------------------------------------------------------------
    wire [H_W-1:0]    h_node        [0:N_VERT-1];
    wire [EXC_W-1:0]  exc_node      [0:N_VERT-1];
    wire [N_VERT-1:0] active_vec;
    wire [N_VERT-1:0] gapped_vec;
    wire [N_VERT-1:0] visited_vec;
    wire [N_VERT-1:0] has_excess_vec;
    wire [N_VERT-1:0] cam_eq_vec;

    reg               vstate_clear_all;
    reg               vstate_gr_reset;
    reg               h_reg_wen;
    reg [V_W-1:0]     h_reg_waddr;
    reg [H_W-1:0]     h_reg_wdata;
    reg               act_set_en;
    reg [V_W-1:0]     act_set_addr;
    reg               act_clr_en;
    reg [V_W-1:0]     act_clr_addr;
    reg               vis_set_en;
    reg [V_W-1:0]     vis_set_addr;
    reg               gap_relabel_en;

    genvar gv;
    generate
        for (gv = 0; gv < N_VERT; gv = gv + 1) begin : g_vert
            localparam [V_W-1:0] VID = gv;

            reg [H_W-1:0]   h_r;
            reg [EXC_W-1:0] exc_r;
            reg             act_r;
            reg             gap_r;
            reg             vis_r;
            reg             has_exc_r;

            wire is_h_target   = h_reg_wen && (h_reg_waddr == VID);
            wire is_exc_target = exc_wen   && (exc_waddr   == VID);
            wire in_gap_range  = (h_r > cur_u_h) && (h_r < cfg_n_vert);
            wire is_gap_hit    = gap_relabel_en && (in_gap_range || (VID == cur_u));

            // CAM equality for 1-cycle gap detection on cur_u_h
            assign cam_eq_vec[gv] = (VID != cur_u) && (h_r == cur_u_h);

            always @(posedge clk) begin
                if (!rst_n) begin
                    h_r       <= {H_W{1'b0}};
                    exc_r     <= {EXC_W{1'b0}};
                    act_r     <= 1'b0;
                    gap_r     <= 1'b0;
                    vis_r     <= 1'b0;
                    has_exc_r <= 1'b0;
                end else begin
                    // Height & gap flag
                    if (is_gap_hit) begin
                        h_r   <= cfg_n_vert;
                        gap_r <= 1'b1;
                    end else if (is_h_target) begin
                        h_r   <= h_reg_wdata;
                        if (vstate_clear_all || vstate_gr_reset)
                            gap_r <= 1'b0;
                    end else if (vstate_clear_all || vstate_gr_reset) begin
                        gap_r <= 1'b0;
                    end

                    // Excess & has_excess
                    if (is_exc_target) begin
                        exc_r     <= exc_wdata;
                        has_exc_r <= (exc_wdata != {EXC_W{1'b0}});
                    end

                    // Active flag
                    if (vstate_clear_all || vstate_gr_reset) begin
                        act_r <= 1'b0;
                    end else if (is_gap_hit) begin
                        act_r <= 1'b0;
                    end else if (act_clr_en && (act_clr_addr == VID)) begin
                        act_r <= 1'b0;
                    end else if (act_set_en && (act_set_addr == VID)) begin
                        act_r <= 1'b1;
                    end

                    // BFS visited flag
                    if (vstate_clear_all) begin
                        vis_r <= 1'b0;
                    end else if (vstate_gr_reset) begin
                        vis_r <= (VID == bfs_root);
                    end else if (vis_set_en && (vis_set_addr == VID)) begin
                        vis_r <= 1'b1;
                    end
                end
            end

            assign h_node        [gv] = h_r;
            assign exc_node      [gv] = exc_r;
            assign active_vec    [gv] = act_r;
            assign gapped_vec    [gv] = gap_r;
            assign visited_vec   [gv] = vis_r;
            assign has_excess_vec[gv] = has_exc_r;
        end
    endgenerate

    // 2-stage Gap CAM OR reduction (1024 -> 32 -> 1)
    wire [GAP_GRPS-1:0] gap_grp_any_w;
    genvar gg;
    generate
        for (gg = 0; gg < GAP_GRPS; gg = gg + 1) begin : g_gap_or
            assign gap_grp_any_w[gg] = |cam_eq_vec[gg*GAP_GSIZE +: GAP_GSIZE];
        end
    endgenerate

    // Internal-vertex residual excess check for Phase 1 -> Phase 2 transition
    wire [N_VERT-1:0] internal_exc_vec;
    genvar gi_exc;
    generate
        for (gi_exc = 0; gi_exc < N_VERT; gi_exc = gi_exc + 1) begin : g_int_exc
            localparam [V_W-1:0] VID_E = gi_exc;
            assign internal_exc_vec[gi_exc] = has_excess_vec[gi_exc] &&
                                              (VID_E != cfg_src) &&
                                              (VID_E != cfg_sink);
        end
    endgenerate
    wire any_internal_exc = |internal_exc_vec;

    // -------------------------------------------------------------------------
    // 1024-Entry Pipelined Highest-Label (Tie-Break: Largest-Excess)
    // Binary Tournament Max-Reduction Tree (heap indices 1 .. 2*N_VERT-1)
    // -------------------------------------------------------------------------
    wire             tn_v  [1:2*N_VERT-1];
    wire [H_W-1:0]   tn_h  [1:2*N_VERT-1];
    wire [EXC_W-1:0] tn_e  [1:2*N_VERT-1];
    wire [V_W-1:0]   tn_id [1:2*N_VERT-1];

    genvar glf;
    generate
        for (glf = 0; glf < N_VERT; glf = glf + 1) begin : g_tree_leaf
            localparam [V_W-1:0] LEAF_ID = glf;
            assign tn_v [N_VERT + glf] = active_vec[glf];
            assign tn_h [N_VERT + glf] = h_node[glf];
            assign tn_e [N_VERT + glf] = exc_node[glf];
            assign tn_id[N_VERT + glf] = LEAF_ID;
        end
    endgenerate

    genvar gp;
    generate
        for (gp = 1; gp < N_VERT; gp = gp + 1) begin : g_tree_node
            wire             lv = tn_v [2*gp];
            wire [H_W-1:0]   lh = tn_h [2*gp];
            wire [EXC_W-1:0] le = tn_e [2*gp];
            wire [V_W-1:0]   li = tn_id[2*gp];
            wire             rv = tn_v [2*gp + 1];
            wire [H_W-1:0]   rh = tn_h [2*gp + 1];
            wire [EXC_W-1:0] re = tn_e [2*gp + 1];
            wire [V_W-1:0]   ri = tn_id[2*gp + 1];

            wire l_gt_h = (lh > rh);
            wire l_eq_h = (lh == rh);
            wire l_ge_e = (le >= re);
            wire pick_l = lv && (!rv || l_gt_h || (l_eq_h && l_ge_e));

            reg             v_r;
            reg [H_W-1:0]   h_r;
            reg [EXC_W-1:0] e_r;
            reg [V_W-1:0]   i_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    v_r <= 1'b0;
                    h_r <= {H_W{1'b0}};
                    e_r <= {EXC_W{1'b0}};
                    i_r <= {V_W{1'b0}};
                end else begin
                    v_r <= lv || rv;
                    h_r <= pick_l ? lh : rh;
                    e_r <= pick_l ? le : re;
                    i_r <= pick_l ? li : ri;
                end
            end

            assign tn_v [gp] = v_r;
            assign tn_h [gp] = h_r;
            assign tn_e [gp] = e_r;
            assign tn_id[gp] = i_r;
        end
    endgenerate

    wire             tree_valid = tn_v [1];
    wire [H_W-1:0]   tree_h     = tn_h [1];
    wire [EXC_W-1:0] tree_exc   = tn_e [1];
    wire [V_W-1:0]   tree_id    = tn_id[1];

    // -------------------------------------------------------------------------
    // 16-Way Parallel Chunk Buffers, Admissibility, Min-Height Tree &
    // 2-Stage Pipelined Prefix-Sum Burst Push Planner
    // -------------------------------------------------------------------------
    reg [V_W-1:0]   chunk_dst   [0:PAR_LANES-1];
    reg [E_W-1:0]   chunk_rev   [0:PAR_LANES-1];
    reg [CAP_W-1:0] chunk_cap   [0:PAR_LANES-1];
    reg [PAR_LANES-1:0] chunk_rnz;
    reg [PAR_LANES-1:0] chunk_valid;
    reg [PAR_LANES-1:0] chunk_gapped;
    reg [H_W-1:0]   chunk_eff_h [0:PAR_LANES-1];

    // Stage 1 of scanner eval -> registered for Stage 2 (plan)
    reg [CAP_W-1:0] adm_cap_r   [0:PAR_LANES-1];
    reg [EXC_W-1:0] loc_pref_r  [0:PAR_LANES-1];
    reg [EXC_W-1:0] grp_sum_r   [0:3];
    reg [H_W-1:0]   min_q4_r    [0:3];

    // Stage 2 outputs (latched burst push plan)
    reg [CAP_W-1:0] plan_delta  [0:PAR_LANES-1];
    reg [PAR_LANES-1:0] plan_valid;

    // Push commit working registers
    reg [LANE_W-1:0] p_lane_r;
    reg [EP_W-1:0]   p_e_r;
    reg [V_W-1:0]    p_dst_r;
    reg [E_W-1:0]    p_rev_r;
    reg [CAP_W-1:0]  p_delta_r;
    reg [CAP_W-1:0]  p_new_cap_r;
    reg [H_W-1:0]    p_dst_h_r;
    reg [CAP_W-1:0]  p_new_rev_cap_r;
    reg [EP_W-1:0]   last_push_e;
    reg              last_push_sat;

    // Barrel-rotated 16-lane bank outputs for current scan_ptr[3:0]
    wire [LANE_W-1:0] scan_base_lane = scan_ptr[LANE_W-1:0];
    wire [BROW_W-1:0] scan_base_row  = scan_ptr[E_W-1:LANE_W];

    wire [V_W-1:0]   rot_dst [0:PAR_LANES-1];
    wire [E_W-1:0]   rot_rev [0:PAR_LANES-1];
    wire [CAP_W-1:0] rot_cap [0:PAR_LANES-1];
    wire             rot_rnz [0:PAR_LANES-1];
    wire             rot_gapped [0:PAR_LANES-1];

    genvar gl;
    generate
        for (gl = 0; gl < PAR_LANES; gl = gl + 1) begin : g_rot
            localparam [LANE_W-1:0] LANE_ID = gl;
            wire [LANE_W-1:0] bidx = scan_base_lane + LANE_ID;
            assign rot_dst[gl]    = bank_dst_q[bidx];
            assign rot_rev[gl]    = bank_rev_q[bidx];
            assign rot_cap[gl]    = bank_cap_q[bidx];
            assign rot_rnz[gl]    = bank_rnz_q[bidx];
            assign rot_gapped[gl] = gapped_vec[rot_dst[gl]];
        end
    endgenerate

    // Combinational Stage 1 of scanner eval (admissibility + 4-way local prefix sums + 16->4 min)
    wire [H_W-1:0]   eval_eff_h   [0:PAR_LANES-1];
    wire [CAP_W-1:0] eval_adm_cap [0:PAR_LANES-1];
    wire [H_W-1:0]   eval_min_h   [0:PAR_LANES-1];

    genvar ge;
    generate
        for (ge = 0; ge < PAR_LANES; ge = ge + 1) begin : g_eval_lane
            wire [H_W-1:0] eh = chunk_gapped[ge] ? cfg_n_vert : bank_h_q[ge];
            wire res_ok = chunk_valid[ge] && (chunk_cap[ge] != {CAP_W{1'b0}});
            wire is_adm = res_ok && (cur_u_h != {H_W{1'b0}}) && (eh == (cur_u_h - {{(H_W-1){1'b0}}, 1'b1}));
            assign eval_eff_h  [ge] = eh;
            assign eval_adm_cap[ge] = is_adm ? chunk_cap[ge] : {CAP_W{1'b0}};
            assign eval_min_h  [ge] = res_ok ? eh : cfg_n_vert;
        end
    endgenerate

    // Group-of-4 local prefix sums & 16->4 min reduction
    wire [EXC_W-1:0] eval_loc_pref [0:PAR_LANES-1];
    wire [EXC_W-1:0] eval_grp_sum  [0:3];
    wire [H_W-1:0]   eval_min_q4   [0:3];

    genvar gq;
    generate
        for (gq = 0; gq < 4; gq = gq + 1) begin : g_quad
            wire [EXC_W-1:0] c0 = {{(EXC_W-CAP_W){1'b0}}, eval_adm_cap[4*gq + 0]};
            wire [EXC_W-1:0] c1 = {{(EXC_W-CAP_W){1'b0}}, eval_adm_cap[4*gq + 1]};
            wire [EXC_W-1:0] c2 = {{(EXC_W-CAP_W){1'b0}}, eval_adm_cap[4*gq + 2]};
            wire [EXC_W-1:0] c3 = {{(EXC_W-CAP_W){1'b0}}, eval_adm_cap[4*gq + 3]};

            assign eval_loc_pref[4*gq + 0] = {EXC_W{1'b0}};
            assign eval_loc_pref[4*gq + 1] = c0;
            assign eval_loc_pref[4*gq + 2] = c0 + c1;
            assign eval_loc_pref[4*gq + 3] = c0 + c1 + c2;
            assign eval_grp_sum [gq]       = c0 + c1 + c2 + c3;

            wire [H_W-1:0] m01 = (eval_min_h[4*gq + 0] <= eval_min_h[4*gq + 1]) ?
                                  eval_min_h[4*gq + 0] : eval_min_h[4*gq + 1];
            wire [H_W-1:0] m23 = (eval_min_h[4*gq + 2] <= eval_min_h[4*gq + 3]) ?
                                  eval_min_h[4*gq + 2] : eval_min_h[4*gq + 3];
            assign eval_min_q4[gq] = (m01 <= m23) ? m01 : m23;
        end
    endgenerate

    // Combinational Stage 2 of scanner eval: full prefix sum + per-lane push delta + 4->1 min
    wire [EXC_W-1:0] grp_off [0:3];
    assign grp_off[0] = {EXC_W{1'b0}};
    assign grp_off[1] = grp_sum_r[0];
    assign grp_off[2] = grp_sum_r[0] + grp_sum_r[1];
    assign grp_off[3] = grp_sum_r[0] + grp_sum_r[1] + grp_sum_r[2];

    wire [CAP_W-1:0] plan_delta_w [0:PAR_LANES-1];
    wire [PAR_LANES-1:0] plan_valid_w;

    genvar gpl;
    generate
        for (gpl = 0; gpl < PAR_LANES; gpl = gpl + 1) begin : g_plan
            localparam integer GIDX = gpl / 4;
            wire [EXC_W-1:0] pref = grp_off[GIDX] + loc_pref_r[gpl];
            wire [EXC_W-1:0] rem  = (cur_u_exc > pref) ? (cur_u_exc - pref) : {EXC_W{1'b0}};
            wire [EXC_W-1:0] acap = {{(EXC_W-CAP_W){1'b0}}, adm_cap_r[gpl]};
            wire [CAP_W-1:0] dlt  = (rem < acap) ? rem[CAP_W-1:0] : adm_cap_r[gpl];
            assign plan_delta_w[gpl] = dlt;
            assign plan_valid_w[gpl] = (dlt != {CAP_W{1'b0}});
        end
    endgenerate

    wire [H_W-1:0] min_01 = (min_q4_r[0] <= min_q4_r[1]) ? min_q4_r[0] : min_q4_r[1];
    wire [H_W-1:0] min_23 = (min_q4_r[2] <= min_q4_r[3]) ? min_q4_r[2] : min_q4_r[3];
    wire [H_W-1:0] chunk_min_h = (min_01 <= min_23) ? min_01 : min_23;

    // -------------------------------------------------------------------------
    // Backward-BFS 16-Lane Discovery & Deduplication (in S_GR_SCAN_EVAL)
    // -------------------------------------------------------------------------
    wire [PAR_LANES-1:0] bfs_cand_w;
    wire [PAR_LANES-1:0] bfs_disc_w;

    genvar gbd;
    generate
        for (gbd = 0; gbd < PAR_LANES; gbd = gbd + 1) begin : g_bfs_cand
            assign bfs_cand_w[gbd] = chunk_valid[gbd] &&
                                     chunk_rnz[gbd] &&
                                     !visited_vec[chunk_dst[gbd]] &&
                                     (chunk_dst[gbd] != bfs_excl) &&
                                     (bfs_next_h < cfg_n_vert);
        end
    endgenerate

    // Deduplicate identical destinations within the same 16-arc chunk
    genvar gdd, gdj;
    generate
        for (gdd = 0; gdd < PAR_LANES; gdd = gdd + 1) begin : g_bfs_dedup
            if (gdd == 0) begin : g_d0
                assign bfs_disc_w[0] = bfs_cand_w[0];
            end else begin : g_dn
                wire [gdd-1:0] dup_bits;
                for (gdj = 0; gdj < gdd; gdj = gdj + 1) begin : g_cmp
                    assign dup_bits[gdj] = bfs_cand_w[gdj] && (chunk_dst[gdj] == chunk_dst[gdd]);
                end
                assign bfs_disc_w[gdd] = bfs_cand_w[gdd] && !(|dup_bits);
            end
        end
    endgenerate

    // 16-to-4 lowest-set-bit priority encoders for plan_valid and disc_mask
    function [LANE_W-1:0] first_set_16;
        input [PAR_LANES-1:0] m;
        integer fi;
        begin
            first_set_16 = {LANE_W{1'b0}};
            for (fi = PAR_LANES - 1; fi >= 0; fi = fi - 1) begin
                if (m[fi])
                    first_set_16 = fi[LANE_W-1:0];
            end
        end
    endfunction

    wire [LANE_W-1:0] first_plan_lane = first_set_16(plan_valid);
    wire [LANE_W-1:0] first_disc_lane = first_set_16(disc_mask);
    wire [V_W-1:0]    gr_enq_v        = chunk_dst[first_disc_lane];
    wire [CAP_W-1:0]  revnz_cap_w     = bank_cap_q[revnz_rbank2];
    wire [V_W-1:0]    pre_dst_w       = bank_dst_q[pre_e[LANE_W-1:0]];
    wire [V_W-1:0]    push_dst_w      = chunk_dst[first_plan_lane];

    // -------------------------------------------------------------------------
    // Bank Read-Address Routing
    // -------------------------------------------------------------------------
    wire use_scan_raddr = (state == S_SCAN_ISSUE) || (state == S_GR_SCAN_ISSUE);

    genvar gba;
    generate
        for (gba = 0; gba < PAR_LANES; gba = gba + 1) begin : g_baddr
            localparam [LANE_W-1:0] BID_A = gba;
            wire [BROW_W-1:0] scan_row_b = (BID_A < scan_base_lane) ?
                                           (scan_base_row + {{(BROW_W-1){1'b0}}, 1'b1}) :
                                           scan_base_row;

            // dst_mem, rev_mem, rnz_mem read address
            assign edge_bank_raddr[gba] =
                use_scan_raddr            ? scan_row_b :
                (state == S_INIT_REVNZ)   ? revnz_e0[E_W-1:LANE_W] :
                (state == S_PRE_RD1)      ? pre_e[E_W-1:LANE_W] :
                                            {BROW_W{1'b0}};

            // cap_mem read address
            assign cap_bank_raddr[gba] =
                !busy                     ? rd_edge_idx[E_W-1:LANE_W] :
                (state == S_SCAN_ISSUE)   ? scan_row_b :
                (state == S_INIT_REVNZ)   ? bank_rev_q[revnz_e1[LANE_W-1:0]][E_W-1:LANE_W] :
                (state == S_PRE_RD1)      ? pre_e[E_W-1:LANE_W] :
                (state == S_PRE_RD2)      ? bank_rev_q[pre_e[LANE_W-1:0]][E_W-1:LANE_W] :
                (state == S_PUSH_RD)      ? chunk_rev[first_plan_lane][E_W-1:LANE_W] :
                                            {BROW_W{1'b0}};

            // Replicated height BRAM read address
            assign h_bank_raddr[gba] =
                (state == S_SCAN_HREAD)   ? rot_dst[gba] :
                (state == S_GR_DEQ2)      ? bfs_q_q :
                                            {V_W{1'b0}};
        end
    endgenerate

    // Combinational BRAM read addresses & write controls
    wire [V_W-1:0] init_v_lo = init_v[V_W-1:0];
    wire [V_W-1:0] gr_v_lo   = gr_v[V_W-1:0];

    always @(*) begin
        // Default read addresses
        row_ptr_raddr = {(V_W+1){1'b0}};
        cur_arc_raddr = {V_W{1'b0}};
        exc_raddr     = {V_W{1'b0}};
        bfs_q_raddr   = bfs_head[V_W-1:0];

        // Default write enables
        cur_arc_wen      = 1'b0;
        cur_arc_waddr    = {V_W{1'b0}};
        cur_arc_wdata    = {EP_W{1'b0}};
        exc_wen          = 1'b0;
        exc_waddr        = {V_W{1'b0}};
        exc_wdata        = {EXC_W{1'b0}};
        bfs_q_wen        = 1'b0;
        bfs_q_waddr      = {V_W{1'b0}};
        bfs_q_wdata      = {V_W{1'b0}};
        cap_int_wen      = 1'b0;
        cap_int_waddr    = {E_W{1'b0}};
        cap_int_wdata    = {CAP_W{1'b0}};
        rnz_int_wen      = 1'b0;
        rnz_int_waddr    = {E_W{1'b0}};
        rnz_int_wdata    = 1'b0;
        h_bram_wen       = 1'b0;
        h_bram_waddr     = {V_W{1'b0}};
        h_bram_wdata     = {H_W{1'b0}};
        h_reg_wen        = 1'b0;
        h_reg_waddr      = {V_W{1'b0}};
        h_reg_wdata      = {H_W{1'b0}};
        vstate_clear_all = 1'b0;
        vstate_gr_reset  = 1'b0;
        act_set_en       = 1'b0;
        act_set_addr     = {V_W{1'b0}};
        act_clr_en       = 1'b0;
        act_clr_addr     = {V_W{1'b0}};
        vis_set_en       = 1'b0;
        vis_set_addr     = {V_W{1'b0}};
        gap_relabel_en   = 1'b0;

        case (state)
            S_START_RD1: begin
                row_ptr_raddr = cfg_n_vert[V_W:0];
            end
            S_START_RD2: begin
                row_ptr_raddr = {1'b0, cfg_src};
            end
            S_START_RD3: begin
                row_ptr_raddr    = {1'b0, cfg_src} + {{V_W{1'b0}}, 1'b1};
                vstate_clear_all = 1'b1;
            end
            S_INIT_VERTS: begin
                row_ptr_raddr = {1'b0, init_v_lo};
                if (init_v_d1) begin
                    cur_arc_wen   = 1'b1;
                    cur_arc_waddr = init_v_addr_d1;
                    cur_arc_wdata = init_v_in_range_d1 ? row_ptr_q : {EP_W{1'b0}};

                    exc_wen       = 1'b1;
                    exc_waddr     = init_v_addr_d1;
                    exc_wdata     = {EXC_W{1'b0}};

                    h_bram_wen    = 1'b1;
                    h_bram_waddr  = init_v_addr_d1;
                    h_bram_wdata  = (!init_v_in_range_d1 || (init_v_addr_d1 == cfg_src)) ?
                                    cfg_n_vert : {H_W{1'b0}};

                    h_reg_wen     = 1'b1;
                    h_reg_waddr   = init_v_addr_d1;
                    h_reg_wdata   = (!init_v_in_range_d1 || (init_v_addr_d1 == cfg_src)) ?
                                    cfg_n_vert : {H_W{1'b0}};
                end
            end
            S_INIT_REVNZ: begin
                if (revnz_v2) begin
                    rnz_int_wen   = 1'b1;
                    rnz_int_waddr = revnz_e2;
                    rnz_int_wdata = (revnz_cap_w != {CAP_W{1'b0}});
                end
            end
            S_PRE_RD2: begin
                exc_raddr = pre_dst_w;
            end
            S_PRE_WR1: begin
                cap_int_wen   = 1'b1;
                cap_int_waddr = pre_e[E_W-1:0];
                cap_int_wdata = {CAP_W{1'b0}};

                rnz_int_wen   = 1'b1;
                rnz_int_waddr = pre_e[E_W-1:0];
                rnz_int_wdata = 1'b1;

                exc_wen       = 1'b1;
                exc_waddr     = pre_dst;
                exc_wdata     = pre_dst_exc_new;

                if (pre_dst != cfg_sink && pre_dst != cfg_src) begin
                    act_set_en   = 1'b1;
                    act_set_addr = pre_dst;
                end
            end
            S_PRE_WR2: begin
                cap_int_wen   = 1'b1;
                cap_int_waddr = pre_rev;
                cap_int_wdata = pre_rev_cap_new;

                rnz_int_wen   = 1'b1;
                rnz_int_waddr = pre_rev;
                rnz_int_wdata = 1'b0;
            end
            S_GR_START: begin
                vstate_gr_reset = 1'b1;
                bfs_q_wen       = 1'b1;
                bfs_q_waddr     = {V_W{1'b0}};
                bfs_q_wdata     = bfs_root;
            end
            S_GR_CLEAR: begin
                row_ptr_raddr = {1'b0, gr_v_lo};
                if (gr_v_d1) begin
                    cur_arc_wen   = 1'b1;
                    cur_arc_waddr = gr_v_addr_d1;
                    cur_arc_wdata = row_ptr_q;

                    h_bram_wen    = 1'b1;
                    h_bram_waddr  = gr_v_addr_d1;
                    h_bram_wdata  = (gr_v_addr_d1 == bfs_root) ? {H_W{1'b0}} : cfg_n_vert;

                    h_reg_wen     = 1'b1;
                    h_reg_waddr   = gr_v_addr_d1;
                    h_reg_wdata   = (gr_v_addr_d1 == bfs_root) ? {H_W{1'b0}} : cfg_n_vert;
                end
            end
            S_GR_DEQ1: begin
                bfs_q_raddr = bfs_head[V_W-1:0];
            end
            S_GR_DEQ2: begin
                row_ptr_raddr = {1'b0, bfs_q_q};
            end
            S_GR_DEQ3: begin
                row_ptr_raddr = {1'b0, bfs_w} + {{V_W{1'b0}}, 1'b1};
            end
            S_GR_ENQUEUE: begin
                vis_set_en   = 1'b1;
                vis_set_addr = gr_enq_v;

                h_bram_wen   = 1'b1;
                h_bram_waddr = gr_enq_v;
                h_bram_wdata = bfs_next_h;

                h_reg_wen    = 1'b1;
                h_reg_waddr  = gr_enq_v;
                h_reg_wdata  = bfs_next_h;

                bfs_q_wen    = 1'b1;
                bfs_q_waddr  = bfs_tail[V_W-1:0];
                bfs_q_wdata  = gr_enq_v;

                if (has_excess_vec[gr_enq_v] && (gr_enq_v != cfg_src) && (gr_enq_v != cfg_sink)) begin
                    act_set_en   = 1'b1;
                    act_set_addr = gr_enq_v;
                end
            end
            S_PHASE1_RD: begin
                exc_raddr = cfg_sink;
            end
            S_FETCH_U1: begin
                row_ptr_raddr = {1'b0, cur_u};
                cur_arc_raddr = cur_u;
            end
            S_FETCH_U2: begin
                row_ptr_raddr = {1'b0, cur_u} + {{V_W{1'b0}}, 1'b1};
            end
            S_PUSH_RD: begin
                exc_raddr = push_dst_w;
            end
            S_PUSH_WR1: begin
                cap_int_wen   = 1'b1;
                cap_int_waddr = p_e_r[E_W-1:0];
                cap_int_wdata = p_new_cap_r;

                rnz_int_wen   = 1'b1;
                rnz_int_waddr = p_e_r[E_W-1:0];
                rnz_int_wdata = 1'b1;

                exc_wen       = 1'b1;
                exc_waddr     = p_dst_r;
                exc_wdata     = excess_q + {{(EXC_W-CAP_W){1'b0}}, p_delta_r};

                if ((p_dst_r != cfg_src) && (p_dst_r != cfg_sink) && (p_dst_h_r < cfg_n_vert)) begin
                    act_set_en   = 1'b1;
                    act_set_addr = p_dst_r;
                end
            end
            S_PUSH_WR2: begin
                cap_int_wen   = 1'b1;
                cap_int_waddr = p_rev_r;
                cap_int_wdata = p_new_rev_cap_r;

                rnz_int_wen   = 1'b1;
                rnz_int_waddr = p_rev_r;
                rnz_int_wdata = (p_new_cap_r != {CAP_W{1'b0}});

                exc_wen       = 1'b1;
                exc_waddr     = cur_u;
                exc_wdata     = cur_u_exc;

                if (cur_u_exc == {EXC_W{1'b0}}) begin
                    act_clr_en    = 1'b1;
                    act_clr_addr  = cur_u;
                    cur_arc_wen   = 1'b1;
                    cur_arc_waddr = cur_u;
                    cur_arc_wdata = last_push_sat ?
                                    (last_push_e + {{(EP_W-1){1'b0}}, 1'b1}) :
                                    last_push_e;
                end
            end
            S_RELABEL_DO: begin
                cur_arc_wen   = 1'b1;
                cur_arc_waddr = cur_u;
                cur_arc_wdata = u_row_start;

                if (gap_detected) begin
                    gap_relabel_en = 1'b1;
                    h_bram_wen     = 1'b1;
                    h_bram_waddr   = cur_u;
                    h_bram_wdata   = cfg_n_vert;
                end else begin
                    h_bram_wen   = 1'b1;
                    h_bram_waddr = cur_u;
                    h_bram_wdata = relabel_new_h;

                    h_reg_wen    = 1'b1;
                    h_reg_waddr  = cur_u;
                    h_reg_wdata  = relabel_new_h;

                    if (relabel_new_h >= cfg_n_vert) begin
                        act_clr_en   = 1'b1;
                        act_clr_addr = cur_u;
                    end
                end
            end
            default: begin
                // Idle / wait / eval states
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Main Sequential Controller
    // -------------------------------------------------------------------------
    integer li;
    reg [EP_W-1:0] lane_e_tmp;
    reg [PAR_LANES-1:0] next_disc_mask;

    always @(posedge clk) begin
        if (!rst_n) begin
            state             <= S_IDLE;
            busy              <= 1'b0;
            done              <= 1'b0;
            max_flow          <= {EXC_W{1'b0}};
            cfg_n_vert        <= N_VERT[H_W-1:0];
            cfg_src           <= {V_W{1'b0}};
            cfg_sink          <= {{(V_W-1){1'b0}}, 1'b1};
            cfg_gr_period     <= 16'd64;
            push_cnt          <= 32'd0;
            relabel_cnt       <= 32'd0;
            gr_cnt            <= 16'd0;
            gap_cnt           <= 16'd0;
            relabels_since_gr <= 16'd0;
            phase             <= 1'b0;
            wait_cnt          <= 4'd0;
            total_edges       <= {EP_W{1'b0}};
            src_row_start     <= {EP_W{1'b0}};
            src_row_end       <= {EP_W{1'b0}};
            init_v            <= {H_W{1'b0}};
            init_v_d1         <= 1'b0;
            init_v_addr_d1    <= {V_W{1'b0}};
            init_v_in_range_d1 <= 1'b0;
            revnz_e0          <= {EP_W{1'b0}};
            revnz_v1          <= 1'b0;
            revnz_e1          <= {E_W{1'b0}};
            revnz_v2          <= 1'b0;
            revnz_e2          <= {E_W{1'b0}};
            revnz_rbank2      <= {LANE_W{1'b0}};
            pre_e             <= {EP_W{1'b0}};
            pre_dst           <= {V_W{1'b0}};
            pre_rev           <= {E_W{1'b0}};
            pre_cap           <= {CAP_W{1'b0}};
            pre_rev_cap_new   <= {CAP_W{1'b0}};
            pre_dst_exc_new   <= {EXC_W{1'b0}};
            gr_v              <= {H_W{1'b0}};
            gr_v_d1           <= 1'b0;
            gr_v_addr_d1      <= {V_W{1'b0}};
            bfs_head          <= {H_W{1'b0}};
            bfs_tail          <= {H_W{1'b0}};
            bfs_w             <= {V_W{1'b0}};
            bfs_next_h        <= {H_W{1'b0}};
            w_row_end         <= {EP_W{1'b0}};
            disc_mask         <= {PAR_LANES{1'b0}};
            cur_u             <= {V_W{1'b0}};
            cur_u_h           <= {H_W{1'b0}};
            cur_u_exc         <= {EXC_W{1'b0}};
            u_row_start       <= {EP_W{1'b0}};
            u_row_end         <= {EP_W{1'b0}};
            scan_ptr          <= {EP_W{1'b0}};
            clean_full_scan   <= 1'b0;
            min_nbr_h         <= {H_W{1'b0}};
            relabel_new_h     <= {H_W{1'b0}};
            gap_grp_any_r     <= {GAP_GRPS{1'b0}};
            gap_detected      <= 1'b0;
            plan_valid        <= {PAR_LANES{1'b0}};
            chunk_rnz         <= {PAR_LANES{1'b0}};
            chunk_valid       <= {PAR_LANES{1'b0}};
            chunk_gapped      <= {PAR_LANES{1'b0}};
            p_lane_r          <= {LANE_W{1'b0}};
            p_e_r             <= {EP_W{1'b0}};
            p_dst_r           <= {V_W{1'b0}};
            p_rev_r           <= {E_W{1'b0}};
            p_delta_r         <= {CAP_W{1'b0}};
            p_new_cap_r       <= {CAP_W{1'b0}};
            p_dst_h_r         <= {H_W{1'b0}};
            p_new_rev_cap_r   <= {CAP_W{1'b0}};
            last_push_e       <= {EP_W{1'b0}};
            last_push_sat     <= 1'b0;
            for (li = 0; li < PAR_LANES; li = li + 1) begin
                chunk_dst[li]   <= {V_W{1'b0}};
                chunk_rev[li]   <= {E_W{1'b0}};
                chunk_cap[li]   <= {CAP_W{1'b0}};
                chunk_eff_h[li] <= {H_W{1'b0}};
                adm_cap_r[li]   <= {CAP_W{1'b0}};
                loc_pref_r[li]  <= {EXC_W{1'b0}};
                plan_delta[li]  <= {CAP_W{1'b0}};
            end
            for (li = 0; li < 4; li = li + 1) begin
                grp_sum_r[li] <= {EXC_W{1'b0}};
                min_q4_r[li]  <= {H_W{1'b0}};
            end
        end else begin
            // Host config write when idle
            if (wr_en && !busy && (wr_mode == 2'b10)) begin
                if (!wr_addr[0]) begin
                    cfg_n_vert <= wr_data[H_W-1:0];
                    cfg_src    <= wr_data[H_W+V_W-1:H_W];
                    cfg_sink   <= wr_data[H_W+2*V_W-1:H_W+V_W];
                end else begin
                    cfg_gr_period <= wr_data[15:0];
                end
            end

            case (state)
                // -------------------------------------------------------------
                // IDLE & STARTUP
                // -------------------------------------------------------------
                S_IDLE: begin
                    if (start) begin
                        busy              <= 1'b1;
                        done              <= 1'b0;
                        max_flow          <= {EXC_W{1'b0}};
                        push_cnt          <= 32'd0;
                        relabel_cnt       <= 32'd0;
                        gr_cnt            <= 16'd0;
                        gap_cnt           <= 16'd0;
                        relabels_since_gr <= 16'd0;
                        phase             <= 1'b0;
                        state             <= S_START_RD1;
                    end
                end

                S_START_RD1: begin
                    state <= S_START_RD2;
                end

                S_START_RD2: begin
                    total_edges <= row_ptr_q;
                    state       <= S_START_RD3;
                end

                S_START_RD3: begin
                    src_row_start      <= row_ptr_q;
                    init_v             <= {H_W{1'b0}};
                    init_v_d1          <= 1'b0;
                    init_v_addr_d1     <= {V_W{1'b0}};
                    init_v_in_range_d1 <= 1'b0;
                    state              <= S_INIT_VERTS;
                end

                // -------------------------------------------------------------
                // Initialize all N_VERT vertex entries (cur_arc, excess, height)
                // -------------------------------------------------------------
                S_INIT_VERTS: begin
                    if (init_v == {H_W{1'b0}})
                        src_row_end <= row_ptr_q;

                    if (init_v < N_VERT[H_W-1:0]) begin
                        init_v_d1          <= 1'b1;
                        init_v_addr_d1     <= init_v[V_W-1:0];
                        init_v_in_range_d1 <= (init_v < cfg_n_vert);
                        init_v             <= init_v + {{(H_W-1){1'b0}}, 1'b1};
                    end else begin
                        init_v_d1 <= 1'b0;
                        revnz_e0  <= {EP_W{1'b0}};
                        revnz_v1  <= 1'b0;
                        revnz_v2  <= 1'b0;
                        state     <= S_INIT_REVNZ;
                    end
                end

                // -------------------------------------------------------------
                // Pipelined 1-edge/cycle initialization of rev_nz[e] = (cap[rev[e]] > 0)
                // -------------------------------------------------------------
                S_INIT_REVNZ: begin
                    if (revnz_e0 < total_edges) begin
                        revnz_v1 <= 1'b1;
                        revnz_e1 <= revnz_e0[E_W-1:0];
                        revnz_e0 <= revnz_e0 + {{(EP_W-1){1'b0}}, 1'b1};
                    end else begin
                        revnz_v1 <= 1'b0;
                    end

                    revnz_v2     <= revnz_v1;
                    revnz_e2     <= revnz_e1;
                    revnz_rbank2 <= bank_rev_q[revnz_e1[LANE_W-1:0]][LANE_W-1:0];

                    if ((revnz_e0 >= total_edges) && !revnz_v1 && !revnz_v2) begin
                        pre_e <= src_row_start;
                        state <= S_PRE_RD1;
                    end
                end

                // -------------------------------------------------------------
                // Preflow Initialization: saturate all outgoing arcs from S
                // -------------------------------------------------------------
                S_PRE_RD1: begin
                    if (pre_e >= src_row_end) begin
                        state <= S_GR_START;
                    end else begin
                        state <= S_PRE_RD2;
                    end
                end

                S_PRE_RD2: begin
                    pre_dst <= bank_dst_q[pre_e[LANE_W-1:0]];
                    pre_rev <= bank_rev_q[pre_e[LANE_W-1:0]];
                    pre_cap <= bank_cap_q[pre_e[LANE_W-1:0]];
                    if ((bank_cap_q[pre_e[LANE_W-1:0]] == {CAP_W{1'b0}}) ||
                        (bank_dst_q[pre_e[LANE_W-1:0]] == cfg_src)) begin
                        pre_e <= pre_e + {{(EP_W-1){1'b0}}, 1'b1};
                        state <= S_PRE_RD1;
                    end else begin
                        state <= S_PRE_RD3;
                    end
                end

                S_PRE_RD3: begin
                    pre_rev_cap_new <= bank_cap_q[pre_rev[LANE_W-1:0]] + pre_cap;
                    pre_dst_exc_new <= excess_q + {{(EXC_W-CAP_W){1'b0}}, pre_cap};
                    state           <= S_PRE_WR1;
                end

                S_PRE_WR1: begin
                    push_cnt <= push_cnt + 32'd1;
                    state    <= S_PRE_WR2;
                end

                S_PRE_WR2: begin
                    pre_e <= pre_e + {{(EP_W-1){1'b0}}, 1'b1};
                    state <= S_PRE_RD1;
                end

                // -------------------------------------------------------------
                // Backward-BFS Global Relabeling Engine
                //   Phase 0: from T (excluding S)
                //   Phase 1: from S (excluding T)
                // -------------------------------------------------------------
                S_GR_START: begin
                    gr_cnt            <= gr_cnt + 16'd1;
                    relabels_since_gr <= 16'd0;
                    bfs_head          <= {H_W{1'b0}};
                    bfs_tail          <= {{(H_W-1){1'b0}}, 1'b1};
                    gr_v              <= {H_W{1'b0}};
                    gr_v_d1           <= 1'b0;
                    gr_v_addr_d1      <= {V_W{1'b0}};
                    state             <= S_GR_CLEAR;
                end

                S_GR_CLEAR: begin
                    if (gr_v < cfg_n_vert) begin
                        gr_v_d1      <= 1'b1;
                        gr_v_addr_d1 <= gr_v[V_W-1:0];
                        gr_v         <= gr_v + {{(H_W-1){1'b0}}, 1'b1};
                    end else begin
                        gr_v_d1 <= 1'b0;
                        state   <= S_GR_DEQ1;
                    end
                end

                S_GR_DEQ1: begin
                    if (bfs_head == bfs_tail) begin
                        wait_cnt <= V_W[3:0];
                        state    <= S_SELECT_WAIT;
                    end else begin
                        bfs_head <= bfs_head + {{(H_W-1){1'b0}}, 1'b1};
                        state    <= S_GR_DEQ2;
                    end
                end

                S_GR_DEQ2: begin
                    bfs_w <= bfs_q_q;
                    state <= S_GR_DEQ3;
                end

                S_GR_DEQ3: begin
                    scan_ptr   <= row_ptr_q;
                    bfs_next_h <= bank_h_q[0] + {{(H_W-1){1'b0}}, 1'b1};
                    state      <= S_GR_DEQ4;
                end

                S_GR_DEQ4: begin
                    w_row_end <= row_ptr_q;
                    state     <= S_GR_SCAN_ISSUE;
                end

                S_GR_SCAN_ISSUE: begin
                    if (scan_ptr >= w_row_end) begin
                        state <= S_GR_DEQ1;
                    end else begin
                        state <= S_GR_SCAN_ROT;
                    end
                end

                S_GR_SCAN_ROT: begin
                    for (li = 0; li < PAR_LANES; li = li + 1) begin
                        lane_e_tmp      = scan_ptr + li[EP_W-1:0];
                        chunk_dst[li]   <= rot_dst[li];
                        chunk_rnz[li]   <= rot_rnz[li];
                        chunk_valid[li] <= (lane_e_tmp < w_row_end);
                    end
                    state <= S_GR_SCAN_EVAL;
                end

                S_GR_SCAN_EVAL: begin
                    scan_ptr <= scan_ptr + PAR_LANES[EP_W-1:0];
                    if (bfs_disc_w == {PAR_LANES{1'b0}}) begin
                        state <= S_GR_SCAN_ISSUE;
                    end else begin
                        disc_mask <= bfs_disc_w;
                        state     <= S_GR_ENQUEUE;
                    end
                end

                S_GR_ENQUEUE: begin
                    bfs_tail       <= bfs_tail + {{(H_W-1){1'b0}}, 1'b1};
                    next_disc_mask  = disc_mask & ~({{(PAR_LANES-1){1'b0}}, 1'b1} << first_disc_lane);
                    disc_mask      <= next_disc_mask;
                    if (next_disc_mask == {PAR_LANES{1'b0}})
                        state <= S_GR_SCAN_ISSUE;
                end

                // -------------------------------------------------------------
                // Highest-Label Active-Vertex Priority Selection
                // -------------------------------------------------------------
                S_SELECT_WAIT: begin
                    if (wait_cnt != 4'd0) begin
                        wait_cnt <= wait_cnt - 4'd1;
                    end else if (tree_valid) begin
                        cur_u     <= tree_id;
                        cur_u_h   <= tree_h;
                        cur_u_exc <= tree_exc;
                        state     <= S_FETCH_U1;
                    end else if (!phase) begin
                        state <= S_PHASE1_RD;
                    end else begin
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                S_PHASE1_RD: begin
                    state <= S_PHASE1_CHK;
                end

                S_PHASE1_CHK: begin
                    max_flow <= excess_q;
                    if (any_internal_exc) begin
                        phase <= 1'b1;
                        state <= S_GR_START;
                    end else begin
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                // -------------------------------------------------------------
                // Fetch CSR bounds & current-arc pointer for active vertex u
                // -------------------------------------------------------------
                S_FETCH_U1: begin
                    state <= S_FETCH_U2;
                end

                S_FETCH_U2: begin
                    u_row_start <= row_ptr_q;
                    scan_ptr    <= cur_arc_q;
                    state       <= S_FETCH_U3;
                end

                S_FETCH_U3: begin
                    u_row_end       <= row_ptr_q;
                    clean_full_scan <= (scan_ptr == u_row_start);
                    min_nbr_h       <= cfg_n_vert;
                    state           <= S_SCAN_ISSUE;
                end

                // -------------------------------------------------------------
                // 16-Way Parallel Admissible-Arc Scanner & Burst Push Planner
                // -------------------------------------------------------------
                S_SCAN_ISSUE: begin
                    if (scan_ptr >= u_row_end) begin
                        state <= S_END_LIST;
                    end else begin
                        state <= S_SCAN_HREAD;
                    end
                end

                S_SCAN_HREAD: begin
                    for (li = 0; li < PAR_LANES; li = li + 1) begin
                        lane_e_tmp       = scan_ptr + li[EP_W-1:0];
                        chunk_dst[li]    <= rot_dst[li];
                        chunk_rev[li]    <= rot_rev[li];
                        chunk_cap[li]    <= rot_cap[li];
                        chunk_valid[li]  <= (lane_e_tmp < u_row_end);
                        chunk_gapped[li] <= rot_gapped[li];
                    end
                    state <= S_SCAN_EVAL;
                end

                S_SCAN_EVAL: begin
                    for (li = 0; li < PAR_LANES; li = li + 1) begin
                        chunk_eff_h[li] <= eval_eff_h[li];
                        adm_cap_r[li]   <= eval_adm_cap[li];
                        loc_pref_r[li]  <= eval_loc_pref[li];
                    end
                    for (li = 0; li < 4; li = li + 1) begin
                        grp_sum_r[li] <= eval_grp_sum[li];
                        min_q4_r[li]  <= eval_min_q4[li];
                    end
                    state <= S_SCAN_PLAN;
                end

                S_SCAN_PLAN: begin
                    if (chunk_min_h < min_nbr_h)
                        min_nbr_h <= chunk_min_h;

                    for (li = 0; li < PAR_LANES; li = li + 1)
                        plan_delta[li] <= plan_delta_w[li];
                    plan_valid <= plan_valid_w;

                    if (plan_valid_w == {PAR_LANES{1'b0}}) begin
                        scan_ptr <= scan_ptr + PAR_LANES[EP_W-1:0];
                        state    <= S_SCAN_ISSUE;
                    end else begin
                        clean_full_scan <= 1'b0;
                        state           <= S_PUSH_RD;
                    end
                end

                // -------------------------------------------------------------
                // Atomic Push Commit (from 16-lane burst plan)
                // -------------------------------------------------------------
                S_PUSH_RD: begin
                    p_lane_r    <= first_plan_lane;
                    p_e_r       <= scan_ptr + {{(EP_W-LANE_W){1'b0}}, first_plan_lane};
                    p_dst_r     <= chunk_dst[first_plan_lane];
                    p_rev_r     <= chunk_rev[first_plan_lane];
                    p_delta_r   <= plan_delta[first_plan_lane];
                    p_new_cap_r <= chunk_cap[first_plan_lane] - plan_delta[first_plan_lane];
                    p_dst_h_r   <= chunk_eff_h[first_plan_lane];
                    state       <= S_PUSH_WR1;
                end

                S_PUSH_WR1: begin
                    p_new_rev_cap_r <= bank_cap_q[p_rev_r[LANE_W-1:0]] + p_delta_r;
                    cur_u_exc       <= cur_u_exc - {{(EXC_W-CAP_W){1'b0}}, p_delta_r};
                    last_push_e     <= p_e_r;
                    last_push_sat   <= (p_new_cap_r == {CAP_W{1'b0}});
                    push_cnt        <= push_cnt + 32'd1;
                    plan_valid      <= plan_valid & ~({{(PAR_LANES-1){1'b0}}, 1'b1} << p_lane_r);
                    state           <= S_PUSH_WR2;
                end

                S_PUSH_WR2: begin
                    if (cur_u_exc == {EXC_W{1'b0}}) begin
                        wait_cnt <= V_W[3:0];
                        state    <= S_SELECT_WAIT;
                    end else if (plan_valid != {PAR_LANES{1'b0}}) begin
                        state <= S_PUSH_RD;
                    end else begin
                        scan_ptr <= scan_ptr + PAR_LANES[EP_W-1:0];
                        state    <= S_SCAN_ISSUE;
                    end
                end

                // -------------------------------------------------------------
                // End of Adjacency List: Wrap-around clean scan OR Relabel + Gap
                // -------------------------------------------------------------
                S_END_LIST: begin
                    if (!clean_full_scan) begin
                        scan_ptr        <= u_row_start;
                        clean_full_scan <= 1'b1;
                        min_nbr_h       <= cfg_n_vert;
                        state           <= S_SCAN_ISSUE;
                    end else begin
                        relabel_new_h <= (min_nbr_h >= cfg_n_vert) ?
                                         cfg_n_vert :
                                         (min_nbr_h + {{(H_W-1){1'b0}}, 1'b1});
                        state         <= S_GAP_CHK1;
                    end
                end

                S_GAP_CHK1: begin
                    gap_grp_any_r <= gap_grp_any_w;
                    state         <= S_GAP_CHK2;
                end

                S_GAP_CHK2: begin
                    gap_detected <= (cur_u_h != {H_W{1'b0}}) &&
                                    (cur_u_h < cfg_n_vert) &&
                                    !(|gap_grp_any_r);
                    state        <= S_RELABEL_DO;
                end

                S_RELABEL_DO: begin
                    relabel_cnt       <= relabel_cnt + 32'd1;
                    relabels_since_gr <= relabels_since_gr + 16'd1;
                    if (gap_detected)
                        gap_cnt <= gap_cnt + 16'd1;

                    if ((cfg_gr_period != 16'd0) &&
                        ((relabels_since_gr + 16'd1) >= cfg_gr_period)) begin
                        state <= S_GR_START;
                    end else if (gap_detected || (relabel_new_h >= cfg_n_vert)) begin
                        wait_cnt <= V_W[3:0];
                        state    <= S_SELECT_WAIT;
                    end else begin
                        // u was highest-label and its height strictly increased -> keep discharging
                        cur_u_h         <= relabel_new_h;
                        scan_ptr        <= u_row_start;
                        clean_full_scan <= 1'b1;
                        min_nbr_h       <= cfg_n_vert;
                        state           <= S_SCAN_ISSUE;
                    end
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

endmodule
