// Breadth-first search accelerator (Graph500-style kernel) over an on-chip CSR graph.
// - Graph: V vertices, up to E directed edges (store both directions for undirected graphs),
//   CSR row pointers (V+1 entries) and column indices, loaded by the host into BRAM.
// - Level-synchronous BFS with two ping-pong frontier queues in BRAM. Per frontier vertex:
//   read row_ptr[v], row_ptr[v+1]; then stream its edges at one edge per cycle:
//   col_idx[e] -> level[u] check -> if unvisited: level[u] = L+1, parent[u] = v, enqueue u.
//   Back-to-back discoveries of the same u are caught by forwarding the previous write.
// - Outputs per vertex (host read port): BFS level (0xFF = unreachable) and parent (BFS tree).
// - Statistics: number of levels, vertices visited, edges traversed.
// - start: clears level[] (V-cycle sweep), then runs from root; done pulses at the end.
module bfs_engine #(
    parameter int LOGV = 14,          // 16384 vertices
    parameter int LOGE = 17           // 131072 edges
) (
    input  logic            clk,
    input  logic            rst,
    // graph load
    input  logic            ld_we,
    input  logic            ld_sel,         // 0: row_ptr[ld_addr], 1: col_idx[ld_addr]
    input  logic [LOGE-1:0] ld_addr,
    input  logic [LOGE:0]   ld_data,
    // control
    input  logic            start,
    input  logic [LOGV-1:0] root,
    output logic            busy,
    output logic            done,
    // results
    input  logic [LOGV-1:0] res_addr,
    output logic [7:0]      res_level,
    output logic [LOGV-1:0] res_parent,
    output logic [7:0]      num_levels,
    output logic [LOGV:0]   num_visited,
    output logic [LOGE:0]   num_edges
);
    localparam int V = 1 << LOGV;
    localparam int E = 1 << LOGE;
    localparam logic [7:0] UNVIS = 8'hFF;

    // ---------------- memories ----------------
    logic [LOGE:0]   rowptr [0:V];        // V+1 entries, values 0..E
    logic [LOGV-1:0] colidx [E];
    logic [7:0]      level  [V];
    logic [LOGV-1:0] parent [V];
    logic [LOGV-1:0] qmem0  [V];
    logic [LOGV-1:0] qmem1  [V];

    // ---------------- control state ----------------
    typedef enum logic [2:0] {S_IDLE, S_CLEAR, S_ROOT, S_VFETCH, S_VWAIT1, S_VWAIT2, S_RP, S_EDGES} st_t;
    st_t st;
    logic            rp_wait;
    logic [LOGV-1:0] clr_a;
    logic            qsel;                // current queue = qmem[qsel], next = qmem[!qsel]
    logic [LOGV:0]   qhead, qcnt, ncnt;   // read index into current queue, its size, next size
    logic [7:0]      lvl;
    logic [LOGV-1:0] curv;
    logic [LOGE:0]   e_ptr, e_end;
    logic [LOGV-1:0] root_r;

    // memory read ports (registered outputs)
    logic [LOGV-1:0] q_rd_a, q_rd0, q_rd1;
    logic [LOGV:0]   rp_a;   logic [LOGE:0] rp_lo, rp_hi;
    logic [LOGE-1:0] col_a;  logic [LOGV-1:0] col_d;
    logic [7:0]      lv_d;

    // edge pipeline: p1 = col_idx read issued, pc = col_idx data valid (level read issued),
    // p2 = level data valid -> discover (writes level/parent/next queue at the clock edge)
    logic            p1_v, pc_v, p2_v;
    logic [LOGV-1:0] p1_src, pc_src, p2_src, p2_u;
    logic            lw_v;  logic [LOGV-1:0] lw_u;     // previous discovery (forwarding)
    wire             disc = p2_v && lv_d == UNVIS && !(lw_v && lw_u == p2_u);

    // rowptr / colidx: host writes, engine reads
    always_ff @(posedge clk) begin
        if (ld_we && !ld_sel) rowptr[ld_addr[LOGV:0]] <= ld_data;
        if (ld_we &&  ld_sel) colidx[ld_addr] <= ld_data[LOGV-1:0];
        rp_lo <= rowptr[rp_a];
        rp_hi <= rowptr[rp_a + 1'b1];
        col_d <= colidx[col_a];
    end

    // level / parent: clear sweep, root, discoveries; engine read + host read
    logic            lv_we; logic [LOGV-1:0] lv_wa, pa_wd; logic [7:0] lv_wd;
    always_comb begin
        lv_we = disc; lv_wa = p2_u; lv_wd = lvl + 8'd1; pa_wd = p2_src;
        if (st == S_CLEAR) begin lv_we = 1'b1; lv_wa = clr_a; lv_wd = UNVIS; end
        else if (st == S_ROOT) begin lv_we = 1'b1; lv_wa = root_r; lv_wd = 8'd0; pa_wd = root_r; end
    end
    always_ff @(posedge clk) begin
        if (lv_we) level[lv_wa] <= lv_wd;
        if (lv_we) parent[lv_wa] <= pa_wd;
        lv_d       <= level[col_d];
        res_level  <= level[res_addr];
        res_parent <= parent[res_addr];
    end

    // frontier queues: write the next queue, read the current one
    logic            nq_we; logic [LOGV-1:0] nq_wa, nq_wd;
    always_comb begin
        nq_we = disc; nq_wa = ncnt[LOGV-1:0]; nq_wd = p2_u;
        if (st == S_ROOT) begin nq_we = 1'b1; nq_wa = '0; nq_wd = root_r; end
    end
    always_ff @(posedge clk) begin
        if (nq_we &&  qsel) qmem0[nq_wa] <= nq_wd;
        if (nq_we && !qsel) qmem1[nq_wa] <= nq_wd;
        q_rd0 <= qmem0[q_rd_a];
        q_rd1 <= qmem1[q_rd_a];
    end
    wire [LOGV-1:0] q_rd = qsel ? q_rd1 : q_rd0;

    // pipeline registers
    always_ff @(posedge clk) begin
        if (rst) begin pc_v <= 1'b0; p2_v <= 1'b0; lw_v <= 1'b0; end
        else begin
            pc_v <= p1_v;  pc_src <= p1_src;
            p2_v <= pc_v;  p2_src <= pc_src; p2_u <= col_d;
            lw_v <= disc;  lw_u <= p2_u;
        end
    end

    // ---------------- main FSM ----------------
    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; p1_v <= 1'b0; qsel <= 1'b0;
            num_levels <= '0; num_visited <= '0; num_edges <= '0;
        end else begin
            p1_v <= 1'b0;
            if (disc) begin ncnt <= ncnt + 1'b1; num_visited <= num_visited + 1'b1; end
            case (st)
            S_IDLE: if (start) begin
                st <= S_CLEAR; busy <= 1'b1; clr_a <= '0; root_r <= root; qsel <= 1'b1;
            end
            S_CLEAR: begin
                clr_a <= clr_a + 1'b1;
                if (clr_a == LOGV'(V - 1)) st <= S_ROOT;
            end
            S_ROOT: begin                 // level[root] = 0; root written to qmem0, which becomes current
                qsel <= 1'b0; lvl <= 8'd0; qhead <= '0; qcnt <= 1; ncnt <= '0;
                num_visited <= 1; num_edges <= '0; num_levels <= 8'd1;
                st <= S_VFETCH;
            end
            S_VFETCH: begin
                if (qhead != qcnt) begin
                    q_rd_a <= qhead[LOGV-1:0]; qhead <= qhead + 1'b1; st <= S_VWAIT1;
                end else if (!p1_v && !pc_v && !p2_v) begin
                    // level finished and no discoveries in flight
                    if (ncnt == 0 && !disc) begin st <= S_IDLE; busy <= 1'b0; done <= 1'b1; end
                    else if (!disc) begin
                        qsel <= !qsel; qcnt <= ncnt; ncnt <= '0; qhead <= '0;
                        lvl <= lvl + 8'd1; num_levels <= num_levels + 8'd1;
                    end
                end
            end
            S_VWAIT1: st <= S_VWAIT2;     // queue read in flight
            S_VWAIT2: begin curv <= q_rd; rp_a <= {1'b0, q_rd}; st <= S_RP; rp_wait <= 1'b1; end
            S_RP: begin                   // row-pointer read in flight
                rp_wait <= 1'b0;
                if (!rp_wait) begin e_ptr <= rp_lo; e_end <= rp_hi; st <= S_EDGES; end
            end
            S_EDGES: begin
                if (e_ptr == e_end) st <= S_VFETCH;
                else begin
                    col_a <= e_ptr[LOGE-1:0]; p1_v <= 1'b1; p1_src <= curv;
                    e_ptr <= e_ptr + 1'b1; num_edges <= num_edges + 1'b1;
                end
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
