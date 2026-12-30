// -----------------------------------------------------------------------------
// surface_code_uf.v
// Distributed 2D-Mesh Quantum Surface-Code Union-Find (Delfosse-Nickerson)
// Syndrome Decoder with Kruskal-Invariant Spanning-Forest Maintenance and
// Parallel Leaf Peeling.
//
// Default geometry: Distance D = 21 planar surface code
//   - R = D = 21 rows x C = D-1 = 20 cols = 420 interior X-syndrome vertices
//   - Horizontal data-qubit edges: D x D = 441 (col 0 = Left Rough Boundary,
//     col D-1 = Right Rough Boundary, cols 1..D-2 = interior)
//   - Vertical data-qubit edges: (D-1) x (D-1) = 400 (interior only;
//     top & bottom are Smooth Boundaries)
//   - Total data qubits: D^2 + (D-1)^2 = 841
// -----------------------------------------------------------------------------

module uf_prio4 #(
    parameter W = 22
) (
    input  wire [3:0]       in_valid,
    input  wire [4*W-1:0]   in_data,
    output wire             out_valid,
    output wire [1:0]       out_idx,
    output wire [W-1:0]     out_data
);
    assign out_valid = |in_valid;
    assign out_idx   = in_valid[0] ? 2'd0 :
                       in_valid[1] ? 2'd1 :
                       in_valid[2] ? 2'd2 :
                       in_valid[3] ? 2'd3 : 2'd0;
    assign out_data  = in_valid[0] ? in_data[0*W +: W] :
                       in_valid[1] ? in_data[1*W +: W] :
                       in_valid[2] ? in_data[2*W +: W] :
                       in_valid[3] ? in_data[3*W +: W] : {W{1'b0}};
endmodule

module uf_prio6 #(
    parameter W = 22
) (
    input  wire [5:0]       in_valid,
    input  wire [6*W-1:0]   in_data,
    output wire             out_valid,
    output wire [2:0]       out_idx,
    output wire [W-1:0]     out_data
);
    assign out_valid = |in_valid;
    assign out_idx   = in_valid[0] ? 3'd0 :
                       in_valid[1] ? 3'd1 :
                       in_valid[2] ? 3'd2 :
                       in_valid[3] ? 3'd3 :
                       in_valid[4] ? 3'd4 :
                       in_valid[5] ? 3'd5 : 3'd0;
    assign out_data  = in_valid[0] ? in_data[0*W +: W] :
                       in_valid[1] ? in_data[1*W +: W] :
                       in_valid[2] ? in_data[2*W +: W] :
                       in_valid[3] ? in_data[3*W +: W] :
                       in_valid[4] ? in_data[4*W +: W] :
                       in_valid[5] ? in_data[5*W +: W] : {W{1'b0}};
endmodule

module uf_row_prio #(
    parameter COLS  = 21,
    parameter ROW_W = 5,
    parameter PAY_W = 22
) (
    input  wire [COLS-1:0]        in_valid,
    input  wire [COLS*PAY_W-1:0]  in_pay,
    output wire                   out_valid,
    output wire [ROW_W-1:0]       out_col,
    output wire [PAY_W-1:0]       out_pay
);
    // Pad up to 24 lanes -> 4 groups of 6 -> 1 group of 4
    localparam PAD = 24 - COLS;
    wire [23:0]        v_pad;
    wire [24*PAY_W-1:0] d_pad;

    generate
        if (PAD > 0) begin : gen_pad
            assign v_pad = {{PAD{1'b0}}, in_valid};
            assign d_pad = {{(PAD*PAY_W){1'b0}}, in_pay};
        end else begin : gen_nopad
            assign v_pad = in_valid[23:0];
            assign d_pad = in_pay[24*PAY_W-1:0];
        end
    endgenerate

    localparam SUB_W = 3 + PAY_W;
    wire [3:0]         sub_valid;
    wire [4*SUB_W-1:0] sub_pack;

    genvar k;
    generate
        for (k = 0; k < 4; k = k + 1) begin : gen_sub
            wire [2:0]       idx_k;
            wire [PAY_W-1:0] pay_k;
            uf_prio6 #(.W(PAY_W)) u_p6 (
                .in_valid (v_pad[k*6 +: 6]),
                .in_data  (d_pad[k*6*PAY_W +: 6*PAY_W]),
                .out_valid(sub_valid[k]),
                .out_idx  (idx_k),
                .out_data (pay_k)
            );
            assign sub_pack[k*SUB_W +: SUB_W] = {idx_k, pay_k};
        end
    endgenerate

    wire [1:0]       grp_idx;
    wire [SUB_W-1:0] win_pack;
    uf_prio4 #(.W(SUB_W)) u_p4 (
        .in_valid (sub_valid),
        .in_data  (sub_pack),
        .out_valid(out_valid),
        .out_idx  (grp_idx),
        .out_data (win_pack)
    );

    wire [2:0] win_sub_idx = win_pack[SUB_W-1:PAY_W];
    // col = grp_idx * 6 + win_sub_idx = (grp_idx << 2) + (grp_idx << 1) + win_sub_idx
    wire [4:0] col_full = {1'b0, grp_idx, 2'b00} + {2'b00, grp_idx, 1'b0} + {2'b00, win_sub_idx};
    assign out_col = col_full[ROW_W-1:0];
    assign out_pay = win_pack[PAY_W-1:0];
endmodule

module uf_spu #(
    parameter ID_W = 9,
    parameter [ID_W-1:0] LOCAL_ID = 0
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire            syn_load_en,
    input  wire            syn_load_bit,
    input  wire            cmd_init,
    input  wire            cmd_admit,
    input  wire [ID_W-1:0] admit_new_root,
    input  wire [ID_W-1:0] admit_old_root,
    input  wire            admit_new_parity,
    input  wire            admit_new_bdy,
    input  wire            cmd_prop,
    input  wire            cmd_peel_init,
    input  wire            cmd_peel_step,

    // 4-neighbor spanning-tree propagation links
    input  wire            tree_n,
    input  wire            tree_s,
    input  wire            tree_w,
    input  wire            tree_e,
    input  wire            nb_sync_n,
    input  wire            nb_sync_s,
    input  wire            nb_sync_w,
    input  wire            nb_sync_e,
    input  wire [ID_W-1:0] nb_root_n,
    input  wire [ID_W-1:0] nb_root_s,
    input  wire [ID_W-1:0] nb_root_w,
    input  wire [ID_W-1:0] nb_root_e,
    input  wire            nb_par_n,
    input  wire            nb_par_s,
    input  wire            nb_par_w,
    input  wire            nb_par_e,
    input  wire            nb_bdy_n,
    input  wire            nb_bdy_s,
    input  wire            nb_bdy_w,
    input  wire            nb_bdy_e,

    // 4-neighbor peeling & residual-syndrome links
    input  wire            alive_n,
    input  wire            alive_s,
    input  wire            alive_w,
    input  wire            alive_e,
    input  wire            peel_out_n,
    input  wire            peel_out_s,
    input  wire            peel_out_w,
    input  wire            peel_out_e,
    input  wire            peel_in_n,
    input  wire            peel_in_s,
    input  wire            peel_in_w,
    input  wire            peel_in_e,
    input  wire            corr_n,
    input  wire            corr_s,
    input  wire            corr_w,
    input  wire            corr_e,

    output reg  [ID_W-1:0] root_id,
    output reg             cluster_parity,
    output reg             cluster_bdy,
    output reg             prop_synced,
    output wire            active,
    output wire            is_leaf,
    output reg             peel_defect,
    output wire            syn_ok
);
    reg orig_syn;

    assign active = cluster_parity & ~cluster_bdy;

    wire [2:0] deg = {2'b00, alive_n} + {2'b00, alive_s}
                   + {2'b00, alive_w} + {2'b00, alive_e};
    assign is_leaf = (deg == 3'd1);

    assign syn_ok  = ~(orig_syn ^ corr_n ^ corr_s ^ corr_w ^ corr_e);

    wire any_peel_out = peel_out_n | peel_out_s | peel_out_w | peel_out_e;
    wire hit_new_root = (LOCAL_ID == admit_new_root);
    wire in_merge_set = (root_id == admit_new_root) | (root_id == admit_old_root);

    wire take_n = tree_n & nb_sync_n;
    wire take_s = tree_s & nb_sync_s;
    wire take_w = tree_w & nb_sync_w;
    wire take_e = tree_e & nb_sync_e;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            orig_syn       <= 1'b0;
            root_id        <= LOCAL_ID;
            cluster_parity <= 1'b0;
            cluster_bdy    <= 1'b0;
            prop_synced    <= 1'b1;
            peel_defect    <= 1'b0;
        end else begin
            if (syn_load_en) begin
                orig_syn <= syn_load_bit;
            end

            if (cmd_init) begin
                root_id        <= LOCAL_ID;
                cluster_parity <= orig_syn;
                cluster_bdy    <= 1'b0;
                prop_synced    <= 1'b1;
                peel_defect    <= orig_syn;
            end else if (cmd_admit) begin
                if (hit_new_root) begin
                    root_id        <= admit_new_root;
                    cluster_parity <= admit_new_parity;
                    cluster_bdy    <= admit_new_bdy;
                    prop_synced    <= 1'b1;
                end else if (in_merge_set) begin
                    prop_synced    <= 1'b0;
                end
            end else if (cmd_prop) begin
                if (!prop_synced) begin
                    if (take_n) begin
                        root_id        <= nb_root_n;
                        cluster_parity <= nb_par_n;
                        cluster_bdy    <= nb_bdy_n;
                        prop_synced    <= 1'b1;
                    end else if (take_s) begin
                        root_id        <= nb_root_s;
                        cluster_parity <= nb_par_s;
                        cluster_bdy    <= nb_bdy_s;
                        prop_synced    <= 1'b1;
                    end else if (take_w) begin
                        root_id        <= nb_root_w;
                        cluster_parity <= nb_par_w;
                        cluster_bdy    <= nb_bdy_w;
                        prop_synced    <= 1'b1;
                    end else if (take_e) begin
                        root_id        <= nb_root_e;
                        cluster_parity <= nb_par_e;
                        cluster_bdy    <= nb_bdy_e;
                        prop_synced    <= 1'b1;
                    end
                end
            end

            if (cmd_peel_init) begin
                peel_defect <= orig_syn;
            end else if (cmd_peel_step) begin
                if (any_peel_out) begin
                    peel_defect <= 1'b0;
                end else begin
                    peel_defect <= peel_defect ^ peel_in_n ^ peel_in_s ^ peel_in_w ^ peel_in_e;
                end
            end
        end
    end
endmodule

module uf_edge_int #(
    parameter ID_W = 9
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire            cmd_init,
    input  wire            cmd_grow,
    input  wire            admit_this,
    input  wire            cmd_peel_init,
    input  wire            cmd_peel_step,

    // Endpoint A (lower node ID: West or North)
    input  wire            act_a,
    input  wire [ID_W-1:0] root_a,
    input  wire            bdy_a,
    input  wire            leaf_a,
    input  wire            pdef_a,

    // Endpoint B (higher node ID: East or South)
    input  wire            act_b,
    input  wire [ID_W-1:0] root_b,
    input  wire            bdy_b,
    input  wire            leaf_b,
    input  wire            pdef_b,

    output reg             in_tree,
    output reg             peel_alive,
    output reg             corr,
    output wire            elig,
    output wire            peel_a_out,
    output wire            peel_b_out,
    output wire            peel_to_a,
    output wire            peel_to_b
);
    reg [1:0] growth;

    wire [1:0] inc  = {1'b0, act_a} + {1'b0, act_b};
    wire [2:0] gsum = {1'b0, growth} + {1'b0, inc};

    // Kruskal cycle-free + at-most-one-boundary-per-tree condition
    assign elig = (growth == 2'd2) && !in_tree && (root_a != root_b) && !(bdy_a && bdy_b);

    // Deterministic tie-break on isolated 2-node tree: higher-ID endpoint B peels
    assign peel_a_out = peel_alive && leaf_a && !leaf_b;
    assign peel_b_out = peel_alive && leaf_b;
    assign peel_to_a  = peel_b_out && pdef_b;
    assign peel_to_b  = peel_a_out && pdef_a;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            growth     <= 2'd0;
            in_tree    <= 1'b0;
            peel_alive <= 1'b0;
            corr       <= 1'b0;
        end else if (cmd_init) begin
            growth     <= 2'd0;
            in_tree    <= 1'b0;
            peel_alive <= 1'b0;
            corr       <= 1'b0;
        end else begin
            if (cmd_grow) begin
                growth <= (gsum >= 3'd2) ? 2'd2 : gsum[1:0];
            end
            if (admit_this) begin
                in_tree <= 1'b1;
            end
            if (cmd_peel_init) begin
                peel_alive <= in_tree;
            end else if (cmd_peel_step && (peel_a_out || peel_b_out)) begin
                peel_alive <= 1'b0;
            end
            if (cmd_peel_step) begin
                if (peel_a_out) begin
                    corr <= pdef_a;
                end else if (peel_b_out) begin
                    corr <= pdef_b;
                end
            end
        end
    end
endmodule

module uf_edge_bdy (
    input  wire clk,
    input  wire rst_n,
    input  wire cmd_init,
    input  wire cmd_grow,
    input  wire admit_this,
    input  wire cmd_peel_init,
    input  wire cmd_peel_step,

    // Interior endpoint U connected to Left or Right Rough Boundary
    input  wire act_u,
    input  wire bdy_u,
    input  wire leaf_u,
    input  wire pdef_u,

    output reg  in_tree,
    output reg  peel_alive,
    output reg  corr,
    output wire elig,
    output wire peel_u_out
);
    reg [1:0] growth;

    assign elig       = (growth == 2'd2) && !in_tree && !bdy_u;
    assign peel_u_out = peel_alive && leaf_u;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            growth     <= 2'd0;
            in_tree    <= 1'b0;
            peel_alive <= 1'b0;
            corr       <= 1'b0;
        end else if (cmd_init) begin
            growth     <= 2'd0;
            in_tree    <= 1'b0;
            peel_alive <= 1'b0;
            corr       <= 1'b0;
        end else begin
            if (cmd_grow && act_u && (growth != 2'd2)) begin
                growth <= growth + 2'd1;
            end
            if (admit_this) begin
                in_tree <= 1'b1;
            end
            if (cmd_peel_init) begin
                peel_alive <= in_tree;
            end else if (cmd_peel_step && peel_u_out) begin
                peel_alive <= 1'b0;
            end
            if (cmd_peel_step && peel_u_out) begin
                corr <= pdef_u;
            end
        end
    end
endmodule

module surface_code_uf #(
    parameter D     = 21,
    parameter ROW_W = 5,
    parameter ID_W  = 9
) (
    input  wire             clk,
    input  wire             rst_n,

    // Narrow row-wise syndrome load interface (D rows x (D-1) bits)
    input  wire             syn_we,
    input  wire [ROW_W-1:0] syn_row,
    input  wire [D-2:0]     syn_wdata,

    // Decode control & telemetry
    input  wire             start,
    output reg              done,
    output reg              syndrome_clean,
    output reg              logical_flip,
    output reg  [7:0]       grow_rounds,
    output reg  [9:0]       merges_done,
    output reg  [7:0]       peel_cycles,

    // Correction readout (corr_is_v=0: D rows x D bits; corr_is_v=1: (D-1) rows x (D-1) bits)
    input  wire             corr_is_v,
    input  wire [ROW_W-1:0] corr_row,
    output reg  [D-1:0]     corr_rdata
);
    localparam R      = D;
    localparam C      = D - 1;
    localparam N_V    = R * C;
    localparam N_H    = D * D;
    localparam N_VE   = (D - 1) * (D - 1);
    localparam N_ROWS = 2 * D - 1;
    localparam PAY_W  = 2 * ID_W + 4;
    // Stage-2 packet: {is_v (1), row (ROW_W), col (ROW_W), pay (PAY_W)}
    localparam S2_W   = 1 + 2 * ROW_W + PAY_W;

    // FSM states
    localparam [3:0] ST_IDLE         = 4'd0;
    localparam [3:0] ST_INIT         = 4'd1;
    localparam [3:0] ST_CHECK_ACTIVE = 4'd2;
    localparam [3:0] ST_GROW         = 4'd3;
    localparam [3:0] ST_SCAN_0       = 4'd4;
    localparam [3:0] ST_SCAN_1       = 4'd5;
    localparam [3:0] ST_SCAN_2       = 4'd6;
    localparam [3:0] ST_MERGE_ADMIT  = 4'd7;
    localparam [3:0] ST_MERGE_PROP   = 4'd8;
    localparam [3:0] ST_PEEL_INIT    = 4'd9;
    localparam [3:0] ST_PEEL         = 4'd10;
    localparam [3:0] ST_VERIFY       = 4'd11;

    reg [3:0] state;

    // Registered Stage-3 Kruskal admission payload
    reg             admit_valid;
    reg             admit_is_v;
    reg [ROW_W-1:0] admit_row;
    reg [ROW_W-1:0] admit_col;
    reg [ID_W-1:0]  admit_new_root;
    reg [ID_W-1:0]  admit_old_root;
    reg             admit_new_parity;
    reg             admit_new_bdy;

    // Phase command signals
    wire cmd_init      = (state == ST_INIT);
    wire cmd_grow      = (state == ST_GROW);
    wire cmd_admit     = (state == ST_MERGE_ADMIT) && admit_valid;
    wire cmd_prop      = (state == ST_MERGE_PROP);
    wire cmd_peel_init = (state == ST_PEEL_INIT);
    wire cmd_peel_step = (state == ST_PEEL);

    // -------------------------------------------------------------------------
    // Flat mesh interconnect buses (Verilog-2005 clean)
    // -------------------------------------------------------------------------
    wire [N_V*ID_W-1:0] spu_root;
    wire [N_V-1:0]      spu_par;
    wire [N_V-1:0]      spu_bdy;
    wire [N_V-1:0]      spu_sync;
    wire [N_V-1:0]      spu_active;
    wire [N_V-1:0]      spu_leaf;
    wire [N_V-1:0]      spu_pdef;
    wire [N_V-1:0]      spu_syn_ok;

    // Horizontal edges: r in [0..D-1], c in [0..D-1], index = r*D + c
    wire [N_H-1:0]        h_tree;
    wire [N_H-1:0]        h_alive;
    wire [N_H-1:0]        h_corr;
    wire [N_H-1:0]        h_elig;
    wire [N_H-1:0]        h_peel_a_out; // peeled by West interior node (c > 0)
    wire [N_H-1:0]        h_peel_b_out; // peeled by East interior node (c < D-1)
    wire [N_H-1:0]        h_peel_to_a;
    wire [N_H-1:0]        h_peel_to_b;
    wire [N_H*PAY_W-1:0]  h_pay;

    // Vertical edges: r in [0..D-2], c in [0..D-2], index = r*C + c
    wire [N_VE-1:0]       v_tree;
    wire [N_VE-1:0]       v_alive;
    wire [N_VE-1:0]       v_corr;
    wire [N_VE-1:0]       v_elig;
    wire [N_VE-1:0]       v_peel_a_out; // peeled by North node (r, c)
    wire [N_VE-1:0]       v_peel_b_out; // peeled by South node (r+1, c)
    wire [N_VE-1:0]       v_peel_to_a;
    wire [N_VE-1:0]       v_peel_to_b;
    wire [N_VE*PAY_W-1:0] v_pay;

    // -------------------------------------------------------------------------
    // 2D Grid of R x C = 420 Syndrome Processing Units (SPUs)
    // -------------------------------------------------------------------------
    genvar r, c;
    generate
        for (r = 0; r < R; r = r + 1) begin : gen_spu_r
            localparam [ROW_W-1:0] R_IDX = r;
            wire row_we = syn_we && (syn_row == R_IDX);
            for (c = 0; c < C; c = c + 1) begin : gen_spu_c
                localparam integer U   = r * C + c;
                localparam [ID_W-1:0] U_ID = r * C + c;
                localparam integer HEW = r * D + c;
                localparam integer HEE = r * D + c + 1;
                localparam integer VEN = (r > 0) ? ((r - 1) * C + c) : 0;
                localparam integer VES = (r < R - 1) ? (r * C + c) : 0;
                localparam integer UN  = (r > 0) ? ((r - 1) * C + c) : 0;
                localparam integer US  = (r < R - 1) ? ((r + 1) * C + c) : 0;
                localparam integer UW  = (c > 0) ? (r * C + c - 1) : 0;
                localparam integer UE  = (c < C - 1) ? (r * C + c + 1) : 0;

                wire w_tree_n = (r > 0)     ? v_tree[VEN]  : 1'b0;
                wire w_tree_s = (r < R - 1) ? v_tree[VES]  : 1'b0;
                wire w_tree_w = (c > 0)     ? h_tree[HEW]  : 1'b0;
                wire w_tree_e = (c < C - 1) ? h_tree[HEE]  : 1'b0;

                wire            w_nsync_n = (r > 0)     ? spu_sync[UN] : 1'b0;
                wire            w_nsync_s = (r < R - 1) ? spu_sync[US] : 1'b0;
                wire            w_nsync_w = (c > 0)     ? spu_sync[UW] : 1'b0;
                wire            w_nsync_e = (c < C - 1) ? spu_sync[UE] : 1'b0;

                wire [ID_W-1:0] w_nroot_n = (r > 0)     ? spu_root[UN*ID_W +: ID_W] : {ID_W{1'b0}};
                wire [ID_W-1:0] w_nroot_s = (r < R - 1) ? spu_root[US*ID_W +: ID_W] : {ID_W{1'b0}};
                wire [ID_W-1:0] w_nroot_w = (c > 0)     ? spu_root[UW*ID_W +: ID_W] : {ID_W{1'b0}};
                wire [ID_W-1:0] w_nroot_e = (c < C - 1) ? spu_root[UE*ID_W +: ID_W] : {ID_W{1'b0}};

                wire w_npar_n = (r > 0)     ? spu_par[UN] : 1'b0;
                wire w_npar_s = (r < R - 1) ? spu_par[US] : 1'b0;
                wire w_npar_w = (c > 0)     ? spu_par[UW] : 1'b0;
                wire w_npar_e = (c < C - 1) ? spu_par[UE] : 1'b0;

                wire w_nbdy_n = (r > 0)     ? spu_bdy[UN] : 1'b0;
                wire w_nbdy_s = (r < R - 1) ? spu_bdy[US] : 1'b0;
                wire w_nbdy_w = (c > 0)     ? spu_bdy[UW] : 1'b0;
                wire w_nbdy_e = (c < C - 1) ? spu_bdy[UE] : 1'b0;

                wire w_alive_n = (r > 0)     ? v_alive[VEN] : 1'b0;
                wire w_alive_s = (r < R - 1) ? v_alive[VES] : 1'b0;
                wire w_alive_w = h_alive[HEW];
                wire w_alive_e = h_alive[HEE];

                wire w_pout_n = (r > 0)     ? v_peel_b_out[VEN] : 1'b0;
                wire w_pout_s = (r < R - 1) ? v_peel_a_out[VES] : 1'b0;
                wire w_pout_w = h_peel_b_out[HEW];
                wire w_pout_e = h_peel_a_out[HEE];

                wire w_pin_n  = (r > 0)     ? v_peel_to_b[VEN]  : 1'b0;
                wire w_pin_s  = (r < R - 1) ? v_peel_to_a[VES]  : 1'b0;
                wire w_pin_w  = h_peel_to_b[HEW];
                wire w_pin_e  = h_peel_to_a[HEE];

                wire w_corr_n = (r > 0)     ? v_corr[VEN] : 1'b0;
                wire w_corr_s = (r < R - 1) ? v_corr[VES] : 1'b0;
                wire w_corr_w = h_corr[HEW];
                wire w_corr_e = h_corr[HEE];

                uf_spu #(
                    .ID_W    (ID_W),
                    .LOCAL_ID(U_ID)
                ) u_spu (
                    .clk             (clk),
                    .rst_n           (rst_n),
                    .syn_load_en     (row_we),
                    .syn_load_bit    (syn_wdata[c]),
                    .cmd_init        (cmd_init),
                    .cmd_admit       (cmd_admit),
                    .admit_new_root  (admit_new_root),
                    .admit_old_root  (admit_old_root),
                    .admit_new_parity(admit_new_parity),
                    .admit_new_bdy   (admit_new_bdy),
                    .cmd_prop        (cmd_prop),
                    .cmd_peel_init   (cmd_peel_init),
                    .cmd_peel_step   (cmd_peel_step),
                    .tree_n          (w_tree_n),
                    .tree_s          (w_tree_s),
                    .tree_w          (w_tree_w),
                    .tree_e          (w_tree_e),
                    .nb_sync_n       (w_nsync_n),
                    .nb_sync_s       (w_nsync_s),
                    .nb_sync_w       (w_nsync_w),
                    .nb_sync_e       (w_nsync_e),
                    .nb_root_n       (w_nroot_n),
                    .nb_root_s       (w_nroot_s),
                    .nb_root_w       (w_nroot_w),
                    .nb_root_e       (w_nroot_e),
                    .nb_par_n        (w_npar_n),
                    .nb_par_s        (w_npar_s),
                    .nb_par_w        (w_npar_w),
                    .nb_par_e        (w_npar_e),
                    .nb_bdy_n        (w_nbdy_n),
                    .nb_bdy_s        (w_nbdy_s),
                    .nb_bdy_w        (w_nbdy_w),
                    .nb_bdy_e        (w_nbdy_e),
                    .alive_n         (w_alive_n),
                    .alive_s         (w_alive_s),
                    .alive_w         (w_alive_w),
                    .alive_e         (w_alive_e),
                    .peel_out_n      (w_pout_n),
                    .peel_out_s      (w_pout_s),
                    .peel_out_w      (w_pout_w),
                    .peel_out_e      (w_pout_e),
                    .peel_in_n       (w_pin_n),
                    .peel_in_s       (w_pin_s),
                    .peel_in_w       (w_pin_w),
                    .peel_in_e       (w_pin_e),
                    .corr_n          (w_corr_n),
                    .corr_s          (w_corr_s),
                    .corr_w          (w_corr_w),
                    .corr_e          (w_corr_e),
                    .root_id         (spu_root[U*ID_W +: ID_W]),
                    .cluster_parity  (spu_par[U]),
                    .cluster_bdy     (spu_bdy[U]),
                    .prop_synced     (spu_sync[U]),
                    .active          (spu_active[U]),
                    .is_leaf         (spu_leaf[U]),
                    .peel_defect     (spu_pdef[U]),
                    .syn_ok          (spu_syn_ok[U])
                );
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Horizontal Data-Qubit Edge Units (D x D = 441)
    //   c = 0     : Left Rough Boundary -- (r, 0)
    //   1..D-2    : Interior (r, c-1)   -- (r, c)
    //   c = D-1   : (r, D-2)            -- Right Rough Boundary
    // -------------------------------------------------------------------------
    generate
        for (r = 0; r < D; r = r + 1) begin : gen_he_r
            localparam [ROW_W-1:0] R_IDX = r;
            for (c = 0; c < D; c = c + 1) begin : gen_he_c
                localparam integer HE = r * D + c;
                localparam [ROW_W-1:0] C_IDX = c;
                wire admit_he = cmd_admit && !admit_is_v
                                && (admit_row == R_IDX)
                                && (admit_col == C_IDX);

                if (c == 0) begin : gen_lbdy
                    localparam integer U = r * C;
                    wire pu_out;
                    uf_edge_bdy u_he_l (
                        .clk          (clk),
                        .rst_n        (rst_n),
                        .cmd_init     (cmd_init),
                        .cmd_grow     (cmd_grow),
                        .admit_this   (admit_he),
                        .cmd_peel_init(cmd_peel_init),
                        .cmd_peel_step(cmd_peel_step),
                        .act_u        (spu_active[U]),
                        .bdy_u        (spu_bdy[U]),
                        .leaf_u       (spu_leaf[U]),
                        .pdef_u       (spu_pdef[U]),
                        .in_tree      (h_tree[HE]),
                        .peel_alive   (h_alive[HE]),
                        .corr         (h_corr[HE]),
                        .elig         (h_elig[HE]),
                        .peel_u_out   (pu_out)
                    );
                    // Endpoint U is East of this boundary edge -> drives h_peel_b_out
                    assign h_peel_a_out[HE] = 1'b0;
                    assign h_peel_b_out[HE] = pu_out;
                    assign h_peel_to_a[HE]  = 1'b0;
                    assign h_peel_to_b[HE]  = 1'b0;
                    assign h_pay[HE*PAY_W +: PAY_W] = {
                        spu_root[U*ID_W +: ID_W],
                        spu_root[U*ID_W +: ID_W],
                        spu_par[U], 1'b0,
                        spu_bdy[U], 1'b1
                    };
                end else if (c == D - 1) begin : gen_rbdy
                    localparam integer U = r * C + (C - 1);
                    wire pu_out;
                    uf_edge_bdy u_he_r (
                        .clk          (clk),
                        .rst_n        (rst_n),
                        .cmd_init     (cmd_init),
                        .cmd_grow     (cmd_grow),
                        .admit_this   (admit_he),
                        .cmd_peel_init(cmd_peel_init),
                        .cmd_peel_step(cmd_peel_step),
                        .act_u        (spu_active[U]),
                        .bdy_u        (spu_bdy[U]),
                        .leaf_u       (spu_leaf[U]),
                        .pdef_u       (spu_pdef[U]),
                        .in_tree      (h_tree[HE]),
                        .peel_alive   (h_alive[HE]),
                        .corr         (h_corr[HE]),
                        .elig         (h_elig[HE]),
                        .peel_u_out   (pu_out)
                    );
                    // Endpoint U is West of this boundary edge -> drives h_peel_a_out
                    assign h_peel_a_out[HE] = pu_out;
                    assign h_peel_b_out[HE] = 1'b0;
                    assign h_peel_to_a[HE]  = 1'b0;
                    assign h_peel_to_b[HE]  = 1'b0;
                    assign h_pay[HE*PAY_W +: PAY_W] = {
                        spu_root[U*ID_W +: ID_W],
                        spu_root[U*ID_W +: ID_W],
                        spu_par[U], 1'b0,
                        spu_bdy[U], 1'b1
                    };
                end else begin : gen_hint
                    localparam integer UA = r * C + (c - 1);
                    localparam integer UB = r * C + c;
                    uf_edge_int #(.ID_W(ID_W)) u_he_i (
                        .clk          (clk),
                        .rst_n        (rst_n),
                        .cmd_init     (cmd_init),
                        .cmd_grow     (cmd_grow),
                        .admit_this   (admit_he),
                        .cmd_peel_init(cmd_peel_init),
                        .cmd_peel_step(cmd_peel_step),
                        .act_a        (spu_active[UA]),
                        .root_a       (spu_root[UA*ID_W +: ID_W]),
                        .bdy_a        (spu_bdy[UA]),
                        .leaf_a       (spu_leaf[UA]),
                        .pdef_a       (spu_pdef[UA]),
                        .act_b        (spu_active[UB]),
                        .root_b       (spu_root[UB*ID_W +: ID_W]),
                        .bdy_b        (spu_bdy[UB]),
                        .leaf_b       (spu_leaf[UB]),
                        .pdef_b       (spu_pdef[UB]),
                        .in_tree      (h_tree[HE]),
                        .peel_alive   (h_alive[HE]),
                        .corr         (h_corr[HE]),
                        .elig         (h_elig[HE]),
                        .peel_a_out   (h_peel_a_out[HE]),
                        .peel_b_out   (h_peel_b_out[HE]),
                        .peel_to_a    (h_peel_to_a[HE]),
                        .peel_to_b    (h_peel_to_b[HE])
                    );
                    assign h_pay[HE*PAY_W +: PAY_W] = {
                        spu_root[UA*ID_W +: ID_W],
                        spu_root[UB*ID_W +: ID_W],
                        spu_par[UA], spu_par[UB],
                        spu_bdy[UA], spu_bdy[UB]
                    };
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Vertical Data-Qubit Edge Units ((D-1) x (D-1) = 400, all interior)
    // -------------------------------------------------------------------------
    generate
        for (r = 0; r < D - 1; r = r + 1) begin : gen_ve_r
            localparam [ROW_W-1:0] R_IDX = r;
            for (c = 0; c < D - 1; c = c + 1) begin : gen_ve_c
                localparam integer VE = r * C + c;
                localparam integer UA = r * C + c;
                localparam integer UB = (r + 1) * C + c;
                localparam [ROW_W-1:0] C_IDX = c;
                wire admit_ve = cmd_admit && admit_is_v
                                && (admit_row == R_IDX)
                                && (admit_col == C_IDX);

                uf_edge_int #(.ID_W(ID_W)) u_ve_i (
                    .clk          (clk),
                    .rst_n        (rst_n),
                    .cmd_init     (cmd_init),
                    .cmd_grow     (cmd_grow),
                    .admit_this   (admit_ve),
                    .cmd_peel_init(cmd_peel_init),
                    .cmd_peel_step(cmd_peel_step),
                    .act_a        (spu_active[UA]),
                    .root_a       (spu_root[UA*ID_W +: ID_W]),
                    .bdy_a        (spu_bdy[UA]),
                    .leaf_a       (spu_leaf[UA]),
                    .pdef_a       (spu_pdef[UA]),
                    .act_b        (spu_active[UB]),
                    .root_b       (spu_root[UB*ID_W +: ID_W]),
                    .bdy_b        (spu_bdy[UB]),
                    .leaf_b       (spu_leaf[UB]),
                    .pdef_b       (spu_pdef[UB]),
                    .in_tree      (v_tree[VE]),
                    .peel_alive   (v_alive[VE]),
                    .corr         (v_corr[VE]),
                    .elig         (v_elig[VE]),
                    .peel_a_out   (v_peel_a_out[VE]),
                    .peel_b_out   (v_peel_b_out[VE]),
                    .peel_to_a    (v_peel_to_a[VE]),
                    .peel_to_b    (v_peel_to_b[VE])
                );
                assign v_pay[VE*PAY_W +: PAY_W] = {
                    spu_root[UA*ID_W +: ID_W],
                    spu_root[UB*ID_W +: ID_W],
                    spu_par[UA], spu_par[UB],
                    spu_bdy[UA], spu_bdy[UB]
                };
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3-Stage Pipelined Kruskal Eligible-Edge Reduction Tree
    //   Stage 1: 41 row priority selectors (21 H-rows + 20 V-rows) -> s1_reg
    //   Stage 2: 8 x 6-way super-group selectors (48 padded slots) -> s2_reg
    //   Stage 3: 8 -> 1 final selector + root_min/max comparator   -> admit_reg
    // -------------------------------------------------------------------------
    wire [N_ROWS-1:0]       s1_valid_c;
    wire [N_ROWS*S2_W-1:0]  s1_pkt_c;

    reg  [N_ROWS-1:0]       s1_valid_q;
    reg  [N_ROWS*S2_W-1:0]  s1_pkt_q;

    genvar g;
    generate
        // Horizontal rows: 0 .. D-1
        for (g = 0; g < D; g = g + 1) begin : gen_s1_h
            localparam [ROW_W-1:0] G_IDX = g;
            wire [ROW_W-1:0] col_g;
            wire [PAY_W-1:0] pay_g;
            uf_row_prio #(
                .COLS (D),
                .ROW_W(ROW_W),
                .PAY_W(PAY_W)
            ) u_rp_h (
                .in_valid (h_elig[g*D +: D]),
                .in_pay   (h_pay[g*D*PAY_W +: D*PAY_W]),
                .out_valid(s1_valid_c[g]),
                .out_col  (col_g),
                .out_pay  (pay_g)
            );
            assign s1_pkt_c[g*S2_W +: S2_W] = {1'b0, G_IDX, col_g, pay_g};
        end

        // Vertical rows: D .. 2*D-2
        for (g = 0; g < D - 1; g = g + 1) begin : gen_s1_v
            localparam integer IDX = D + g;
            localparam [ROW_W-1:0] G_IDX = g;
            wire [ROW_W-1:0] col_g;
            wire [PAY_W-1:0] pay_g;
            uf_row_prio #(
                .COLS (C),
                .ROW_W(ROW_W),
                .PAY_W(PAY_W)
            ) u_rp_v (
                .in_valid (v_elig[g*C +: C]),
                .in_pay   (v_pay[g*C*PAY_W +: C*PAY_W]),
                .out_valid(s1_valid_c[IDX]),
                .out_col  (col_g),
                .out_pay  (pay_g)
            );
            assign s1_pkt_c[IDX*S2_W +: S2_W] = {1'b1, G_IDX, col_g, pay_g};
        end
    endgenerate

    // Pad N_ROWS up to 48 for Stage 2 (8 groups of 6)
    localparam S2_PAD = 48 - N_ROWS;
    wire [47:0]         s1_v_pad;
    wire [48*S2_W-1:0]  s1_p_pad;
    generate
        if (S2_PAD > 0) begin : gen_s2_pad
            assign s1_v_pad = {{S2_PAD{1'b0}}, s1_valid_q};
            assign s1_p_pad = {{(S2_PAD*S2_W){1'b0}}, s1_pkt_q};
        end else begin : gen_s2_nopad
            assign s1_v_pad = s1_valid_q[47:0];
            assign s1_p_pad = s1_pkt_q[48*S2_W-1:0];
        end
    endgenerate

    wire [7:0]        s2_valid_c;
    wire [8*S2_W-1:0] s2_pkt_c;
    reg  [7:0]        s2_valid_q;
    reg  [8*S2_W-1:0] s2_pkt_q;

    generate
        for (g = 0; g < 8; g = g + 1) begin : gen_s2
            wire [2:0] unused_idx;
            uf_prio6 #(.W(S2_W)) u_s2_p6 (
                .in_valid (s1_v_pad[g*6 +: 6]),
                .in_data  (s1_p_pad[g*6*S2_W +: 6*S2_W]),
                .out_valid(s2_valid_c[g]),
                .out_idx  (unused_idx),
                .out_data (s2_pkt_c[g*S2_W +: S2_W])
            );
        end
    endgenerate

    // Stage 3: 8 -> 1 via two uf_prio4 + 2:1 select
    wire            s3_v_lo, s3_v_hi;
    wire [1:0]      s3_unused_lo, s3_unused_hi;
    wire [S2_W-1:0] s3_p_lo, s3_p_hi;

    uf_prio4 #(.W(S2_W)) u_s3_lo (
        .in_valid (s2_valid_q[3:0]),
        .in_data  (s2_pkt_q[0 +: 4*S2_W]),
        .out_valid(s3_v_lo),
        .out_idx  (s3_unused_lo),
        .out_data (s3_p_lo)
    );

    uf_prio4 #(.W(S2_W)) u_s3_hi (
        .in_valid (s2_valid_q[7:4]),
        .in_data  (s2_pkt_q[4*S2_W +: 4*S2_W]),
        .out_valid(s3_v_hi),
        .out_idx  (s3_unused_hi),
        .out_data (s3_p_hi)
    );

    wire            s3_valid = s3_v_lo | s3_v_hi;
    wire [S2_W-1:0] s3_pkt   = s3_v_lo ? s3_p_lo : s3_p_hi;

    wire             s3_is_v = s3_pkt[S2_W-1];
    wire [ROW_W-1:0] s3_row  = s3_pkt[PAY_W + ROW_W +: ROW_W];
    wire [ROW_W-1:0] s3_col  = s3_pkt[PAY_W +: ROW_W];
    wire [PAY_W-1:0] s3_pay  = s3_pkt[PAY_W-1:0];

    wire [ID_W-1:0]  s3_ra   = s3_pay[4 + ID_W +: ID_W];
    wire [ID_W-1:0]  s3_rb   = s3_pay[4 +: ID_W];
    wire             s3_pa   = s3_pay[3];
    wire             s3_pb   = s3_pay[2];
    wire             s3_ba   = s3_pay[1];
    wire             s3_bb   = s3_pay[0];

    wire             s3_a_lt_b  = (s3_ra < s3_rb);
    wire [ID_W-1:0]  s3_new_rt  = s3_a_lt_b ? s3_ra : s3_rb;
    wire [ID_W-1:0]  s3_old_rt  = s3_a_lt_b ? s3_rb : s3_ra;
    wire             s3_new_par = s3_pa ^ s3_pb;
    wire             s3_new_bdy = s3_ba | s3_bb;

    // -------------------------------------------------------------------------
    // Global Status & Verification Reductions (shallow 4-LUT trees)
    // -------------------------------------------------------------------------
    wire any_active     = |spu_active;
    wire all_synced     = &spu_sync;
    wire any_peel_alive = (|h_alive) | (|v_alive);
    wire all_syn_ok     = &spu_syn_ok;

    // Logical Z / X-error homology parity along Left Rough Boundary (h_corr[r, 0])
    wire [D-1:0] lbdy_corr_vec;
    generate
        for (r = 0; r < D; r = r + 1) begin : gen_lflip
            assign lbdy_corr_vec[r] = h_corr[r * D];
        end
    endgenerate
    wire lflip_comb = ^lbdy_corr_vec;

    // -------------------------------------------------------------------------
    // Main FSM & Reduction Pipeline Registers
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= ST_IDLE;
            done             <= 1'b0;
            syndrome_clean   <= 1'b0;
            logical_flip     <= 1'b0;
            grow_rounds      <= 8'd0;
            merges_done      <= 10'd0;
            peel_cycles      <= 8'd0;
            s1_valid_q       <= {N_ROWS{1'b0}};
            s1_pkt_q         <= {(N_ROWS*S2_W){1'b0}};
            s2_valid_q       <= 8'd0;
            s2_pkt_q         <= {(8*S2_W){1'b0}};
            admit_valid      <= 1'b0;
            admit_is_v       <= 1'b0;
            admit_row        <= {ROW_W{1'b0}};
            admit_col        <= {ROW_W{1'b0}};
            admit_new_root   <= {ID_W{1'b0}};
            admit_old_root   <= {ID_W{1'b0}};
            admit_new_parity <= 1'b0;
            admit_new_bdy    <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        done           <= 1'b0;
                        syndrome_clean <= 1'b0;
                        logical_flip   <= 1'b0;
                        grow_rounds    <= 8'd0;
                        merges_done    <= 10'd0;
                        peel_cycles    <= 8'd0;
                        state          <= ST_INIT;
                    end
                end

                ST_INIT: begin
                    state <= ST_CHECK_ACTIVE;
                end

                ST_CHECK_ACTIVE: begin
                    if (any_active) begin
                        state <= ST_GROW;
                    end else begin
                        state <= ST_PEEL_INIT;
                    end
                end

                ST_GROW: begin
                    grow_rounds <= grow_rounds + 8'd1;
                    state       <= ST_SCAN_0;
                end

                ST_SCAN_0: begin
                    s1_valid_q <= s1_valid_c;
                    s1_pkt_q   <= s1_pkt_c;
                    state      <= ST_SCAN_1;
                end

                ST_SCAN_1: begin
                    s2_valid_q <= s2_valid_c;
                    s2_pkt_q   <= s2_pkt_c;
                    state      <= ST_SCAN_2;
                end

                ST_SCAN_2: begin
                    admit_valid      <= s3_valid;
                    admit_is_v       <= s3_is_v;
                    admit_row        <= s3_row;
                    admit_col        <= s3_col;
                    admit_new_root   <= s3_new_rt;
                    admit_old_root   <= s3_old_rt;
                    admit_new_parity <= s3_new_par;
                    admit_new_bdy    <= s3_new_bdy;
                    state            <= ST_MERGE_ADMIT;
                end

                ST_MERGE_ADMIT: begin
                    if (admit_valid) begin
                        merges_done <= merges_done + 10'd1;
                        state       <= ST_MERGE_PROP;
                    end else begin
                        state       <= ST_CHECK_ACTIVE;
                    end
                end

                ST_MERGE_PROP: begin
                    if (all_synced) begin
                        state <= ST_SCAN_0;
                    end
                end

                ST_PEEL_INIT: begin
                    state <= ST_PEEL;
                end

                ST_PEEL: begin
                    if (any_peel_alive) begin
                        peel_cycles <= peel_cycles + 8'd1;
                    end else begin
                        state <= ST_VERIFY;
                    end
                end

                ST_VERIFY: begin
                    syndrome_clean <= all_syn_ok;
                    logical_flip   <= lflip_comb;
                    done           <= 1'b1;
                    state          <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Correction Readout Mux (flat-vector indexed for Verilog-2005 safety)
    // -------------------------------------------------------------------------
    integer ri;
    always @(*) begin
        corr_rdata = {D{1'b0}};
        if (!corr_is_v) begin
            for (ri = 0; ri < D; ri = ri + 1) begin
                if (corr_row == ri[ROW_W-1:0]) begin
                    corr_rdata = h_corr[ri*D +: D];
                end
            end
        end else begin
            for (ri = 0; ri < D - 1; ri = ri + 1) begin
                if (corr_row == ri[ROW_W-1:0]) begin
                    corr_rdata = {1'b0, v_corr[ri*C +: C]};
                end
            end
        end
    end
endmodule
