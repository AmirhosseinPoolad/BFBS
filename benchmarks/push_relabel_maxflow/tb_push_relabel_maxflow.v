// Self-checking testbench for push_relabel_maxflow at full default parameters
// (N_VERT=1024, M_EDGES=8192, PAR_LANES=16).
// Independent golden reference: Edmonds-Karp BFS shortest-augmenting-path max-flow solver,
// plus full hardware residual-capacity readback verifying capacity conservation,
// exact flow conservation at every internal vertex, and exact Max-Flow == Min-Cut.
// Pure Verilog-2005.

module tb_push_relabel_maxflow;

    localparam integer N_VERT    = 1024;
    localparam integer V_W       = 10;
    localparam integer M_EDGES   = 8192;
    localparam integer E_W       = 13;
    localparam integer PAR_LANES = 16;
    localparam integer LANE_W    = 4;
    localparam integer CAP_W     = 16;
    localparam integer EXC_W     = 24;
    localparam integer H_W       = 11;

    reg                         clk;
    reg                         rst_n;
    reg                         start;
    reg                         wr_en;
    reg  [1:0]                  wr_mode;
    reg  [E_W-1:0]              wr_addr;
    reg  [CAP_W+E_W+V_W-1:0]    wr_data;
    reg  [E_W-1:0]              rd_edge_idx;
    reg  [1:0]                  stat_sel;
    wire                        busy;
    wire                        done;
    wire [EXC_W-1:0]            max_flow;
    wire [CAP_W-1:0]            rd_cap;
    wire [31:0]                 stat_data;

    push_relabel_maxflow #(
        .N_VERT    (N_VERT),
        .V_W       (V_W),
        .M_EDGES   (M_EDGES),
        .E_W       (E_W),
        .PAR_LANES (PAR_LANES),
        .LANE_W    (LANE_W),
        .CAP_W     (CAP_W),
        .EXC_W     (EXC_W),
        .H_W       (H_W)
    ) dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .start       (start),
        .wr_en       (wr_en),
        .wr_mode     (wr_mode),
        .wr_addr     (wr_addr),
        .wr_data     (wr_data),
        .rd_edge_idx (rd_edge_idx),
        .stat_sel    (stat_sel),
        .busy        (busy),
        .done        (done),
        .max_flow    (max_flow),
        .rd_cap      (rd_cap),
        .stat_data   (stat_data)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Testbench graph storage & independent Edmonds-Karp reference
    // -------------------------------------------------------------------------
    localparam integer MAX_DIR_EDGES = M_EDGES / 2;

    integer g_n, g_src, g_sink;
    integer g_num_dir;
    integer dir_u   [0:MAX_DIR_EDGES-1];
    integer dir_v   [0:MAX_DIR_EDGES-1];
    integer dir_cap [0:MAX_DIR_EDGES-1];

    integer csr_row_ptr  [0:N_VERT];
    integer csr_cur_pos  [0:N_VERT-1];
    integer csr_src_v    [0:M_EDGES-1];
    integer csr_dst_v    [0:M_EDGES-1];
    integer csr_rev_e    [0:M_EDGES-1];
    integer csr_orig_cap [0:M_EDGES-1];
    integer csr_total_e;

    // Edmonds-Karp working arrays
    integer ek_cap       [0:M_EDGES-1];
    integer ek_parent_v  [0:N_VERT-1];
    integer ek_parent_e  [0:N_VERT-1];
    integer ek_q         [0:N_VERT-1];
    integer ek_maxflow;

    // Residual readback & verification arrays
    integer hw_res_cap   [0:M_EDGES-1];
    integer net_out      [0:N_VERT-1];
    integer reach        [0:N_VERT-1];

    integer err_cnt;
    integer cyc_cnt;
    reg [31:0] prng;
    reg [31:0] st_push, st_relabel, st_gr, st_gap;

    function [31:0] lfsr_next;
        input [31:0] s;
        begin
            // Standard 32-bit xorshift PRNG for random graph generation
            s = s ^ (s << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            lfsr_next = s;
        end
    endfunction

    task g_reset;
        input integer n;
        input integer s;
        input integer t;
        begin
            g_n       = n;
            g_src     = s;
            g_sink    = t;
            g_num_dir = 0;
        end
    endtask

    task g_add_edge;
        input integer u;
        input integer v;
        input integer c;
        begin
            if (g_num_dir >= MAX_DIR_EDGES) begin
                $display("FAIL: too many edges in testbench");
                $finish;
            end
            dir_u[g_num_dir]   = u;
            dir_v[g_num_dir]   = v;
            dir_cap[g_num_dir] = c;
            g_num_dir          = g_num_dir + 1;
        end
    endtask

    task build_csr;
        integer i, u, v, fidx, ridx;
        begin
            for (i = 0; i <= g_n; i = i + 1)
                csr_row_ptr[i] = 0;

            // Count outgoing residual arcs per vertex
            for (i = 0; i < g_num_dir; i = i + 1) begin
                u = dir_u[i];
                v = dir_v[i];
                csr_row_ptr[u + 1] = csr_row_ptr[u + 1] + 1;
                csr_row_ptr[v + 1] = csr_row_ptr[v + 1] + 1;
            end

            // Prefix sum
            for (i = 0; i < g_n; i = i + 1) begin
                csr_row_ptr[i + 1] = csr_row_ptr[i + 1] + csr_row_ptr[i];
                csr_cur_pos[i]     = csr_row_ptr[i];
            end
            csr_total_e = csr_row_ptr[g_n];

            // Populate CSR forward & reverse arcs
            for (i = 0; i < g_num_dir; i = i + 1) begin
                u    = dir_u[i];
                v    = dir_v[i];
                fidx = csr_cur_pos[u];
                csr_cur_pos[u] = fidx + 1;
                ridx = csr_cur_pos[v];
                csr_cur_pos[v] = ridx + 1;

                csr_src_v[fidx]    = u;
                csr_dst_v[fidx]    = v;
                csr_rev_e[fidx]    = ridx;
                csr_orig_cap[fidx] = dir_cap[i];

                csr_src_v[ridx]    = v;
                csr_dst_v[ridx]    = u;
                csr_rev_e[ridx]    = fidx;
                csr_orig_cap[ridx] = 0;
            end
        end
    endtask

    // Independent golden Edmonds-Karp BFS max-flow solver
    task solve_edmonds_karp;
        integer i, head, tail, u, v, e, aug, found;
        begin
            for (i = 0; i < csr_total_e; i = i + 1)
                ek_cap[i] = csr_orig_cap[i];
            ek_maxflow = 0;

            found = 1;
            while (found) begin
                for (i = 0; i < g_n; i = i + 1) begin
                    ek_parent_v[i] = -1;
                    ek_parent_e[i] = -1;
                end
                head = 0;
                tail = 0;
                ek_q[tail] = g_src;
                tail = tail + 1;
                ek_parent_v[g_src] = g_src;

                while ((head < tail) && (ek_parent_v[g_sink] == -1)) begin
                    u = ek_q[head];
                    head = head + 1;
                    for (e = csr_row_ptr[u]; e < csr_row_ptr[u + 1]; e = e + 1) begin
                        v = csr_dst_v[e];
                        if ((ek_parent_v[v] == -1) && (ek_cap[e] > 0)) begin
                            ek_parent_v[v] = u;
                            ek_parent_e[v] = e;
                            ek_q[tail] = v;
                            tail = tail + 1;
                        end
                    end
                end

                if (ek_parent_v[g_sink] == -1) begin
                    found = 0;
                end else begin
                    aug = 32'h7fffffff;
                    v = g_sink;
                    while (v != g_src) begin
                        e = ek_parent_e[v];
                        if (ek_cap[e] < aug)
                            aug = ek_cap[e];
                        v = ek_parent_v[v];
                    end
                    v = g_sink;
                    while (v != g_src) begin
                        e = ek_parent_e[v];
                        ek_cap[e]            = ek_cap[e] - aug;
                        ek_cap[csr_rev_e[e]] = ek_cap[csr_rev_e[e]] + aug;
                        v = ek_parent_v[v];
                    end
                    ek_maxflow = ek_maxflow + aug;
                end
            end
        end
    endtask

    task load_dut_and_run;
        input integer gr_period;
        integer i;
        begin
            // Load row_ptr[0..g_n]
            for (i = 0; i <= g_n; i = i + 1) begin
                @(negedge clk);
                wr_en   = 1'b1;
                wr_mode = 2'b00;
                wr_addr = i[E_W-1:0];
                wr_data = {{(CAP_W+E_W+V_W-E_W-1){1'b0}}, csr_row_ptr[i][E_W:0]};
            end

            // Load edges 0..csr_total_e-1
            for (i = 0; i < csr_total_e; i = i + 1) begin
                @(negedge clk);
                wr_en   = 1'b1;
                wr_mode = 2'b01;
                wr_addr = i[E_W-1:0];
                wr_data = {csr_orig_cap[i][CAP_W-1:0],
                           csr_rev_e[i][E_W-1:0],
                           csr_dst_v[i][V_W-1:0]};
            end

            // Load config 0: {sink, src, n_vert}
            @(negedge clk);
            wr_en   = 1'b1;
            wr_mode = 2'b10;
            wr_addr = {E_W{1'b0}};
            wr_data = {{(CAP_W+E_W+V_W-H_W-2*V_W){1'b0}},
                       g_sink[V_W-1:0],
                       g_src[V_W-1:0],
                       g_n[H_W-1:0]};

            // Load config 1: gr_period
            @(negedge clk);
            wr_en   = 1'b1;
            wr_mode = 2'b10;
            wr_addr = {{(E_W-1){1'b0}}, 1'b1};
            wr_data = {{(CAP_W+E_W+V_W-16){1'b0}}, gr_period[15:0]};

            @(negedge clk);
            wr_en = 1'b0;

            // Start pulse
            @(negedge clk);
            start = 1'b1;
            @(negedge clk);
            start = 1'b0;

            // Wait for done with timeout guard
            cyc_cnt = 0;
            while (!done && cyc_cnt < 500000) begin
                @(posedge clk);
                cyc_cnt = cyc_cnt + 1;
            end
            if (!done) begin
                $display("FAIL: timeout waiting for done after %0d cycles", cyc_cnt);
                $finish;
            end

            // Read stats
            @(negedge clk); stat_sel = 2'd0; #1; st_push    = stat_data;
            @(negedge clk); stat_sel = 2'd1; #1; st_relabel = stat_data;
            @(negedge clk); stat_sel = 2'd2; #1; st_gr      = stat_data;
            @(negedge clk); stat_sel = 2'd3; #1; st_gap     = stat_data;
        end
    endtask

    task verify_test;
        input [8*32-1:0] tname;
        input integer expected_flow;
        input integer check_gr_min;
        integer i, e, r, u, v, flw, head, tail, cut_cap;
        begin
            // 1. Check max_flow exact match
            if (max_flow !== expected_flow[EXC_W-1:0]) begin
                $display("FAIL [%0s]: hw_max_flow=%0d != expected=%0d",
                         tname, max_flow, expected_flow);
                err_cnt = err_cnt + 1;
            end

            // 2. Read back all residual edge capacities
            for (i = 0; i < csr_total_e; i = i + 1) begin
                @(negedge clk);
                rd_edge_idx = i[E_W-1:0];
                @(posedge clk);
                #1;
                hw_res_cap[i] = rd_cap;
            end

            // 3. Verify pairwise capacity conservation and flow conservation
            for (i = 0; i < g_n; i = i + 1)
                net_out[i] = 0;

            for (e = 0; e < csr_total_e; e = e + 1) begin
                r = csr_rev_e[e];
                if ((hw_res_cap[e] + hw_res_cap[r]) != (csr_orig_cap[e] + csr_orig_cap[r])) begin
                    $display("FAIL [%0s]: capacity conservation broken on edge %0d (res=%0d+%0d, orig=%0d+%0d)",
                             tname, e, hw_res_cap[e], hw_res_cap[r], csr_orig_cap[e], csr_orig_cap[r]);
                    err_cnt = err_cnt + 1;
                end
                // For every original forward edge (csr_orig_cap > 0), flow = orig - res
                if (csr_orig_cap[e] > 0) begin
                    flw = csr_orig_cap[e] - hw_res_cap[e];
                    if (flw < 0 || flw > csr_orig_cap[e]) begin
                        // Note: anti-parallel edges have orig_cap on both, handled individually
                        if (csr_orig_cap[r] == 0) begin
                            $display("FAIL [%0s]: illegal flow %0d on edge %0d (orig_cap=%0d)",
                                     tname, flw, e, csr_orig_cap[e]);
                            err_cnt = err_cnt + 1;
                        end
                    end
                    net_out[csr_src_v[e]] = net_out[csr_src_v[e]] + flw;
                    net_out[csr_dst_v[e]] = net_out[csr_dst_v[e]] - flw;
                end
            end

            if (net_out[g_src] != expected_flow) begin
                $display("FAIL [%0s]: net_out[S]=%0d != %0d", tname, net_out[g_src], expected_flow);
                err_cnt = err_cnt + 1;
            end
            if (net_out[g_sink] != -expected_flow) begin
                $display("FAIL [%0s]: net_out[T]=%0d != %0d", tname, net_out[g_sink], -expected_flow);
                err_cnt = err_cnt + 1;
            end
            for (i = 0; i < g_n; i = i + 1) begin
                if ((i != g_src) && (i != g_sink) && (net_out[i] != 0)) begin
                    $display("FAIL [%0s]: flow conservation violated at vertex %0d (net_out=%0d)",
                             tname, i, net_out[i]);
                    err_cnt = err_cnt + 1;
                end
            end

            // 4. Verify Max-Flow == Min-Cut via BFS from S on hardware residual graph
            for (i = 0; i < g_n; i = i + 1)
                reach[i] = 0;
            head = 0;
            tail = 0;
            ek_q[tail] = g_src;
            tail = tail + 1;
            reach[g_src] = 1;

            while (head < tail) begin
                u = ek_q[head];
                head = head + 1;
                for (e = csr_row_ptr[u]; e < csr_row_ptr[u + 1]; e = e + 1) begin
                    v = csr_dst_v[e];
                    if (!reach[v] && (hw_res_cap[e] > 0)) begin
                        reach[v] = 1;
                        ek_q[tail] = v;
                        tail = tail + 1;
                    end
                end
            end

            if (reach[g_sink]) begin
                $display("FAIL [%0s]: augmenting path still exists in residual graph!", tname);
                err_cnt = err_cnt + 1;
            end

            cut_cap = 0;
            for (e = 0; e < csr_total_e; e = e + 1) begin
                if (csr_orig_cap[e] > 0) begin
                    if (reach[csr_src_v[e]] && !reach[csr_dst_v[e]])
                        cut_cap = cut_cap + csr_orig_cap[e];
                end
            end

            if (cut_cap != expected_flow) begin
                $display("FAIL [%0s]: min_cut_cap=%0d != max_flow=%0d",
                         tname, cut_cap, expected_flow);
                err_cnt = err_cnt + 1;
            end

            if (st_gr < check_gr_min) begin
                $display("FAIL [%0s]: gr_cnt=%0d < expected min %0d",
                         tname, st_gr, check_gr_min);
                err_cnt = err_cnt + 1;
            end

            $display("OK [%0s]: V=%0d E_res=%0d flow=%0d (EK=%0d, MinCut=%0d) cyc=%0d push=%0d rel=%0d gr=%0d gap=%0d",
                     tname, g_n, csr_total_e, max_flow, expected_flow, cut_cap,
                     cyc_cnt, st_push, st_relabel, st_gr, st_gap);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer t_i, t_j, t_u, t_v, t_c, t_layer;

    initial begin
        rst_n       = 1'b0;
        start       = 1'b0;
        wr_en       = 1'b0;
        wr_mode     = 2'b00;
        wr_addr     = {E_W{1'b0}};
        wr_data     = {(CAP_W+E_W+V_W){1'b0}};
        rd_edge_idx = {E_W{1'b0}};
        stat_sel    = 2'd0;
        err_cnt     = 0;
        prng        = 32'h1357_9BDF;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Classic CLRS Cormen 6-vertex network (exact max_flow == 23)
        // ---------------------------------------------------------------------
        g_reset(6, 0, 5);
        g_add_edge(0, 1, 16);
        g_add_edge(0, 2, 13);
        g_add_edge(1, 2, 10);
        g_add_edge(1, 3, 12);
        g_add_edge(2, 1, 4);
        g_add_edge(2, 4, 14);
        g_add_edge(3, 2, 9);
        g_add_edge(3, 5, 20);
        g_add_edge(4, 3, 7);
        g_add_edge(4, 5, 4);
        build_csr();
        solve_edmonds_karp();
        if (ek_maxflow != 23) begin
            $display("FAIL: golden EK on CLRS gave %0d != 23", ek_maxflow);
            err_cnt = err_cnt + 1;
        end
        load_dut_and_run(16);
        verify_test("CLRS_6V", 23, 1);

        // ---------------------------------------------------------------------
        // Test 2: Multi-layer diamond / bottleneck graph forcing reverse-arc
        //         backward flow cancellation
        // ---------------------------------------------------------------------
        g_reset(10, 0, 9);
        // Greedy diagonal trap: 0->1->2->9 vs 0->1->4->9 and 0->3->2->9
        g_add_edge(0, 1, 50);
        g_add_edge(0, 3, 50);
        g_add_edge(1, 2, 40);
        g_add_edge(1, 4, 30);
        g_add_edge(3, 2, 35);
        g_add_edge(3, 5, 20);
        g_add_edge(2, 6, 30);
        g_add_edge(2, 7, 45);
        g_add_edge(4, 6, 25);
        g_add_edge(4, 8, 15);
        g_add_edge(5, 7, 25);
        g_add_edge(5, 8, 20);
        g_add_edge(6, 7, 18);
        g_add_edge(7, 6, 12);
        g_add_edge(6, 9, 40);
        g_add_edge(7, 9, 35);
        g_add_edge(8, 9, 30);
        build_csr();
        solve_edmonds_karp();
        load_dut_and_run(8);
        verify_test("DIAMOND_CANCEL_10V", ek_maxflow, 1);

        // ---------------------------------------------------------------------
        // Test 3: Disconnected S/T graph (max_flow == 0, with dead-end excess
        //         from S that must be returned in Phase 2 for flow conservation!)
        // ---------------------------------------------------------------------
        g_reset(12, 0, 11);
        // S-component: 0 -> 1, 2, 3 -> 4, 5 (dead ends, no path to T=11)
        g_add_edge(0, 1, 100);
        g_add_edge(0, 2, 75);
        g_add_edge(1, 3, 60);
        g_add_edge(2, 3, 50);
        g_add_edge(3, 4, 40);
        g_add_edge(4, 5, 30);
        g_add_edge(5, 1, 20);
        // Disconnected T-component: 6 -> 7 -> 8 -> 11
        g_add_edge(6, 7, 80);
        g_add_edge(7, 8, 90);
        g_add_edge(8, 11, 70);
        g_add_edge(9, 10, 50);
        g_add_edge(10, 11, 60);
        build_csr();
        solve_edmonds_karp();
        if (ek_maxflow != 0) begin
            $display("FAIL: golden EK on disconnected gave %0d != 0", ek_maxflow);
            err_cnt = err_cnt + 1;
        end
        load_dut_and_run(16);
        verify_test("DISCONNECTED_12V", 0, 1);

        // ---------------------------------------------------------------------
        // Test 4: Large 128-vertex, ~1,200-directed-arc (2,400 residual arcs)
        //         random capacitated flow network with high out-degree (>32)
        //         hubs, exercising multi-chunk 16-lane scanning, multiple
        //         relabels, Gap Relabeling, and periodic Global Relabeling BFS!
        // ---------------------------------------------------------------------
        g_reset(128, 0, 127);

        // High-degree source fanout (36 outgoing edges from S=0 -> 3 chunks!)
        for (t_i = 1; t_i <= 36; t_i = t_i + 1) begin
            prng = lfsr_next(prng);
            t_c  = 100 + (prng % 900);
            g_add_edge(0, t_i, t_c);
        end

        // High-degree hub vertices 10 and 40 (out-degree > 36 each!)
        for (t_i = 0; t_i < 38; t_i = t_i + 1) begin
            prng = lfsr_next(prng);
            t_v  = 37 + (t_i % 60);
            t_c  = 50 + (prng % 400);
            g_add_edge(10, t_v, t_c);
        end
        for (t_i = 0; t_i < 38; t_i = t_i + 1) begin
            prng = lfsr_next(prng);
            t_v  = 65 + (t_i % 62);
            t_c  = 50 + (prng % 400);
            g_add_edge(40, t_v, t_c);
        end

        // Layered random mesh across 128 vertices (~1,050 more directed edges)
        for (t_i = 0; t_i < 1050; t_i = t_i + 1) begin
            prng = lfsr_next(prng);
            t_u  = 1 + (prng % 125); // 1..125
            prng = lfsr_next(prng);
            // Bias forward with occasional cross/backward edges to stress relabels
            t_layer = prng % 10;
            if (t_layer < 7) begin
                t_v = t_u + 1 + ((prng >> 8) % 28);
                if (t_v > 126) t_v = 127;
            end else if (t_layer < 9) begin
                t_v = 1 + ((prng >> 8) % 126);
                if (t_v == t_u) t_v = (t_u < 126) ? (t_u + 1) : 1;
            end else begin
                t_v = (t_u > 10) ? (t_u - 1 - ((prng >> 8) % 10)) : (t_u + 2);
            end
            prng = lfsr_next(prng);
            t_c  = 20 + (prng % 500);
            if (t_u != t_v && t_u != 127 && t_v != 0)
                g_add_edge(t_u, t_v, t_c);
        end

        // Sink fan-in (38 incoming edges into T=127)
        for (t_i = 89; t_i <= 126; t_i = t_i + 1) begin
            prng = lfsr_next(prng);
            t_c  = 80 + (prng % 700);
            g_add_edge(t_i, 127, t_c);
        end

        build_csr();
        solve_edmonds_karp();
        // Set cfg_gr_period = 20 so periodic Global Relabeling fires multiple times!
        load_dut_and_run(20);
        verify_test("RANDOM_128V_1200E", ek_maxflow, 2);

        if (st_relabel == 0) begin
            $display("FAIL [RANDOM_128V_1200E]: expected relabel_cnt > 0");
            err_cnt = err_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // Test 5: Narrow-bridge bottleneck graph (24 vertices, periodic GR off)
        //         forcing 1-cycle Hardware CAM Gap Detection & Parallel Gap
        //         Relabeling (asserts gap_cnt > 0!) + Phase-2 excess return!
        // ---------------------------------------------------------------------
        g_reset(24, 0, 23);
        // High-capacity S-side cluster (1..10) funneling through narrow bridge 10->11
        for (t_i = 1; t_i <= 4; t_i = t_i + 1)
            g_add_edge(0, t_i, 300);
        for (t_i = 1; t_i <= 4; t_i = t_i + 1) begin
            g_add_edge(t_i, t_i + 4, 250);
            g_add_edge(t_i + 4, 9, 200);
            g_add_edge(t_i + 4, 10, 200);
        end
        g_add_edge(9, 10, 150);
        g_add_edge(10, 9, 150);
        // Narrow bottleneck cut across bridge (total capacity = 45)
        g_add_edge(9, 11, 20);
        g_add_edge(10, 12, 25);
        // T-side chain (11..23)
        for (t_i = 11; t_i <= 20; t_i = t_i + 1)
            g_add_edge(t_i, t_i + 2, 100);
        g_add_edge(21, 23, 100);
        g_add_edge(22, 23, 100);

        build_csr();
        solve_edmonds_karp();
        load_dut_and_run(0);
        verify_test("GAP_BOTTLENECK_24V", ek_maxflow, 1);

        if (st_gap == 0) begin
            $display("FAIL [GAP_BOTTLENECK_24V]: expected gap_cnt > 0");
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d error(s)", err_cnt);
        end
        $finish;
    end

endmodule
