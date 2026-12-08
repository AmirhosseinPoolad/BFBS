// Self-checking TB for bfs_engine: builds a random undirected graph (V=16384, ~60k undirected
// edges stored as ~120k directed CSR edges, with duplicates and self-loops) plus a long path
// component and isolated vertices, loads it, and runs BFS from several roots. A reference BFS in
// the TB gives the expected level of every vertex; every parent must be a neighbour one level up.
// num_visited / num_levels / num_edges are checked too.
`timescale 1ns/1ps
module tb_bfs_engine;
    localparam int LOGV = 14, LOGE = 17, V = 1 << LOGV, E = 1 << LOGE;
    localparam int NU = 58000, PATH0 = 15000, PLEN = 220;
    logic clk = 0, rst = 1, ld_we = 0, ld_sel = 0, start = 0;
    logic [LOGE-1:0] ld_addr = 0; logic [LOGE:0] ld_data = 0;
    logic [LOGV-1:0] root = 0, res_addr = 0;
    logic busy, done; logic [7:0] res_level, num_levels; logic [LOGV-1:0] res_parent;
    logic [LOGV:0] num_visited; logic [LOGE:0] num_edges;
    always #5 clk = ~clk;
    bfs_engine dut(.*);

    int deg [V], rp [V+1], fill [V], col [E], eu [2*NU+2*PLEN], ev [2*NU+2*PLEN];
    int lvl [V], q [V];
    int ne, errors = 0;

    task automatic add_edge(int a, int b);
        eu[ne] = a; ev[ne] = b; ne++;
        eu[ne] = b; ev[ne] = a; ne++;
    endtask

    task automatic run(int r);
        int qh, qt, nvis, nlev, nedg, maxl, t, v, p, ok;
        // reference BFS
        for (int i = 0; i < V; i++) lvl[i] = -1;
        lvl[r] = 0; q[0] = r; qh = 0; qt = 1; nedg = 0; maxl = 0;
        while (qh < qt) begin
            v = q[qh++];
            for (int e = rp[v]; e < rp[v+1]; e++) begin
                nedg++;
                if (lvl[col[e]] < 0) begin lvl[col[e]] = lvl[v] + 1; q[qt++] = col[e]; if (lvl[v] + 1 > maxl) maxl = lvl[v] + 1; end
            end
        end
        nvis = qt; nlev = maxl + 1;
        // DUT
        @(posedge clk); #1; root = r; start = 1; @(posedge clk); #1; start = 0;
        t = 0; while (!done) begin @(posedge clk); t++; end
        #1;
        if (num_visited !== nvis || num_levels !== nlev || num_edges !== nedg) begin
            errors++; $display("root %0d: visited %0d/%0d levels %0d/%0d edges %0d/%0d", r, num_visited, nvis, num_levels, nlev, num_edges, nedg);
        end
        for (int i = 0; i < V; i++) begin
            res_addr = i; @(posedge clk); @(posedge clk); #1;
            if (lvl[i] < 0) begin
                if (res_level !== 8'hFF) begin errors++; if (errors < 20) $display("v %0d: level %0d exp unreachable", i, res_level); end
            end else begin
                if (res_level !== lvl[i]) begin errors++; if (errors < 20) $display("v %0d: level %0d exp %0d", i, res_level, lvl[i]); end
                p = res_parent;
                if (i == r) ok = (p == r);
                else begin
                    ok = 0;
                    if (lvl[p] == lvl[i] - 1)
                        for (int e = rp[p]; e < rp[p+1]; e++) if (col[e] == i) ok = 1;
                end
                if (!ok) begin errors++; if (errors < 20) $display("v %0d: bad parent %0d", i, p); end
            end
        end
        $display("root %0d: %0d visited, %0d levels, %0d edges, %0d cycles", r, nvis, nlev, nedg, t);
    endtask

    int a, b;
    initial begin
        ne = 0;
        // random component(s) over vertices 0..PATH0-1 (some untouched -> isolated)
        for (int i = 0; i < NU; i++) begin
            a = $urandom % (PATH0 - 500); b = (i % 10 == 0) ? a : $urandom % (PATH0 - 500);
            if (i % 7 == 0) b = (a + 1) % (PATH0 - 500);
            add_edge(a, b);
        end
        // long path PATH0 .. PATH0+PLEN-1, plus a chord
        for (int i = 0; i < PLEN - 1; i++) add_edge(PATH0 + i, PATH0 + i + 1);
        add_edge(PATH0 + 10, PATH0 + 100);
        // CSR
        for (int i = 0; i < V; i++) deg[i] = 0;
        for (int i = 0; i < ne; i++) deg[eu[i]] = deg[eu[i]] + 1;
        rp[0] = 0; for (int i = 0; i < V; i++) rp[i+1] = rp[i] + deg[i];
        if (rp[V] > E) begin $display("FAIL graph too large"); $finish; end
        for (int i = 0; i < V; i++) fill[i] = rp[i];
        for (int i = 0; i < ne; i++) begin col[fill[eu[i]]] = ev[i]; fill[eu[i]] = fill[eu[i]] + 1; end
        $display("graph: %0d directed edges", rp[V]);
        repeat (3) @(posedge clk); rst = 0;
        for (int i = 0; i <= V; i++) begin @(posedge clk); #1; ld_we = 1; ld_sel = 0; ld_addr = i; ld_data = rp[i]; end
        for (int i = 0; i < rp[V]; i++) begin @(posedge clk); #1; ld_we = 1; ld_sel = 1; ld_addr = i; ld_data = col[i]; end
        @(posedge clk); #1; ld_we = 0;
        run(5);
        run(PATH0 + PLEN - 1);
        run(PATH0 - 3);            // isolated vertex
        run(1234);
        if (errors == 0) $display("PASS");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
