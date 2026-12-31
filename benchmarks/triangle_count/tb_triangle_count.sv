// Self-checking bench. gen_tri.py writes graphs (as beats of the load port) and the expected results, computed with sets.
// Each environment loads its graphs one after another; the next one starts in the clock in which done rises, or some clocks later.
// Checked for every graph: each vertex reported exactly once with its count, m_last with the last one only, total, sizes, error bits,
// clock limit where the file gives one. Checked in every clock: no unknown handshake, s_ready low in reset and from the last beat to
// done, results hold while stalled, no result while loading or after done, status stable from done to the next graph.
// RESETS: the first graph is cut off by a one-clock reset after every number of clocks, with a beat on offer in that clock; one of the
// other graphs follows in the next clock, or some clocks later (outputs must stay 0). The same again with the second graph, a faulty one.
// The default run takes a few minutes: all error, limit, stall and reset cases on small configurations, and two graphs at the default size.
// EXTENDED = 1 adds 16 engines on 4 banks and the large graphs at the default size (about an hour):
//   iverilog -g2012 -s tb_triangle_count -Ptb_triangle_count.EXTENDED=1 -o /tmp/tri.vvp tb_triangle_count.sv triangle_count.sv && vvp -n /tmp/tri.vvp
`timescale 1ns/1ps

module tri_env #(
    parameter int IDW = 7, parameter int LP = 2, parameter int LB = 2, parameter int BW = 6, parameter int KB = 2,
    parameter string FILE = "small.hex",
    parameter int MAXW = 65536,
    parameter bit RESETS = 0,
    parameter int ID = 0
) (
    output logic   done_all,
    output integer errors,
    output integer checks
);
    localparam int CW = 2*KB + 5;
    logic                clk = 0, rst = 1;
    logic                s_valid = 0, s_ready, s_last = 0, s_end = 0, m_valid, m_ready = 0, m_last, done;
    logic [2:0]          s_n = 0;
    logic [3:0][IDW-1:0] s_id = 0;
    logic [IDW-1:0]      m_vertex, n_vertices;
    logic [CW-1:0]       m_count;
    logic [4:0]          err;
    logic [31:0]         total;
    logic [BW+3:0]       n_edges;
    always #5 if (!done_all) clk = ~clk;

    triangle_count #(.IDW(IDW), .LP(LP), .LB(LB), .BW(BW), .KB(KB)) dut (.*);

    logic [31:0] vec [MAXW];
    integer      seed, graphs, resets, busy_resets;
    integer      rmode;                                                  // m_ready: 0 high, 1 random, 2 mostly low

    task automatic fail(input string what);
        errors = errors + 1;
        if (errors <= 20) $display("[%0d] ERROR t=%0t graph %0d: %s", ID, $time, graphs, what);
        if (errors == 20) begin
            $display("FAIL: stopped after 20 errors");
            $finish;
        end
    endtask

    // ---- every clock
    integer                 at_count, nv, got, cyc, t_end;               // expected counts of the graph under way, results so far
    bit                     running;                                     // the last beat has been taken, done is not up yet
    bit                     expect_none;                                 // the graph has an error
    bit                     seen [1 << IDW];
    logic                   held;
    logic [IDW+CW:0]        was;
    logic                   quiet;
    logic [31+IDW+BW+4+5:0] status;
    initial begin
        held = 0; quiet = 0; running = 0; cyc = 0; got = 0; was = 0; status = 0; t_end = 0; expect_none = 0; nv = 0; at_count = 0;
    end
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst && ^{s_ready, m_valid, done} === 1'bx) fail("unknown handshake");
        if (rst && s_ready !== 1'b0) fail("s_ready during a reset");
        if (!rst && !running && s_ready !== !rest[1]) fail("s_ready");
        model_loader;
        if (!rst && running && s_ready !== 1'b0) fail("s_ready before done");
        if (!rst && m_valid === 1'b1 && (!running || expect_none)) fail("result without a graph");
        if (held && !rst && {m_valid, m_last, m_vertex, m_count} !== {1'b1, was}) fail("result changed while stalled");
        held = m_valid === 1'b1 && !m_ready && !rst;
        was  = {m_last, m_vertex, m_count};
        if (quiet && !rst && (done !== 1'b1 || {total, n_vertices, n_edges, err} !== status)) fail("status changed after done");
        quiet  = done === 1'b1 && !rst && !(s_valid && s_ready === 1'b1);
        status = {total, n_vertices, n_edges, err};
        if (!rst && m_valid === 1'b1 && m_ready) begin
            checks = checks + 1;
            if (32'(m_vertex) >= nv) fail($sformatf("result for vertex %0d of %0d", m_vertex, nv));
            else begin
                if (seen[m_vertex]) fail($sformatf("vertex %0d twice", m_vertex));
                seen[m_vertex] = 1;
                if (32'(m_count) !== vec[at_count + 32'(m_vertex)])
                    fail($sformatf("vertex %0d: %0d triangles, expected %0d", m_vertex, m_count, vec[at_count + 32'(m_vertex)]));
            end
            got = got + 1;
            if (m_last !== (got == nv)) fail("m_last");
        end
        case (rmode)
            0:       m_ready <= 1;
            1:       m_ready <= $urandom(seed);
            default: m_ready <= $unsigned($urandom(seed)) % 8 == 0;
        endcase
    end

    // ---- the only clocks in which s_ready may be low while a graph is loaded: two clocks after a last beat that leaves a rest block
    logic [1:0] rest;
    integer     lu, lf;                                                  // vertex, numbers in the open block
    initial begin
        rest = 0; lu = 0; lf = 0;
    end
    task automatic model_loader;
        integer kept;
        rest = {rest[0], 1'b0};
        if (rst || (done === 1'b1 && !(s_valid && s_ready))) begin
            rest = 0; lu = 0; lf = 0;
        end else if (s_valid && s_ready === 1'b1) begin
            if (done === 1'b1) begin
                lu = 0; lf = 0;
            end
            kept = 0;
            for (int i = 0; i < s_n; i++) if (32'(s_id[i]) >= lu) kept = kept + 1;
            lf = lf % 8 + kept;
            if (s_last) begin
                rest[0] = lf > 8;
                lf = 0;
                lu = lu + 1;
            end
        end
    endtask

    // ---- one graph from word p on; stops after `limit` clocks (0: runs to the end)
    integer w, left, stall;
    task automatic junk;
        s_n <= $unsigned($urandom(seed)) % 5; s_last <= $urandom(seed); s_end <= $urandom(seed);
        for (int i = 0; i < 4; i++) s_id[i] <= $urandom(seed);
    endtask
    task automatic beat(input logic [31:0] c, input logic [31:0] lo, input logic [31:0] hi);
        s_valid <= 1;
        s_n     <= c[2:0];
        s_last  <= c[3];
        s_end   <= c[3] ? c[4] : 1'($urandom(seed));                     // no meaning without s_last
        for (int i = 0; i < 4; i++)                                      // nor numbers from s_n on
            s_id[i] <= i < c[2:0] ? IDW'(i == 0 ? lo[15:0] : i == 1 ? lo[31:16] : i == 2 ? hi[15:0] : hi[31:16]) : IDW'($urandom(seed));
    endtask
    task automatic graph(input integer p, input integer limit, output integer after);
        integer n, q, rep, start;
        logic [4:0] e;
        bit   stop, took;
        n        = vec[p+3];
        e        = vec[p+5];
        at_count = p + 7;
        q        = p + 7 + (e == 0 ? n : 0);
        after    = q + 1 + 3*vec[q];
        nv       = n; got = 0; expect_none = e != 0;
        rmode    = vec[p+1][3:2];
        for (int i = 0; i < (1 << IDW); i++) seen[i] = 0;
        start = cyc;
        stop  = 0;
        for (int b = 0; b < vec[q] && !stop; b++)
            for (rep = vec[q+1+3*b][31:8]; rep >= 0 && !stop; rep--) begin
                if (vec[p+1][1:0] == 1)
                    while ($urandom(seed) % 3 == 0) begin
                        s_valid <= 0;
                        junk;
                        @(posedge clk);
                        #1;
                    end
                beat(vec[q+1+3*b], vec[q+2+3*b], vec[q+3+3*b]);
                stall = 0;
                @(posedge clk);
                while (s_ready !== 1'b1 && stall < 100 && !(limit != 0 && cyc - start >= limit)) begin
                    stall = stall + 1;
                    @(posedge clk);
                end
                if (stall == 100) begin
                    fail("beat not taken");
                    $display("FAIL: timeout");
                    $finish;
                end
                took = s_ready === 1'b1;
                #1;
                if (took && b == vec[q] - 1 && rep == 0) running = 1;
                if (took && done !== 1'b0) fail("done while loading");
                stop = limit != 0 && cyc - start >= limit;
            end
        s_valid <= 0;
        junk;
        t_end = cyc;
        #1;
        left = 200000 + 200*n;
        while (done !== 1'b1 && left > 0 && !stop) begin
            @(posedge clk);
            #1;
            left = left - 1;
            stop = limit != 0 && cyc - start >= limit;
        end
        if (left == 0) begin
            fail($sformatf("not done, %0d of %0d results", got, n));
            $display("FAIL: timeout");
            $finish;
        end
        if (!stop) begin
            running = 0;
            checks  = checks + 4;
            graphs  = graphs + 1;
            if (err !== e) fail($sformatf("error bits %b, expected %b", err, e));
            if (total !== vec[p+6]) fail($sformatf("%0d triangles, expected %0d", total, vec[p+6]));
            if (got != (e == 0 ? n : 0)) fail($sformatf("%0d results, expected %0d", got, n));
            if (e == 0 && (32'(n_vertices) !== n || 32'(n_edges) !== vec[p+4]))
                fail($sformatf("%0d vertices, %0d edges, expected %0d, %0d", n_vertices, n_edges, n, vec[p+4]));
            if (vec[p+2] != 0 && cyc - t_end > vec[p+2]) fail($sformatf("%0d clocks after the last beat, limit %0d", cyc - t_end, vec[p+2]));
            if ($test$plusargs("clocks")) $display("[%0d] graph %0d: n=%0d edges=%0d triangles=%0d load=%0d run=%0d", ID, graphs, n, n_edges, total,
                                                   t_end - start, cyc - t_end);
        end
    endtask

    integer p, p1, q, k, len, base;
    initial begin
        errors = 0; checks = 0; done_all = 0; seed = 5 + ID; graphs = 0; resets = 0; busy_resets = 0; rmode = 0;
        $readmemh(FILE, vec);
        repeat (1) @(posedge clk);
        #1;
        rst <= 0;
        if (RESETS) begin
            graph(0, 0, p1);
            graph(p1, 0, p1);
            p = p1;
            for (int s = 0; s < 4; s++) begin
              base = 0;
              if (s[0]) graph(0, 0, base);
              len = cyc;
              graph(base, 0, q);
              len = cyc - len;
              for (k = 1; k < len + 5; k++) begin
                graph(base, k, q);
                if (done !== 1'b1) busy_resets = busy_resets + 1;
                rst <= 1;
                s_valid <= 1;                                            // a beat that must not be taken
                junk;
                @(posedge clk);
                #1;
                rst <= 0; s_valid <= 0; running = 0;
                resets = resets + 1;
                #1;
                checks = checks + 1;
                if (done !== 1'b0 || m_valid !== 1'b0 || total !== 0 || err !== 0 || n_vertices !== 0 || n_edges !== 0) fail("outputs after a reset");
                if (s[1]) repeat (6) begin
                    @(posedge clk);
                    #1;
                    if (done !== 1'b0 || m_valid !== 1'b0 || total !== 0 || err !== 0 || n_vertices !== 0 || n_edges !== 0) fail("outputs after a reset");
                end
                if (vec[p] != 1) p = p1;
                graph(p, 0, q);
                p = q;
              end
            end
            while (vec[p] == 1) graph(p, 0, p);
        end else begin
            p = 0;
            while (vec[p] === 1) begin
                graph(p, 0, q);
                p = q;
                if (graphs % 4 == 0) repeat (graphs % 7) @(posedge clk);
                #1;
            end
        end
        if (vec[p] !== 2 || (!RESETS && vec[p+1] !== graphs)) fail("vector file damaged");
        $display("[%0d] IDW=%0d engines=%0d banks=%0d %s: graphs=%0d checks=%0d errors=%0d resets=%0d (%0d under way) clocks=%0d", ID, IDW, 1 << LP, 1 << LB, FILE,
                 graphs, checks, errors, resets, busy_resets, cyc);
        done_all = 1;
    end
endmodule

module tb_triangle_count #(parameter bit EXTENDED = 0);
    localparam int N = EXTENDED ? 7 : 5;
    logic   [N-1:0] done;
    integer errors [N];
    integer checks [N];
    tri_env #(.ID(0), .IDW(7), .LP(2), .LB(2), .BW(6), .KB(2), .FILE("small.hex")) e0 (.done_all(done[0]), .errors(errors[0]), .checks(checks[0]));
    tri_env #(.ID(1), .IDW(6), .LP(0), .LB(1), .BW(5), .KB(1), .FILE("single.hex")) e1 (.done_all(done[1]), .errors(errors[1]), .checks(checks[1]));
    tri_env #(.ID(3), .IDW(7), .LP(2), .LB(2), .BW(6), .KB(2), .FILE("reset.hex"), .RESETS(1)) e3 (.done_all(done[2]), .errors(errors[2]), .checks(checks[2]));
    tri_env #(.ID(5), .IDW(8), .LP(0), .LB(1), .BW(8), .KB(4), .FILE("long.hex")) e5 (.done_all(done[3]), .errors(errors[3]), .checks(checks[3]));
    tri_env #(.ID(6), .IDW(14), .LP(5), .LB(5), .BW(14), .KB(6), .FILE("short_default.hex")) e6 (.done_all(done[4]), .errors(errors[4]), .checks(checks[4]));
    if (EXTENDED) begin : g_ext
        tri_env #(.ID(2), .IDW(10), .LP(4), .LB(2), .BW(10), .KB(4), .FILE("medium.hex")) e2 (.done_all(done[5]), .errors(errors[5]), .checks(checks[5]));
        tri_env #(.ID(4), .IDW(14), .LP(5), .LB(5), .BW(14), .KB(6), .FILE("default.hex")) e4 (.done_all(done[6]), .errors(errors[6]), .checks(checks[6]));
    end

    integer e, c;
    initial begin
        #1;
        wait (&done);
        #1;
        e = 0; c = 0;
        for (int i = 0; i < N; i++) begin
            e = e + errors[i];
            c = c + checks[i];
        end
        if (e == 0 && c > 0) $display("PASS: %0d checks", c);
        else                 $display("FAIL: %0d errors in %0d checks", e, c);
        $finish;
    end
    initial begin
        #100000000;                                                      // 10M clocks
        $display("FAIL: timeout");
        $finish;
    end
endmodule
