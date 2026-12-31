// Testbench for ecc_p256.
//  1. The field unit alone: all pairs of 14 extreme operands and random ones, additions and
//     subtractions in every clock with products every 8 clocks, against wide % arithmetic.
//  2. The core on vectors.hex (gen_vectors.py): results, flags, exact latency, word order,
//     m_last, stalled output, gaps in the input, requests queued behind a running one.
//  3. One-clock resets in every kind of state, each followed at once by a complete request.
//  4. Resets while the input offers a word, which must be dropped, after every number of words.
// A scalar multiplication takes 35065 clocks. The default run does 15 of the 64 accepted requests, all
// 27 refused ones and 60 resets, most of them followed by a refused request, which is answered at once;
// every kind of state is still followed by a complete one. -DEXTENDED runs all 91 requests and 76 resets.
`timescale 1ns/1ps
module tb_ecc_p256;
`ifdef EXTENDED
    localparam bit FULL = 1;
`else
    localparam bit FULL = 0;
`endif
    localparam logic [255:0] P = 256'hffffffff_00000001_00000000_00000000_00000000_ffffffff_ffffffff_ffffffff;
    localparam int LAT = 35065, LAT_CURVE = 59, LAT_RANGE = 1;     // last input word to m_valid

    logic clk = 0;
    always #5 clk = !clk;
    // only the instance under test is clocked, to save simulation time
    logic unit_test = 1;
    wire  clk_fu = clk && unit_test, clk_core = clk && !unit_test;
    int errors = 0;
    int clock = 0;
    always @(posedge clk) clock <= clock + 1;

    task automatic fail(input string s);
        errors++;
        if (errors <= 30) $display("ERROR at clock %0d: %s", clock, s);
    endtask

    // ------------------------------------------------------------------ field unit
    logic [4:0]   u_ra = 0, u_rb = 0, u_xwa = 0;
    logic         u_load = 0, u_sub = 0, u_rm = 0, u_xwe = 0;
    logic [255:0] u_xwd = 0, u_res;
    p256_field_unit fu (.clk(clk_fu), .ra(u_ra), .rb(u_rb), .flip_a(1'b0), .flip_b(1'b0), .mul_load(u_load),
                        .sub(u_sub), .res_mul(u_rm), .res(u_res), .we(1'b0), .wa(5'd0),
                        .xwe(u_xwe), .xwa(u_xwa), .xwd(u_xwd));

    logic [255:0] opnd [32];
    logic [255:0] xa [16], xb [16];         // operands by issue time
    int fu_add = 0, fu_mul = 0, n_wrap = 0, n_borrow = 0, n_eqp = 0;

    function automatic logic [255:0] rnd256();
        for (int i = 0; i < 8; i++) rnd256[32*i +: 32] = $urandom;
    endfunction

    function automatic logic [255:0] corner(input int i);
        case (i)
            0: corner = 0;
            1: corner = 1;
            2: corner = P - 1;
            3: corner = P - 2;
            4: corner = 256'd1 << 255;
            5: corner = {32'hffffffff, 224'd0};
            6: corner = (256'd1 << 224) - 1;
            7: corner = (256'd1 << 96) - 1;
            8: corner = 256'd1 << 96;
            9: corner = {32'hffffffff, 32'd0, {192{1'b1}}};
            10: corner = P >> 1;
            11: corner = (P >> 1) + 1;
            12: corner = 256'hffffffff;
            default: corner = {{4{16'hffff, 16'h0000}}, {8{16'h0000, 16'hffff}}} >> 1;
        endcase
    endfunction

    // One round: load 32 registers, then 32 x 32 or n random pairs. Pair number j is issued in
    // clock j, as a product if j is a multiple of 8, else as a sum or difference.
    task automatic fu_round(input int n, input bit exhaustive, input int shift);
        logic [512:0] full;
        logic [255:0] a, b;
        logic         sb [16];
        int           m;
        for (int i = 0; i < 32; i++) begin
            opnd[i] = i < 14 ? corner(i) : rnd256() % P;
            if (i >= 28) opnd[i] = P - opnd[i - 14];        // sums of exactly p
            @(negedge clk);
            u_xwe = 1; u_xwa = i; u_xwd = opnd[i];
        end
        @(negedge clk);
        u_xwe = 0;
        for (int j = 0; j < n + 16; j++) begin
            // results of earlier clocks
            if (j >= 3 && j - 3 < n && (j - 3) % 8 != 0 && j % 8 != 5) begin
                u_rm = 0;
                #1;
                a = xa[(j - 3) % 16]; b = xb[(j - 3) % 16];
                full = sb[(j - 3) % 16] ? (a >= b ? a - b : {1'b0, a} + P - b) : ({257'd0, a} + b) % P;
                if (sb[(j - 3) % 16]) n_borrow += (a < b);
                else begin
                    n_wrap += ({1'b0, a} + b > P);
                    n_eqp  += ({1'b0, a} + b == P);
                end
                fu_add++;
                if (u_res !== full[255:0]) fail($sformatf("field unit add/sub: %h %h -> %h", a, b, u_res));
            end
            if (j >= 13 && j % 8 == 5) begin
                u_rm = 1;
                #1;
                a = xa[(j - 13) % 16]; b = xb[(j - 13) % 16];
                // product r is right if r < p and r * 2^256 = a * b modulo p
                full = ({257'd0, a} * b) % P;
                fu_mul++;
                if (!(u_res < P) || ({1'b0, u_res, 256'd0} % P) !== full)
                    fail($sformatf("field unit product: %h %h -> %h", a, b, u_res));
            end
            u_load = (j % 8 == 1);
            u_sub  = sb[(j + 15) % 16];
            m = exhaustive ? j + shift : 0;
            u_ra = exhaustive ? m / 32 : $urandom;
            u_rb = exhaustive ? m % 32 : $urandom;
            xa[j % 16] = opnd[u_ra];
            xb[j % 16] = opnd[u_rb];
            sb[j % 16] = $urandom;
            @(negedge clk);
        end
        u_load = 0;
    endtask

    // ------------------------------------------------------------------ core
    logic        rst = 1, s_valid = 0, s_ready, s_gen = 0, m_valid, m_ready = 0, m_last, m_inf, m_err;
    logic [31:0] s_data = 0, m_data;
    ecc_p256 dut (.clk(clk_core), .*);

    logic [1287:0] vec [0:255];
    int nvec;

    // input side: words of request `v`, with idle clocks if gaps is set
    int t_last;                              // clock in which the last word was taken
    task automatic send(input int v, input int gaps, input int nwords);
        logic [1287:0] r;
        logic [767:0]  w;
        int            n;
        r = vec[v];
        w[0   +: 256] = r[1024 +: 256];      // k
        w[256 +: 256] = r[768 +: 256];       // x
        w[512 +: 256] = r[512 +: 256];       // y
        n = r[1280] ? 8 : 24;
        if (nwords < n) n = nwords;
        for (int i = 0; i < n; i++) begin
            while (gaps != 0 && $urandom % 3 == 0) begin
                s_valid = 0; s_data = $urandom; s_gen = $urandom;
                @(negedge clk);
            end
            s_valid = 1;
            s_data  = w[32*i +: 32];
            s_gen   = i == 0 ? r[1280] : $urandom;
            #1;
            for (int t = 0; !s_ready; t++) begin
                if (t == LAT + 1000) begin
                    fail($sformatf("request %0d: word %0d is not taken", v, i));
                    $display("FAIL: %0d errors", errors);
                    $finish;
                end
                @(negedge clk); #1;
            end
            t_last = clock;
            @(negedge clk);
        end
        s_valid = 0; s_data = $urandom; s_gen = $urandom;
    endtask

    // output side: one result, stall: probability in 1/8 that m_ready is low
    int results = 0, n_stall = 0;
    task automatic receive(input int v, input int stall);
        logic [1287:0] r;
        logic [511:0]  e;
        int            lat, t0;
        logic [34:0]   held;
        r = vec[v];
        e = {r[0 +: 256], r[256 +: 256]};
        lat = r[1282] ? LAT_RANGE : r[1283] ? LAT_CURVE : r[1280] ? LAT + 2 : LAT;
        m_ready = 0;
        #1;
        t0 = 0;
        while (!m_valid && t0 < LAT + 200) begin
            if (s_ready) fail("s_ready high during a computation");
            @(negedge clk); #1;
            t0++;
        end
        if (clock - t_last != lat) fail($sformatf("request %0d: latency %0d, expected %0d", v, clock - t_last, lat));
        for (int i = 0; i < 16; i++) begin
            m_ready = 0;
            while ($urandom % 8 < stall) begin
                #1 held = {m_data, m_last, m_inf, m_err};
                @(negedge clk);
                #1 n_stall++;
                if (!m_valid || held !== {m_data, m_last, m_inf, m_err}) fail("output changed while stalled");
            end
            #1;
            if (m_valid !== 1'b1) fail($sformatf("request %0d: word %0d missing", v, i));
            if (m_data !== e[32*i +: 32]) fail($sformatf("request %0d: word %0d is %h, expected %h", v, i, m_data, e[32*i +: 32]));
            if (m_last !== (i == 15)) fail("m_last");
            if (m_inf !== r[1281] || m_err !== (r[1282] | r[1283])) fail($sformatf("request %0d: flags inf %b err %b", v, m_inf, m_err));
            if (s_ready) fail("s_ready high during output");
            m_ready = 1;
            @(negedge clk);
        end
        m_ready = 0;
        #1;
        if (m_valid || !s_ready) fail("not idle after the last word");
        results++;
    endtask

    task automatic reset_now;
        rst = 1;
        @(negedge clk);
        rst = 0;
        #1;
        if (m_valid || !s_ready) fail("not idle after reset");
    endtask

    // Abort request v in the clock in which the sequencer is at (segment, pass, pc) or, for
    // segment 63, `pass` clocks after the last input word, then run request w at once.
    int resets = 0, offered = 0;

    // Send the first n words of request v, reset for some clocks with the following words at the
    // input, then run request w at once.
    task automatic offer_in_reset(input int v, input int n, input int clocks, input int w);
        logic [767:0] d;
        d[0   +: 256] = vec[v][1024 +: 256];
        d[256 +: 256] = vec[v][768 +: 256];
        d[512 +: 256] = vec[v][512 +: 256];
        send(v, 0, n);
        rst = 1;
        for (int i = n; i < n + clocks; i++) begin
            s_valid = 1; s_data = d[32*(i % 24) +: 32]; s_gen = i == 0 ? vec[v][1280] : $urandom;
            #1 if (s_ready) offered++;
            @(negedge clk);
        end
        rst = 0; s_valid = 0;
        #1 if (m_valid || !s_ready) fail("not idle after reset with a word offered");
        resets++;
        send(w, 0, 99);
        receive(w, 0);
    endtask
    task automatic abort_at(input int v, input int seg, input int pass, input int pc, input int w);
        int n;
        send(v, 0, 99);
        n = 0;
        if (seg == 63) repeat (pass) @(negedge clk);
        else while (!(dut.state == dut.RUN && dut.seg_no == seg && dut.pass == pass && dut.pc == pc) && n < 40000) begin
            @(negedge clk);
            n++;
        end
        if (n == 40000) fail("abort point not reached");
        reset_now;
        resets++;
        send(w, 0, 99);
        receive(w, 0);
    endtask

    int g1, p1, c1, r1;                      // a base point, a plain, an off-curve and an out-of-range request
    int n0;
    int list [1:256], nreq;                  // the requests of part 2, in this order
    // Accepted requests of the default run: k = 2, 0, n - 1, 2^256 - 1, n and n + 1, alternating bits, a long run
    // of ones, a published key exchange, points with x or y at either end of the range, random ones.
    function automatic bit chosen(input int v);
        case (v)
            1, 5, 11, 16, 29, 31, 34, 41, 44, 46, 50, 52, 67, 71, 73: chosen = 1;
            default: chosen = 0;
        endcase
    endfunction
    int after;
    int seed;
    initial begin
        if ($value$plusargs("seed=%d", seed)) void'($urandom(seed));
        $readmemh("vectors.hex", vec);
        nvec = vec[0][31:0];

        // 1
        for (int s = 0; s < 8; s++) fu_round(1024, 1, s);    // every pair is a product once
        for (int s = 0; s < 30; s++) fu_round(800, 0, 0);
        $display("field unit: %0d sums and differences (%0d above p, %0d equal to p, %0d borrows), %0d products",
                 fu_add, n_wrap, n_eqp, n_borrow, fu_mul);
        if (n_wrap < 1000 || n_eqp < 20 || n_borrow < 1000) fail("field unit coverage");

        // 2
        @(negedge clk);
        unit_test = 0;
        @(negedge clk);
        reset_now;
        g1 = 0; p1 = 0; c1 = 0; r1 = 0;
        for (int v = 1; v <= nvec; v++) begin
            if (vec[v][1283:1280] == 4'd1) g1 = v;
            if (vec[v][1283:1280] == 4'd0) p1 = v;
            if (vec[v][1283]) c1 = v;
            if (vec[v][1282]) r1 = v;
        end
        nreq = 0;
        for (int v = 1; v <= nvec; v++)
            if (FULL || vec[v][1282] || vec[v][1283] || chosen(v)) begin nreq++; list[nreq] = v; end
        for (int v = 1; v <= nreq; v++) begin
            // every third request offers its first word while the one before is still being computed
            if (v % 3 == 0 && v < nreq) begin
                send(list[v], 0, 99);
                s_valid = 1; s_data = vec[list[v + 1]][1024 +: 32]; s_gen = vec[list[v + 1]][1280];
                receive(list[v], 0);         // the core is idle in this clock and takes the word at its end
                send(list[v + 1], 0, 99);
                receive(list[v + 1], 3);
                v++;
            end else begin
                send(list[v], v % 2, 99);
                receive(list[v], v % 5);
            end
        end
        $display("core: %0d requests, %0d stalled clocks", results, n_stall);
        if (results != nreq || nreq != (FULL ? 91 : 42)) fail("number of results");
        if (n_stall < (FULL ? 300 : 120)) fail("too few stalled clocks");

        // 3
        n0 = results;
        for (int i = 1; i < 24; i += 3) begin                       // while loading
            send(p1, 0, i);
            reset_now;
            resets++;
            send(i % 2 ? c1 : r1, 0, 99);
            receive(i % 2 ? c1 : r1, 0);
        end
        send(p1, 0, 17); reset_now; resets++; send(g1, 0, 99); receive(g1, 0);
        if (FULL) begin send(p1, 0, 5);  reset_now; resets++; send(p1, 0, 99); receive(p1, 0); end
        // the two clocks after the base point request, the first and last words and the wait of the
        // curve check
        for (int i = 0; i < 4; i++) abort_at(g1, 63, i, 0, (FULL || i == 2) ? g1 : c1);
        for (int i = 54; i < 60; i++) abort_at(p1, 63, i, 0, (FULL || i == 57) ? g1 : c1);
        // ladder: first step; the clocks around the change to the next scalar bit; the last step
        if (FULL) begin
            abort_at(p1, 1, 0, 0, g1);
            abort_at(g1, 1, 0, 121, g1);
            abort_at(g1, 1, 1, 0, g1);
            abort_at(g1, 1, 1, 1, p1);
            abort_at(p1, 1, 100, 60, g1);
            abort_at(g1, 1, 255, 121, g1);
            // copy of the result, inversion (single operations and repeated squarings), last products
            abort_at(g1, 2, 0, 3, g1);
            abort_at(g1, 17, 12, 7, g1);
            abort_at(g1, 26, 100, 0, g1);
            for (int i = 25; i < 28; i++) abort_at(g1, 37, 0, i, g1);
            // the wait before the output, and the output
            for (int i = LAT; i < LAT + 5; i++) abort_at(g1, 63, i, 0, g1);
        end else begin
            abort_at(p1, 1, 0, 0, c1);
            abort_at(g1, 1, 0, 121, g1);
            abort_at(g1, 1, 1, 0, r1);
            abort_at(p1, 1, 100, 60, p1);
            abort_at(g1, 26, 100, 0, g1);                    // inversion
            abort_at(g1, 63, LAT + 2, 0, c1);                // the wait before the output
        end
        // Reset after a part of the output, then a good point, one off the curve and one out of
        // range: nothing of the dropped result may show in the zeros of a refused request.
        for (int i = 0; i < 3; i++) begin
            after = i == 0 ? g1 : i == 1 ? c1 : r1;
            send(p1, 0, 99);
            repeat (LAT + 1) @(negedge clk);
            m_ready = 1;
            repeat (6) @(negedge clk);
            m_ready = 0;
            reset_now;
            resets++;
            send(after, 0, 99);
            receive(after, 0);
        end
        // 4
        for (int i = 0; i < 24; i++) begin
            if (FULL) after = i % 4 == 0 ? p1 : i % 4 == 1 ? c1 : i % 4 == 2 ? r1 : g1;
            else      after = i == 23 ? p1 : i % 2 ? c1 : r1;
            offer_in_reset(p1, i, 1, after);
        end
        for (int i = 0; i < 8; i++) offer_in_reset(g1, i, 1, (FULL ? i % 2 : i == 7) ? g1 : c1);
        for (int i = 0; i < 4; i++) offer_in_reset(p1, 5 + 6 * i, 3, FULL ? (i % 2 ? p1 : g1) : i % 2 ? r1 : c1);
        if (offered != 24 + 8 + 12) fail("words offered during a reset");
        $display("resets: %0d, words offered during them: %0d, requests completed after them: %0d", resets, offered, results - n0);
        if (results - n0 != resets || resets != (FULL ? 76 : 64)) fail("results after resets");
        if (errors == 0) $display("PASS");
        else             $display("FAIL: %0d errors", errors);
        $finish;
    end

    initial begin
        #(64'd10 * 40000 * 400);
        $display("FAIL: timeout");
        $finish;
    end
endmodule
