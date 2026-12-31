// Bench for lattice_qcd: the two arithmetic units alone, a small lattice (2 x 8 x 4 x 8) through every function, and the default
// size. The reference applies the same operations in the same order with the simulator's double precision, rounded to binary32
// after each one, and must agree bit by bit. On the small lattice the results are also compared with those of gen_fields.py, which
// come from the full gamma matrices in double precision.
// The standard run has fewer operand pairs, D and its adjoint on random fields, and then short_checks and a few resets on fields that
// are equal at nearly all sites, which simulate fast. Define LATTICE_QCD_FULL for everything; that takes well over an hour.
`timescale 1ns/1ps

// ------------------------------------------------------------------------- binary32 on top of real
package lq_ref;
    localparam logic [31:0] QNAN = 32'h7fc0_0000;
    function automatic real wide(input logic [31:0] a);
        if (a[30:23] == 8'd0)        wide = $bitstoreal({a[31], 63'd0});
        else if (a[30:23] == 8'd255) wide = $bitstoreal({a[31], 11'h7ff, a[22:0], 29'd0});
        else                         wide = $bitstoreal({a[31], 11'(a[30:23]) + 11'd896, a[22:0], 29'd0});
    endfunction
    // the exact sum or product of two binary32 numbers rounded to 53 bits and then to 24 is the correctly rounded one
    function automatic logic [31:0] narrow(input real r);
        logic [63:0] d;
        logic [34:0] m;
        int          e;
        d = $realtobits(r);
        m = {1'b0, d[62:29]} + 35'(d[28] && (d[27:0] != 0 || d[29]));
        e = int'(m[34:23]) - 896;
        if (d[62:52] == 11'h7ff) narrow = (d[51:0] != 0) ? QNAN : {d[63], 8'hff, 23'd0};
        else if (e < 1)          narrow = {d[63], 31'd0};
        else if (e > 254)        narrow = {d[63], 8'hff, 23'd0};
        else                     narrow = {d[63], 8'(e), m[22:0]};
    endfunction
    function automatic logic [31:0] add(input logic [31:0] a, b);
        add = narrow(wide(a) + wide(b));
    endfunction
    function automatic logic [31:0] mul(input logic [31:0] a, b);
        mul = narrow(wide(a) * wide(b));
    endfunction
    // operands around every limit of the format
    function automatic logic [31:0] odd_number(input int kind);
        logic [31:0] r;
        r = $urandom;
        case (kind)
            0:       odd_number = r;
            1:       odd_number = {r[31], 8'd0, r[22:0]};                       // subnormal
            2:       odd_number = {r[31], 8'(r[24:23]), r[22:0]};               // least normal
            3:       odd_number = {r[31], 8'd252 + 8'(r[24:23]), r[22:0]};      // largest, infinity's exponent
            4:       odd_number = {r[31], 31'd0};
            5:       odd_number = {r[31], 8'hff, 23'd0};
            6:       odd_number = {r[31], 8'd127 + 8'(r[24:23]), 23'd0};
            7:       odd_number = {r[31], 8'd126 + 8'(r[24:23]), {23{1'b1}}};
            8:       odd_number = {r[31], 8'd100 + 8'(r[27:23]), r[22:0]};
            default: odd_number = {r[31], 8'd126 + 8'(r[24:23]), r[22:0]};
        endcase
    endfunction
endpackage


// ------------------------------------------------------------------------- the adder and the multiplier
module fp_env #(parameter int N = 400000) (
    input  logic clk,
    output logic finished,
    output int   errors, checks
);
    import lq_ref::*;
    // pairs random draws do not find: products above a tie by their lowest bit alone (4 with the leading one in the top place, 4 below
    // it), then products just under 2^-126 that rounding brings up to it (4) and that stay under it (4)
    localparam int EDGES = 16;
    localparam logic [64*EDGES-1:0] EDGE = {
        64'h3df814e9_4eb20359, 64'hb263b229_271e0a19, 64'h2e71e0c1_aef2af41, 64'hb9b59eef_b35f500f,
        64'h432a9ebb_4609f673, 64'hb5346c6f_3732728f, 64'h4c0585a1_d34f9e61, 64'hdbaf4d4d_da20b385,
        64'h0dad1634_323d50c4, 64'ha085da84_1f74ce08, 64'h216b3843_9e8b4eda, 64'haf60597b_90920ecc,
        64'h0cf3ec28_33065677, 64'h999e7821_264ec73d, 64'h2f9ba95a_9052820d, 64'h9cde0730_a31395be};
    logic [31:0] a = 0, b = 0, s, p;
    logic [31:0] es [0:4], ep [0:4];
    int          n = 0, seen_inf = 0, seen_nan = 0, seen_zero = 0;
    lq_fadd u_add (.clk(clk), .a(a), .b(b), .s(s));
    lq_fmul u_mul (.clk(clk), .a(a), .b(b), .p(p));
    initial begin errors = 0; checks = 0; finished = 0; end
    logic [31:0] x, y;
    always @(posedge clk) if (!finished) begin
        if (n < N) begin
            x = odd_number($urandom_range(9));
            y = odd_number($urandom_range(9));
            case (n % 8)
                1: y = {y[31], x[30:0]};                                            // equal size
                2: y = {!x[31], x[30:0] + 31'($urandom_range(4)) - 31'd2};          // nearly cancels
                3: y = {y[31], x[30:23] - 8'($urandom_range(28)), y[22:0]};         // every alignment
                4: y = {y[31], 8'd127 - x[30:23] - 8'($urandom_range(2)) + 8'd0, y[22:0]};          // product about 2^-126
                5: y = {y[31], 8'(9'd381 - 9'(x[30:23]) - 9'($urandom_range(2))), y[22:0]};         // product about 2^128
                6: y = {y[31], x[30:23] - 8'($urandom_range(26, 22)), {20{y[0]}}, y[2:0]};
                default: ;
            endcase
        end else if (n < N + EDGES) {x, y} = EDGE[64*(EDGES - 1 - (n - N)) +: 64];
        a <= x;
        b <= y;
        es[0] <= add(x, y);
        ep[0] <= mul(x, y);
        for (int k = 1; k < 5; k++) begin
            es[k] <= es[k-1];
            ep[k] <= ep[k-1];
        end
        n <= n + 1;
        if (n >= 6) begin
            checks += 2;
            if (s !== es[4]) bad("sum", s, es[4]);
            if (p !== ep[3]) bad("product", p, ep[3]);
            if (p[30:0] == 31'h7f80_0000) seen_inf++;
            if (p == QNAN) seen_nan++;
            if (p[30:0] == 0) seen_zero++;
        end
        if (n == N + EDGES + 6) begin
            $display("arithmetic: %0d sums and products; infinity %0d, NaN %0d, zero %0d times", N + EDGES, seen_inf, seen_nan, seen_zero);
            finished <= 1;
        end
    end
    task automatic bad(input string what, input logic [31:0] got, want);
        errors++;
        if (errors <= 10) $display("FAIL %s: got %h, expected %h, item %0d", what, got, want, n);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask
endmodule


// ------------------------------------------------------------------------- a lattice
module lat_env #(
    parameter int LX = 2, LY = 8, LZ = 4, LT = 8, FULL = 0, ALL = 1
) (
    input  logic clk,
    input  logic start_env,
    output logic finished,
    output int   errors, checks
);
    import lq_ref::*;
    localparam int LINES = LY * LZ * LT, V = LX * LINES, SW = $clog2(V), DRAIN = 43;
    logic          rst = 1, wr_valid = 0, wr_ready, rd_valid = 0, rd_ready, rd_dvalid, start = 0, dagger = 0, busy, done;
    logic [1:0]    wr_sel = 0;
    logic [SW-1:0] wr_site = 0, rd_site = 0;
    logic [5:0]    wr_word = 0;
    logic [3:0]    rd_word = 0;
    logic [63:0]   wr_data = 0, rd_data;
    logic [15:0]   sweeps = 0;
    logic [31:0]   kappa = 0;
    lattice_qcd #(.LX(LX), .LY(LY), .LZ(LZ), .LT(LT)) dut (.*);

    int now = 0;
    always @(posedge clk) now <= now + 1;
    initial begin errors = 0; checks = 0; finished = 0; end
    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL (LX=%0d) %s, clock %0d", LX, what, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // ------------------------------------------------------------ reference: fields as binary32 words, real part first
    logic [31:0] mx [0:24*V-1], mb [0:24*V-1], mn [0:24*V-1], mu [0:72*V-1], keep [0:24*V-1];
    // gamma matrices, rows from spin 0, columns likewise: 0 empty, 1: 1, 2: i, 3: -1, 4: -i
    localparam logic [255:0] GAMMA = {64'h0002_0020_0400_4000, 64'h0003_0010_0100_3000, 64'h0020_0004_4000_0200, 64'h0010_0001_1000_0100};
    function automatic int G(input int k);
        G = int'(GAMMA[255 - 4*k -: 4]);
    endfunction
    // c * i^(g-1), and its negative
    function automatic logic [63:0] phase(input logic [31:0] re, im, input int g, input bit neg);
        logic [31:0] r, i;
        case (g)
            1:       begin r = re;                     i = im;                     end
            2:       begin r = im ^ 32'h8000_0000;     i = re;                     end
            3:       begin r = re ^ 32'h8000_0000;     i = im ^ 32'h8000_0000;     end
            default: begin r = im;                     i = re ^ 32'h8000_0000;     end
        endcase
        phase = {i[31] ^ neg, i[30:0], r[31] ^ neg, r[30:0]};
    endfunction
    function automatic int neighbour(input int s, input int m, input int d);
        int x, y, z, t;
        x = s % LX;
        y = (s / LX) % LY;
        z = (s / (LX * LY)) % LZ;
        t = s / (LX * LY * LZ);
        case (m)
            0:       x = (x + d + LX) % LX;
            1:       y = (y + d + LY) % LY;
            2:       z = (z + d + LZ) % LZ;
            default: t = (t + d + LT) % LT;
        endcase
        neighbour = x + LX * (y + LY * (z + LZ * t));
    endfunction
    logic [31:0] term [0:7][0:23];                  // contribution of each direction
    logic [31:0] h [0:5], w [0:5], acc [0:1], pr [0:3], pi;
    task automatic direction(input int s, input int k, input bit dag);
        int          m, n, l, g, uw, part;
        bit          back, minus;
        logic [63:0] q;
        m     = k / 2;
        back  = (k % 2 == 1);
        minus = (back == dag);                      // 1 - G forward, 1 + G backward; the other way round for the adjoint
        n     = neighbour(s, m, back ? -1 : 1);
        l     = back ? n : s;
        for (int a = 0; a < 2; a++) begin
            for (int p = 0; p < 4; p++) if (G(16*m + 4*a + p) != 0) part = p;
            g = G(16*m + 4*a + part);
            for (int c = 0; c < 3; c++) begin
                q = phase(mx[24*n + 6*part + 2*c], mx[24*n + 6*part + 2*c + 1], g, minus);
                h[2*c]     = add(mx[24*n + 6*a + 2*c], q[31:0]);
                h[2*c + 1] = add(mx[24*n + 6*a + 2*c + 1], q[63:32]);
            end
            for (int r = 0; r < 3; r++) begin
                for (int c = 0; c < 3; c++) begin
                    uw = 72*l + 18*m + (back ? 6*c + 2*r : 6*r + 2*c);
                    pi = mu[uw + 1] ^ {back, 31'd0};
                    pr[0] = add(mul(mu[uw], h[2*c]), mul(pi, h[2*c + 1]) ^ 32'h8000_0000);
                    pr[1] = add(mul(mu[uw], h[2*c + 1]), mul(pi, h[2*c]));
                    acc[0] = (c == 0) ? pr[0] : add(acc[0], pr[0]);
                    acc[1] = (c == 0) ? pr[1] : add(acc[1], pr[1]);
                end
                term[k][6*a + 2*r]     = acc[0];
                term[k][6*a + 2*r + 1] = acc[1];
                q = phase(acc[0], acc[1], G(16*m + 4*part + a), minus);
                term[k][6*part + 2*r]     = q[31:0];
                term[k][6*part + 2*r + 1] = q[63:32];
            end
        end
    endtask
    // A site is plain if it holds the same numbers as site 1. All sites with only plain numbers at their inputs give the same result,
    // which is computed once; with random fields there are none.
    logic        x_plain [0:V-1], bu_plain [0:V-1];
    logic [31:0] common [0:23];
    task automatic ref_sweep(input logic [31:0] kap, input bit dag);
        logic [31:0] e;
        logic        plain, have_common;
        have_common = 0;
        for (int s = 0; s < V; s++) begin
            x_plain[s]  = 1;
            bu_plain[s] = 1;
            for (int j = 0; j < 24 && x_plain[s]; j++)  x_plain[s]  = mx[24*s + j] === mx[24 + j];
            for (int j = 0; j < 24 && bu_plain[s]; j++) bu_plain[s] = mb[24*s + j] === mb[24 + j];
            for (int j = 0; j < 72 && bu_plain[s]; j++) bu_plain[s] = mu[72*s + j] === mu[72 + j];
        end
        for (int s = 0; s < V; s++) begin
            plain = bu_plain[s];
            for (int k = 0; k < 8 && plain; k++)
                plain = x_plain[neighbour(s, k / 2, k % 2 ? -1 : 1)] && bu_plain[neighbour(s, k / 2, k % 2 ? -1 : 1)];
            if (plain && have_common) begin
                for (int j = 0; j < 24; j++) mn[24*s + j] = common[j];
            end else begin
                for (int k = 0; k < 8; k++) direction(s, k, dag);
                for (int j = 0; j < 24; j++) begin
                    e = add(add(add(term[0][j], term[1][j]), add(term[2][j], term[3][j])), add(add(term[4][j], term[5][j]), add(term[6][j], term[7][j])));
                    mn[24*s + j] = add(mb[24*s + j], mul(kap, e));
                    if (plain) common[j] = mn[24*s + j];
                end
                if (plain) have_common = 1;
            end
        end
        for (int i = 0; i < 24 * V; i++) mx[i] = mn[i];
    endtask

    // ------------------------------------------------------------ direct access to the memories, for speed
    event put_x, put_bu, get_x;
    int   n_direct = 0;
    for (genvar k = 0; k < 8; k++) begin : g_bank
        for (genvar i = 0; i < LX; i++) begin : g_x
            for (genvar c = 0; c < 12; c++) begin : g_c
                int s;
                always @(put_x) for (int n = 0; n < LINES; n++)
                    if ((n % LY + 2 * ((n / LY) % LZ) + 3 * (n / (LY * LZ))) % 8 == k) begin
                        s = LX * n + i;
                        if (dut.cur) dut.g_bank[k].g_x[i].g_c[c].u_1.mem[n / 8] = {mx[24*s + 2*c + 1], mx[24*s + 2*c]};
                        else         dut.g_bank[k].g_x[i].g_c[c].u_0.mem[n / 8] = {mx[24*s + 2*c + 1], mx[24*s + 2*c]};
                    end
                always @(get_x) for (int n = 0; n < LINES; n++)
                    if ((n % LY + 2 * ((n / LY) % LZ) + 3 * (n / (LY * LZ))) % 8 == k) begin
                        s = LX * n + i;
                        n_direct++;
                        if ((dut.cur ? dut.g_bank[k].g_x[i].g_c[c].u_1.mem[n / 8] : dut.g_bank[k].g_x[i].g_c[c].u_0.mem[n / 8])
                            !== {mx[24*s + 2*c + 1], mx[24*s + 2*c]}) fail($sformatf("memory of x, site %0d word %0d", s, c));
                    end
            end
        end
    end
    for (genvar i = 0; i < LX; i++) begin : g_mem
        for (genvar c = 0; c < 12; c++) begin : g_b
            always @(put_bu) for (int n = 0; n < LINES; n++)
                dut.g_mem[i].g_b[c].u_b.mem[n] = {mb[24*(LX*n + i) + 2*c + 1], mb[24*(LX*n + i) + 2*c]};
        end
        for (genvar c = 0; c < 9; c++) begin : g_u
            always @(put_bu) for (int n = 0; n < LINES; n++)
                dut.g_mem[i].g_u[c].u_x.mem[n] = {mu[72*(LX*n + i) + 2*c + 1], mu[72*(LX*n + i) + 2*c]};
            for (genvar m = 1; m < 4; m++) begin : g_mu
                for (genvar h2 = 0; h2 < 2; h2++) begin : g_half
                    localparam int B = (m == 1) ? 1 : (m == 2) ? LY : LY * LZ;  // lines from a site to its neighbour in mu
                    int a;
                    always @(put_bu) begin
                        a = 0;
                        for (int n = 0; n < LINES; n++) if ((n / B) % 2 == h2) begin
                            dut.g_mem[i].g_u[c].g_mu[m].g_half[h2].u_m.mem[a] =
                                {mu[72*(LX*n + i) + 18*m + 2*c + 1], mu[72*(LX*n + i) + 18*m + 2*c]};
                            a = a + 1;
                        end
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------ continuous checks: handshake, run length, read latency
    logic        in_run = 0, due = 0;
    int          t_done = 0, n_runs = 0, n_reads = 0, n_done = 0;
    logic [4:0]  rv = 0;
    logic [63:0] rx [0:4];
    always @(posedge clk) begin
        if (rst) begin
            in_run <= 0;
            due    <= 0;
            rv     <= 0;
        end else begin
            if (busy !== in_run) fail("busy");
            if (wr_ready !== !in_run || rd_ready !== !in_run) fail("ready");
            if (done !== due) fail("done");
            if (done === 1'b1) n_done++;
            due <= 0;
            if (start && !in_run) begin
                n_runs++;
                if (sweeps == 0) due <= 1;
                else begin
                    in_run <= 1;
                    t_done <= now + int'(sweeps) * (LINES + DRAIN);
                end
            end
            if (in_run && now == t_done) begin
                in_run <= 0;
                due    <= 1;
            end
            if (rd_dvalid !== rv[4]) fail("rd_dvalid");
            if (rv[4]) begin
                checks++;
                if (rd_data !== rx[4]) fail($sformatf("read %h, expected %h", rd_data, rx[4]));
            end
            rv <= {rv[3:0], rd_valid && !in_run};
            if (rd_valid && !in_run) n_reads++;
        end
        rx[0] <= {mx[24*rd_site + 2*rd_word + 1], mx[24*rd_site + 2*rd_word]};
        for (int k = 1; k < 5; k++) rx[k] <= rx[k-1];
    end

    // ------------------------------------------------------------ host side
    task automatic idle_bus();
        wr_valid <= 0;
        wr_sel   <= 2'($urandom);
        wr_site  <= SW'($urandom);
        wr_word  <= 6'($urandom);
        wr_data  <= {$urandom, $urandom};
        rd_valid <= 0;
    endtask
    task automatic put(input int sel, input int s, input int word, input logic [63:0] d);           // one write, reference too
        wr_valid <= 1;
        wr_sel   <= 2'(sel);
        wr_site  <= SW'(s);
        wr_word  <= 6'(word);
        wr_data  <= d;
        @(posedge clk);
        while (wr_ready !== 1'b1) begin
            if (now > t_done + 1000) begin
                $display("FAIL (LX=%0d) port stuck at clock %0d", LX, now);
                $finish;
            end
            @(posedge clk);
        end
        if (sel == 3) begin
            if (word < 36) {mu[72*s + 2*word + 1], mu[72*s + 2*word]} <= d;
        end else if (word < 12) begin
            if (sel != 1) {mx[24*s + 2*word + 1], mx[24*s + 2*word]} <= d;
            if (sel != 0) {mb[24*s + 2*word + 1], mb[24*s + 2*word]} <= d;
        end
        wr_valid <= 0;
    endtask
    task automatic get(input int s, input int word);
        rd_valid <= 1;
        rd_site  <= SW'(s);
        rd_word  <= 4'(word);
        @(posedge clk);
        rd_valid <= 0;
    endtask
    task automatic get_some(input int n);           // stride 1235: every word of every lane
        for (int k = 0; k < n; k++) get(((k * 1235 + 11) % (12 * V)) / 12, ((k * 1235 + 11) % (12 * V)) % 12);
        repeat (7) @(posedge clk);
    endtask
    task automatic wait_done();
        @(posedge clk);
        while (done !== 1'b1) begin
            if (now > t_done + 1000) begin
                $display("FAIL (LX=%0d) hang at clock %0d", LX, now);
                $finish;
            end
            @(posedge clk);
        end
    endtask
    task automatic run(input int n, input logic [31:0] k, input bit d);         // returns in the clock in which done is high
        start  <= 1;
        sweeps <= 16'(n);
        kappa  <= k;
        dagger <= d;
        @(posedge clk);
        start  <= 0;
        sweeps <= 16'($urandom);                    // must not matter after the start
        kappa  <= $urandom;
        dagger <= 1'($urandom);
        #1;                                         // reads and writes taken together with the start come first
        for (int i = 0; i < n; i++) ref_sweep(k, d);
        wait_done();
    endtask
    task automatic check_x();
        -> get_x;
        #1 checks += 12 * V;
    endtask

    // kinds of field: 0 ordinary numbers, 1 few values that cancel often, 2 with numbers at the limits of the format
    function automatic logic [31:0] value(input int kind);
        case (kind)
            0:       value = {1'($urandom), 8'($urandom_range(127, 120)), 23'($urandom)};
            1:       value = {1'($urandom), ($urandom_range(3) == 0) ? 31'd0 : 31'h3f80_0000};
            default: value = ($urandom_range(999) < 6) ? odd_number($urandom_range(7, 1)) : {1'($urandom), 8'($urandom_range(180, 74)), 23'($urandom)};
        endcase
    endfunction
    task automatic new_x(input int kind);
        for (int i = 0; i < 24 * V; i++) mx[i] = value(kind);
        -> put_x;
        #1;
    endtask
    // the same values everywhere except in one line of 16 (in the standard run: the last line and one more): few signals change, which makes the simulation fast
    task automatic new_sparse(input bit all);                   // all: b and the links as well
        int pick;
        pick = $urandom_range(LINES - 2, 1);
        for (int i = 0; i < 24; i++) mx[i] = value(0);
        for (int i = 24; i < 24 * V; i++) mx[i] = mx[i % 24];
        for (int n = 0; n < LINES; n++) if (ALL != 0 ? $urandom_range(15) == 0 : n == LINES - 1 || n == pick)
            for (int i = 24 * LX * n; i < 24 * LX * (n + 1); i++) mx[i] = value(0);
        if (all) begin
            for (int i = 0; i < 24 * V; i++) mb[i] = (i < 24) ? value(0) : mb[i % 24];
            for (int i = 0; i < 72 * V; i++) mu[i] = (i < 72) ? value(0) : mu[i % 72];
            -> put_bu;
        end
        -> put_x;
        #1;
    endtask
    task automatic new_bu(input int kind);
        for (int i = 0; i < 24 * V; i++) mb[i] = value(kind);
        for (int i = 0; i < 72 * V; i++) mu[i] = value(kind);
        -> put_bu;
        #1;
    endtask
    logic [31:0] file [0:1];
    real         worst;
    logic [31:0] gold [0:(FULL != 0 ? 0 : 192*V-1)];
    task automatic compare(input int from, input real tol);     // reference against the double precision result of the generator
        real d;
        worst = 0;
        for (int i = 0; i < 24 * V; i++) begin
            d = wide(mx[i]) - wide(gold[from + i]);
            if (d < 0) d = -d;
            if (!(d <= worst)) worst = d;
        end
        checks++;
        $display("largest difference from the double precision result: %g, clock %0d", worst, now);
        $fflush;
        if (!(worst < tol)) fail("double precision result");
    endtask

    task automatic load(input bit with_b);                      // the fields of the generator; without b: b = x
        for (int i = 0; i < 24 * V; i++) begin
            mx[i] = gold[i];
            mb[i] = gold[with_b ? 24*V + i : i];
        end
        for (int i = 0; i < 72 * V; i++) mu[i] = gold[48*V + i];
        -> put_x;
        -> put_bu;
        #1;
    endtask
    logic [63:0] right [0:2047];
    int          r_n, r_a;
    task automatic spoil(input int nx, nb, nu);                 // remember the right values, put others in their place
        r_n = 0;
        for (int k = 0; k < nx; k++) begin
            r_a = (k * 1235 + 77) % (12 * V);
            right[r_n] = {mx[2*r_a + 1], mx[2*r_a]};
            {mx[2*r_a + 1], mx[2*r_a]} = {value(0), value(0)};
            r_n = r_n + 1;
        end
        for (int k = 0; k < nb; k++) begin
            r_a = (k * 1235 + 77) % (12 * V);
            right[r_n] = {mb[2*r_a + 1], mb[2*r_a]};
            {mb[2*r_a + 1], mb[2*r_a]} = {value(0), value(0)};
            r_n = r_n + 1;
        end
        for (int k = 0; k < nu; k++) begin
            r_a = (k * 1235 + 77) % (36 * V);
            right[r_n] = {mu[2*r_a + 1], mu[2*r_a]};
            {mu[2*r_a + 1], mu[2*r_a]} = {value(0), value(0)};
            r_n = r_n + 1;
        end
        -> put_x;
        -> put_bu;
        #1;
    endtask
    task automatic repair(input int nx, nb, nu);                // the right values through the port, with gaps
        r_n = 0;
        for (int k = 0; k < nx + nb + nu; k++) begin
            r_a = ((k < nx ? k : k < nx + nb ? k - nx : k - nx - nb) * 1235 + 77) % ((k < nx + nb) ? 12 * V : 36 * V);
            put(k < nx ? 0 : k < nx + nb ? 1 : 3, r_a / ((k < nx + nb) ? 12 : 36), r_a % ((k < nx + nb) ? 12 : 36), right[r_n]);
            r_n = r_n + 1;
            if ($urandom_range(15) == 0) begin
                idle_bus();
                repeat ($urandom_range(3)) @(posedge clk);
            end
        end
        @(posedge clk) #1;
    endtask

    // For each kind of write: a write of wrong values, a read and a start are held from the second clock of a run to its last and have to
    // be refused; in the clock of done another write and the read are taken. Wrong values in b or the links show in the next run.
    task automatic held_offers();
        int place, n_sw;
        for (int sel = (ALL != 0 ? 0 : 2); sel < 4; sel++) begin
            new_sparse(sel == 0);
            place = $urandom_range(V - 1);
            n_sw  = (ALL == 0 && sel == 2) ? 2 : 1;
            fork
                run(n_sw, 32'h3e00_0000, 1'(sel));
                begin
                    @(posedge clk);
                    #2;
                    wr_valid = 1;
                    wr_sel   = 2'(sel);
                    wr_site  = SW'(place);
                    wr_word  = 6'd7;
                    wr_data  = {32'h4110_0000, 32'hc120_0000};
                    rd_valid = 1;
                    rd_site  = SW'(place);
                    rd_word  = 4'd7;
                    start    = 1;
                    repeat (n_sw * (LINES + DRAIN)) begin
                        @(posedge clk);
                        if (busy !== 1'b1) fail("run too short");
                    end
                    start <= 0;
                    put(sel, (place + 1) % V, 7, {value(0), value(0)});
                    rd_valid <= 0;
                end
            join
            repeat (7) @(posedge clk);
            check_x();
        end
        held_start();
    endtask

    task automatic held_start();                                // the second run is taken in the clock in which done is high
        start  <= 1;
        sweeps <= 16'd1;
        kappa  <= 32'h3e80_0000;
        dagger <= 0;
        @(posedge clk);
        #1 ref_sweep(32'h3e80_0000, 0);
        wait_done();
        start <= 0;
        #1 ref_sweep(32'h3e80_0000, 0);
        wait_done();
        check_x();
    endtask

    task automatic short_checks();
        new_sparse(1);
        fork                                                    // a run started together with a write to x and b
            put(2, V - 1, 11, {value(0), value(0)});
            #1 run(1, 32'hbe00_0000, 0);
        join
        check_x();
        held_offers();
        run(0, 32'h3f80_0000, 0);                               // no sweep: x stays
        check_x();
        $display("short checks, clock %0d", now);
        $fflush;
    endtask

    // clocks of a sweep at which the reset sweep strikes: every one around its two ends and the last line, some in between
    function automatic bit reset_here(input int p);
        if (ALL == 0) reset_here = 0;                           // two places, see below
        else reset_here = p < 4 || p >= LINES + DRAIN - 4 || (p >= LINES - 3 && p < LINES + 3) || p % ((p < LINES) ? 61 : 7) == 0;
    endfunction
    int n_reset = 0, n_port, a, seen_nan, seen_inf;
    initial begin
        wait (start_env);
        idle_bus();
        @(posedge clk);
        rst <= 0;
        @(posedge clk);
        if (FULL == 0) begin
            $readmemh("fields.hex", gold);
            if (^gold[192*V-1] === 1'bx) begin
                $display("FAIL: fields.hex incomplete");
                $finish;
            end
            // the fields go straight into the memories, with wrong values in places spread over all of them; the port corrects these
            load(1);
            for (int i = 0; i < 24 * V; i++) mb[i] = 0;
            n_port = (ALL != 0) ? 700 : 80;
            spoil(n_port, 0, 2 * n_port);
            repair(n_port, 0, 2 * n_port);
            for (int k = 0; k < 100; k++)                       // word numbers that do not exist
                put(k % 4, $urandom_range(V - 1), $urandom_range(k < 50 ? 63 : 44, k % 4 == 3 ? 36 : 12), {value(0), value(0)});
            idle_bus();
            get_some(n_port);
            $display("fields written and read back, clock %0d", now);
            $fflush;
            // D and its adjoint
            for (int i = 0; i < 24 * V; i++) keep[i] = mx[i];
            run(1, 32'h3f80_0000, 0);
            get_some(ALL != 0 ? 500 : 100);
            compare(120*V, 1e-5);
            check_x();
            // the adjoint, in the standard run on a field that is zero outside one line of y
            for (int i = 0; i < 24 * V; i++) mx[i] = (ALL != 0 || i / (24 * LX * LY) == LZ * LT - 1) ? keep[i] : 32'd0;
            -> put_x;
            #1 run(1, 32'h3f80_0000, 1);
            check_x();
            if (ALL == 0) $readmemh("adjoint.hex", gold, 144*V, 168*V - 1);
            compare(144*V, 1e-5);
            if (ALL == 0) short_checks();
            else begin
                // solver loop
                load(1);
                spoil(0, 500, 0);
                repair(0, 500, 0);
                run(3, 32'h3de1_47ae, 0);
                check_x();
                compare(168*V, 1e-4);
                // x and b in one write, then the Wilson matrix; the run starts together with the last write
                load(0);
                for (int k = 0; k < 300; k++) begin
                    a = (k * 1235 + 77) % (12 * V - 1);
                    put(2, a / 12, a % 12, {value(0), value(0)});
                end
                fork
                    put(2, V - 1, 11, {value(0), value(0)});
                    #1 run(1, 32'hbe00_0000, 0);
                join
                check_x();
                // a new run in the clock of done, with a read of the last result in the same clock and one that waits for the end
                fork
                    run(2, 32'h3e00_0000, 1);
                    begin
                        get(V - 1, 11);
                        repeat (3) @(posedge clk);
                        rd_valid <= 1;                              // refused while busy
                        wr_valid <= 1;
                        repeat (200) begin
                            wr_sel  <= 2'($urandom);
                            rd_site <= SW'($urandom);
                            wr_site <= SW'($urandom);
                            wr_word <= 6'($urandom_range(14));
                            start   <= 1'($urandom);
                            sweeps  <= 16'($urandom_range(3));
                            dagger  <= !dagger;
                            @(posedge clk);
                        end
                        rd_valid <= 0;
                        wr_valid <= 0;
                        start    <= 0;
                    end
                join
                check_x();
                // start held high: the second run is taken in the clock in which done is high
                start  <= 1;
                sweeps <= 16'd1;
                kappa  <= 32'h3e80_0000;
                dagger <= 0;
                @(posedge clk);
                #1 ref_sweep(32'h3e80_0000, 0);
                wait_done();
                start <= 0;
                #1 ref_sweep(32'h3e80_0000, 0);
                wait_done();
                check_x();
                // a read in the clock of a write to the same place gives the old value, one in the next clock the new one
                for (int k = 0; k < 40; k++) begin
                    a = $urandom_range(V - 1);
                    fork
                        put(k % 2 * 2, a, k % 12, {value(0), value(0)});
                        begin get(a, k % 12); get(a, k % 12); end
                    join
                end
                held_offers();
                run(0, 32'h3f80_0000, 0);                           // no sweep: x stays
                check_x();
                run(0, 32'h3f80_0000, 0);
                get_some(100);
                $display("runs and handshake, clock %0d", now);
                $fflush;
                // numbers that cancel, and numbers at the limits
                for (int k = 0; k < 4; k++) begin
                    new_x(k == 0 ? 1 : 2);
                    new_bu(k == 0 ? 1 : 2);
                    run(1, k == 3 ? 32'h7e80_0000 : k == 2 ? 32'h0180_0000 : 32'h3f80_0000, 1'(k));
                    check_x();
                    seen_nan = 0;
                    seen_inf = 0;
                    for (int i = 0; i < 24 * V; i++) begin
                        if (mx[i] == QNAN) seen_nan++;
                        if (mx[i][30:0] == 31'h7f80_0000) seen_inf++;
                    end
                    $display("field %0d: %0d NaN and %0d infinities of %0d results", k, seen_nan, seen_inf, 24 * V);
                    $fflush;
                    if (k >= 1 && (seen_nan < 20 || seen_nan > 12 * V)) fail("no useful field");
                end
                $display("special numbers, clock %0d", now);
                $fflush;
                // sweep counter: a long run; after its first sweep the counter is set to a number with ones at both ends, after the second to 1
                new_x(0);
                new_bu(0);
                for (int i = 0; i < 24 * V; i++) mb[i] = 0;
                -> put_bu;
                #1;
                ref_sweep(32'h3d00_0000, 0);
                start  <= 1;
                sweeps <= 16'hffff;
                kappa  <= 32'h3d00_0000;
                dagger <= 0;
                @(posedge clk);
                start <= 0;
                repeat (LINES + DRAIN + 20) @(posedge clk);
                checks++;
                if (dut.left !== 16'hfffe) fail("sweeps left");
                #1 dut.left = 16'h8101;
                t_done = t_done - 65532 * (LINES + DRAIN);
                ref_sweep(32'h3d00_0000, 0);
                repeat (LINES + DRAIN) @(posedge clk);
                checks++;
                if (dut.left !== 16'h8100) fail("sweeps left");
                #1 dut.left = 16'd1;
                ref_sweep(32'h3d00_0000, 0);
                wait_done();
                check_x();
            end
            // one clock of reset at many clocks of a run of two sweeps and shortly after it; then x is written and a run started at once
            new_sparse(1);
            for (int k = 0; k < 2 * (LINES + DRAIN) + 4; k++) if (reset_here(k % (LINES + DRAIN)) || ALL == 0 && (k == 60 || k == LINES + DRAIN - 1)) begin
                new_sparse(0);
                start  <= 1;
                sweeps <= 16'd2;
                kappa  <= 32'h3f00_0000;
                @(posedge clk);
                start <= 0;
                repeat (k) @(posedge clk);
                rst <= 1;
                if (k % 2 == 1) begin                           // nothing offered during the reset is taken
                    start    <= 1;
                    wr_valid <= 1;
                    wr_sel   <= (k % 4 == 1) ? 2 : 3;
                    wr_site  <= SW'(k);
                    wr_word  <= 6'd3;
                    rd_valid <= 1;
                end
                @(posedge clk);
                rst      <= 0;
                start    <= 0;
                wr_valid <= 0;
                rd_valid <= 0;
                n_reset++;
                #1 new_sparse(0);
                run(1, 32'h3f00_0000, 1'(n_reset));
                check_x();
                if (n_reset % 8 == 0) begin
                    $display("%0d resets, clock %0d", n_reset, now);
                    $fflush;
                end
            end
            for (int k = 1; k < 7; k++) begin                   // reads under way are dropped
                get(5, 3);
                get(6, 4);
                repeat (k - 1) @(posedge clk);
                rst <= 1;
                @(posedge clk);
                rst <= 0;
                n_reset++;
                repeat (8) @(posedge clk);
                -> put_x;                                       // the reset may have changed the buffer
                #1;
            end
        end else begin
            // default size: one run from each buffer, in the standard run only one. The fields go straight into the memories, then some words through the port,
            // both ends included
            new_sparse(1);
            if (ALL != 0) begin
                run(1, 32'h3e00_0000, 0);
                check_x();
                $display("default size, first run checked, clock %0d", now);
            end
            $fflush;
            if (ALL != 0) begin
                new_x(0);
                new_bu(0);
            end else new_sparse(1);
            for (int k = 0; k < (ALL != 0 ? 200 : 80); k += (ALL != 0 || k % 40 < 8 || k % 40 == 39) ? 1 : 31) begin
                a = (k < 40) ? k : (k < 80) ? 36 * V - 1 - (k - 40) : $urandom_range(36 * V - 1);
                put(3, a / 36, a % 36, {value(0), value(0)});
                a = (k < 40) ? k : (k < 80) ? 12 * V - 1 - (k - 40) : $urandom_range(12 * V - 1);
                put(k % 3, a / 12, a % 12, {value(0), value(0)});
            end
            idle_bus();
            run(1, 32'hbe00_0000, 1);
            check_x();
            for (int k = 0; k < (ALL != 0 ? 400 : 24); k++) get((k < 100) ? V - 1 - k / 12 : $urandom_range(V - 1), k % 12);
            repeat (7) @(posedge clk);
        end
        repeat (ALL != 0 ? 60 : 10) @(posedge clk);
        $display("%0d x %0d x %0d x %0d: %0d runs, %0d ended, %0d reads, %0d resets, %0d values compared in the memories", LX, LY, LZ, LT, n_runs,
                 n_done, n_reads, n_reset, n_direct);
        finished = 1;
    end
endmodule


module tb_lattice_qcd;
`ifdef LATTICE_QCD_FULL
    localparam int ALL = 1;
`else
    localparam int ALL = 0;
`endif
    logic clk_p = 0, clk_s = 0, clk_f = 0, done_p, done_s, done_f;
    int   e [0:2], c [0:2];
    always #5 begin                                 // one after the other; the clocks of the others stand still, for speed
        if (done_p !== 1'b1)      clk_p = ~clk_p;
        else if (done_s !== 1'b1) clk_s = ~clk_s;
        else                      clk_f = ~clk_f;
    end
    fp_env #(.N(ALL != 0 ? 400000 : 40000)) u_fp (.clk(clk_p), .finished(done_p), .errors(e[0]), .checks(c[0]));
    lat_env #(.LX(2), .LY(8), .LZ(4), .LT(8), .ALL(ALL)) u_small (.clk(clk_s), .start_env(done_p), .finished(done_s), .errors(e[1]), .checks(c[1]));
    lat_env #(.LX(4), .LY(8), .LZ(8), .LT(16), .FULL(1), .ALL(ALL)) u_full (.clk(clk_f), .start_env(done_s), .finished(done_f), .errors(e[2]), .checks(c[2]));
    initial begin
        wait (done_p === 1'b1 && done_s === 1'b1 && done_f === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && c[0] > (ALL != 0 ? 800000 : 80000) && c[1] > (ALL != 0 ? 400000 : 55000) && c[2] > (ALL != 0 ? 98000 : 49000)) $display("PASS %0d checks", c[0] + c[1] + c[2]);
        else $display("FAIL: %0d errors in %0d checks", e[0] + e[1] + e[2], c[0] + c[1] + c[2]);
        $finish;
    end
endmodule
