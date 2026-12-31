// Self-checking testbench for tfhe_pbs, three instances run one after the other (the clocks of the others stand still).
//   a  NLWE = 4, L = 3:  results of the integer model (gen_vectors.py), bit for bit: random keys and tables, borders of the modulus
//                        switch, largest products, gaps, stalls, output blocked; then real encryption
//   b  NLWE = 3, L = 1:  the same with the whole key written through the port, and one-clock resets
//   d  default size:     sixteen real bootstraps. The bench makes the LWE key, the ring key and the bootstrapping key, encrypts, decrypts
//                        the results and checks message and noise. This does not use the integer model. The mask words a_12 .. a_617 are
//                        zero. Such a step adds zero to the accumulator, so the bench moves the step counters over them, from 12
//                        to 618. With ALL_STEPS = 1 all mask words are random and all 630 steps run, with three samples (several hours).
// +PARTS selects what runs:
//   8 (default, scripts/sim.sh)  short regression, every operation once.
//      b: words offered in the clock of a reset, a reset while a result goes to the output buffer; sixteen full slots; a whole result with latency and distance of the next one, stalls; a reset
//         while a result waits and a rotation is in the pipeline; one more sample. 18 results are compared in the accumulators, all 2048
//         coefficients, at the clock at which they must be complete, and the words at the output with the same model.
//      d: at the default size one encryption, bootstrap and decryption with steps 0 and 629 active, and two samples whose only active
//         step is step 1, compared bit for bit in the accumulators: the largest products and sums at L = 3, and a random one. Key and
//         table words through the port, some in a reset, some while samples are inside. The other sets are placed in the memories directly.
//         Steps 2 .. 628 have zero mask words and are left out.
//   7                    a, b and d in full (about four hours)
//   4 with +ALL_STEPS=1  the default size through all 630 steps
// Other values are partial runs and do not print PASS. From the benchmark directory:
//   iverilog -g2012 -s tb_tfhe_pbs -o /tmp/pbs.vvp tb_tfhe_pbs.sv tfhe_pbs.sv
//   vvp -n /tmp/pbs.vvp +PARTS=7                 or  +PARTS=4 +ALL_STEPS=1
// Parameters BN, BL, DN set the size of b and d. The ends of the ranges, in a directory with its own vec_b.hex: gen_vectors.py b 2 2, then
//   iverilog with -Ptb_tfhe_pbs.BN=2 -Ptb_tfhe_pbs.BL=2 -Ptb_tfhe_pbs.DN=1023, short regression.
`timescale 1ns/1ps

module pbs_harness #(parameter int NLWE = 4, L = 3) ();
    localparam int NV = 80000, QN = 32, Q = 67104769, HALF = (Q - 1) / 2;
    logic        clk = 0, run = 0, rst = 1;
    logic        cfg_valid = 0, cfg_sel = 0;
    logic [23:0] cfg_addr = 0;
    logic [25:0] cfg_data = 0;
    logic        s_valid = 0, s_ready, m_valid, m_ready = 0, m_last, idle;
    logic [11:0] s_data = 0;
    logic [25:0] m_data;
    logic [1:0]  s_table = 0;
    tfhe_pbs #(.NLWE(NLWE), .L(L)) dut (.*);
    always #5 if (run) clk = !clk;

    int errors = 0, checks = 0, cyc = 0;
    task err(input string s);
        begin
            errors++;
            $display("ERROR (n = %0d) clock %0d: %s", NLWE, cyc, s);
            if (errors == 20) begin $display("FAIL, stopped at 20 errors"); $finish; end
        end
    endtask

    // ------------------------------------------------------------------ access to the key memory, one row of 128 words at a time
    logic [15:0]        ka;
    logic [127:0][25:0] kw, kr;
    int                 kl, ko;
    event               poke, peek;
    genvar l, o;
    generate
        for (l = 0; l < L; l++) begin : g_l
            for (o = 0; o < 2; o++) begin : g_o
                always @(poke) if (kl == l && ko == o) dut.g_lev[l].g_out[o].key[ka] = kw;
                always @(peek) if (kl == l && ko == o) kr = dut.g_lev[l].g_out[o].key[ka];
            end
        end
    endgenerate

    // ------------------------------------------------------------------ driver and monitor
    logic [13:0] iq [QN * (NLWE + 1)];               // {table, word}
    logic [25:0] eq [QN * 1025];
    int          ni = 0, ne = 0, si = 0, ei = 0;      // words queued, done
    int          gap = 0, stall = 0, seed = 1;
    logic        feed = 0, block = 0, on = 0, exact = 1;
    logic [25:0] got [QN * 1025];
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (s_valid && s_ready && !rst) begin si = si + 1; s_valid <= 0; end
        if (feed && (!s_valid || s_ready)) begin
            if (si < ni && $unsigned($random(seed)) % 100 >= gap) begin
                s_valid <= 1; s_data <= iq[si][11:0];
                s_table <= si % (NLWE + 1) == NLWE ? iq[si][13:12] : 2'($random(seed));
            end else begin
                s_valid <= 0; s_data <= $random(seed); s_table <= $random(seed);
            end
        end
    end
    logic        held = 0;
    int          si_word = 0;                          // word of the sample at the input
    logic [26:0] was;
    int          held_n = 0, full = 0;                // samples begun, completely loaded, and not finished
    logic        exp_idle = 1, inres = 0;              // inres: between the first and the last word of a result
    logic        was_ready = 0, was_valid = 0;
    int          t_room = 0;
    int          full_n = 0, room_n = 0, stall_n = 0, reset_n = 0, whole_n = 0;     // coverage: clocks, results, words, resets, accumulators
    // time: first word of a result against the last word of its sample, and the distance of the results
    int          t_b = 0, t_first = 0, nb = 0, nres = 0, steps = NLWE;
    logic        timed = 0;                            // no gaps, no stalls, output free since start()
    always @(posedge clk) begin
        m_ready <= !block && $unsigned($random(seed)) % 100 >= stall;
        held <= m_valid && !m_ready && !rst; was <= {m_last, m_data}; was_ready <= s_ready && !rst; was_valid <= m_valid && !rst;
        if (rst) begin held_n <= 0; full <= 0; exp_idle <= 1; inres <= 0; if (on) reset_n = reset_n + 1; end
        else if (on) begin
            if (^{s_ready, m_valid, idle} === 1'bx) err("control output is X");
            if (held && (!m_valid || {m_last, m_data} !== was)) err("output changed while waiting");
            held_n <= held_n + ((s_valid && s_ready && si_word == 0) ? 1 : 0) - ((m_valid && m_ready && m_last) ? 1 : 0);
            full <= full + ((s_valid && s_ready && si_word == NLWE) ? 1 : 0) - ((m_valid && m_ready && m_last) ? 1 : 0);
            exp_idle <= held_n == 0 && !(s_valid && s_ready);
            if (m_valid && m_ready) inres <= !m_last;
            if (idle !== exp_idle) err($sformatf("idle = %0d", idle));
            // sixteen slots: a seventeenth sample has room from 28 clocks before the first word of a result
            if (full < 16 && !s_ready) err("s_ready low with a slot free");
            if ((full > 16 || (full == 16 && m_valid)) && s_ready !== (full == 16)) err($sformatf("s_ready = %0d with %0d samples", s_ready, full));
            if (full == 16 && !s_ready) full_n = full_n + 1;
            if (full >= 16 && s_ready && !was_ready) t_room = cyc;
            if (full >= 16 && m_valid && !was_valid) begin
                room_n = room_n + 1;
                if (cyc - t_room != 28) err($sformatf("s_ready rose %0d clocks before the result", cyc - t_room));
            end
            if (m_valid && full == 0) err("result without a sample");
            if (inres && !m_valid) err("gap in a result");
            if (m_valid && !m_ready) stall_n = stall_n + 1;
            if (s_valid && s_ready && si_word == NLWE) begin if (nb == 0) t_b = cyc; nb = nb + 1; end
            if (m_valid && m_ready) begin
                checks++;
                if (ei >= ne) err("word too many");
                else begin
                    if (m_last !== (ei % 1025 == 1024)) err("m_last");
                    if ((exact || whole[ei / 1025]) && m_data !== eq[ei]) err($sformatf("result %0d word %0d: %h, expected %h", ei / 1025, ei % 1025, m_data, eq[ei]));
                    if (^m_data === 1'bx) err("X in the result");
                    got[ei] = m_data;
                    if (ei % 1025 == 0) begin
                        if (timed && nres == 0 && (cyc - t_b <= 256 * (steps + 1) + 24 || cyc - t_b > 256 * (steps + 2) + 34))
                            err($sformatf("first result after %0d clocks", cyc - t_b));
                        if (timed && nres > 0 && cyc - t_first != 1296) err($sformatf("result %0d clocks after the one before", cyc - t_first));
                        t_first = cyc; nres = nres + 1;
                    end
                    ei = ei + 1;
                end
            end
        end
    end
    always @(posedge clk) if (rst) si_word <= 0; else if (s_valid && s_ready) si_word <= si_word == NLWE ? 0 : si_word + 1;

    // ------------------------------------------------------------------ accumulators
    // Slots are filled in turn from slot 0 after a reset, and slot k has its turn when the clocks since the reset are 16 k mod 256. The last
    // write of a sample follows 171 clocks after the one that chooses its last step. Then the accumulator must hold the whole result.
    localparam int WRITTEN = 172;
    logic [25:0] eb [QN * 1024];                       // polynomial B
    logic        whole [QN];                           // compare this sample; it has B in the vectors
    logic        still [QN];                           // all mask words are zero
    int          still_n = 0;
    int          left [16], who [16], sl = 0;
    logic [7:0]  phase = 0;
    initial for (int i = 0; i < QN; i++) begin whole[i] = 0; still[i] = 0; end
    initial for (int i = 0; i < 16; i++) left[i] = 0;
    always @(posedge clk)
        if (rst) begin
            phase <= 0; sl <= 0;
            for (int i = 0; i < 16; i++) left[i] = 0;
        end else begin
            phase <= phase + 1;
            for (int i = 0; i < 16; i++) if (left[i] != 0) begin
                left[i] = left[i] - 1;
                if (left[i] == 0) begin compare_acc(i, who[i]); whole_n++; end
                // Without rotations it holds the result from the first turn on. A word off by Q could be right again one turn later.
                if (left[i] == 256 && still[who[i]]) begin compare_acc(i, who[i]); still_n = still_n + 1; end
            end
            if (s_valid && s_ready && si_word == NLWE) begin
                sl <= (sl + 1) % 16;
                if (whole[loaded]) begin
                    who[sl] = loaded;
                    left[sl] = ((16 * sl + 251 - int'(phase)) & 255) + 1 + 256 * steps + WRITTEN;
                end
            end
        end
    int          loaded = 0;                           // number of the sample at the input
    always @(posedge clk) if (!rst && s_valid && s_ready && si_word == NLWE) loaded <= loaded + 1;
    task compare_acc(input int k, input int smp);
        logic [127:0][25:0] ra, rb;
        logic [25:0] ea, ex;
        int j, bad;
        begin
            bad = 0;
            for (int c = 0; c < 8; c++) begin
                ra = dut.acc[16 * k + c]; rb = dut.acc[16 * k + 8 + c];
                for (int u = 0; u < 128; u++) begin
                    j = 8 * u + c;
                    ea = j == 0 ? eq[1025 * smp] : -eq[1025 * smp + 1024 - j];
                    ex = j == 0 ? eq[1025 * smp + 1024] : eb[1024 * smp + j];
                    if (ra[u] !== ea || rb[u] !== ex) begin
                        if (bad == 0) err($sformatf("sample %0d, accumulator %0d, coefficient %0d: %h %h, expected %h %h", smp, k, j, ra[u], rb[u], ea, ex));
                        bad++;
                    end
                end
            end
            checks += 2048;
        end
    endtask

    task drain(input int limit);
        int t;
        begin
            t = 0;
            while ((si < ni || ei < ne) && t < limit) begin @(posedge clk); t++; end
            repeat (4) @(posedge clk);
            #1 if (si != ni || ei != ne) err($sformatf("timeout: %0d of %0d words in, %0d of %0d out", si, ni, ei, ne));
        end
    endtask
    // like drain, but only until word number last of the results has come
    task drain_to(input int last, input int limit);
        int t;
        begin
            t = 0;
            while (ei < last && t < limit) begin @(posedge clk); t++; end
            #1 if (si != ni || ei < last) err($sformatf("timeout: %0d of %0d words in, %0d of %0d out", si, ni, ei, last));
        end
    endtask
    // steps skip_from .. skip_to - 1 have a mask word of zero and are left out
    int          skip_from = 0, skip_to = 0, skipped = 0;
    always @(posedge clk) if (skip_to != 0) begin
        #1;
        for (int i = 0; i < 16; i++) if (dut.iter[i] == 10'(skip_from)) begin dut.iter[i] = 10'(skip_to); skipped++; end
    end
    task start(input int g, input int s);
        begin
            #1 si = 0; ei = 0; loaded = 0; nb = 0; nres = 0; gap = g; stall = s; timed = g == 0 && s == 0 && !block; feed = 1; on = 1;
        end
    endtask
    logic        direct = 0;                           // words go straight into the memories, without a clock
    task cfg(input logic sel, input logic [23:0] a, input logic [25:0] d);
        if (direct) begin
            if (sel) dut.tab[8 * a[11:10] + a[2:0]][a[9:3]] = d;
            else if (a[23:14] < NLWE && a[12:11] < L) begin
                kl = a[12:11]; ko = a[10]; ka = 16 * a[23:14] + 8 * a[13] + a[5:3];
                ->peek; #1; kw = kr; kw[lane(a[9:0])] = d; ->poke; #1;
            end
        end else begin
            cfg_valid = 1; cfg_sel = sel; cfg_addr = a; cfg_data = d;
            @(posedge clk); #1;
            cfg_valid = 0; cfg_addr = $random(seed); cfg_data = $random(seed); cfg_sel = $random(seed);
        end
    endtask

    // ------------------------------------------------------------------ vectors
    logic [63:0] vec [NV];
    logic [63:0] x;
    int          vp = 0;
    function automatic logic [25:0] centred(input longint v);          // residue of v, two's complement
        longint r;
        r = v % Q;
        if (r > HALF) r = r - Q; else if (r < -HALF) r = r + Q;
        return r[25:0];
    endfunction
    function automatic int lane(input int j);                          // place of word j of a spectrum in a row; the row is j / 8 % 8
        return j / 64 * 8 + j % 8;
    endfunction
    // key and tables of the generator, through the port or straight into the memories
    int          rows = NLWE, row0 = 0;                // steps of the set and where they go
    task make_set(input logic [63:0] sd, input logic port);
        int i, p, k, j;
        logic [25:0] w;
        logic [25:0] col [1024];
        logic [127:0][25:0] trow;
        begin
            x = sd;
            for (i = row0; i < row0 + rows; i++) for (p = 0; p < 2; p++) for (kl = 0; kl < L; kl++) for (ko = 0; ko < 2; ko++) begin
                for (j = 0; j < 1024; j++) begin
                    x = x * 64'd6364136223846793005 + 64'd1442695040888963407;
                    w = centred({32'd0, x[63:32]});
                    if (port) cfg(0, {10'(i), 1'(p), 2'(kl), 1'(ko), 10'(j)}, w); else col[j] = w;
                end
                if (!port) for (k = 0; k < 8; k++) begin
                    for (j = 0; j < 16; j++) for (int m = 0; m < 8; m++) kw[8 * j + m] = col[64 * j + 8 * k + m];
                    ka = 16 * i + 8 * p + k; ->poke; #1;
                end
            end
            for (i = 0; i < 4; i++) begin
                for (j = 0; j < 1024; j++) begin
                    x = x * 64'd6364136223846793005 + 64'd1442695040888963407;
                    w = centred({32'd0, x[63:32]});
                    if (port) cfg(1, {12'($random(seed)), 2'(i), 10'(j)}, w); else col[j] = w;
                end
                if (!port) for (k = 0; k < 8; k++) begin
                    for (j = 0; j < 128; j++) trow[j] = col[8 * j + k];
                    dut.tab[i * 8 + k] = trow;
                end
            end
            // addresses that do not exist
            if (rows == NLWE) for (j = 0; j < 40; j++) cfg(0, {10'(NLWE + j * 5), 14'($random(seed))}, $random(seed));
            if (rows == NLWE) for (j = 0; j < 40; j++) cfg(0, {10'(j % NLWE), 1'(j), 2'(L + j % (4 - L)), 11'($random(seed))}, $random(seed));
        end
    endtask
    logic [23:0] va;
    int          nw;
    task skip_sets(input int count);
        repeat (count) begin vp++; while (vec[vp][63:60] != 1) vp++; end
    endtask
    task load_vectors(input string name);
        begin
            $readmemh(name, vec);
            vp = 0;
            while (vp < NV - 1 && vec[vp][63:60] !== 4'd15 && ^vec[vp] !== 1'bx) vp++;
            if (vec[vp] !== {4'd15, 60'(vp)}) begin $display("FAIL vector file %s damaged", name); $finish; end
            vp = 0;
        end
    endtask
    // the next set: key, tables, then all its samples into the queues
    task next_set(input logic port);
        begin
            feed = 0;                                  // the queues change below
            make_set({4'd0, vec[vp][59:0]}, port);
            vp++;
            while (vec[vp][63:60] >= 2 && vec[vp][63:60] <= 4) begin
                case (vec[vp][63:60])
                    4'd3:    va = vec[vp][23:0];
                    4'd2:    cfg(0, va + 24'(row0 << 14), vec[vp][25:0]);
                    default: begin cfg(1, va, vec[vp][25:0]); va = va + 1; end
                endcase
                vp++;
            end
            ni = 0; ne = 0;
            nw = 0;
            for (int i = 0; i < QN; i++) begin whole[i] = 0; still[i] = rows == NLWE; end
            while (vec[vp][63:60] >= 5 && vec[vp][63:60] <= 7) begin
                case (vec[vp][63:60])
                    4'd5:    begin
                        iq[ni] = vec[vp][13:0];
                        if (ni % (NLWE + 1) != NLWE && iq[ni][11:0] != 0) still[ni / (NLWE + 1)] = 0;
                        ni++;
                    end
                    4'd6:    begin eq[ne] = vec[vp][25:0]; ne++; end
                    default: begin whole[ne / 1025 - 1] = 1; eb[ne / 1025 * 1024 - 1023 + nw % 1023] = vec[vp][25:0]; nw++; end
                endcase
                vp++;
            end
            @(posedge clk); #1;
        end
    endtask
    // one-clock reset with a word offered in the same clock, which is withdrawn; the queues start again
    task reset1();
        begin
            #1 rst = 1; feed = 0; s_valid = 1; s_data = $random(seed);
            @(posedge clk); #1;
            rst = 0; s_valid = 0; on = 1;
        end
    endtask

    // ------------------------------------------------------------------ encryption
    localparam longint PSI = 53465886;
    longint tw [2048];                                 // powers of psi
    longint fw [1024], sk [1024], sa [1024];           // spectra: result of ntt(), ring key, mask of a row
    int     er [1024], rev [1024];
    logic   key_n [1024], key_r [1024];                // LWE and ring key
    int     fseed = 77;
    // er -> fw: value of the polynomial at psi^(2 r + 1), r = index. Factors psi^j, bit reversal, cyclic transform with psi^2.
    task ntt();
        int h, b, j;
        longint t;
        begin
            for (j = 0; j < 1024; j++) fw[rev[j]] = ((er[j] + Q) * tw[j]) % Q;
            for (h = 1; h < 1024; h = h * 2)
                for (j = 0; j < h; j++)
                    for (b = j; b < 1024; b = b + 2 * h) begin
                        t = (fw[b+h] * tw[j * (1024 / h)]) % Q;
                        fw[b+h] = fw[b] - t + (fw[b] < t ? Q : 0);
                        fw[b]   = fw[b] + t - (fw[b] + t >= Q ? Q : 0);
                    end
        end
    endtask
    function automatic int key_error();                // rounded normal distribution, standard deviation 3.2
        int e;
        e = $dist_normal(fseed, 0, 320);
        return e >= 0 ? (e + 50) / 100 : -((50 - e) / 100);
    endfunction
    // spectrum fw / 1024 of one polynomial of a row into the key memory
    task write_row(input int i, input int p, input int lev, input int out);
        int c, j;
        begin
            kl = lev; ko = out;
            for (c = 0; c < 8; c++) begin
                for (j = 8 * c; j < 1024; j = j + (j % 8 == 7 ? 57 : 1)) kw[lane(j)] = centred(fw[rev[j]] * (Q - (Q - 1) / 1024));
                ka = 16 * i + 8 * p + c; ->poke; #1;
            end
        end
    endtask
    task keygen();
        int i, j, p, lev;
        longint g;
        begin
            tw[0] = 1;
            for (j = 1; j < 2048; j++) tw[j] = (tw[j-1] * PSI) % Q;
            for (j = 0; j < 1024; j++) begin rev[j] = 0; for (i = 0; i < 10; i++) if ((j >> i) & 1) rev[j] = rev[j] + (512 >> i); end
            for (j = 0; j < 1024; j++) begin key_n[j] = $random(fseed); key_r[j] = $random(fseed); er[j] = key_r[j]; end
            ntt();
            for (j = 0; j < 1024; j++) sk[j] = fw[j];
            for (i = 0; i < NLWE; i++) if (i < skip_from || i >= skip_to) for (p = 0; p < 2; p++) for (lev = 0; lev < L; lev++) begin
                // row: (a, b = a * ring key + e) plus s_i 2^(19 - 7 lev) in polynomial p; a is uniform, and so is its spectrum
                g = key_n[i] ? 1 << (19 - 7 * lev) : 0;
                for (j = 0; j < 1024; j++) begin sa[j] = $unsigned($random(fseed)) % Q; er[j] = key_error(); end
                ntt();
                for (j = 0; j < 1024; j++) fw[j] = (fw[j] + sa[j] * sk[j] + (p == 1 ? g : 0)) % Q;
                write_row(i, p, lev, 1);
                for (j = 0; j < 1024; j++) fw[j] = sa[j] + (p == 0 ? g : 0);
                write_row(i, p, lev, 0);
            end
        end
    endtask

    // count samples of messages 0..15 (four bits, phase (m + 1/2) / 16) through the function table t: j -> f(j / 128) / 16
    int  msg [QN], tbl [QN], fun [4][8];
    real noise2, sigma;
    // beside = 1: samples 1 and 2 are those of vec_c.hex. Their step is step 1, where the encrypted sample has no rotation.
    task crypt(input int count, input logic beside = 0);
        int j, q, t, m;
        logic [13:0] xq [4];
        logic [25:0] tw3 [64];
        logic [31:0] a, b;
        longint ph;
        real rd;
        begin
            keygen();
            for (t = 0; t < 4; t++) for (j = 0; j < 8; j++) fun[t][j] = t == 0 ? j : $unsigned($random(fseed)) % 16;
            for (t = 0; t < 4; t++) for (j = 0; j < 1024; j++) cfg(1, {12'd0, 2'(t), 10'(j)}, centred(longint'(fun[t][j / 128]) * Q / 16));
            if (beside) begin                          // key of step 1, tables 0 and 1; the sample to be decrypted uses table 2
                load_vectors("vec_c.hex");
                rows = 1; row0 = 1; next_set(0);
                for (j = 0; j < 4; j++) xq[j] = iq[j];
                for (j = 2 * 1025 - 1; j >= 0; j--) eq[j + 1025] = eq[j];
                for (j = 2 * 1024 - 1; j >= 0; j--) eb[j + 1024] = eb[j];
                whole[0] = 0; whole[1] = 1; whole[2] = 1;
                for (t = 2; t < 4; t++) for (j = 0; j < 1024; j++) cfg(1, {12'd0, 2'(t), 10'(j)}, centred(longint'(fun[t][j / 128]) * Q / 16));
            end
            direct = 0;
            ni = 0; ne = count * 1025;
            for (q = 0; q < count; q++) begin
                msg[q] = q < 16 ? (q * 7 + 3) % 16 : $unsigned($random(fseed)) % 16; tbl[q] = beside ? 2 : q / 2 % 4;
                b = 0;
                for (j = 0; j < NLWE; j++) begin
                    a = (j >= skip_from && j < skip_to) || (beside && j == 1) ? 0 : $random(fseed);
                    if (key_n[j]) b = b + a;
                    iq[ni] = {2'(tbl[q]), a[31:20]}; ni++;
                end
                b = b + (32'(msg[q]) << 28) + 32'h0800_0000 + $dist_normal(fseed, 0, 131072);
                iq[ni] = {2'(tbl[q]), b[31:20]}; ni++;
            end
            if (beside) ne = 3 * 1025;
            if (beside) for (q = 0; q < 2; q++) for (j = 0; j <= NLWE; j++) begin
                iq[ni] = j == 1 ? xq[2 * q] : j == NLWE ? xq[2 * q + 1] : 14'(q << 12); ni++;
            end
            exact = 0; steps = NLWE - (skip_to - skip_from);
            start(0, 0);
            if (count < 7) begin                       // table 3 is not in use: written while the samples are inside
                repeat (60) @(posedge clk);
                #1 checks++;
                if (idle) err("idle before the table is written");
                for (j = 0; j < 64; j++) begin tw3[j] = $random(seed); cfg(1, {12'd0, 2'd3, 10'(j * 37)}, tw3[j]); end
                @(posedge clk); #1;
                for (j = 0; j < 64; j++) begin
                    checks++;
                    if (dut.tab[24 + (j * 37) % 8][(j * 37) % 1024 / 8] !== tw3[j]) err("table word not written while busy");
                end
            end
            if (beside) begin
                port_words(24, 0);
                drain_to(1025, 5 * NLWE + 4000);
                j = 0;
                while (whole_n < 2 && j < 1000) begin @(posedge clk); j++; end
                #1 ;
            end else drain(256 * (NLWE + 4) + 1100 * count + 2000);
            // expected deviation: 2 L N products of a digit, uniform in -64 .. 63, and a key error per step
            sigma = $sqrt(2.0 * L * 1024.0 * 1365.5 * 10.24 * (NLWE - (skip_to - skip_from) - int'(beside)));
            noise2 = 0;
            for (q = 0; q < count; q++) begin
                ph = $signed(got[q * 1025 + 1024]);
                for (j = 0; j < 1024; j++) if (key_r[j]) ph = ph - $signed(got[q * 1025 + j]);
                m = fun[tbl[q]][msg[q] % 8]; if (msg[q] >= 8) m = -m;
                rd = $signed(centred(ph - longint'(m) * Q / 16)); noise2 = noise2 + rd * rd / count;
                checks++;
                if (rd > 6.0 * sigma || rd < -6.0 * sigma) err($sformatf("sample %0d, message %0d: phase off by %0.0f", q, msg[q], rd));
            end
            exact = 1;
            $display("n = %0d: %0d bootstraps decrypted, noise %0.0f (rms, of Q = %0d), expected %0.0f", NLWE, count, $sqrt(noise2), Q, sigma);
            checks++;
            if (count >= 16 && (noise2 < 0.25 * sigma * sigma || noise2 > 2.5 * sigma * sigma)) err("noise");
        end
    endtask
    // key words over the port at random addresses, into places that hold something else
    // The first two go to the last and the first word of the key. free = 0: samples are inside, only steps that are left out, no resets
    // and no table words.
    task port_words(input int count, input logic free = 1);
        int q, i, p, j;
        logic [25:0] d;
        begin
            for (q = 0; q < count; q++) begin
                i = $unsigned($random(seed)) % NLWE; p = $unsigned($random(seed)) % 2; j = $unsigned($random(seed)) % 1024;
                kl = $unsigned($random(seed)) % L; ko = $unsigned($random(seed)) % 2;
                if (!free) i = skip_from + i % (skip_to - skip_from);
                else if (q == 0) begin i = NLWE - 1; p = 1; j = 1023; kl = L - 1; ko = 1; end
                else if (q == 1) begin i = 0; p = 0; j = 0; kl = 0; ko = 0; end
                ka = 16 * i + 8 * p + j / 8 % 8;
                for (int m = 0; m < 128; m++) kw[m] = $random(seed);
                ->poke; #1; d = ~kw[lane(j)];
                rst = free && q % 8 == 0;                           // a reset does not stop a write
                cfg(0, {10'(i), 1'(p), 2'(kl), 1'(ko), 10'(j)}, d);
                rst = 0;
                @(posedge clk); #1;
                kw[lane(j)] = d; ->peek; #1;
                checks++;
                if (kr !== kw) err($sformatf("key word i %0d p %0d l %0d o %0d j %0d not written", i, p, kl, ko, j));
                // a table word the same way
                if (free) begin
                d = $random(seed); dut.tab[8 * (q % 4) + j % 8][j / 8] = ~d;
                rst = q % 8 < 2;
                cfg(1, {12'($random(seed)), 2'(q), 10'(j)}, d);
                rst = 0;
                @(posedge clk); #1;
                checks++;
                if (dut.tab[8 * (q % 4) + j % 8][j / 8] !== d) err($sformatf("table word %0d of table %0d not written", j, q % 4));
                end
            end
        end
    endtask
endmodule

module tb_tfhe_pbs;
    parameter int BN = 3, BL = 1, DN = 630;
    int PARTS = 8;                                     // 1: instance a, 2: b, 4: default size, 8: short regression
    int ALL_STEPS = 0;
    pbs_harness #(.NLWE(4), .L(3)) a ();
    pbs_harness #(.NLWE(BN), .L(BL)) b ();
    pbs_harness d ();
    defparam d.NLWE = DN;

    int q, t, errors;
    initial begin
        void'($value$plusargs("PARTS=%d", PARTS)); void'($value$plusargs("ALL_STEPS=%d", ALL_STEPS));
        if (PARTS & 1) begin
            a.run = 1; @(posedge a.clk); #1 a.rst = 0; a.on = 1;            // one clock of reset from power-up
            a.load_vectors("vec_a.hex");
            a.next_set(0);
            a.start(0, 0); a.drain(40000);
            $display("a: %0d random and border samples, %0d errors", a.ne / 1025, a.errors);
            // the same with the output blocked until nothing goes in any more, then gaps and stalls
            a.block = 1; a.start(20, 40);
            repeat (4000) @(posedge a.clk);
            #1 a.checks++;
            if (a.si != 17 * 5 || a.s_ready) a.err($sformatf("%0d words taken with the output blocked", a.si));
            a.block = 0; a.drain(80000);
            $display("a: gaps and stalls, %0d errors", a.errors);
            a.next_set(0);
            a.start(0, 0); a.drain(40000);
            $display("a: largest words, %0d errors", a.errors);
            a.crypt(3);
            a.run = 0;
        end
        if (PARTS & 2) begin
            b.run = 1; @(posedge b.clk); #1 b.rst = 0; b.on = 1;
            b.load_vectors("vec_b.hex");
            b.next_set(1);
            b.start(0, 0); b.drain(40000);
            $display("b: key over the port, %0d errors", b.errors);
            // One-clock resets, each followed at once by one checked sample, not the one that was in slot 0. From the reset before, the
            // first sample is loaded in clocks 1..4, has its turns at 256, 512 .. 1280, and sends its result in 1305..2329.
            for (q = 0; q < 104; q++) begin
                t = q < 20 ? q + 1 : q < 60 ? q + 1248 : q < 80 ? q + 2258 : 230 + 50 * (q - 80);
                b.reset1();                                    // the same starting point for every offset
                b.ni = (q < 80 ? 5 : 19) * 4;                  // the last 24 fill all sixteen slots
                b.ne = b.ni / 4 * 1025;
                b.start(0, 0);
                b.block = q >= 100;                            // the last ones with the output blocked
                repeat (b.block ? 1500 : t) @(posedge b.clk);
                b.reset1();
                b.block = 0;
                b.ni = 4 * (q % 5 + 2); b.ne = 1025 * (q % 5 + 2);
                b.start(0, 0); b.si = b.ni - 4; b.ei = b.ne - 1025;
                // every fourth result to its end, the others up to word 99; the next reset then finds the output busy
                if (q % 4 == 3) b.drain(4000); else b.drain_to(b.ei + 100, 4000);
            end
            $display("b: resets at 104 points, %0d errors", b.errors);
            b.next_set(0);
            b.start(0, 0); b.drain(40000);
            $display("b: largest words, %0d errors", b.errors);
            b.run = 0;
        end
        if (PARTS & 4) begin
            d.run = 1; @(posedge d.clk); #1 d.rst = 0; d.on = 1;
            if (!ALL_STEPS) begin d.skip_from = 12; d.skip_to = DN - 12; end
            d.crypt(ALL_STEPS ? 3 : 16);
            d.checks++;
            if (d.skipped != (ALL_STEPS ? 0 : 16)) d.err($sformatf("steps left out in %0d samples", d.skipped));
            d.port_words(400);
            d.run = 0;
        end
        if (PARTS & 8) begin
            b.run = 1; @(posedge b.clk); #1 b.rst = 0; b.on = 1;
            b.direct = 1;
            b.load_vectors("vec_b.hex");
            b.skip_sets(2); b.next_set(0);
            b.direct = 0;                              // key words of the first step too many, of steps 8, 13 .. and of levels that the size does not have
            for (q = 0; q < 12; q++) b.cfg(0, {q < 6 ? 10'(q == 0 ? BN : 3 + 5 * q) : 10'(q % BN), 1'(q), q < 6 ? 2'd0 : 2'(q % (4 - BL) + BL), 1'(q / 2), 10'(q * 83)}, 26'(q * 77777 + 1));
            // table words as they are, at addresses whose upper bits would be those of key words in use
            for (q = 0; q < 8; q++) b.cfg(1, {10'(q % BN), 1'(q), 1'b0, 2'(q), 10'(q * 131)}, b.dut.tab[8 * (q % 4) + q * 131 % 8][q * 131 / 8]);
            // a reset in the second sample, then one in the first, both in the clock of an offered word
            b.start(0, 0);
            repeat (BN + 4) @(posedge b.clk);
            #1 b.checks++;
            if (b.si <= BN + 1 || b.si >= 2 * BN + 2 || !b.s_ready) b.err($sformatf("reset not in the second sample: %0d words in", b.si));
            b.reset1();
            b.start(0, 0);
            repeat (3) @(posedge b.clk);
            b.reset1();
            // a reset while a result is on its way from the accumulator to the output buffer. Slot 1 is marked as finished for that.
            b.feed = 0; b.on = 0; b.dut.st[1] = 3'd4; b.dut.uslot = 4'd1;
            repeat (28) @(posedge b.clk);
            #1 b.checks++; b.on = 1;
            if (b.dut.opd[1] !== 2'd3) b.err("no result on its way to the output buffer");
            b.reset1();
            // sixteen samples fill the slots, the others follow when results leave
            b.ni = 18 * (BN + 1); b.ne = 18 * 1025;
            b.start(20, 0); b.timed = 1;
            repeat (256 * (BN + 1) + 150) @(posedge b.clk);
            #1 b.checks++;
            if (b.si != 16 * (BN + 1) || b.s_ready) b.err($sformatf("%0d words taken by sixteen slots", b.si));
            b.gap = 0;
            t = 0;
            while (b.ei < 1025 + 10 && t < 3000) begin @(posedge b.clk); t++; end
            #1 b.timed = 0; b.stall = 40;
            // until sample 17, in slot 1, is in the pipeline with its first rotation
            t = 0;
            while (!(b.loaded == 18 && b.phase == 8'd40) && t < 600) begin @(posedge b.clk); t++; end
            while (!(b.m_valid && !b.m_ready) && t < 700) begin @(posedge b.clk); #1 t++; end
            #1 b.checks++;
            if (b.ei <= 1025 || b.ei >= 2050 || t >= 700) b.err($sformatf("reset not in the second result: %0d words out", b.ei));
            b.reset1();
            // the last sample has a rotation in the last step only
            b.skip_from = 0; b.skip_to = BN - 1; b.steps = 1;
            b.ni = 19 * (BN + 1); b.ne = 19 * 1025;
            b.start(0, 0); b.si = 18 * (BN + 1); b.ei = 18 * 1025; b.loaded = 18;
            b.drain_to(18 * 1025 + 60, 2000);
            b.checks++;
            if (b.whole_n != 18 || b.still_n != 11 || b.reset_n != 4 || b.room_n != 2 || b.full_n < 500 || b.stall_n < 30)
                b.err($sformatf("coverage: %0d accumulators, %0d resets, %0d waits for room, %0d clocks full, %0d words stalled", b.whole_n, b.reset_n, b.room_n, b.full_n, b.stall_n));
            $display("short b: %0d results in the accumulators, %0d words stalled, %0d errors", b.whole_n, b.stall_n, b.errors);
            b.run = 0;
            d.run = 1; @(posedge d.clk); #1 d.rst = 0; d.on = 1;
            d.port_words(16);
            d.skip_from = 2; d.skip_to = DN - 1; d.direct = 1;
            d.crypt(1, 1);
            d.checks++;
            if (d.skipped != 3 || d.whole_n != 2) d.err($sformatf("steps left out in %0d samples, %0d compared", d.skipped, d.whole_n));
            d.run = 0;
        end
        errors = a.errors + b.errors + d.errors;
        $display("%0d checks, %0d errors", a.checks + b.checks + d.checks, errors);
        if (errors != 0) $display("FAIL");
        else if (PARTS == 8 && b.checks + d.checks < 31 * 2048 + 1025) $display("FAIL too few checks");
        else if (PARTS == 8) $display("PASS short regression");
        else if (PARTS == 7 && !ALL_STEPS) $display("PASS full regression");
        else if (PARTS == 4 && ALL_STEPS) $display("PASS all steps at the default size");
        else $display("partial run");
        $finish;
    end
    initial begin #30000000; $display("FAIL timeout"); $finish; end
endmodule
