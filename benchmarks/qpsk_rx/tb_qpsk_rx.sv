// Self-checking testbench for qpsk_rx. vec.hex comes from gen_vectors.py: samples of a floating-point transmitter and full-scale
// patterns, the results of an integer model, and the transmitted differences of quadrants.
//   1  all runs with samples back to back, 2 again with random gaps: every output and both loops after every symbol, bit for bit;
//      decisions against the transmitted data; s_ready and the latency in every clock; register writes with a sample under way
//   3  one-clock resets at every offset in 128 clocks, with a sample and a register write offered in the same clock
//   4  a write of F at every offset around the update of the loop
`timescale 1ns/1ps
module tb_qpsk_rx;
    localparam int NV = 100000, LATENCY = 23;
    logic               clk = 0, rst = 1;
    logic               cfg_valid = 0, cfg_addr = 0;
    logic [15:0]        cfg_data = 0;
    logic               s_valid = 0, s_ready;
    logic signed [11:0] s_i = 0, s_q = 0;
    logic               m_valid, lock;
    logic signed [15:0] m_i, m_q, freq, period;
    logic [1:0]         m_quad, m_diff;
    qpsk_rx dut (.*);
    always #5 clk = !clk;

    int errors = 0, checks = 0, cyc = 0;
    task err(input string s);
        begin
            errors++;
            if (errors <= 10) $display("ERROR clock %0d: %s", cyc, s);
            if (errors == 50) begin $display("FAIL, stopped at 50 errors"); $finish; end
        end
    endtask

    logic [63:0] vec [NV];
    int          nv;
    logic [36:0] eq_s [4096];                          // expected symbols of a run
    logic [31:0] eq_l [4096];
    int          eq_t [4096];                          // clock in which the symbol has to come, -1 = sample not yet taken
    int          ne, ng;                               // symbols of the run, symbols received
    int          si;                                   // symbols whose sample was taken
    logic [2:0]  sent [4096];                          // {known, difference}
    int          wrong, compared, total_sent = 0;
    int          loop_checks = 0, expected_loop_checks = 0;
    int          nohit = 0;                            // samples since the last one that completed a symbol
    int          busy0 = 0, busy1 = 0;                 // writes of registers 0 and 1 with a sample under way

    // ------------------------------------------------------------------ monitor, in every clock
    int          since = 1000;                         // clocks since the last sample was taken
    logic        on = 0;
    int          back = 0, locks = 0;
    logic        was_lock = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        since <= rst ? 1000 : s_valid && s_ready ? 1 : since + 1;
        if (since == 8 && s_valid && !rst) back++;
        if (on && !rst) begin
            checks++;
            if (s_ready !== (since >= 8)) err("s_ready");
            if (m_valid !== (ng < si && eq_t[ng] == cyc)) err($sformatf("m_valid is %b", m_valid));
            if (m_valid === 1'b1 && ng < ne) begin
                if ({lock, m_diff, m_quad, m_q, m_i} !== eq_s[ng])
                    err($sformatf("symbol %0d: lock %b diff %0d quad %0d q %0d i %0d, expected %b %0d %0d %0d %0d", ng, lock, m_diff, m_quad, m_q, m_i,
                        eq_s[ng][36], eq_s[ng][35:34], eq_s[ng][33:32], $signed(eq_s[ng][31:16]), $signed(eq_s[ng][15:0])));
                loop_checks++;
                if ({period, freq} !== eq_l[ng])
                    err($sformatf("at symbol %0d: period %0d freq %0d, expected %0d %0d", ng, period, freq,
                        $signed(eq_l[ng][31:16]), $signed(eq_l[ng][15:0])));
                if (sent[ng][2]) begin compared++; if (m_diff !== sent[ng][1:0]) wrong++; end
                ng <= ng + 1;
            end
            // the loops show the values of the model from this clock until the next update
            if (ng > 0 && ng == si && !m_valid && eq_t[ng-1] + 1 == cyc && {period, freq} !== eq_l[ng-1] && !cfg_valid)
                err($sformatf("after symbol %0d: period %0d freq %0d, expected %0d %0d", ng - 1, period, freq,
                    $signed(eq_l[ng-1][31:16]), $signed(eq_l[ng-1][15:0])));
            if (lock !== was_lock) begin locks++; if (!m_valid) err("lock changed without a symbol"); end
        end
        was_lock <= rst ? 1'b0 : lock;
    end

    task write(input logic a, input logic [15:0] d);
        begin
            cfg_valid = 1; cfg_addr = a; cfg_data = d;
            @(posedge clk); #1;
            cfg_valid = 0; cfg_addr = $urandom; cfg_data = $urandom;
        end
    endtask
    // One sample; hit: it completes a symbol. Returns after the clock in which it was taken.
    task send(input logic [23:0] d, input logic hit);
        begin
            s_valid = 1; {s_q, s_i} = d;
            while (!s_ready) begin @(posedge clk); #1; end
            if (hit) begin eq_t[si] = cyc + LATENCY; si = si + 1; end
            nohit = hit ? 0 : nohit + 1;
            @(posedge clk); #1;
            s_valid = 0; {s_q, s_i} = $urandom;
        end
    endtask
    // a reset of one clock; everything offered in it is lost
    task reset1();
        begin
            rst = 1; s_valid = 1; {s_q, s_i} = $urandom; cfg_valid = 1; cfg_addr = $urandom; cfg_data = $urandom;
            @(posedge clk); #1;
            rst = 0; s_valid = 0; cfg_valid = 0;
            si = 0; ng = 0; nohit = 0;
            if (freq !== 0 || period !== 0 || lock !== 0 || m_valid !== 0) err("state after the reset");
        end
    endtask

    // Expected values of the run that starts at line p; q: first line of the next one.
    task load(input int p, output int q);
        begin
            ne = 0; q = p + 1;
            while (vec[q][63:60] != 1 && vec[q][63:60] != 15) begin
                case (vec[q][63:60])
                    4'd4: begin eq_s[ne] = vec[q][36:0]; sent[ne] = 0; ne++; end
                    4'd5: eq_l[ne-1] = vec[q][31:0];
                    4'd6: sent[ne-1] = {1'b1, vec[q][1:0]};
                    default: ;
                endcase
                q++;
            end
        end
    endtask
    // Sends the samples and writes in lines p + 1 .. q - 1, with gaps before gap % of the samples.
    task play(input int p, input int q, input int gap);
        int n;
        begin
            for (n = p + 1; n < q; n++) begin
                if (vec[n][63:60] == 2) begin
                    // The model writes between two samples. Three samples after a symbol its update of the loops is over and the next
                    // one far enough away, so the write can be made at once, in the clock after the sample was taken.
                    if (nohit >= 3) begin
                        if (s_ready !== 1'b0) err("s_ready should be low");
                        if (vec[n][16]) busy1++; else busy0++;
                    end else begin
                        repeat (40) @(posedge clk);
                        #1;
                    end
                    write(vec[n][16], vec[n][15:0]);
                end
                if (vec[n][63:60] == 3) begin
                    if ($urandom % 100 < gap) begin repeat (1 + $urandom % ($urandom % 4 == 0 ? 40 : 12)) @(posedge clk); #1; end
                    send(vec[n][23:0], n + 1 < q && vec[n+1][63:60] == 4);
                end
            end
        end
    endtask

    int          p, q, k, n, t, pass, runs;
    logic signed [63:0] f;
    logic signed [15:0] w, f0;
    initial begin
        $readmemh("vec.hex", vec);
        nv = 0;
        while (nv < NV - 1 && vec[nv][63:60] !== 4'd15 && ^vec[nv] !== 1'bx) nv++;
        if (vec[nv] !== {4'd15, 60'(nv)}) begin $display("FAIL vec.hex is damaged"); $finish; end
        @(posedge clk); #1;
        for (pass = 1; pass <= 2; pass++) begin
            p = 0; runs = 0;
            while (vec[p][63:60] == 1) begin
                load(p, q);
                reset1(); on = 1; wrong = 0; compared = 0;
                expected_loop_checks += ne;
                play(p, q, pass == 1 ? 0 : 35);
                repeat (LATENCY + 10) @(posedge clk);
                #1 if (ng != ne || si != ne) err($sformatf("run %0d: %0d of %0d symbols", runs, ng, ne));
                if (wrong > vec[p][59:0]) err($sformatf("run %0d: %0d of %0d decisions differ from the transmitted data", runs, wrong, compared));
                total_sent = total_sent + compared;
                checks = checks + compared;
                p = q; runs++;
            end
            $display("pass %0d: %0d runs, %0d decisions compared with the transmitter, %0d errors", pass, runs, total_sent, errors);
        end
        // The clean run is stopped after about 24 symbols, at every clock of the time that four symbols take; the noise follows at once.
        load(0, k);
        for (t = 0; t < 128; t++) begin
            on = 0;
            q = k + 1;                                 // the lines of 96 samples and more
            for (n = 0; n < 96 + t / 8; q++) if (vec[q][63:60] == 3) n++;
            play(k, q, 0);
            repeat (t % 8) @(posedge clk);
            #1 if (freq == 0 || period == 0) err("nothing to clear");
            reset1(); on = 1;
            expected_loop_checks += ne;
            play(0, k, 0);
            repeat (LATENCY + 10) @(posedge clk);
            #1 if (ng != ne) err($sformatf("after reset %0d: %0d of %0d symbols", t, ng, ne));
            on = 0; reset1();
        end
        $display("symbol-boundary loop comparisons: %0d of %0d expected", loop_checks, expected_loop_checks);
        if (loop_checks != expected_loop_checks) err("symbol-boundary loop comparison count");
        $display("resets: %0d errors", errors);
        // The write is taken t + 1 clock edges after the sample. The edge LATENCY - 1 updates F and raises m_valid; a write at that edge,
        // t = LATENCY - 2, wins.
        for (t = 0; t < 40; t++) begin
            reset1();
            for (k = 1; si < 12; k++) if (vec[k][63:60] == 3) send(vec[k][23:0], vec[k+1][63:60] == 4);
            w = 16'(t * 1700 - 32000);
            repeat (t) @(posedge clk);
            #1 write(1, w);
            if (freq !== w) err("F after a write");
            repeat (45 - t) @(posedge clk);
            #1 f = 64'(w) * 65536;
            if (t < LATENCY - 2)                       // before the update: F = w, then 2^7 ec
                f = f + 128 * ((m_quad == 0 || m_quad == 3 ? 64'(m_q) : -64'(m_q)) - (m_quad < 2 ? 64'(m_i) : -64'(m_i)));
            checks++;
            if (freq !== f[31:16]) err($sformatf("F written %0d clocks after a sample: %0d, expected %0d", t, freq, $signed(f[31:16])));
        end
        $display("%0d samples at full speed, lock changed %0d times", back, locks);
        $display("writes with a sample under way: %0d of register 0, %0d of register 1", busy0, busy1);
        if (back < 40000 || locks < 20 || total_sent < 5000 || busy0 < 20 || busy1 < 2) err("too few of something");
        $display("%0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
    initial begin #100000000; $display("FAIL timeout"); $finish; end
endmodule
