// Self-checking testbench for voq_switch.
// A model written from the description of the switch (queues of cell records, the iSLIP rules as loops
// over integers, one evaluation per slot) runs next to the design and sees the same host port. After each
// run all statistics of all ports and every captured word are compared; latency sums and maxima per port
// and class depend on every single match, so a different schedule shows up in them.
//   u_4, u_8, u_16   smaller switches, more random runs and resets; u_4 also moves counters close to their
//              wrap or saturation value by hierarchical assignment, together with those of the model
//   u_def      default parameters: random runs, full mirror, and the known properties of iSLIP
// The default run takes a few minutes: every kind of test at 4 ports, with fewer random runs and resets than in the
// long run; at the other sizes host cells, inserted errors, random runs, a start on a filled switch and resets under
// load (QUICK). EXTENDED = 1 (about 25 minutes) runs all of them at every size, with the two iSLIP properties at 32 ports:
//   iverilog -g2012 -s tb_voq_switch -Ptb_voq_switch.EXTENDED=1 -o /tmp/voq.vvp tb_voq_switch.sv voq_switch.sv && vvp -n /tmp/voq.vvp
`timescale 1ns/1ps
module tb_voq_switch #(parameter bit EXTENDED = 0);
    logic clk = 0;
    always #5 clk = ~clk;
    wire [3:0] done;
    wire [31:0] e0, e1, e2, e3;
    switch_bench #(.ID(0), .N(4),  .W(128), .CELL_LOG(2), .RUNS(EXTENDED ? 72 : 24), .RESETS(EXTENDED ? 100 : 24), .SEED(3))
        u_4 (.clk(clk && done[0] !== 1'b1), .done(done[0]), .errs(e0));
    switch_bench #(.ID(1), .N(8),  .W(512), .CELL_LOG(1), .RUNS(EXTENDED ? 12 : 3), .RESETS(EXTENDED ? 12 : 2), .QUICK(!EXTENDED), .SEED(5))
        u_8 (.clk(clk && done[1] !== 1'b1), .done(done[1]), .errs(e1));
    switch_bench #(.ID(2), .N(16), .W(128), .CELL_LOG(3), .RUNS(EXTENDED ? 6 : 2), .RESETS(EXTENDED ? 4 : 1), .QUICK(!EXTENDED), .SEED(7))
        u_16 (.clk(clk && done[2] !== 1'b1), .done(done[2]), .errs(e2));
    switch_bench #(.ID(3), .RUNS(EXTENDED ? 2 : 1), .RESETS(EXTENDED ? 2 : 1), .SEED(9), .THEORY(EXTENDED), .QUICK(!EXTENDED))
        u_def (.clk(clk && done[3] !== 1'b1), .done(done[3]), .errs(e3));
    initial begin
        fork
            wait (&done);
            begin
                repeat (3000000) @(posedge clk);
                $display("timeout");
            end
        join_any
        if (&done && e0 + e1 + e2 + e3 == 0) $display("PASS");
        else $display("FAIL errors %0d %0d %0d %0d done %b", e0, e1, e2, e3, done);
        $finish;
    end
endmodule

module switch_bench #(
    parameter int ID = 0, RUNS = 1, RESETS = 1, SEED = 1, THEORY = 0, QUICK = 0,
    parameter int N = 32, W = 256, CELL_LOG = 4
) (input logic clk, output logic done, output logic [31:0] errs);
    localparam int CAP = 1 << CELL_LOG, L = W / 32, Q = 2 * N;

    logic        rst = 0, h_we = 0, h_re = 0, h_rvalid;
    logic [11:0] h_addr = 0;
    logic [31:0] h_wdata = 0, h_rdata;
    if (ID == 3) begin : g
        voq_switch dut (.*);
    end else begin : g
        voq_switch #(.N(N), .W(W), .CELL_LOG(CELL_LOG)) dut (.*);
    end

    int seed = SEED;
    function automatic int rnd(input int lo, input int hi);
        rnd = lo + int'($unsigned($random(seed)) % (hi - lo + 1));
    endfunction
    int nerr = 0;
    assign errs = nerr;
    task fail(input string s);
        nerr++;
        if (nerr <= 15) $display("[%0d] ERROR at %0t: %s", ID, $time, s);
        if (nerr == 500) begin $display("FAIL stopped after 500 errors"); $finish; end
    endtask

    // ================================================================ model
    function automatic logic [31:0] xsh(input logic [31:0] v);
        logic [31:0] t;
        t = v;
        t ^= t * 32'd8192;
        t ^= t / 32'd131072;
        t ^= t * 32'd32;
        xsh = t;
    endfunction

    // registers
    int m_ph, m_now, m_clr;
    logic m_ready, m_run, m_startreq, m_go, m_pend, m_rel;
    logic [31:0] m_rslots, m_left;
    logic [N-1:0] m_rpause, m_pause;
    int m_riter, m_iter, m_mport, m_iport, m_idst, m_icls;
    logic m_men, m_mhost;
    logic [31:0] m_ibuf [0:4*L-1];
    logic [31:0] g_r [0:N-1], g_rp [0:N-1];
    int g_rate [0:N-1], g_burst [0:N-1], g_hotp [0:N-1], g_hot [0:N-1], g_mask [0:N-1], g_base [0:N-1], g_high [0:N-1];
    int g_left [0:N-1], g_bdst [0:N-1], g_bcls [0:N-1];
    logic g_ins0 [0:N-1], g_ins1 [0:N-1], g_ins2 [0:N-1];
    // decisions of the slot: 0 none, 1 generated, 2 host
    int d_kind [0:N-1], d_dst [0:N-1], d_cls [0:N-1];
    // queues, circular; a record is {payload damaged, seq error, misroute, header, ts}
    int q_n [0:N*Q-1], q_h [0:N*Q-1];
    logic [31:0] q_hdr [0:N*Q*CAP-1];
    int q_ts [0:N*Q*CAP-1];
    logic q_bad [0:N*Q*CAP-1];
    int g_seq [0:N*Q-1], x_seq [0:N*Q-1];
    // current match: input -> output/class
    int mt_o [0:N-1], mt_c [0:N-1];
    int p_g [0:N*2-1], p_a [0:N*2-1];
    // statistics
    int s_off [0:N-1], s_drop [0:N-1], s_cells [0:N*2-1], s_lmax [0:N*2-1], s_seq [0:N-1], s_pay [0:N-1], s_mis [0:N-1];
    longint s_lsum [0:N*2-1];
    int s_match [0:3];
    // mirror
    logic [31:0] cap [0:64*4*L-1];
    int cap_w, cap_r, cap_dropped;
    int m_inside;                               // cells in queues
    int m_quiet;                                // clocks since the model became empty
    int cov_drop = 0, cov_two = 0, cov_retry = 0, cov_mdrop = 0, cov_late = 0, cov_host = 0, cov_ign = 0, cov_lat = 0, cov_over = 0;
    int cov_iter [0:3];
    logic w1_v;
    logic [11:0] w1_a;
    logic [31:0] w1_d;
    logic [2:0] st_q0 = 0, st_q1 = 0;           // CTRL bits one and two clocks ago (the design registers them)
    int quiet_q = 0;

    // the iSLIP rules; result in mt_o/mt_c
    task schedule;
        int gi [0:N-1], gc [0:N-1];
        logic im [0:N-1], om [0:N-1];
        int c, i, j, hit;
        for (int a = 0; a < N; a++) begin im[a] = 0; om[a] = 0; mt_o[a] = -1; end
        for (int it = 0; it <= m_iter; it++) begin
            for (j = 0; j < N; j++) begin       // every free output grants one request
                gi[j] = -1;
                if (!om[j] && !m_pause[j])
                    for (c = 1; c >= 0 && gi[j] < 0; c--)
                        for (int a = 0; a < N && gi[j] < 0; a++) begin
                            i = (p_g[2*j + c] + a) % N;
                            // a low-class cell asks only if there is no high-class cell for the same output
                            if (!im[i] && q_n[i*Q + c*N + j] > 0 && (c == 1 || q_n[i*Q + N + j] == 0)) begin
                                gi[j] = i; gc[j] = c;
                            end
                        end
            end
            for (i = 0; i < N; i++) if (!im[i]) begin   // every free input accepts one grant
                hit = 0;
                for (c = 1; c >= 0 && hit == 0; c--)
                    for (int a = 0; a < N && hit == 0; a++) begin
                        j = (p_a[2*i + c] + a) % N;
                        if (gi[j] == i && gc[j] == c) begin
                            hit = 1;
                            im[i] = 1; om[j] = 1; mt_o[i] = j; mt_c[i] = c;
                            s_match[it]++;
                            cov_iter[it]++;
                            if (it == 0) begin
                                p_g[2*j + c] = (i + 1) % N;
                                p_a[2*i + c] = (j + 1) % N;
                            end
                        end
                    end
            end
        end
    endtask

    // cells on their way from the queues to the statistics, [slots ago * N + output]; a cell sent in slot s is
    // counted in phase 1 of slot s + 3
    logic dl_v [0:4*N-1], dl_seq [0:4*N-1], dl_pay [0:4*N-1], dl_mis [0:4*N-1];
    int dl_c [0:4*N-1], dl_lat [0:4*N-1];
    task count_delivered;
        int a, f;
        for (int j = 0; j < N; j++) begin
            a = 3*N + j;
            if (dl_v[a]) begin
                f = 2*j + dl_c[a];
                s_cells[f]++;
                s_lsum[f] += dl_lat[a];
                if (dl_lat[a] > s_lmax[f]) s_lmax[f] = dl_lat[a];
                if (dl_seq[a] && s_seq[j] < 65535) s_seq[j]++;
                if (dl_pay[a] && s_pay[j] < 65535) s_pay[j]++;
                if (dl_mis[a] && s_mis[j] < 65535) s_mis[j]++;
            end
        end
        for (a = 4*N - 1; a >= N; a--) begin
            dl_v[a] = dl_v[a-N]; dl_seq[a] = dl_seq[a-N]; dl_pay[a] = dl_pay[a-N]; dl_mis[a] = dl_mis[a-N];
            dl_c[a] = dl_c[a-N]; dl_lat[a] = dl_lat[a-N];
        end
        for (a = 0; a < N; a++) dl_v[a] = 0;
    endtask

    task deliver(input int i, input int j, input int c);
        int q, e, lat;
        logic [31:0] h, x;
        logic host;
        q = i*Q + c*N + j;
        e = q*CAP + q_h[q];
        q_h[q] = (q_h[q] + 1) % CAP;
        q_n[q]--;
        m_inside--;
        h = q_hdr[e];
        host = h[31];
        lat = (m_now + 2 - q_ts[e]) & 'hffff;
        if (lat > cov_lat) cov_lat = lat;
        dl_v[j] = 1; dl_c[j] = c; dl_lat[j] = lat; dl_seq[j] = 0; dl_pay[j] = 0; dl_mis[j] = 0;
        if (!host) begin
            dl_seq[j] = int'(h[15:0]) != x_seq[j*Q + c*N + i];
            x_seq[j*Q + c*N + i] = (int'(h[15:0]) + 1) & 'hffff;
            dl_pay[j] = q_bad[e];
            dl_mis[j] = int'(h[24:20]) != j;
        end
        if (m_men && m_mport == j && (host || !m_mhost)) begin
            if (cap_w - cap_r/(4*L) >= 64) begin cap_dropped += cap_dropped < 65535; cov_mdrop++; end
            else begin
                for (int k = 0; k < L; k++) begin
                    x = h ^ (32'(k) * 32'h9e3779b9);
                    for (int b = 0; b < 4; b++) begin
                        x = xsh(x);
                        cap[(cap_w % 64)*4*L + b*L + k] = host ? h_cell[(q_hid[e] % 256)*4*L + b*L + k] : x;
                    end
                end
                if (q_bad[e]) cap[(cap_w % 64)*4*L + 4*L - 1] ^= 32'h80000000;
                cap[(cap_w % 64)*4*L] = h;
                cap[(cap_w % 64)*4*L + 1] = {16'h564f, 16'(q_ts[e])};
                cap_w++;
            end
        end
    endtask
    logic [31:0] h_cell [0:256*4*L-1];          // contents of the last 256 host cells
    int h_num = 0;
    int q_hid [0:N*Q*CAP-1];                    // which of them a record is

    task clear_statistics;
        for (int i = 0; i < N; i++) begin
            s_off[i] = 0; s_drop[i] = 0; s_seq[i] = 0; s_pay[i] = 0; s_mis[i] = 0;
        end
        for (int i = 0; i < 2*N; i++) begin s_cells[i] = 0; s_lsum[i] = 0; s_lmax[i] = 0; end
        for (int t = 0; t < 4; t++) s_match[t] = 0;
        cap_dropped = 0;
    endtask

    always @(posedge clk) begin : model
        int i, q, e, gen;
        logic new_run, was_run, was_pend;
        was_run = m_run; was_pend = m_pend;     // writes see the state before this clock
        if (rst) begin
            m_ph = 0; m_now = 0; m_clr = 0; m_ready = 0; m_run = 0; m_startreq = 0; m_go = 0; m_pend = 0; m_rel = 0;
            m_rslots = 0; m_left = 0; m_rpause = 0; m_pause = 0; m_riter = 3; m_iter = 3; m_mport = 0; m_men = 0; m_mhost = 0;
            for (i = 0; i < N; i++) begin
                g_r[i] = 32'(i + 1) * 32'h9e3779b9; g_rp[i] = 0;
                g_rate[i] = 0; g_burst[i] = 0; g_hotp[i] = 0; g_hot[i] = 0; g_mask[i] = N - 1; g_base[i] = 0; g_high[i] = 0;
                g_left[i] = 0; g_ins0[i] = 0; g_ins1[i] = 0; g_ins2[i] = 0; d_kind[i] = 0; mt_o[i] = -1;
            end
            for (i = 0; i < N*Q; i++) begin q_n[i] = 0; q_h[i] = 0; g_seq[i] = 0; x_seq[i] = 0; end
            for (i = 0; i < 2*N; i++) begin p_g[i] = 0; p_a[i] = 0; end
            for (i = 0; i < 4*N; i++) dl_v[i] = 0;
            cap_w = 0; cap_r = 0; m_inside = 0; m_quiet = 0; w1_v = 0;
            clear_statistics;
        end else begin
            if (m_ph == 0) begin
                for (i = 0; i < N; i++) if (mt_o[i] >= 0) deliver(i, mt_o[i], mt_c[i]);
                schedule;
                for (i = 0; i < N; i++) begin
                    gen = 0;
                    if (!m_run) g_left[i] = 0;
                    else if (g_left[i] > 0) begin gen = 1; g_left[i]--; end
                    else if (int'(g_rp[i][15:0]) < g_rate[i]) begin
                        gen = 1;
                        g_left[i] = g_burst[i];
                        g_bcls[i] = int'(g_rp[i][31:24]) < g_high[i];
                        g_bdst[i] = (int'(g_rp[i][23:16]) < g_hotp[i] ? g_hot[i]
                                     : g_base[i] + (int'(g_r[i][31:16]) & g_mask[i])) % N;
                    end
                    d_kind[i] = gen ? 1 : (m_go && m_iport == i) ? 2 : 0;
                    d_dst[i] = gen ? g_bdst[i] : m_idst;
                    d_cls[i] = gen ? g_bcls[i] : m_icls;
                end
            end
            if (m_ph == 1) count_delivered;
            if (m_ph == 2) for (i = 0; i < N; i++) if (d_kind[i] != 0) begin
                q = i*Q + d_cls[i]*N + d_dst[i];
                if (d_kind[i] == 1) s_off[i]++;
                if (q_n[q] == CAP) begin
                    if (d_kind[i] == 1) begin s_drop[i]++; cov_drop++; end else cov_retry++;
                end else begin
                    e = q*CAP + (q_h[q] + q_n[q]) % CAP;
                    q_n[q]++;
                    m_inside++;
                    q_ts[e] = m_now;
                    q_bad[e] = 0;
                    if (d_kind[i] == 2) begin
                        q_hdr[e] = {1'b1, 1'(d_cls[i]), 5'(i), 5'(d_dst[i]), 20'd0};
                        q_hid[e] = h_num;
                        for (int k = 0; k < 4*L; k++) h_cell[(h_num % 256)*4*L + k] = m_ibuf[k];
                        h_num++;
                        m_go = 0; m_rel = 0;
                        cov_host++;
                    end else begin
                        if (g_ins1[i]) g_seq[q] = (g_seq[q] + 1) & 'hffff;
                        q_hdr[e] = {1'b0, 1'(d_cls[i]), 5'(i), 5'(d_dst[i] ^ int'(g_ins2[i])), 4'd0, 16'(g_seq[q])};
                        g_seq[q] = (g_seq[q] + 1) & 'hffff;
                        q_bad[e] = g_ins0[i];
                        g_ins0[i] = 0; g_ins1[i] = 0; g_ins2[i] = 0;
                    end
                end
            end
            new_run = 0;
            if (m_ph == 3) begin
                m_pause = m_rpause; m_iter = m_riter;
                if (m_run) begin
                    m_left--;
                    if (m_left == 0) m_run = 0;
                end else if (m_startreq && m_rslots != 0) begin m_run = 1; m_left = m_rslots; new_run = 1; end
                m_startreq = 0;
                if (m_pend && !m_go) begin
                    if (m_rel) m_pend = 0;
                    m_rel = 1;
                end
            end
            for (i = 0; i < N; i++) begin g_rp[i] = g_r[i]; g_r[i] = xsh(g_r[i]); end
            // host write, one clock after it was on the port
            if (w1_v) begin
                i = int'(w1_a[9:4]);
                if (w1_a[11:10] == 1 && i < N) case (w1_a[3:0])
                    0: begin g_rate[i] = w1_d[16:0]; g_burst[i] = w1_d[31:24]; end
                    1: begin g_hotp[i] = w1_d[31:24]; g_hot[i] = w1_d[20:16]; g_mask[i] = w1_d[12:8]; g_base[i] = w1_d[4:0]; end
                    2: g_high[i] = w1_d[8:0];
                    3: g_r[i] = w1_d;
                    default: ;
                endcase
                else if (w1_a >= 'h100 && w1_a < 'h100 + 4*L) m_ibuf[w1_a - 'h100] = w1_d;
                else case (w1_a)
                    0: if (w1_d[0] && !was_run) m_startreq = 1;
                    1: m_rslots = w1_d;
                    2: m_rpause = w1_d[N-1:0];
                    3: m_riter = w1_d[1:0];
                    4: begin m_mport = w1_d[4:0]; m_men = w1_d[8]; m_mhost = w1_d[9]; end
                    5: if (!was_pend) begin m_pend = 1; m_go = 1; m_icls = w1_d[16]; m_idst = w1_d[12:8] % N; m_iport = w1_d[4:0]; end
                    8: if (int'(w1_d[4:0]) < N) case (w1_d[9:8])
                        0: g_ins0[w1_d[4:0]] = 1;
                        1: g_ins1[w1_d[4:0]] = 1;
                        2: g_ins2[w1_d[4:0]] = 1;
                        default: ;
                    endcase
                    default: ;
                endcase
            end
            w1_v = h_we && m_ready; w1_a = h_addr; w1_d = h_wdata;
            if (new_run) clear_statistics;
            if (m_clr == 2*N - 1) m_ready = 1;
            m_clr++;
            m_ph = (m_ph + 1) % 4;
            if (m_ph == 0) m_now = (m_now + 1) & 'hffff;
            i = 0;
            for (int a = 0; a < N; a++) if (mt_o[a] >= 0 || d_kind[a] != 0) i = 1;
            for (int a = 0; a < 4*N; a++) if (dl_v[a]) i = 1;           // sent but not yet counted
            if (m_run || m_startreq || m_pend || m_inside != 0 || i != 0) m_quiet = 0;
            else m_quiet++;
        end
        st_q0 <= {m_pend, m_ready, m_run || m_startreq};
        st_q1 <= st_q0;
        quiet_q <= m_quiet;
    end

    // ================================================================ host port
    // expected read values in order; kind 1 = compare all, 2 = CTRL
    logic [31:0] rx_val [0:4095];
    int rx_kind [0:4095], rx_adr [0:4095];
    int rx_w = 0, rx_r = 0, nread = 0;
    logic [31:0] last_ctrl = 0;
    logic [2:0] re_d = 0;
    logic alive = 0;                            // after the first reset
    always @(posedge clk) begin
        if (alive && h_rvalid !== re_d[2]) fail("h_rvalid timing");
        if (rst) alive = 1;
        re_d = rst ? 3'd0 : {re_d[1:0], h_re};
        if (rst) rx_r = rx_w;
        else if (h_rvalid === 1'b1) begin
            nread++;
            if (rx_kind[rx_r % 4096] == 1 && h_rdata !== rx_val[rx_r % 4096])
                fail($sformatf("read %h: got %h expected %h", rx_adr[rx_r % 4096], h_rdata, rx_val[rx_r % 4096]));
            if (rx_kind[rx_r % 4096] == 2) begin
                last_ctrl = h_rdata;
                if ({h_rdata[3], h_rdata[2], h_rdata[0]} !== st_q1) fail($sformatf("CTRL %b, expected %b", h_rdata[3:0], st_q1));
                if (h_rdata[1] && quiet_q == 0) fail("idle with a cell inside");
                if (!h_rdata[1] && quiet_q > 80) fail("not idle 80 clocks after the last cell");
            end
            rx_r++;
        end
    end

    task wrt(input logic [11:0] a, input logic [31:0] d);
        h_we <= 1; h_addr <= a; h_wdata <= d;
        @(posedge clk);
        h_we <= 0;
    endtask
    task rdx(input logic [11:0] a, input int kind, input logic [31:0] v);
        rx_val[rx_w % 4096] = v; rx_kind[rx_w % 4096] = kind; rx_adr[rx_w % 4096] = a;
        rx_w++;
        h_re <= 1; h_addr <= a;
        @(posedge clk);
        h_re <= 0;
    endtask
    task sync;                                  // all reads returned
        repeat (4) @(posedge clk);
        if (rx_r != rx_w) begin fail("read data missing"); rx_r = rx_w; end
    endtask
    task wait_idle(input int limit);
        int t;
        t = 0;
        last_ctrl = 0;
        while (!last_ctrl[1] && t < limit) begin rdx(0, 2, 0); t++; end
        sync;
        if (!last_ctrl[1]) begin fail("never idle"); $display("FAIL design hangs"); $finish; end
    endtask
    int part = 0;
    task compare_some;                          // QUICK: a quarter of the ports, another one each time
        part++;
        compare_ports(QUICK ? part % 4 : 0, QUICK ? 4 : 1);
    endtask
    task compare_stats;
        compare_ports(0, 1);
    endtask
    task compare_ports(input int first, input int step);
        for (int t = 0; t < 4; t++) rdx(12'h010 + t, 1, s_match[t]);
        for (int p = first; p < N; p += step) begin
            rdx('h400 + 16*p + 0, 1, s_off[p]);
            rdx('h400 + 16*p + 1, 1, s_drop[p]);
            for (int c = 0; c < 2; c++) begin
                rdx('h400 + 16*p + 2 + c, 1, s_cells[2*p + c]);
                rdx('h400 + 16*p + 4 + 2*c, 1, s_lsum[2*p + c][31:0]);
                rdx('h400 + 16*p + 5 + 2*c, 1, s_lsum[2*p + c] >> 32);
            end
            rdx('h400 + 16*p + 8, 1, {16'(s_lmax[2*p + 1]), 16'(s_lmax[2*p])});
            rdx('h400 + 16*p + 9, 1, {16'(s_seq[p]), 16'(s_pay[p])});
            rdx('h400 + 16*p + 10, 1, s_mis[p]);
        end
        sync;
    endtask
    task read_mirror(input int words);          // -1: all, and one read of the empty FIFO
        int n;
        rdx(6, 1, {16'(cap_dropped), 16'(cap_w - cap_r/(4*L))});
        n = words < 0 ? cap_w*4*L - cap_r : words;
        for (int k = 0; k < n; k++) begin
            rdx(7, 1, cap[cap_r % (64*4*L)]);
            cap_r++;
        end
        if (words < 0) begin rdx(7, 1, 0); rdx(6, 1, {16'(cap_dropped), 16'd0}); end
        sync;
    endtask
    task reset(input int clocks);
        rst <= 1; h_we <= 0; h_re <= 0;
        repeat (clocks) @(posedge clk);
        rst <= 0;
        @(posedge clk);
    endtask
    task inject(input int p, input int d, input int c);
        for (int k = 0; k < 4*L; k++) wrt('h100 + k, $random(seed));
        wrt(5, c << 16 | d << 8 | p);
    endtask
    // pattern 0 uniform, 1 one output per input (a permutation), 2 hot spot, 3 random
    task traffic(input int pattern, input int rate, input int burst, input int high);
        int hot, sh;
        hot = rnd(0, N - 1);
        sh = rnd(0, N - 1);
        for (int p = 0; p < N; p++) begin
            wrt('h400 + 16*p, burst << 24 | rate);
            case (pattern)
                0: wrt('h401 + 16*p, 'h1f << 8);
                1: wrt('h401 + 16*p, (p + sh) % N);
                2: wrt('h401 + 16*p, 128 << 24 | hot << 16 | 'h1f << 8);
                default: begin
                    wrt('h400 + 16*p, (rnd(0, 1) ? rnd(0, 20) : 0) << 24 | rnd(0, 65536));
                    wrt('h401 + 16*p, rnd(0, 255) << 24 | rnd(0, 31) << 16 | rnd(0, 31) << 8 | rnd(0, 31));
                end
            endcase
            wrt('h402 + 16*p, high < 0 ? rnd(0, 256) : high);
            wrt('h403 + 16*p, $random(seed) | 1);
        end
    endtask

    int slots, t0, n, late;
    initial begin
        done = 0;
        for (int i = 0; i < 4; i++) cov_iter[i] = 0;
        @(posedge clk);
        reset(1);
        wrt(1, 5); wrt(0, 1);                   // ignored: the design is not ready yet
        rdx(0, 2, 0);
        repeat (2*N + 6) @(posedge clk);
        wait_idle(200);
        compare_some;
        rdx(12'h00c, 1, 0); rdx(12'h3ff, 1, 0); rdx(12'hfff, 1, 0); rdx(12'h40b, 1, 0);

        // host cells through the empty switch: every input and every output once (N = 32: every fifth input)
        for (int p = 0; p < N; p += N > 16 ? 9 : 1) begin
            wrt(4, 'h100 | (p*3 + 1) % N);
            inject(p, (p*3 + 1) % N, p & 1);
            wait_idle(400);
            read_mirror(-1);
        end
        compare_some;

        // inserted errors, one kind at a time
        for (int k = QUICK ? ID % 3 : 0; k < (QUICK ? ID % 3 + 1 : 3); k++) begin
            traffic(0, 30000, 0, 128);
            wrt(1, 12); wrt(4, 'h100 | rnd(0, N - 1));
            for (int p = k; p < N; p += 3) wrt(8, k << 8 | p);
            wrt(0, 1);
            wait_idle(4000);
            n = 0;
            for (int p = 0; p < N; p++) n += k == 0 ? s_pay[p] : k == 1 ? s_seq[p] : s_mis[p];
            if (n == 0) fail("bench: no error arrived");
            compare_stats;
            read_mirror(-1);
        end

        // random runs; settings, pauses, host cells and error insertions while cells are moving
        for (int r = 0; r < RUNS; r++) begin
            traffic(r % 4, rnd(0, 2) ? rnd(20000, 65536) : 65536, rnd(0, 3) == 0 ? 255 : rnd(0, 1) ? rnd(0, 15) : 0, rnd(0, 2) ? -1 : rnd(0, 1)*256);
            slots = N == 4 && r % 8 == 1 ? 700 : rnd(20, N > 16 ? 80 : 40 + 4*N);
            wrt(1, slots); wrt(3, r % 5 == 0 ? rnd(0, 2) : rnd(0, 1) ? 3 : rnd(0, 3));
            wrt(4, rnd(0, 1) << 9 | (rnd(0, 5) != 0) << 8 | rnd(0, N - 1));
            if (rnd(0, 2) == 0) wrt(2, $random(seed));
            wrt(0, 1);
            for (int k = 0; k < slots/6; k++) begin
                repeat (rnd(0, 20)) @(posedge clk);
                case (rnd(0, 6))
                    0: wrt(2, $random(seed) & $random(seed));
                    1: wrt(8, rnd(0, 2) << 8 | rnd(0, N - 1));
                    2: wrt(3, rnd(0, 3));
                    3: wrt(0, 1);                       // ignored in a run
                    4: begin                            // ignored while a host cell is pending
                        if (m_pend) cov_ign++;
                        wrt(5, rnd(0, 1) << 16 | rnd(0, N - 1) << 8 | rnd(0, N - 1));
                    end
                    default: if (!m_pend && !w1_v && !h_we) inject(rnd(0, N - 1), rnd(0, N - 1), rnd(0, 1));
                endcase
                rdx(0, 2, 0);
            end
            if (r % 4 == 3) begin
                // leave cells behind paused outputs and start the next run on top of them
                wrt(2, '1);
                while (m_run || m_startreq || w1_v) rdx(0, 2, 0);
                repeat (40) @(posedge clk);
                if (m_inside != 0) cov_late++;
                wrt(1, 10); wrt(0, 1);
                repeat (30) @(posedge clk);
            end
            wrt(2, 0);
            wait_idle(8*CAP*Q*N + 4*slots + 200);
            compare_stats;
            read_mirror(-1);
        end

        if (ID == 0) for (int k = 0; k < 12; k++) begin
            // long waits and full counters without the clocks they would take
            wrt(2, '1); wrt(3, 3);
            traffic(0, 65536, 0, 128);
            wrt(1, 12); wrt(4, 'h100 | rnd(0, N - 1)); wrt(0, 1);
            wait_not_running;
            while (m_ph != 1) @(posedge clk);
            #1;
            n = rnd(0, 1) ? 65535 - rnd(0, 30) : rnd(20000, 60000);     // the slot number jumps while cells wait
            m_now = n; g.dut.now = n;
            for (int c = 0; c < 2; c++) begin
                s_lsum[2*1 + c] = (longint'(k & 1 ? 1 : 255) << 32) - rnd(1, 40000);
                g.dut.outp[1].st_lsum[c] = s_lsum[2*1 + c];
            end
            for (int c = 0; c < 2; c++) begin           // an earlier maximum anywhere in the range
                s_lmax[2*1 + c] = rnd(0, 65535);
                g.dut.outp[1].st_lmax[c] = s_lmax[2*1 + c];
            end
            s_seq[1] = 65534; g.dut.outp[1].st_seq = 65534;
            s_pay[1] = 65534; g.dut.outp[1].st_pay = 65534;
            s_mis[1] = 65534; g.dut.outp[1].st_mis = 65534;
            for (int q = 0; q < Q; q++) begin           // sequence numbers of input 2 about to wrap
                g_seq[2*Q + q] = 65533; g.dut.inp[2].seq_m[q] = 65533;
            end
            wrt(2, 0);
            wait_idle(8000);
            compare_stats; read_mirror(-1);
            // a second run, not cleared by its start: error counters saturate, sequence numbers wrap
            for (int p = 0; p < N; p++) for (int j = 0; j < 3; j++) wrt(8, j << 8 | p);
            traffic(1, 65536, 0, 256*(k & 1));
            for (int p = 0; p < N; p++) wrt('h401 + 16*p, 1);           // all to output 1
            wrt(1, 12); wrt(0, 1);
            wait_started;
            s_seq[1] = 65533 + k % 3; g.dut.outp[1].st_seq = 65533 + k % 3;
            s_pay[1] = 65533 + k % 3; g.dut.outp[1].st_pay = 65533 + k % 3;
            s_mis[1] = 65533 + k % 3; g.dut.outp[1].st_mis = 65533 + k % 3;
            wait_idle(8000);
            compare_stats; read_mirror(-1);
        end

        if (ID == 0) begin
            // second start at every distance from the first, across the end of a run of 3 slots
            traffic(0, 65536, 0, 128);
            wrt(1, 3); wrt(4, 'h100);
            for (int o = 0; o < 24; o++) begin
                wrt(0, 1);
                repeat (o) @(posedge clk);
                wrt(0, 1);
                wait_idle(1000);
                compare_stats; read_mirror(-1);
            end
            // second inject command at every distance from the first, across the release of the buffer
            for (int o = 0; o < 24; o++) begin
                inject(o % N, 0, 0);
                repeat (o) @(posedge clk);
                wrt(5, 1 << 16 | (o + 1) % N);
                wait_idle(1000);
                compare_stats; read_mirror(-1);
            end
        end

        // a run started while the queues of the one before are being emptied
        for (int k = 0; k < (QUICK ? 1 : N > 8 ? 4 : 12); k++) begin
            traffic(0, 65536, 0, -1);
            wrt(3, 3); wrt(4, 0); wrt(1, 40); wrt(0, 1);
            repeat (8) @(posedge clk);
            wrt(1, 2);
            while (m_run) @(posedge clk);
            repeat (rnd(0, 7)) @(posedge clk);
            if (m_inside != 0) cov_over++;
            wrt(0, 1);
            wait_idle(8*CAP*Q*N);
            compare_some;
        end

        if (!QUICK) begin
        // run length 0: nothing starts
        traffic(0, 65536, 0, 128);
        wrt(1, 0); wrt(0, 1);
        repeat (20) rdx(0, 2, 0);
        wait_idle(1000);
        compare_stats;
        // run lengths that need the upper bits: still running after 40 slots, the rest is skipped in both
        for (int p = 0; p < N; p++) wrt('h400 + 16*p, 0);
        for (int k = 0; k < 2; k++) begin
            wrt(1, k == 0 ? 32'h0001_0002 : 32'h8000_0002); wrt(0, 1);
            repeat (160) rdx(0, 2, 0);
            sync;
            while (m_ph != 1) @(posedge clk);
            #1;
            m_left = 2; g.dut.slots_left = 2;
            wait_idle(1000);
        end

        // capture while reading, no loss expected
        traffic(0, 16000, 0, 128);
        wrt(1, 60); wrt(4, 'h100 | rnd(0, N - 1)); wrt(0, 1);
        repeat (300) begin
            repeat (rnd(0, 3)) @(posedge clk);
            // the model counts a cell when it leaves its queue; those of the last 3 slots may still be on the way
            if (cap_w*4*L - cap_r > 4*L*4) begin rdx(7, 1, cap[cap_r % (64*4*L)]); cap_r++; end
        end
        wait_idle(4000);
        read_mirror(-1);
        // more cells than the mirror holds
        traffic(1, 65536, 0, 256);
        wrt(1, 80); wrt(4, 'h100 | rnd(0, N - 1)); wrt(0, 1);
        wait_idle(4000);
        read_mirror(-1);
        compare_stats;
        // again, with the count of lost cells close to its end
        wrt(0, 1);
        wait_started;
        cap_dropped = 65530; g.dut.cap_drop = 65530;
        wait_idle(4000);
        if (cap_dropped != 65535) fail("bench: count of lost cells not at its end");
        read_mirror(-1);
        compare_stats;
        end

        if (THEORY != 0) begin
            // All queues of one class full and one iteration: the pointers spread out and from then on every
            // output is served in every slot (McKeown: 100% throughput for uniform traffic with a single
            // iteration), so the N*CAP cells of an input leave in N*CAP slots plus the spreading phase of
            // less than N slots. Filled by N runs of CAP slots, a different permutation in each.
            wrt(2, '1); wrt(3, 0); wrt(4, 0);
            for (int k = 0; k < N; k++) begin
                for (int p = 0; p < N; p++) begin
                    wrt('h400 + 16*p, (CAP - 1) << 24 | 65536);
                    wrt('h401 + 16*p, (p + k) % N);
                    wrt('h402 + 16*p, 0);
                end
                wrt(1, CAP); wrt(0, 1);
                wait_not_running;
            end
            if (m_inside != N*N*CAP) fail("bench: backlog not complete");
            wrt(1, 1); wrt(0, 1);               // clears the statistics; its cells are all dropped
            wait_not_running;
            wrt(2, 0);
            t0 = m_now;
            wait_idle(8*CAP*Q*N);
            n = (m_now - t0) & 'hffff;          // includes about 10 slots until idle is seen
            $display("[%0d] one iteration, %0d cells: drained in %0d slots", ID, N*N*CAP, n);
            if (n > N*CAP + N + 12) fail("one-iteration drain slower than desynchronised round robin");
            compare_stats;
            // uniform Bernoulli traffic at 90%: hardly any loss
            wrt(3, 3);
            traffic(0, 58982, 0, 0);
            wrt(1, 300); wrt(0, 1);
            wait_idle(20000);
            compare_stats;
            n = 0; t0 = 0;
            for (int p = 0; p < N; p++) begin n += s_drop[p]; t0 += s_off[p]; end
            $display("[%0d] uniform load 0.9, four iterations: offered %0d, dropped %0d, matches per iteration %0d %0d %0d %0d",
                     ID, t0, n, s_match[0], s_match[1], s_match[2], s_match[3]);
            if (n*1000 > t0) fail("loss above 0.1% at load 0.9");
        end

        // After a reset all pointers are equal, so with full queues every iteration adds a match. A run started
        // at every distance from that moment: matches of the slot before its start must not be counted.
        if (ID == 0) for (int o = 0; o < 24; o++) begin
            reset(1);
            while (!m_ready) rdx(0, 2, 0);
            wrt(2, '1);
            traffic(0, 65536, 0, 0);
            wrt(1, 60); wrt(0, 1);
            wait_not_running;
            for (int p = 0; p < N; p++) wrt('h400 + 16*p, 0);
            wrt(1, 1);
            wrt(2, 0);
            repeat (o) @(posedge clk);
            wrt(0, 1);
            wait_idle(2000);
            compare_stats;
        end

        // one-clock resets while cells move, each followed at once by a checked run
        for (int r = 0; r < RESETS; r++) begin
            // no setting is at its reset value when the reset comes
            wrt(3, rnd(0, 2));
            if (r % 2 == 0) begin               // under load
                traffic(rnd(0, 3), 65536, rnd(0, 3), -1);
                wrt(1, 1000); wrt(4, 'h100 | rnd(0, N - 1)); wrt(0, 1);
                if (rnd(0, 1)) inject(rnd(0, N - 1), rnd(0, N - 1), 1);
                wrt(2, $random(seed) | 1);
                repeat (rnd(0, 60)) @(posedge clk);
            end else begin                      // at rest, a mirrored cell read in part, error insertions pending
                traffic(1, 65536, 1, 256);
                wrt(1, 6); wrt(4, 'h100 | rnd(1, N - 1)); wrt(0, 1);
                wait_idle(4000);
                if (cap_w == 0) fail("bench: nothing captured");
                read_mirror(rnd(1, 4*L - 1));
                for (int k = 0; k < 3; k++) wrt(8, k << 8 | ((r + k) % N));
                wrt(2, $random(seed) | 1 << (r/2 % N));
                repeat (rnd(1, 6)) @(posedge clk);
            end
            reset(1);
            while (!m_ready) rdx(0, 2, 0);
            compare_stats;                      // all zero, whatever was under way before the reset
            if (r % 4 < 2) begin
                traffic(rnd(0, 3), 65536, 0, -1);
                wrt(4, 'h100 | rnd(0, N - 1));
            end else begin                      // on the settings after reset, only the rate is given
                for (int p = 0; p < N; p++) wrt('h400 + 16*p, 65536);
                if (r % 8 < 4) wrt(4, 'h100 | rnd(0, N - 1));
            end
            wrt(1, rnd(2, 12)); wrt(0, 1);
            wait_idle(4000);
            compare_stats;
            read_mirror(-1);
        end
        $display("[%0d] %0d reads compared, %0d errors; drops %0d, host cells %0d (retries %0d), mirror drops %0d, runs on old cells %0d, ignored injects %0d, longest latency %0d, matches per iteration %0d %0d %0d %0d",
                 ID, nread, nerr, cov_drop, cov_host, cov_retry, cov_mdrop, cov_late, cov_ign, cov_lat, cov_iter[0], cov_iter[1], cov_iter[2], cov_iter[3]);
        if (QUICK) begin
            if (!cov_over || !cov_host || !cov_iter[1] || (ID == 3 && !cov_iter[3])) fail("coverage hole");
        end else if (!cov_over || !cov_drop || !cov_host || !cov_mdrop || (!cov_late && RUNS > 3) || !cov_iter[1]
            || (ID == 0 && (!cov_ign || !cov_retry || cov_lat < 32768)) || (ID == 3 && !cov_iter[3]))  fail("coverage hole");
        done = 1;
    end
    task wait_started;                          // to just after the clock that clears the statistics
        while (!m_run) @(posedge clk);
        @(posedge clk);
        #1;
    endtask
    task wait_not_running;
        repeat (8) @(posedge clk);
        while (m_run || m_startreq) @(posedge clk);
        repeat (8) @(posedge clk);
    endtask
endmodule
