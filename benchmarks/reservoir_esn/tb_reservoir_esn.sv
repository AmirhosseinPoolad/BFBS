// Self-checking testbench for reservoir_esn.
//
// Each environment holds one instance and a model that is driven only by accepted transfers:
//  - when a step starts, the model evaluates the equations of the header neuron by neuron and synapse by synapse in 64-bit arithmetic;
//  - cfg_ready, busy, s_ready, m_valid, m_data, m_last, cfg_rvalid and cfg_rdata are compared in every clock, so the documented
//    step time is checked as well.
// gen_esn.py supplies a trained network with inputs and outputs that do not depend on this model.
`timescale 1ns/1ps

module esn_env #(
    parameter int ID = 0,
    parameter int P  = 8,
    parameter int K  = 2,
    parameter int R  = 8,
    parameter int D  = 32,
    parameter int CM = 4,
    parameter int L  = 2
) (
    input logic clk
);
    localparam int S  = P/K;
    localparam int SB = $clog2(S);
    localparam int RW = $clog2(R);
    localparam int DW = $clog2(D);
    localparam int KW = $clog2(K);
    localparam int PW = $clog2(P);
    localparam int LB = $clog2(L);
    localparam bit YSAT = PW + RW > 10;         // the sum can leave the 32 bits of an output

    logic        rst = 0, cfg_valid = 0, cfg_ready, cfg_we = 0, cfg_rvalid, busy, s_valid = 0, s_ready, m_valid, m_ready = 0, m_last;
    logic [23:0] cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata, m_data;
    logic [15:0] s_data = 0;

    reservoir_esn #(.P(P), .K(K), .R(R), .D(D), .CM(CM), .L(L)) dut (.*);

    int checks = 0, errors = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
    endtask

    // ---------------------------------------------------------------- model state
    int          mw [0:P*K*D-1];                // {column, slot, a}
    int          ms [0:P*K*D-1];                // {source column, slot, a}
    logic [31:0] mrot [0:D-1];
    logic [24:0] mi [0:P*D-1];
    int          mb [0:P*R-1];                  // {column, row}
    logic [31:0] mact [0:1023];
    int          mo [0:P*L*D-1];                // {column, lane, a}
    int          x [0:P*R-1], nx [0:P*R-1];     // {column, row}
    int          fb [0:63];
    int          ub [0:127];
    int          rows = 0, clks = 0, nin = 0, nout = 0, leak = 0, free = 0;
    logic [31:0] steps = 0;
    logic        fresh = 1, act = 0, isfree = 0, wb = 0, rb = 0;
    logic [1:0]  full = 0;
    int          icnt = 0, ilen = 0, oi = 0;
    longint      now = 0, tv = 0;
    logic        up = 0;                        // the first reset has been seen
    logic [31:0] yq [0:63];
    logic [4:1]  rv = 0;
    logic [31:0] rd [1:4];
    // reach counters
    int n_steps = 0, n_free = 0, n_stall = 0, n_swait = 0, n_cwait = 0, n_reads = 0, n_clear = 0, n_part = 0;
    int c_z [0:1], c_f [0:1], c_y [0:1], c_b [0:1];
    initial for (int i = 0; i < 2; i++) begin c_z[i] = 0; c_f[i] = 0; c_y[i] = 0; c_b[i] = 0; end

    function automatic longint rnd(input longint v, input int s);
        rnd = (v + (64'sd1 <<< (s - 1))) >>> s;
    endfunction

    task automatic step();
        longint sum, z, f, e, v;
        int c1, a, q, s, j;
        c1 = clks + 1;
        for (int p = 0; p < P; p++) for (int r = 0; r <= rows; r++) begin
            sum = longint'(mb[p*R + r]) * 32768;
            for (int c = 0; c < c1; c++) begin
                a = r*c1 + c;
                for (int k = 0; k < K; k++) begin
                    s = (SB > 0) ? int'((mrot[a] >> (k*SB)) & 32'(S - 1)) : 0;
                    q = (p + k + K*s) % P;
                    if (!fresh) sum = sum + longint'(mw[(p*K + k)*D + a]) * x[q*R + ms[(q*K + k)*D + a]];
                end
                j = int'(mi[p*D + a][23:18]);
                if (mi[p*D + a][24]) v = fresh ? 0 : fb[j];
                else                 v = isfree ? 0 : ub[int'(rb)*64 + j];
                sum = sum + longint'($signed(mi[p*D + a][17:0])) * v;
            end
            z = rnd(sum, 15);
            if (z > 131071)  begin z = 131071;  c_z[0]++; end
            if (z < -131072) begin z = -131072; c_z[1]++; end
            s = int'((z >>> 8) + 512);
            f = longint'($signed(mact[s][15:0])) + rnd(longint'($signed(mact[s][31:16])) * (z & 255), 8);
            if (f > 32767)  begin f = 32767;  c_f[0]++; end
            if (f < -32768) begin f = -32768; c_f[1]++; end
            e = fresh ? 0 : x[p*R + r];
            nx[p*R + r] = int'(e + rnd(leak * (f - e), 16));
        end
        for (int o = 0; o <= nout; o++) begin
            sum = 0;
            for (int p = 0; p < P; p++) for (int r = 0; r <= rows; r++)
                sum = sum + longint'(mo[(p*L + o % L)*D + r*c1 + o/L]) * nx[p*R + r];
            z = rnd(sum, 12);
            if (z > 64'sh7fffffff)  begin z = 64'sh7fffffff;  c_y[0]++; end
            if (z < -64'sh80000000) begin z = -64'sh80000000; c_y[1]++; end
            yq[o] = 32'(z);
            if (z > 32767)  begin z = 32767;  c_b[0]++; end
            if (z < -32768) begin z = -32768; c_b[1]++; end
            fb[o] = int'(z);
        end
        for (int p = 0; p < P; p++) for (int r = 0; r <= rows; r++) x[p*R + r] = nx[p*R + r];
        n_steps++;
        if (isfree) n_free++;
    endtask

    task automatic mem_write(input logic [3:0] region, input int a, input logic [31:0] d);
        case (region)
            1: mw[a]   = int'($signed(d[17:0]));
            2: ms[a]   = int'(d % R);
            3: mrot[a] = d;
            4: mi[a]   = d[24:0];
            5: mb[a]   = int'($signed(d[17:0]));
            6: mact[a] = d;
            7: mo[a]   = int'($signed(d[17:0]));
            default: ;
        endcase
    endtask

    // ---------------------------------------------------------------- monitor and model, one step per clock
    logic e_pend, e_rdy, e_sr, e_mv;
    int   ad, reg_n;
    always @(posedge clk) begin
        e_pend = free != 0 || full[rb];
        e_rdy  = !act && !e_pend;
        e_sr   = !full[wb];
        e_mv   = act && now >= tv;
        if (up) begin
            checks++;
            if (cfg_ready !== e_rdy) err($sformatf("cfg_ready %b", cfg_ready));
            if (busy !== (act || e_pend)) err($sformatf("busy %b", busy));
            if (s_ready !== e_sr) err($sformatf("s_ready %b", s_ready));
            if (m_valid !== e_mv) err($sformatf("m_valid %b", m_valid));
            if (cfg_rvalid !== rv[4]) err($sformatf("cfg_rvalid %b", cfg_rvalid));
            if (rv[4]) begin
                checks++;
                n_reads++;
                if (cfg_rdata !== rd[4]) err($sformatf("read %h expected %h", cfg_rdata, rd[4]));
            end
            if (e_mv) begin
                checks++;
                if (m_data !== yq[oi] || m_last !== (oi == nout))
                    err($sformatf("step %0d output %0d got %b %h expected %b %h", n_steps, oi, m_last, m_data, oi == nout, yq[oi]));
            end
        end
        if (e_mv && !m_ready) n_stall++;
        if (s_valid && !e_sr) n_swait++;
        if (cfg_valid && !e_rdy) n_cwait++;

        // host port
        rv = {rv[3:1], 1'b0};
        rd[4] = rd[3]; rd[3] = rd[2]; rd[2] = rd[1];
        ad = int'(cfg_addr[19:0]);
        if (cfg_valid && e_rdy && !cfg_we) begin
            rv[1] = 1; rd[1] = 0;
            if (cfg_addr[23:20] == 0) case (ad)
                0: rd[1] = rows;
                1: rd[1] = clks;
                2: rd[1] = nin;
                3: rd[1] = nout;
                4: rd[1] = leak;
                7: rd[1] = steps;
                default: ;
            endcase
            if (cfg_addr[23:20] == 8) rd[1] = fresh ? 0 : x[ad % (P*R)];
        end

        // engine
        if (!act) begin
            if (e_pend) begin
                act = 1; oi = 0;
                isfree = free != 0;
                if (isfree) free--;
                tv = now + (rows + 2)*(clks + 1) + KW + PW + 24;
                step();
            end
        end else if (e_mv && m_ready) begin
            if (oi == nout) begin
                act = 0; fresh = 0; steps++;
                if (!isfree) begin full[rb] = 0; rb = !rb; end
            end else oi++;
        end

        // input
        if (s_valid && e_sr) begin
            if (icnt == 0) ilen = nin;
            ub[int'(wb)*64 + icnt] = int'($signed(s_data));
            if (icnt == ilen) begin full[wb] = 1; wb = !wb; icnt = 0; end else icnt++;
        end
        if (cfg_valid && e_rdy && cfg_we && !rst) case (cfg_addr[23:20])
            0: case (ad)
                0: rows = int'(cfg_wdata % R);
                1: clks = int'(cfg_wdata % CM);
                2: nin  = int'(cfg_wdata[5:0]);
                3: nout = int'(cfg_wdata[5:0]);
                4: leak = cfg_wdata[16] ? 65536 : int'(cfg_wdata[15:0]);
                5: begin fresh = 1; steps = 0; n_clear++; end
                6: free = int'(cfg_wdata[15:0]);
                default: ;
            endcase
            default: mem_write(cfg_addr[23:20], ad, cfg_wdata);
        endcase
        now++;
        if (rst) begin
            up = 1;
            if (icnt != 0) n_part++;
            rows = 0; clks = 0; nin = 0; nout = 0; leak = 0; free = 0; steps = 0; fresh = 1; act = 0; wb = 0; rb = 0; full = 0; icnt = 0; rv = 0;
        end
    end

    // direct copy of the model's memories into the design, for the size at which the host port would take too long
    event ev_load;
    genvar gp, gk;
    generate for (gp = 0; gp < P; gp = gp + 1) begin : g_ld
        for (gk = 0; gk < K; gk = gk + 1) begin : g_k
            always @(ev_load) for (int a = 0; a < D; a++) begin
                dut.g_col[gp].nrn.g_syn[gk].mem[a] = 18'(mw[(gp*K + gk)*D + a]);
                dut.g_col[gp].bank.g_slot[gk].src[a] = RW'(ms[(gp*K + gk)*D + a]);
            end
        end
        for (gk = 0; gk < L; gk = gk + 1) begin : g_l
            always @(ev_load) for (int a = 0; a < D; a++) dut.g_col[gp].nrn.g_out[gk].mem[a] = 18'(mo[(gp*L + gk)*D + a]);
        end
        always @(ev_load) begin
            for (int a = 0; a < D; a++) dut.g_col[gp].nrn.wmem[a] = mi[gp*D + a];
            for (int r = 0; r < R; r++) dut.g_col[gp].nrn.bmem[r] = 18'(mb[gp*R + r]);
        end
    end endgenerate

    // The rest of the memories, copied in the same way: rotation words and activation tables.
    event ev_tab;
    generate for (gp = 0; gp < P; gp = gp + 1) begin : g_ld_tab
        always @(ev_tab) for (int i = 0; i < 1024; i++) dut.g_col[gp].nrn.amem[i] = mact[i];
    end
    if (SB > 0) begin : g_ld_rot
        always @(ev_tab) for (int i = 0; i < D; i++) dut.g_rot.mem[i] = (K*SB)'(mrot[i]);
    end endgenerate

    // direct = 1: memory writes go to the model alone, and load() copies them; only where the host port is not what is tested
    logic direct = 0;
    task automatic load();
        ->ev_load;
        ->ev_tab;
        #1;
    endtask

    // ---------------------------------------------------------------- drivers (inputs change at the falling edge)
    int   p_ready = 100, p_gap = 0;             // percent
    logic abort = 0;                            // ends all driver tasks at the next edge
    always @(negedge clk) m_ready = ($urandom % 100) < p_ready;

    task automatic host(input logic we, input int region, input int a, input logic [31:0] d);
        if (direct && we && region >= 1 && region <= 7) mem_write(4'(region), a, d);
        else if (!abort) begin
            cfg_valid = 1; cfg_we = we; cfg_addr = {4'(region), 20'(a)}; cfg_wdata = d;
            do @(posedge clk); while (cfg_ready !== 1'b1 && !abort);
            @(negedge clk) cfg_valid = 0;
            cfg_we = $urandom; cfg_addr = $urandom; cfg_wdata = $urandom;
        end
    endtask
    task automatic wreg(input int a, input logic [31:0] d); host(1, 0, a, d); endtask
    task automatic rreg(input int a); host(0, 0, a, 0); endtask

    task automatic vec(input int n);
        for (int i = 0; i < n; i++) begin
            while (($urandom % 100) < p_gap) @(negedge clk);
            if (!abort) begin
                s_valid = 1; s_data = ($urandom % 8 == 0) ? (($urandom % 2) ? 16'h7fff : 16'h8000) : $urandom;
                do @(posedge clk); while (s_ready !== 1'b1 && !abort);
                @(negedge clk) s_valid = 0;
                s_data = $urandom;
            end
        end
    endtask
    task automatic idle();
        do @(negedge clk); while (busy !== 1'b0);
    endtask
    task automatic pulse_rst();
        rst = 1;
        @(negedge clk) rst = 0;
    endtask

    function automatic int rs(input int bits); rs = $signed($urandom) >>> (32 - bits); endfunction

    // table kind 0: tanh, 1: anything, 2: constant v
    logic [31:0] tanh_t [0:1023];
    initial $readmemh("esn_act.hex", tanh_t);
    task automatic table_set(input int kind, input int v);
        for (int i = 0; i < 1024; i++) host(1, 6, i, (kind == 0) ? tanh_t[i] : (kind == 1) ? $urandom : {16'd0, 16'(v)});
        if (direct) load();
    endtask

    // all synapses in use: weights of the given number of bits, inputs up to ji, outputs up to jo
    task automatic network(input int nr, input int nc, input int bw, input int bo, input int ji, input int jo);
        for (int a = 0; a < nr*nc; a++) begin
            host(1, 3, a, $urandom);
            for (int p = 0; p < P; p++) begin
                for (int k = 0; k < K; k++) begin
                    host(1, 1, (p*K + k)*D + a, {14'($urandom), 18'(rs(bw))});
                    host(1, 2, (p*K + k)*D + a, $urandom % nr);
                end
                if ($urandom % 2) host(1, 4, p*D + a, {7'($urandom), 1'b0, 6'($urandom % (ji + 1)), 18'(rs(bw))});
                else              host(1, 4, p*D + a, {7'($urandom), 1'b1, 6'($urandom % (jo + 1)), 18'(rs(bw))});
                for (int l = 0; l < L; l++) host(1, 7, (p*L + l)*D + a, {14'($urandom), 18'(rs(bo))});
            end
        end
        for (int p = 0; p < P; p++) for (int r = 0; r < nr; r++) host(1, 5, p*R + r, {14'($urandom), 18'(rs(bw))});
        if (direct) load();
    endtask
    task automatic regs(input int nr, input int nc, input int ni, input int no, input int lk);
        wreg(0, nr - 1); wreg(1, nc - 1); wreg(2, ni - 1); wreg(3, no - 1); wreg(4, lk);
    endtask
    task automatic read_states(input int nr);
        for (int p = 0; p < P; p++) for (int r = 0; r < nr; r++) host(0, 8, p*R + r, 0);
    endtask

    // first reset of one clock, registers and their ranges
    task automatic start_up();
        repeat (3) @(negedge clk);
        pulse_rst();
        for (int i = 0; i < 8; i++) rreg(i);
        for (int i = 0; i < 5; i++) begin wreg(i, $urandom); for (int j = 0; j < 8; j++) rreg(j); end
        wreg(4, 32'h0001ffff); rreg(4);
        wreg(4, 32'hfffeffff); rreg(4);
        host(1, 0, 8, 1); host(1, 0, 32, 3); host(1, 9, 0, 5); host(1, 15, 4, 5);
        for (int i = 0; i < 10; i++) rreg(i);
        host(0, 1, 0, 0); host(0, 15, 0, 0);
        wreg(0, 0); wreg(1, 0); wreg(2, 0); wreg(3, 0);
        repeat (6) @(negedge clk);
    endtask

    task automatic random_runs(input int n);
        int nr, nc, ni, no, nv, nf;
        for (int i = 0; i < n; i++) begin
            nc = 1 + $urandom % CM;
            nr = 1 + $urandom % ((D/nc < R) ? D/nc : R);
            if (i % 4 == 0) begin nc = CM; nr = (D/CM < R) ? D/CM : R; end
            if (i % 4 == 1) begin nr = R; nc = (D/R < CM) ? D/R : CM; end
            ni = (i % 3 == 0) ? 1 + $urandom % 64 : 1 + $urandom % 6;
            no = (i % 5 == 0) ? nc*L : 1 + $urandom % (nc*L);
            table_set((i % 3 == 2) ? 1 : 0, 0);
            network(nr, nc, (i % 3 == 0) ? 18 : 15, 10 + $urandom % 9, ni - 1, no - 1);
            regs(nr, nc, ni, no, (i % 4 == 3) ? 65536 : $urandom % 65536);
            wreg(5, 0);
            for (int m = 0; m < 4; m++) begin
                p_ready = (m == 0) ? 100 : (m == 1) ? 50 : 10 + $urandom % 90;
                p_gap   = (m == 2) ? 60 : 0;
                nv = 1 + $urandom % 3;
                nf = $urandom % 3;
                vec(nv*ni + ((ni > 1 && m < 3) ? 1 : 0));       // the first word of a vector may stay behind while the host works
                host(1, 0, 6, nf);
                idle();
                if (m == 1) begin
                    // CLEAR right behind a read of a state, and a read right behind the CLEAR
                    host(0, 8, $urandom % P * R, 0);
                    wreg(5, 1);
                    host(0, 8, $urandom % P * R, 0);
                    rreg(7);
                end else read_states(nr);
                rreg(7);
                if (ni > 1 && m < 3) vec(ni - 1);
                host(0, 0, 7, 0);
            end
            p_gap = 0; p_ready = 100;
            idle();
            repeat (5) @(negedge clk);
        end
    endtask

    // largest sums of both signs: all states at an end of their range, all weights at an end of theirs
    task automatic extremes();
        int nr, nc, v, w;
        p_ready = 100; p_gap = 0;
        for (int i = 0; i < 8; i++) begin
            nc = i[2] ? CM : ((D/R < CM) ? D/R : CM);
            nr = i[2] ? ((D/CM < R) ? D/CM : R) : R;
            v  = i[0] ? 32767 : -32768;
            w  = i[1] ? 131071 : -131072;
            network(nr, nc, 18, 18, 0, 0);
            for (int a = 0; a < nr*nc; a++) for (int p = 0; p < P; p++) begin
                for (int k = 0; k < K; k++) host(1, 1, (p*K + k)*D + a, w);
                for (int l = 0; l < L; l++) host(1, 7, (p*L + l)*D + a, w);
                host(1, 4, p*D + a, {8'd1, 6'd0, 18'(w)});      // the fed-back output, saturated as well
            end
            for (int p = 0; p < P; p++) for (int r = 0; r < nr; r++) host(1, 5, p*R + r, i[0] == i[1] ? 131071 : -131072);
            table_set(2, v);
            regs(nr, nc, 1, nc*L, 65536);
            wreg(5, 0);
            vec(2);
            idle();
            table_set(1, 0);
            vec(1);
            idle();
            read_states(nr);
        end
    endtask

    // time of a step and distance of steps
    task automatic timing(input int nr, input int nc, input int no);
        longint t0, t1;
        network(nr, nc, 14, 12, 0, 0);
        regs(nr, nc, 1, no, 30000);
        wreg(5, 0);
        p_ready = 100; p_gap = 0;
        fork
            vec(3);
            begin
                do @(posedge clk); while (!(m_valid && m_last)); t0 = now;
                do @(posedge clk); while (!(m_valid && m_last)); t1 = now;
            end
        join
        idle();
        $display("env %0d: %0d rows of %0d clocks, %0d outputs: a step takes %0d clocks", ID, nr, nc, no, t1 - t0);
        checks++;
        if (t1 - t0 != (nr + 1)*nc + no - 1 + KW + PW + 25) err("step time");
    endtask

    // one-clock reset at every clock of a run of steps with a partial vector, free steps and host accesses that wait
    // or were taken shortly before; then a new run at once. Accesses in the reset clock: reset_writes, reset_reads
    task automatic reset_sweep(input int len, input int inc);
        table_set(0, 0);
        network(3, 2, 16, 14, 0, 0);
        for (int d = 1; d <= len; d += inc) begin
            fork
                begin
                    regs(3, 2, 2, 2*L, 50000);
                    wreg(6, 1);
                    while (!abort) host($urandom % 2, ($urandom % 2) ? 8 : 9, $urandom % (P*3) / 3 * R % (P*R), $urandom);
                end
                begin
                    repeat (6) @(negedge clk);
                    vec(5);
                    while (!abort) begin repeat ($urandom % 60) @(negedge clk); vec(1); end
                end
                begin
                    p_ready = (d % 2) ? 100 : 40;
                    repeat (d) @(negedge clk);
                    rst = 1; abort = 1;
                    @(negedge clk) rst = 0;
                end
            join
            abort = 0;
            cfg_valid = 0; s_valid = 0;
            p_ready = 100;
            case (d % 3)
                0: begin vec(1); idle(); host(0, 8, 0, 0); end              // registers at their reset values
                1: begin host(0, 8, 0, 0); rreg(7); wreg(6, 1); idle(); end
                default: ;
            endcase
            regs(3, 2, 2, 2*L, 40000);
            if (d % 3 != 2) wreg(5, 0);                     // the number of rows was raised after a step
            vec(4);
            idle();
            host(0, 8, R + 1, 0); rreg(7);
        end
        repeat (5) @(negedge clk);
    endtask

    // a write accepted in the clock before a reset counts, one presented together with the reset does not; the bias of neuron 0 shows it
    task automatic reset_writes();
        table_set(0, 0);
        network(1, 1, 14, 14, 0, 0);
        for (int i = 0; i < 6; i++) begin
            host(1, 5, 0, (i % 2) ? 20000 : -9000);
            rst = 1; cfg_valid = (i < 4); cfg_we = 1; cfg_addr = {4'd5, 20'd0}; cfg_wdata = 32'd3000 * i;
            @(negedge clk) rst = 0; cfg_valid = 0;
            wreg(4, 65536);
            vec(1);
            idle();
            host(0, 8, 0, 0);
        end
        repeat (5) @(negedge clk);
    endtask

    // register ranges and take-over: each bit of FREE, the wrap of STEPS, NIN written while a vector is only partly in
    task automatic ranges();
        table_set(0, 0);
        network(1, 1, 14, 14, 0, 0);
        p_ready = 100; p_gap = 0;
        for (int i = 2; i < 16; i++) begin
            wreg(4, 40000);
            wreg(6, 1 << i);
            repeat (100) @(negedge clk);                // some steps; busy, checked in each clock, shows that more are to come
            pulse_rst();
        end
        wreg(4, 40000);
        vec(1);
        idle();
        dut.steps = 32'hfffffffd; steps = 32'hfffffffd;
        rreg(7);
        for (int i = 0; i < 4; i++) begin vec(1); idle(); rreg(7); end
        for (int i = 0; i < 8; i++) begin
            wreg(2, 3 + i);
            vec(1 + i % 3);
            wreg(2, (i % 2) ? 1 : 9);                   // for the vector after this one
            vec(3 + i - i % 3);
            idle();
            vec((i % 2) ? 2 : 10);
            idle();
            host(0, 8, 0, 0); rreg(7);
        end
        repeat (5) @(negedge clk);
    endtask

    // vectors that arrive while free steps are still to run wait until these are done; the states tell the order
    task automatic free_first();
        table_set(0, 0);
        network(4, 2, 16, 14, 1, L - 1);
        regs(4, 2, 2, L, 40000);
        wreg(5, 0);
        for (int i = 0; i < 12; i++) begin
            p_ready = (i % 3 == 2) ? 30 : 100;
            wreg(6, 1 + i % 5);
            if (i % 4 == 3) repeat (20 * i) @(negedge clk);
            vec(2 * (1 + i % 3));
            idle();
            read_states(4);
            rreg(7);
        end
        p_ready = 100;
        repeat (5) @(negedge clk);
    endtask

    // the network of gen_esn.py; needs P = 16, K = 4, R >= 8, L = 4 and D >= 32
    logic [31:0] xs;
    function automatic logic [31:0] xorshift();
        xs = xs ^ (xs << 13);
        xs = xs ^ (xs >> 17);
        xs = xs ^ (xs << 5);
        xorshift = xs;
    endfunction
    task automatic reference();
        logic [31:0] rf [0:532];                      // all words of the file
        int sc, nt, nf, iw [0:127], bad, r0, len;
        for (int i = 0; i < 533; i++) rf[i] = 32'hx;
        $readmemh("esn_ref.hex", rf);
        sc = rf[0]; nt = rf[2]; nf = rf[3];
        len = 4 + 128 + nt + nt + nf;
        checks++;
        if (rf[len] !== 32'h600d0000 + len) err("esn_ref.hex is damaged");
        table_set(0, 0);
        xs = 32'h2545F491;
        for (int a = 0; a < 32; a++) begin
            host(1, 3, a, xorshift() & 32'hff);
            for (int p = 0; p < 16; p++) begin
                for (int k = 0; k < 4; k++) begin
                    r0 = int'(xorshift() >> 16) - 32768;
                    r0 = int'((longint'(r0) * sc) >>> 16);
                    host(1, 1, (p*K + k)*D + a, r0);
                    host(1, 2, (p*K + k)*D + a, (xorshift() >> 8) % 8);
                end
                r0 = int'(xorshift() >> 16) - 32768;
                r0 = r0 >>> 2;
                if (a % 4 == 0) iw[(a/4)*16 + p] = r0;
                host(1, 4, p*D + a, (a % 4 == 0) ? 32'(r0) & 32'h3ffff : (a % 4 == 1) ? 32'h1000000 : 0);
                for (int l = 0; l < 4; l++) host(1, 7, (p*L + l)*D + a, (a % 4 == 0 && l == 0) ? rf[4 + (a/4)*16 + p] : 0);
            end
        end
        for (int i = 0; i < 128; i++) begin
            r0 = int'(xorshift() >> 16) - 32768;
            host(1, 5, (i % 16)*R + i/16, r0 >>> 4);
        end
        regs(8, 4, 1, 1, rf[1]);
        wreg(5, 0);
        p_ready = 100; bad = 0;
        fork
            begin
                for (int i = 0; i < nt; i++) begin
                    s_valid = 1; s_data = rf[132 + i][15:0];
                    do @(posedge clk); while (s_ready !== 1'b1);
                    @(negedge clk) s_valid = 0;
                end
                idle();
                // the prediction now drives the network in place of the input
                for (int i = 0; i < 128; i++) host(1, 4, (i % 16)*D + (i/16)*4 + 1, (32'(iw[i]) & 32'h3ffff) | 32'h1000000);
                wreg(6, nf);
            end
            for (int i = 0; i < nt + nf; i++) begin
                do @(posedge clk); while (!(m_valid && m_ready));
                checks++;
                if (m_data !== rf[132 + nt + i]) begin bad++; if (bad == 1) err($sformatf("prediction %0d got %h, python %h", i, m_data, rf[132 + nt + i])); end
            end
        join
        idle();
        $display("env %0d: Mackey-Glass series, %0d predictions and %0d free steps, %0d wrong", ID, nt, nf, bad);
    endtask

    // full size: memories copied, then a part of the words replaced through the port
    task automatic full_size();
        int nr, nc, p, k, a;
        table_set(0, 0);
        for (int i = 0; i < P*K*D; i++) begin mw[i] = rs(15); ms[i] = $urandom % R; end
        for (int i = 0; i < P*L*D; i++) mo[i] = rs(12);
        for (int i = 0; i < P*D; i++) mi[i] = {1'($urandom), 6'($urandom % 32), 18'(rs(16))};
        ->ev_load;
        #1;
        for (int i = 0; i < D; i++) host(1, 3, i, $urandom);
        for (int i = 0; i < P*R; i++) host(1, 5, i, rs(15));
        for (int m = 0; m < 2; m++) begin
            nc = m ? CM : D/R;
            nr = D/nc;
            for (int i = 0; i < 4000; i++) begin
                a = (i % 4 == 0) ? D - 1 - $urandom % 16 : $urandom % D;
                p = $urandom % P;
                k = $urandom % K;
                case (i % 4)
                    0: host(1, 1, (p*K + k)*D + a, rs(18));
                    1: host(1, 2, (p*K + k)*D + a, $urandom % nr);
                    2: host(1, 4, p*D + a, {1'($urandom), 6'($urandom % 32), 18'(rs(18))});
                    3: host(1, 7, (p*L + k % L)*D + a, rs(18));
                endcase
            end
            if (m) begin
                for (int i = 0; i < P*K*D; i++) ms[i] = ms[i] % nr;
                ->ev_load;
                #1;
            end
            regs(nr, nc, 32, nc*L, 45000);
            wreg(5, 0);
            vec(96);
            wreg(6, 1);
            idle();
            for (int i = 0; i < 300; i++) host(0, 8, $urandom % P * R + $urandom % nr, 0);
        end
        // largest sums: every weight and state at an end of its range; 128 rows for the readout, 16 clocks for the synapses
        for (int m = 0; m < 4; m++) begin
            nc = m[1] ? CM : D/R;
            nr = D/nc;
            for (int i = 0; i < P*K*D; i++) begin mw[i] = -131072; ms[i] = ms[i] % nr; end
            for (int i = 0; i < P*L*D; i++) mo[i] = -131072;
            for (int i = 0; i < P*D; i++) mi[i] = {1'b1, 6'd0, 18'h20000};
            for (int i = 0; i < P*R; i++) mb[i] = m[0] ? -131072 : 131071;
            ->ev_load;
            #1;
            table_set(2, m[0] ? 32767 : -32768);
            regs(nr, nc, 1, 4, 65536);
            wreg(5, 0);
            vec(1);
            table_set(1, 0);
            vec(1);
            idle();
        end
        repeat (6) @(negedge clk);
    endtask

    // Full size in the default run. Rows of one clock make a step over all neurons short.
    task automatic full_size_short();
        int p, k, a;                                        // y(j) up to L-1, the outputs of the first step
        for (int i = 0; i < P*K*D; i++) begin mw[i] = rs(15); ms[i] = $urandom % R; end
        for (int i = 0; i < P*L*D; i++) mo[i] = rs(12);
        for (int i = 0; i < P*D; i++) mi[i] = (i ^ i/D) % 2 ? {7'($urandom % 32), 18'(rs(16))} : {1'b1, 6'($urandom % L), 18'(rs(16))};
        for (int i = 0; i < P*R; i++) mb[i] = rs(15);
        for (int i = 0; i < D; i++) mrot[i] = $urandom;
        for (int i = 0; i < 1024; i++) mact[i] = tanh_t[i];
        load();
        for (int i = 0; i < 5*P; i++) begin                 // each column in five regions
            a = (i % 8 < 2) ? D - 1 - $urandom % 16 : $urandom % D;
            p = i % P;
            k = $urandom % K;
            case (i / P)
                0: host(1, 1, (p*K + k)*D + a, rs(18));
                1: host(1, 2, (p*K + k)*D + a, $urandom % R);
                2: host(1, 4, p*D + a, (i % 2) ? {7'($urandom % 32), 18'(rs(18))} : {1'b1, 6'($urandom % L), 18'(rs(18))});
                3: host(1, 7, (p*L + k % L)*D + a, rs(18));
                4: host(1, 5, p*R + a % R, rs(18));
            endcase
        end
        for (int i = 0; i < 16; i++) begin host(1, 3, D - 1 - $urandom % 512, $urandom); host(1, 6, 256 + $urandom % 512, $urandom); end
        // all rows get a state of their own from bias and input, then a step over all synapse addresses
        regs(R, 1, 32, L, 65536);
        wreg(5, 0);
        vec(32);
        idle();
        regs(R, D/R, 32, D/R*L, 45000);
        vec(32);
        idle();
        for (int i = 0; i < P; i++) host(0, 8, i*R + $urandom % R, 0);
        // largest sums of both signs: all neurons in the readout, then CM clocks of synapses in a row
        for (int m = 0; m < 2; m++) begin
            for (int i = 0; i < P*K*D; i++) begin mw[i] = -131072; ms[i] = 0; end
            for (int i = 0; i < P*L*D; i++) mo[i] = -131072;
            for (int i = 0; i < P*D; i++) mi[i] = {1'b1, 6'd0, 18'h1ffff};     // y(0) has the sign of the other terms
            for (int i = 0; i < P*R; i++) mb[i] = m ? -131072 : 131071;
            for (int i = 0; i < 1024; i++) mact[i] = {16'd0, m ? 16'h7fff : 16'h8000};
            load();
            regs(R, 1, 1, L, 65536);
            wreg(5, 0);
            vec(1);
            idle();
            for (int i = 0; i < 1024; i++) mact[i] = $urandom;
            ->ev_tab;
            #1;
            regs(1, CM, 1, 1, 65536);
            vec(1);
            idle();
            for (int i = 0; i < 8; i++) host(0, 8, (P/8*i + i)*R, 0);
        end
        repeat (6) @(negedge clk);
    endtask

    // reads held at the idle host port during a reset of one or two clocks: no answer; then a checked step and reads
    task automatic reset_reads();
        table_set(0, 0);
        network(1, 1, 14, 14, 0, 0);
        p_ready = 100; p_gap = 0;
        for (int i = 0; i < 12; i++) begin
            wreg(4, 30000 + i);
            vec(1);
            idle();
            cfg_we = 0;
            case (i % 3)                                // a state, LEAK, STEPS
                0:       cfg_addr = {4'd8, 20'((i % P)*R)};
                1:       cfg_addr = {4'd0, 20'd4};
                default: cfg_addr = {4'd0, 20'd7};
            endcase
            rst = 1; cfg_valid = 1;
            if (i % 4 == 3) @(negedge clk);
            @(negedge clk) rst = 0; cfg_valid = 0;
            repeat (i % 5) @(negedge clk);              // the access that follows meets every distance to the missing answer
            wreg(4, 65536);
            vec(1);
            idle();
            host(0, 8, (i % P)*R, 0); rreg(7); rreg(4);
        end
        repeat (8) @(negedge clk);
    endtask

    // a reset at each clock of a step of one row and one clock, then a vector at once: the shortest way into the next step
    task automatic reset_restart();
        table_set(0, 0);
        network(1, 1, 14, 14, 0, 0);
        p_ready = 100; p_gap = 0;
        for (int d = 0; d < 30 + KW + PW; d++) begin
            vec(1);
            repeat (d) @(negedge clk);
            pulse_rst();
            vec(1);
            idle();
            wreg(4, 65536);
            vec(1);
            idle();
            host(0, 8, (d % P)*R, 0);
        end
        repeat (5) @(negedge clk);
    endtask

    task automatic report(input int cov);
        idle();
        repeat (6) @(negedge clk);
        $display("env %0d: P=%0d K=%0d R=%0d D=%0d CM=%0d L=%0d: %0d checks %0d errors; %0d steps, %0d of them free; %0d clears, %0d reads; waits: output %0d input %0d host %0d; resets inside a vector %0d",
                 ID, P, K, R, D, CM, L, checks, errors, n_steps, n_free, n_clear, n_reads, n_stall, n_swait, n_cwait, n_part);
        $display("env %0d: saturated: argument %0d/%0d, activation %0d/%0d, output %0d/%0d, feedback %0d/%0d",
                 ID, c_z[0], c_z[1], c_f[0], c_f[1], c_y[0], c_y[1], c_b[0], c_b[1]);
        if (YSAT && (c_y[0] == 0 || c_y[1] == 0)) err("coverage: output saturation");
        if (cov) begin
            if (c_z[0] == 0 || c_z[1] == 0 || c_f[0] == 0 || c_f[1] == 0 || c_b[0] == 0 || c_b[1] == 0) err("coverage: saturation");
            if (n_free < 10 || n_stall < 100 || n_swait < 100 || n_cwait < 100 || n_part < 10) err("coverage");
        end
    endtask
endmodule

// Default run: every directed test at P = 8, short random runs at the other sizes, 6 steps at the default size.
// EXTENDED = 1: more random runs, a reset at each clock of a run, the largest sums at five sizes, 16 steps at the default size.
module tb_reservoir_esn #(parameter bit EXTENDED = 0);
    logic clk = 0;
    logic [4:0] on = 5'b00001;                   // only one instance is clocked at a time
    always #5 clk = !clk;
    wire clk1 = clk & on[0], clk2 = clk & on[1], clk3 = clk & on[2], clk4 = clk & on[3], clk5 = clk & on[4];

    esn_env #(.ID(1), .P(8),  .K(2),  .R(8),   .D(32),   .CM(4),  .L(2)) e1 (.clk(clk1));
    esn_env #(.ID(2), .P(16), .K(16), .R(4),   .D(4),    .CM(1),  .L(1)) e2 (.clk(clk2));     // no rotation, one clock per row
    esn_env #(.ID(3), .P(16), .K(4),  .R(16),  .D(128),  .CM(16), .L(4)) e3 (.clk(clk3));     // up to 64 outputs
    esn_env #(.ID(4), .P(64), .K(8),  .R(128), .D(1024), .CM(16), .L(4)) e4 (.clk(clk4));     // the defaults of the design
    esn_env #(.ID(5), .P(2),  .K(2),  .R(2),   .D(4),    .CM(4),  .L(1)) e5 (.clk(clk5));     // the smallest P, K, R and D

    task automatic sw(input logic [4:0] n);
        @(negedge clk);
        #1 on = n;
        @(negedge clk);
    endtask

    int checks, errors;
    initial begin
        if (EXTENDED) begin
            e1.start_up();
            e1.random_runs(60);
            e1.timing(1, 1, 1);
            e1.timing(8, 4, 8);
            e1.extremes();
            e1.reset_sweep(260, 1);
            e1.reset_writes();
            e1.ranges();
            e1.free_first();
            e1.reset_reads();
            e1.report(1);

            sw(5'b00010);
            e2.start_up();
            e2.random_runs(40);
            e2.timing(4, 1, 1);
            e2.extremes();
            e2.report(0);

            sw(5'b00100);
            e3.start_up();
            e3.reference();
            e3.random_runs(12);
            e3.timing(8, 16, 64);
            e3.extremes();
            e3.report(0);

            sw(5'b10000);
            e5.start_up();
            e5.random_runs(40);
            e5.timing(1, 4, 4);
            e5.timing(2, 2, 1);
            e5.extremes();
            e5.report(0);

            sw(5'b01000);
            e4.start_up();
            e4.full_size();
            e4.report(0);
        end else begin
            e1.start_up();
            e1.random_runs(12);
            e1.timing(1, 1, 1);
            e1.timing(8, 4, 8);
            e1.direct = 1;
            e1.extremes();
            e1.direct = 0;
            e1.reset_sweep(260, 7);
            e1.reset_writes();
            e1.ranges();
            e1.free_first();
            e1.reset_reads();
            e1.reset_restart();
            e1.report(1);

            sw(5'b00010);
            e2.start_up();
            e2.random_runs(2);
            e2.direct = 1;
            e2.timing(4, 1, 1);
            e2.report(0);

            sw(5'b00100);
            e3.start_up();
            e3.reference();
            e3.direct = 1;
            e3.random_runs(1);
            e3.report(0);

            sw(5'b10000);
            e5.start_up();
            e5.random_runs(12);
            e5.timing(1, 4, 4);
            e5.timing(2, 2, 1);
            e5.extremes();
            e5.report(0);

            sw(5'b01000);
            e4.start_up();
            e4.full_size_short();
            e4.report(0);
        end

        checks = e1.checks + e2.checks + e3.checks + e4.checks + e5.checks;
        errors = e1.errors + e2.errors + e3.errors + e4.errors + e5.errors;
        if (errors == 0) $display("PASS (%0d checks)", checks);
        else             $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    initial begin
        #200ms;
        $display("FAIL: timeout");
        $finish;
    end
endmodule
