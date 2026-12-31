// Self-checking testbench for i2c_master.
// Two masters on unrelated clocks, a 7-bit and a 10-bit addressed memory slave (behavioural,
// driven only by bus edges), a bit-banged third party, and a bus monitor that decodes the wires,
// checks UM10204 timing and records every START, byte and STOP for comparison.
// The random contention runs 60 rounds; -DEXTENDED raises that to 360. All else is the same.
`timescale 1ns/1ps

module tb_i2c_master;
    localparam OK=0, ANACK=1, DNACK=2, ARB=3, BERR=4, TMO=5;
    localparam [6:0] SADDR = 7'h50;
    localparam [9:0] SADDR10 = 10'h2A5;

`ifdef EXTENDED
    localparam ROUNDS = 60;     // per master and traffic setting
`else
    localparam ROUNDS = 10;
`endif

    integer errors = 0, checks = 0;
    task fail(input [8*48-1:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors < 30) $display("FAIL %0t: %0s got %0d want %0d", $time, what, got, want);
        end
    endtask
    task check(input [8*48-1:0] what, input integer got, input integer want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    wire filter_test_done;
    i2c_filter_test filter_test (.complete(filter_test_done));

    // ------------------------------------------------------------------ masters
    // Master 1 has the default parameters, master 0 a shorter stuck-line timeout. The clock of
    // an unused master is stopped to save simulation time.
    localparam TMO0 = 17;
    reg [1:0] rst = 2'b11, run = 2'b11;
    reg clk0 = 0, clk1 = 0;
    always begin wait (run[0]); #5     clk0 = ~clk0; end     // 100 MHz
    always begin wait (run[1]); #5.173 clk1 = ~clk1; end     // 96.7 MHz
    wire [1:0] clk = {clk1, clk0};

    reg  [1:0] cmd_valid = 0, cmd_rnw = 0, cmd_stop = 0, cmd_recover = 0;
    wire [1:0] cmd_ready, tx_ready, rx_valid, rx_last, done, busy, scl_oe, sda_oe;
    reg  [1:0] tx_valid = 0, rx_ready = 0;
    reg  [6:0] cmd_addr [0:1];
    reg  [7:0] cmd_len [0:1], tx_data [0:1];
    wire [7:0] rx_data [0:1], left [0:1];
    wire [2:0] status [0:1];
    reg  [11:0] cfg_low [0:1], cfg_high [0:1], cfg_hold [0:1];

    // The bus: wired-AND with a slow rise and a fast fall. Glitches reach only master 0.
    wire s0_scl, s0_sda, s1_scl, s1_sda;
    reg  rog_scl = 0, rog_sda = 0, gl_scl = 0, gl_sda = 0;
    wire #(120, 20) scl = ~(|scl_oe | s0_scl | s1_scl | rog_scl);
    wire #(120, 20) sda = ~(|sda_oe | s0_sda | s1_sda | rog_sda);

    task automatic tick(input integer i);
        if (i == 0) @(posedge clk0); else @(posedge clk1);
    endtask

    genvar g;
    generate for (g = 0; g < 2; g = g + 1) begin : m
        i2c_master #(.TMO_W(g == 0 ? TMO0 : 22)) dut (
            .clk(clk[g]), .rst(rst[g]),
            .cfg_low(cfg_low[g]), .cfg_high(cfg_high[g]), .cfg_hold(cfg_hold[g]),
            .cmd_valid(cmd_valid[g]), .cmd_ready(cmd_ready[g]), .cmd_addr(cmd_addr[g]),
            .cmd_rnw(cmd_rnw[g]), .cmd_len(cmd_len[g]), .cmd_stop(cmd_stop[g]),
            .cmd_recover(cmd_recover[g]),
            .tx_valid(tx_valid[g]), .tx_ready(tx_ready[g]), .tx_data(tx_data[g]),
            .rx_valid(rx_valid[g]), .rx_ready(rx_ready[g]), .rx_data(rx_data[g]), .rx_last(rx_last[g]),
            .done(done[g]), .status(status[g]), .left(left[g]), .bus_busy(busy[g]),
            .scl_i(scl ^ (g == 0 && gl_scl)), .scl_oe(scl_oe[g]),
            .sda_i(sda ^ (g == 0 && gl_sda)), .sda_oe(sda_oe[g]));

        // Byte source and sink with programmable random gaps.
        reg [7:0] txbuf [0:255];
        reg [7:0] rxbuf [0:255];
        integer txn = 0, rxn = 0, lastn = 0, lastpos = 0, donen = 0;
        reg took;
        always @(posedge clk[g]) begin
            took = tx_valid[g] && tx_ready[g];
            if (took) txn = txn + 1;
            if (took || !tx_valid[g]) begin
                tx_valid[g] <= (gap_tx == 0) || ($urandom % gap_tx == 0);
                tx_data[g]  <= txbuf[txn & 255];
            end
            if (rx_valid[g] && rx_ready[g]) begin
                rxbuf[rxn & 255] = rx_data[g];
                rxn = rxn + 1;
                if (rx_last[g]) begin lastn = lastn + 1; lastpos = rxn; end
            end
            rx_ready[g] <= (gap_rx == 0) || ($urandom % gap_rx == 0);
            if (done[g]) donen = donen + 1;
        end
    end endgenerate
    integer gap_tx = 0, gap_rx = 0;

    task fast(input integer i); begin cfg_hold[i]=30; cfg_low[i]=140; cfg_high[i]=70;  end endtask
    task std (input integer i); begin cfg_hold[i]=30; cfg_low[i]=510; cfg_high[i]=440; end endtask

    // Issue a command at the next clock edge at which it is accepted.
    task automatic issue(input integer i, input [6:0] a, input rnw, input integer len,
                         input stp, input rec);
        begin
            tick(i); #1;
            cmd_addr[i] = a; cmd_rnw[i] = rnw; cmd_len[i] = len;
            cmd_stop[i] = stp; cmd_recover[i] = rec; cmd_valid[i] = 1;
            while (!cmd_ready[i]) begin tick(i); #1; end
            tick(i); #1 cmd_valid[i] = 0;
        end
    endtask

    task automatic wait_done(input integer i, output integer st);
        begin
            while (!done[i]) begin tick(i); #1; end
            st = status[i];
            tick(i); #1;
            check("done is one pulse", done[i], 0);
        end
    endtask

    integer tx_start [0:1], rx_start [0:1], last_start [0:1];
    // Run a transfer; the write data must already be in txbuf starting at index txn.
    task automatic xfer(input integer i, input [6:0] a, input rnw, input integer len,
                        input stp, input rec, output integer st);
        begin
            if (i == 0) begin tx_start[0]=m[0].txn; rx_start[0]=m[0].rxn; last_start[0]=m[0].lastn; end
            else        begin tx_start[1]=m[1].txn; rx_start[1]=m[1].rxn; last_start[1]=m[1].lastn; end
            issue(i, a, rnw, len, stp, rec);
            wait_done(i, st);
            while (rx_valid[i]) begin tick(i); #1; end
        end
    endtask

    // ------------------------------------------------------------------ slaves
    reg  hang = 0;                          // slave 0 stretches for ever
    integer stretch = 0, nack_at = -1;      // max stretch in ns; data byte to refuse
    i2c_mem_slave #(.TEN(0), .ADDR({3'b0, SADDR})) s0 (.scl(scl), .sda(sda), .scl_oe(s0_scl), .sda_oe(s0_sda),
        .stretch(stretch), .nack_at(nack_at), .hang(hang));
    i2c_mem_slave #(.TEN(1), .ADDR(SADDR10)) s1 (.scl(scl), .sda(sda), .scl_oe(s1_scl), .sda_oe(s1_sda),
        .stretch(stretch), .nack_at(nack_at), .hang(1'b0));

    // ------------------------------------------------------------------ bus monitor
    // Log entries: {1,x} START, {2,x} STOP, {0, nack, byte} for a complete 9-bit frame.
    localparam [11:0] T_S = 12'h400, T_P = 12'h800;
    reg [11:0] log [0:8191];
    integer nlog = 0, mbit = 0, partial = 0;
    reg [8:0] msh;
    reg  in_xfer = 0, timing_on = 1, period_on = 1, is_std = 0;
    realtime t_scl_r = 0, t_scl_f = 0, t_sda = 0, t_start = 0, t_stop = 0, t_low = 0, t_high = 0;
    realtime min_period = 1e9;
    task tmin(input [8*48-1:0] what, input realtime t, input realtime sm, input realtime fm);
        if (timing_on) begin
            checks = checks + 1;
            if (t < (is_std ? sm : fm)) fail(what, $rtoi(t), $rtoi(is_std ? sm : fm));
        end
    endtask
    always @(negedge sda) if (scl === 1) begin
        if (in_xfer) tmin("tSU;STA", $realtime - t_scl_r, 4700, 600);
        else         tmin("tBUF", $realtime - t_stop, 4700, 1300);
        if (mbit > 1) partial = partial + 1;
        log[nlog & 8191] = T_S; nlog = nlog + 1; mbit = 0; in_xfer = 1; t_start = $realtime;
    end
    always @(posedge sda) if (scl === 1 && $time > 1000) begin
        tmin("tSU;STO", $realtime - t_scl_r, 4000, 600);
        if (mbit > 1) partial = partial + 1;
        log[nlog & 8191] = T_P; nlog = nlog + 1; mbit = 0; in_xfer = 0; t_stop = $realtime;
    end
    always @(sda) begin
        if (scl === 0 && in_xfer) tmin("tHD;DAT", $realtime - t_scl_f, 200, 200);
        t_sda = $realtime;
    end
    always @(posedge scl) if ($time > 1000) begin
        tmin("tLOW", $realtime - t_scl_f, 4700, 1300);
        if (mbit == 5) t_low = $realtime - t_scl_f;
        tmin("tSU;DAT", $realtime - t_sda, 250, 100);
        if (in_xfer && mbit > 0 && period_on) begin
            tmin("SCL period", $realtime - t_scl_r, 10000, 2500);
            if ($realtime - t_scl_r < min_period) min_period = $realtime - t_scl_r;
        end
        t_scl_r = $realtime;
        msh = {msh[7:0], sda};
        mbit = mbit + 1;
    end
    // A frame counts once SCL falls again, so the SCL pulse of a STOP or START is not a bit.
    always @(negedge scl) if ($time > 1000) begin
        if ($realtime - t_start < $realtime - t_scl_r) tmin("tHD;STA", $realtime - t_start, 4000, 600);
        else begin tmin("tHIGH", $realtime - t_scl_r, 4000, 600); t_high = $realtime - t_scl_r; end
        t_scl_f = $realtime;
        if (mbit == 9) begin
            log[nlog & 8191] = {3'b0, msh[0], msh[8:1]}; nlog = nlog + 1; mbit = 0;
        end
    end

    integer rd = 0;                         // next log entry to be checked
    task expect_ev(input [11:0] e);
        begin
            check("bus trace", (rd < nlog) ? log[rd & 8191] : -1, e);
            rd = rd + 1;
        end
    endtask
    task expect_end;
        begin
            check("extra bus activity", nlog - rd, 0);
            check("partial byte on bus", partial, 0);
            rd = nlog; partial = 0;
        end
    endtask

    // Skip checking after tests that abandon the bus mid-byte.
    task trace_skip; begin rd = nlog; partial = 0; mbit = 0; end endtask

    // ------------------------------------------------------------------ helpers
    reg [7:0] shadow [0:255];
    integer st, i, j, k, n, base;
    reg [7:0] dbyte;
    integer nst [0:7];

    // Load txbuf of master 0 with a pointer and n random bytes; update the shadow memory.
    task fill0(input [7:0] ptr, input integer cnt);
        integer q;
        begin
            m[0].txbuf[m[0].txn & 255] = ptr;
            for (q = 0; q < cnt; q = q + 1) begin
                m[0].txbuf[(m[0].txn + 1 + q) & 255] = $urandom;
                shadow[(ptr + q) & 255] = m[0].txbuf[(m[0].txn + 1 + q) & 255];
            end
            refresh0;
        end
    endtask
    // The byte source may already hold a stale byte; make it reload.
    task refresh0; begin @(posedge clk[0]); #1 tx_valid[0] = 0; @(posedge clk[0]); #1; end endtask

    task write_mem(input [7:0] ptr, input integer cnt);
        integer q, r;
        begin
            fill0(ptr, cnt);
            xfer(0, SADDR, 0, cnt + 1, 1, 0, r);
            check("write status", r, OK);
            check("write left", left[0], 0);
            check("write bytes taken", m[0].txn - tx_start[0], cnt + 1);
            expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev({4'h0, ptr});
            for (q = 0; q < cnt; q = q + 1) expect_ev({4'h0, shadow[(ptr + q) & 255]});
            expect_ev(T_P); expect_end;
        end
    endtask

    task read_mem(input [7:0] ptr, input integer cnt);
        integer q, r;
        begin
            fill0(ptr, 0);
            xfer(0, SADDR, 0, 1, 0, 0, r);
            check("pointer status", r, OK);
            check("SCL held low", scl_oe[0], 1);
            xfer(0, SADDR, 1, cnt, 1, 0, r);
            check("read status", r, OK);
            check("read left", left[0], 0);
            check("read count", m[0].rxn - rx_start[0], cnt);
            check("one rx_last", m[0].lastn - last_start[0], 1);
            check("rx_last position", m[0].lastpos, m[0].rxn);
            expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev({4'h0, ptr});
            expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1});
            for (q = 0; q < cnt; q = q + 1) begin
                check("read data", m[0].rxbuf[(rx_start[0] + q) & 255], shadow[(ptr + q) & 255]);
                expect_ev({3'h0, q == cnt - 1, shadow[(ptr + q) & 255]});
            end
            expect_ev(T_P); expect_end;
        end
    endtask

    task idle_check(input integer who);
        begin
            #3000;
            check("lines released", {scl_oe[who], sda_oe[who]}, 0);
            check("ready", cmd_ready[who], 1);
        end
    endtask

    // Third party, 400 kHz: START, one address byte that nobody answers, STOP.
    task rogue_start; begin #2000 rog_sda = 1; #1000 rog_scl = 1; #400; end endtask
    task rogue_bit(input b);
        begin rog_sda = ~b; #1200 rog_scl = 0; #1100 rog_scl = 1; #400; end
    endtask
    task rogue_stop; begin rog_sda = 1; #1200 rog_scl = 0; #1000 rog_sda = 0; #200; end endtask

    // Hold the bus with a rogue transfer while both masters queue, so that they start together.
    integer st0, st1;
    task automatic duel(input [6:0] a0, input rw0, input integer len0, input stp0,
                        input [6:0] a1, input rw1, input integer len1, input stp1);
        integer q;
        begin
            rogue_start;
            fork
                xfer(0, a0, rw0, len0, stp0, 0, st0);
                xfer(1, a1, rw1, len1, stp1, 0, st1);
                begin
                    for (q = 0; q < 9; q = q + 1) rogue_bit(1);
                    check("masters wait for bus", {scl_oe, sda_oe}, 0);
                    rogue_stop;
                end
            join
        end
    endtask

    // Random multi-master traffic: write a block, read it back, retry whenever the bus is lost.
    // The pointers of the two masters always differ, so ordinary arbitration decides every
    // collision and ARB_LOST is the only acceptable reason for a retry.
    integer lost [0:1];
    integer okn = 0;
    task automatic traffic(input integer who, input integer rounds);
        integer r, q, s, c, tries, w0, r0;
        reg [7:0] b, ptr, dat [0:7];
        begin
            for (r = 0; r < rounds; r = r + 1) begin
                c = 1 + $urandom % 6;
                // 32-byte regions of the two masters alternate, so either one can win on the pointer.
                ptr = ($urandom & 8'hC0) | who * 32 | $urandom % 24;
                for (q = 0; q < c; q = q + 1) dat[q] = $urandom;
                s = -1; tries = 0;
                while (s != OK) begin
                    put(who, 0, ptr);
                    for (q = 0; q < c; q = q + 1) put(who, q + 1, dat[q]);
                    tick(who); #1 tx_valid[who] = 0; tick(who); #1;
                    xfer(who, SADDR, 0, c + 1, 1, 0, s);
                    if (s != OK) begin
                        lost[who] = lost[who] + 1;
                        if (s != ARB) fail("traffic write status", s, ARB);
                    end
                    tries = tries + 1;
                    if (tries > 200) begin fail("starved", tries, 0); s = OK; end
                end
                s = -1;
                while (s != OK) begin
                    put(who, 0, ptr);
                    tick(who); #1 tx_valid[who] = 0; tick(who); #1;
                    xfer(who, SADDR, 0, 1, 0, 0, s);
                    if (s == OK) begin
                        r0 = (who == 0) ? m[0].rxn : m[1].rxn;
                        xfer(who, SADDR, 1, c, 1, 0, s);
                    end
                    if (s != OK) begin
                        lost[who] = lost[who] + 1;
                        if (s != ARB) fail("traffic read status", s, ARB);
                    end
                    tries = tries + 1;
                    if (tries > 400) begin fail("starved", tries, 0); s = OK; end
                end
                check("traffic read count", ((who == 0) ? m[0].rxn : m[1].rxn) - r0, c);
                for (q = 0; q < c; q = q + 1) begin
                    b = (who == 0) ? m[0].rxbuf[(r0 + q) & 255] : m[1].rxbuf[(r0 + q) & 255];
                    check("traffic read data", b, dat[q]);
                end
                okn = okn + 1;
                #($urandom % 6000);
            end
        end
    endtask
    task automatic put(input integer who, input integer ofs, input [7:0] d);
        if (who == 0) m[0].txbuf[(m[0].txn + ofs) & 255] = d;
        else          m[1].txbuf[(m[1].txn + ofs) & 255] = d;
    endtask

    // Spikes of up to 40 ns on the lines seen by master 0.
    reg glitch_on = 0;
    integer gw;
    always begin
        #(150 + $urandom % 300);
        if (glitch_on) begin
            gw = 5 + $urandom % 36;
            if ($urandom & 1) begin gl_scl = 1; #(gw) gl_scl = 0; end
            else              begin gl_sda = 1; #(gw) gl_sda = 0; end
        end
    end

    realtime t0;
    initial begin
        #400_000_000 $display("FAIL: timeout"); $finish;
    end

    initial begin
        for (i = 0; i < 2; i = i + 1) begin
            fast(i); cmd_addr[i] = 0; cmd_len[i] = 0; tx_data[i] = 0; lost[i] = 0;
        end
        for (i = 0; i < 256; i = i + 1) shadow[i] = 0;
        #203 rst = 0; #100 run = 2'b01;

        // 1. After reset the bus is assumed busy until it has been quiet for 2^13 clocks.
        t0 = $realtime;
        write_mem(8'h10, 4);
        check("quiet time before first START", (t_start > t0 + 81_920), 1);
        read_mem(8'h10, 4);
        check("bus idle after STOP", busy[0], 0);
        if (min_period > 2700) fail("Fast-mode period too long", $rtoi(min_period), 2700);
        $display("Fast-mode SCL period %0t", min_period);

        // 2. Standard-mode timing.
        is_std = 1; std(0); #10000; min_period = 1e9;
        write_mem(8'h80, 3);
        read_mem(8'h7F, 5);
        if (min_period > 10400) fail("Standard-mode period too long", $rtoi(min_period), 10400);
        $display("Standard-mode SCL period %0t", min_period);
        #10000 is_std = 0; fast(0);

        // 3. Address-only probes, long transfers, back-to-back random transfers.
        xfer(0, SADDR, 0, 0, 1, 0, st);
        check("probe hit", st, OK);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(T_P); expect_end;
        write_mem(8'h00, 254);
        read_mem(8'h00, 255);
        for (k = 0; k < 40; k = k + 1) begin
            write_mem($urandom, $urandom % 9);
            read_mem($urandom, 1 + $urandom % 9);
        end

        // 4. Nobody at the address: STOP even though a hold was requested, no data taken.
        for (k = 0; k < 4; k = k + 1) begin
            xfer(0, 7'h33, k[0], 5, k[1], 0, st);
            check("address nack", st, ANACK);
            check("address nack left", left[0], 5);
            check("no tx taken", m[0].txn - tx_start[0], 0);
            check("no rx produced", m[0].rxn - rx_start[0], 0);
            expect_ev(T_S); expect_ev({4'h1, 7'h33, k[0]}); expect_ev(T_P); expect_end;
            idle_check(0);
        end

        // 5. Data byte refused at each position.
        for (k = 0; k < 4; k = k + 1) begin
            nack_at = k; fill0(8'h40, 3);
            xfer(0, SADDR, 0, 4, k[0], 0, st);
            check("data nack", st, DNACK);
            check("data nack left", left[0], 4 - k);
            check("data nack taken", m[0].txn - tx_start[0], k + 1);
            expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0});
            for (j = 0; j <= k; j = j + 1)
                expect_ev({3'h0, j == k, (j == 0) ? 8'h40 : shadow[8'h3F + j]});
            expect_ev(T_P); expect_end;
        end
        nack_at = -1;
        write_mem(8'h40, 8); read_mem(8'h40, 8);

        // 6. 10-bit addressing with command pairs.
        m[0].txbuf[m[0].txn & 255] = SADDR10[7:0]; m[0].txbuf[(m[0].txn + 1) & 255] = 8'h21;
        m[0].txbuf[(m[0].txn + 2) & 255] = 8'hC3;  m[0].txbuf[(m[0].txn + 3) & 255] = 8'h5A;
        refresh0;
        xfer(0, {5'b11110, SADDR10[9:8]}, 0, 4, 1, 0, st); check("10-bit write", st, OK);
        check("10-bit memory", {s1.mem[8'h21], s1.mem[8'h22]}, 16'hC35A);
        m[0].txbuf[m[0].txn & 255] = SADDR10[7:0]; m[0].txbuf[(m[0].txn + 1) & 255] = 8'h21;
        refresh0;
        xfer(0, {5'b11110, SADDR10[9:8]}, 0, 2, 0, 0, st); check("10-bit pointer", st, OK);
        xfer(0, {5'b11110, SADDR10[9:8]}, 1, 2, 1, 0, st); check("10-bit read", st, OK);
        check("10-bit data", {m[0].rxbuf[rx_start[0] & 255], m[0].rxbuf[(rx_start[0] + 1) & 255]}, 16'hC35A);
        trace_skip;

        // 7. Stretching slave, slow source and sink, line spikes: separately, then together.
        period_on = 0;
        for (n = 1; n < 8; n = n + 1) begin
            stretch = n[0] ? 8000 : 0;
            gap_tx = n[1] ? 1500 : 0; gap_rx = n[1] ? 1500 : 0;
            glitch_on = n[2];
            for (k = 0; k < 5; k = k + 1) begin
                write_mem($urandom, $urandom % 9);
                read_mem($urandom, 1 + $urandom % 9);
            end
        end
        glitch_on = 0; gap_tx = 0;

        // 8. The rx buffer is never overrun: the master stalls before the second acknowledge.
        stretch = 0; gap_rx = 1 << 30; fill0(8'h00, 0);
        xfer(0, SADDR, 0, 1, 0, 0, st);
        base = m[0].rxn;
        issue(0, SADDR, 1, 3, 1, 0);
        #200000;
        check("stalled with SCL low", {scl_oe[0], rx_valid[0], rx_last[0]}, 3'b110);
        check("first byte waiting", rx_data[0], shadow[0]);
        gap_rx = 0;
        wait_done(0, st);
        #100 check("stalled read", st, OK);
        check("stalled read count", m[0].rxn - base, 3);
        for (k = 0; k < 3; k = k + 1) check("stalled read data", m[0].rxbuf[(base + k) & 255], shadow[k]);
        trace_skip;

        // 8b. The master itself may hold SCL low for longer than the stuck-line timeout. SDA must
        //     not move between the end of the stall and the SCL rise, or it would restart the
        //     timeout: the write resumes with a 1, the read stalls before its final NACK.
        fill0(8'h90, 1);
        m[0].txbuf[(m[0].txn + 1) & 255] = 8'hFF; shadow[8'h90] = 8'hFF;
        gap_tx = 1 << 30; base = m[0].txn;
        issue(0, SADDR, 0, 2, 1, 0);
        #2_000_000 check("write stalled", {scl_oe[0], tx_ready[0], tx_valid[0]}, 3'b110);
        check("one byte taken", m[0].txn - base, 1);
        gap_tx = 0;
        wait_done(0, st);
        check("write after long stall", st, OK);
        check("byte after long stall", s0.mem[8'h90], 8'hFF);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(12'h090); expect_ev(12'h0FF);
        expect_ev(T_P); expect_end;
        s0.ptr = 8'h00; gap_rx = 1 << 30; @(posedge clk0); #1 rx_ready[0] = 0;
        base = m[0].rxn;
        issue(0, SADDR, 1, 2, 1, 0);
        #2_000_000 check("read stalled", {scl_oe[0], rx_valid[0], rx_last[0]}, 3'b110);
        gap_rx = 0;
        wait_done(0, st);
        #100 check("read after long stall", st, OK);
        check("long stall read count", m[0].rxn - base, 2);
        for (k = 0; k < 2; k = k + 1) check("long stall read data", m[0].rxbuf[(base + k) & 255], shadow[k]);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1}); expect_ev({4'h0, shadow[0]});
        expect_ev({4'h1, shadow[1]}); expect_ev(T_P); expect_end;

        // 9. Another master owns the bus: wait for its STOP and the bus-free time (checked by
        //    the monitor); its long quiet phases with SCL low must not look like an idle bus.
        rogue_start;
        fork
            write_mem(8'h20, 2);
            begin
                for (k = 0; k < 9; k = k + 1) rogue_bit(1);
                #150000 check("still waiting", {scl_oe[0], sda_oe[0], busy[0]}, 3'b001);
                rogue_stop;
                expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
            end
        join

        // 9b. The master is idle during a foreign transfer and gets its command only after the STOP,
        //     within the bus-free time, which it has to complete (tBUF in the monitor).
        for (k = 0; k < 4; k = k + 1) begin
            rogue_start;
            for (n = 0; n < 9; n = n + 1) rogue_bit(1);
            rogue_stop;
            expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
            wait (!busy[0]);
            #(k * 250) check("bus free before the command", {busy[0], cmd_ready[0]}, 2'b01);
            check("within the bus-free time", $realtime - t_stop < 1300 - 100, 1);
            write_mem(8'h28, 1);
        end

        // 10. START and STOP forced into a data bit of a read.
        write_mem(8'h60, 1); m[0].txbuf[m[0].txn & 255] = 8'h61; refresh0;
        s0.mem[8'h61] = 8'hFF; shadow[8'h61] = 8'hFF;
        for (k = 0; k < 2; k = k + 1) begin
            m[0].txbuf[m[0].txn & 255] = 8'h61; refresh0;
            xfer(0, SADDR, 0, 1, 0, 0, st);
            timing_on = 0;
            fork
                xfer(0, SADDR, 1, 2, 1, 0, st);
                begin
                    @(negedge sda);                     // repeated START
                    repeat (12) @(posedge scl);         // third data bit
                    if (k == 0) #200 rog_sda = 1;
                    else begin
                        @(negedge scl) #300 rog_sda = 1; @(posedge scl) #200 rog_sda = 0;
                    end
                end
            join
            check("bus error", st, BERR);
            check("bus error left", left[0], 2);
            rog_sda = 0;
            idle_check(0);
            #100000 check("bus free again", busy[0], 0);
            timing_on = 1; trace_skip;
        end
        read_mem(8'h60, 3);

        // 11. Reset in the middle of a read while the slave drives SDA low; the slave blocks the
        //     bus, a normal command times out, the bus clear frees it.
        s0.mem[8'h70] = 8'h00; shadow[8'h70] = 8'h00;
        fill0(8'h70, 0);
        xfer(0, SADDR, 0, 1, 0, 0, st);
        issue(0, SADDR, 1, 4, 1, 0);
        @(negedge sda); repeat (13) @(posedge scl);
        timing_on = 0;
        @(posedge clk[0]); #1 rst[0] = 1; @(posedge clk[0]); #1;
        check("reset releases lines", {scl_oe[0], sda_oe[0], cmd_ready[0], busy[0]}, 4'b0011);
        rst[0] = 0;
        #3000 check("slave blocks SDA", {scl, sda}, 2'b10);
        t0 = $realtime;
        xfer(0, SADDR, 0, 0, 1, 0, st);
        check("blocked bus", st, TMO);
        check("timeout length", ($realtime - t0 > 1_300_000) && ($realtime - t0 < 1_320_000), 1);
        xfer(0, 0, 0, 0, 0, 1, st);
        check("bus clear", st, OK);
        #100 check("bus clear result", {scl, sda, busy[0]}, 3'b110);
        timing_on = 1; trace_skip;
        check("no rx from bus clear", m[0].rxn - rx_start[0], 0);
        write_mem(8'h70, 4); read_mem(8'h70, 4);

        // 12. Bus clear from the hold state, counting its nine clocks, and with SDA stuck.
        xfer(0, SADDR, 0, 0, 0, 0, st); check("held probe", st, OK);
        n = 0;
        fork : clk9
            forever @(posedge scl) n = n + 1;
            begin xfer(0, 0, 0, 0, 0, 1, st); disable clk9; end
        join
        check("bus clear from hold", st, OK);
        check("nine clocks and STOP", n, 10);
        trace_skip;
        timing_on = 0; rog_sda = 1;
        xfer(0, 0, 0, 0, 0, 1, st);
        check("SDA permanently low", st, TMO);
        rog_sda = 0; idle_check(0);
        #100000 timing_on = 1; trace_skip;

        // 13. A slave that never releases SCL.
        fill0(8'h00, 3);
        issue(0, SADDR, 0, 4, 1, 0);
        @(negedge sda); repeat (15) @(posedge scl);
        hang = 1; timing_on = 0;
        wait_done(0, st);
        check("SCL held by slave", st, TMO);
        hang = 0; idle_check(0);
        #100000 check("idle after timeout", busy[0], 0);
        timing_on = 1; trace_skip;
        write_mem(8'h00, 6); read_mem(8'h00, 6);

        // 14. Directed arbitration; the masters start within a few clocks of each other.
        run = 2'b11; #200000;
        // 14a. Address: 0x33 beats 0x50; loser reports it and the winner is undisturbed.
        duel(7'h33, 0, 2, 1, SADDR, 0, 0, 1);
        check("0x33 wins (nack)", st0, ANACK); check("0x50 loses", st1, ARB);
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h1, 7'h33, 1'b0}); expect_ev(T_P); expect_end;
        // 14b. R/W bit: the write wins.
        duel(SADDR, 1, 1, 1, SADDR, 0, 0, 1);
        check("read loses", st0, ARB); check("write wins", st1, OK);
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(T_P); expect_end;
        // 14c. Data byte: pointers 0x22 and 0x21 differ in the last two bits.
        put(0, 0, 8'h22); put(1, 0, 8'h21); refresh0;
        @(posedge clk[1]); #1 tx_valid[1] = 0; @(posedge clk[1]); #1;
        duel(SADDR, 0, 1, 1, SADDR, 0, 1, 1);
        check("0x22 loses", st0, ARB); check("0x22 left", left[0], 1); check("0x21 wins", st1, OK);
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(12'h021); expect_ev(T_P); expect_end;
        // 14d. Acknowledge: both read the same slave, the shorter read sends the first NACK.
        //      The next byte starts with a 1, which a loser that carries on to STOP would corrupt.
        s0.ptr = 8'h02; s0.mem[3] = 8'hFF; shadow[3] = 8'hFF;
        duel(SADDR, 1, 1, 1, SADDR, 1, 2, 1);
        check("NACK loses", st0, ARB); check("ACK wins", st1, OK);
        check("NACK loser left", left[0], 1);
        check("winner data", {m[1].rxbuf[rx_start[1] & 255], m[1].rxbuf[(rx_start[1] + 1) & 255]},
              {shadow[2], shadow[3]});
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1}); expect_ev({4'h0, shadow[2]});
        expect_ev({4'h1, shadow[3]}); expect_ev(T_P); expect_end;
        // 14e. Identical transfers: neither notices the other.
        s0.ptr = 8'h02;
        duel(SADDR, 1, 2, 1, SADDR, 1, 2, 1);
        check("same read 0", st0, OK); check("same read 1", st1, OK);
        check("same data", m[0].rxbuf[(rx_start[0] + 1) & 255], shadow[3]);
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1}); expect_ev({4'h0, shadow[2]});
        expect_ev({4'h1, shadow[3]}); expect_ev(T_P); expect_end;
        // 14f. STOP (k even) and repeated START (k odd) against the next data bit of a longer
        //      write, first a 0 and then a 1. Only the STOP against a 1 beats the write.
        for (k = 0; k < 4; k = k + 1) begin
            dbyte = k[1] ? 8'hC3 : 8'h3C;
            put(0, 0, 8'h05); put(1, 0, 8'h05); put(1, 1, dbyte); refresh0;
            @(posedge clk[1]); #1 tx_valid[1] = 0; @(posedge clk[1]); #1;
            if (!k[0]) duel(SADDR, 0, 1, 1, SADDR, 0, 2, 1);
            else begin
                rogue_start;
                fork
                    begin
                        xfer(0, SADDR, 0, 1, 0, 0, st0);
                        check("prefix ok", st0, OK);
                        xfer(0, SADDR, 1, 1, 1, 0, st0);
                    end
                    xfer(1, SADDR, 0, 2, 1, 0, st1);
                    begin for (n = 0; n < 9; n = n + 1) rogue_bit(1); rogue_stop; end
                join
            end
            check("STOP or Sr status", st0, (k == 2) ? OK : ARB);
            check("longer write status", st1, (k == 2) ? ARB : OK);
            check("longer write left", left[1], (k == 2) ? 1 : 0);
            if (k != 2) shadow[5] = dbyte;
            check("longer write data", s0.mem[5], shadow[5]);
            expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
            expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(12'h005);
            if (k != 2) expect_ev({4'h0, dbyte});
            expect_ev(T_P); expect_end;
        end

        // 14g. Both masters hold the bus after identical pointer writes and issue a repeated START in
        //      the same slot. Master 1 has the longer set-up time: the START of master 0 reaches it
        //      before its own, and it loses.
        put(0, 0, 8'h02); put(1, 0, 8'h02); refresh0;
        @(posedge clk[1]); #1 tx_valid[1] = 0; @(posedge clk[1]); #1;
        duel(SADDR, 0, 1, 0, SADDR, 0, 1, 0);
        check("held write 0", st0, OK); check("held write 1", st1, OK);
        check("both hold SCL", scl_oe, 2'b11);
        cfg_low[1] = 175;
        fork
            xfer(0, SADDR, 1, 1, 1, 0, st0);
            xfer(1, SADDR, 1, 1, 1, 0, st1);
        join
        check("earlier repeated START wins", st0, OK); check("later repeated START loses", st1, ARB);
        check("later repeated START left", left[1], 1);
        check("repeated START data", m[0].rxbuf[rx_start[0] & 255], shadow[2]);
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b0}); expect_ev(12'h002);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1}); expect_ev({4'h1, shadow[2]}); expect_ev(T_P); expect_end;
        fast(1);

        // 15. Clock synchronisation: identical reads by masters with very different SCL shapes.
        //     The bus follows the longest low time and the shortest high time.
        cfg_hold[1] = 400; cfg_high[1] = 440; min_period = 1e9; s0.ptr = 8'h02;
        duel(SADDR, 1, 2, 1, SADDR, 1, 2, 1);
        check("synchronised read 0", st0, OK); check("synchronised read 1", st1, OK);
        for (k = 0; k < 2; k = k + 1) begin
            check("synchronised data 0", m[0].rxbuf[(rx_start[0] + k) & 255], shadow[2 + k]);
            check("synchronised data 1", m[1].rxbuf[(rx_start[1] + k) & 255], shadow[2 + k]);
        end
        expect_ev(T_S); expect_ev(12'h1FF); expect_ev(T_P);
        expect_ev(T_S); expect_ev({4'h0, SADDR, 1'b1}); expect_ev({4'h0, shadow[2]});
        expect_ev({4'h1, shadow[3]}); expect_ev(T_P); expect_end;
        check("SCL low from slow master", t_low > 5400 && t_low < 6200, 1);
        check("SCL high from fast master", t_high > 700 && t_high < 1000, 1);
        fast(1);

        // 16. Random contention with retries, with and without stretching.
        for (n = 0; n < 3; n = n + 1) begin
            stretch = (n == 1) ? 3000 : 0; gap_tx = (n == 2) ? 200 : 0; gap_rx = gap_tx;
            fork traffic(0, ROUNDS); traffic(1, ROUNDS); join
        end
        check("traffic rounds", okn, 6 * ROUNDS);
        check("partial byte in random traffic", partial, 0);
        $display("contention: master 0 lost %0d, master 1 lost %0d", lost[0], lost[1]);
        if (lost[0] < ROUNDS / 3 || lost[1] < ROUNDS / 3) fail("too little contention", lost[0] + lost[1], 2 * (ROUNDS / 3));
        #200000 check("bus idle at the end", {scl, sda, busy, scl_oe, sda_oe}, 8'b11000000);

        // 17. Stuck-line timeout at its default length of 2^22 clocks.
        run = 2'b10; timing_on = 0;
        #1000 rog_scl = 1; t0 = $realtime;
        xfer(1, SADDR, 0, 0, 1, 0, st);
        check("default timeout", st, TMO);
        check("default timeout length", ($realtime - t0 > 43_390_000) && ($realtime - t0 < 43_400_000), 1);

        check("pin filter phase sweep completed", filter_test_done, 1);
        $display("%0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS"); else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule

// Exercise the default 100 MHz filter at the pins without adding time to the bus regression.
module i2c_filter_test(output reg complete = 0);
    reg clk = 0, rst = 1, scl = 1, sda = 1;
    initial while (!complete) #5 clk = ~clk;
    wire busy;
    i2c_master dut (
        .clk(clk), .rst(rst), .cfg_low(12'd140), .cfg_high(12'd70), .cfg_hold(12'd30),
        .cmd_valid(1'b0), .cmd_addr(7'd0), .cmd_rnw(1'b0), .cmd_len(8'd0),
        .cmd_stop(1'b1), .cmd_recover(1'b0), .tx_valid(1'b0), .tx_data(8'd0),
        .rx_ready(1'b1), .scl_i(scl), .sda_i(sda), .bus_busy(busy)
    );

    integer scl_edges = 0, sda_edges = 0, busy_edges = 0, cases = 0;
    always @(dut.scl) scl_edges = scl_edges + 1;
    always @(dut.sda) sda_edges = sda_edges + 1;
    always @(busy)    busy_edges = busy_edges + 1;

    task automatic sweep(input bit data_pin, input bit baseline, input integer width_ns);
        integer phase, first_scl, first_sda, first_busy, edges;
        begin
            scl = data_pin ? 1'b1 : baseline;
            sda = data_pin ? baseline : 1'b1;
            repeat (16) @(negedge clk);
            // A qualified SDA pulse makes both a START and a STOP, in either order.
            // An isolated SCL pulse on an idle bus makes neither.
            edges = (width_ns == 60) ? 2 : 0;
            for (phase = 0; phase < 10; phase = phase + 1) begin
                first_scl = scl_edges;
                first_sda = sda_edges;
                first_busy = busy_edges;
                #(phase + 0.5);
                if (data_pin) sda = !baseline; else scl = !baseline;
                #(width_ns);
                if (data_pin) sda = baseline; else scl = baseline;
                repeat (16) @(negedge clk);
                if (scl_edges - first_scl != (data_pin ? 0 : edges) ||
                    sda_edges - first_sda != (data_pin ? edges : 0) ||
                    busy_edges - first_busy != (data_pin ? edges : 0) ||
                    {dut.scl, dut.sda, busy} !== {scl, sda, !sda})
                    $fatal(1, "pin filter SDA=%0d baseline=%b width=%0d ns phase=%0d+0.5 ns: SCL/SDA/busy edges %0d/%0d/%0d levels %b%b%b",
                           data_pin, baseline, width_ns, phase, scl_edges - first_scl,
                           sda_edges - first_sda, busy_edges - first_busy, dut.scl, dut.sda, busy);
                cases = cases + 1;
            end
            // Release the selected pin before changing which line is exercised.
            scl = 1;
            sda = 1;
            repeat (16) @(negedge clk);
        end
    endtask

    integer pin_sel, level;
    initial begin
        repeat (4) @(negedge clk);
        rst = 0;
        repeat (8300) @(negedge clk);
        for (pin_sel = 0; pin_sel < 2; pin_sel = pin_sel + 1)
            for (level = 0; level < 2; level = level + 1) begin
                sweep(pin_sel, level, 41);
                sweep(pin_sel, level, 45);
                sweep(pin_sel, level, 49);
                sweep(pin_sel, level, 50);
                sweep(pin_sel, level, 60);
            end
        if (cases != 200) $fatal(1, "pin filter cases %0d", cases);
        $display("pin filter: %0d pulse cases checked", cases);
        complete = 1;
    end
endmodule

// Memory slave (24Cxx style): the first data byte written is the pointer, further bytes are
// stored with auto-increment, reads continue from the pointer. TEN = 1 uses 10-bit addressing.
module i2c_mem_slave #(parameter TEN = 0, parameter [9:0] ADDR = 0) (
    input scl, input sda, output reg scl_oe, output reg sda_oe,
    input integer stretch, input integer nack_at, input hang);
    reg [7:0] mem [0:255];
    reg [7:0] ptr, sh, out;
    integer nbit, nbyte, wrn, q;
    reg active, sel, rd, sel10, got, isack;

    initial begin
        scl_oe = 0; sda_oe = 0; active = 0; sel = 0; sel10 = 0; ptr = 0; nbit = 0; rd = 0; got = 0; isack = 0;
        nbyte = 0; wrn = 0;
        for (q = 0; q < 256; q = q + 1) mem[q] = 0;
    end
    always @(negedge sda) if (scl === 1) begin active = 1; sel = 1; nbit = -1; nbyte = 0; wrn = 0; rd = 0; end
    always @(posedge sda) if (scl === 1) begin active = 0; sel = 0; sel10 = 0; sda_oe = 0; end
    always @(posedge scl) begin got = sda; if (nbit < 8 && nbit >= 0) sh = {sh[6:0], sda}; end

    // nbit: -1 after START, 0..7 data bits, 8 acknowledge; advanced on each falling edge.
    always @(negedge scl) if (active && sel) begin
        if (stretch != 0 && $urandom % 6 == 0) begin
            scl_oe = 1; scl_oe <= #(1000 + $urandom % stretch) 0;
        end
        nbit = nbit + 1;
        if (nbit == 9) begin
            nbit = 0; nbyte = nbyte + 1;
            if (rd && nbyte > 1 && got) sel = 0;        // master refused: end of read
        end
        if (nbit == 8) begin                            // decide on the acknowledge
            isack = 0;
            if (nbyte == 0) begin
                rd = sh[0];
                if (!TEN) isack = (sh[7:1] == ADDR[6:0]);
                else begin
                    isack = (sh[7:3] == 5'b11110) && (sh[2:1] == ADDR[9:8]) && (!rd || sel10);
                    if (!rd) sel10 = 0;
                end
                if (!isack) sel = 0;
            end else if (!rd) begin
                if (TEN && nbyte == 1) begin
                    isack = (sh == ADDR[7:0]); sel10 = isack; if (!isack) sel = 0;
                end else if (wrn == nack_at) isack = 0;
                else begin
                    isack = 1;
                    if (wrn == 0) ptr = sh; else begin mem[ptr] = sh; ptr = ptr + 1; end
                    wrn = wrn + 1;
                end
            end
            sda_oe <= #300 isack;
        end else if (sel && rd && nbyte > 0) begin
            if (nbit == 0) begin out = mem[ptr]; ptr = ptr + 1; end
            sda_oe <= #300 ~out[7 - nbit];
        end else sda_oe <= #300 0;
    end
    always @(posedge hang) begin scl_oe = 1; @(negedge hang) scl_oe = 0; sda_oe = 0; active = 0; sel = 0; end
endmodule
