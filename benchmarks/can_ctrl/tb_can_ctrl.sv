// Self-checking TB for can_ctrl: three nodes on a wired-AND bus; node 2 runs from a clock 0.4%
// slower (exercises resynchronization). Checks:
//  A. 40 random frames from node 0 (std/ext, data/remote, DLC 0..15, stuff-heavy data): an
//     independent bus monitor compares every bus bit (SOF..EOF, stuff bits, CRC-15 computed here
//     from the ISO 11898-1 definition, ACK) with a reference bitstream; nodes 1/2 must receive it.
//  B. frames from the drifting node 2 received by nodes 0/1.
//  C. arbitration: nodes 0 and 1 request together; lower ID (std beats ext with same base ID)
//     wins, the loser retransmits; every node receives the other frames in priority order.
//  D. acceptance filters on node 2.
//  E. ACK errors with the receivers disabled: TEC +8 per attempt until error passive (128),
//     then no increase (passive ACK-error exception); then successful frame -> 127.
//  F. stuff error injected on the bus: error frame, retransmission, exactly one delivery.
`timescale 1ns/1ps
module tb_can_ctrl;
    logic clk0 = 0, clk2 = 0, rst = 1;
    always #5 clk0 = ~clk0;
    always #5.02 clk2 = ~clk2;

    logic        wr_en [3]; logic [3:0] wr_addr [3]; logic [31:0] wr_data [3];
    logic [2:0]  rd_addr [3]; logic [31:0] rd_data [3];
    logic        e_tx [3], e_rx [3], e_err [3], e_arb [3], ctx [3];
    logic        inject = 1'b1;
    wire         bus = ctx[0] & ctx[1] & ctx[2] & inject;

    can_ctrl n0(.clk(clk0), .rst, .wr_en(wr_en[0]), .wr_addr(wr_addr[0]), .wr_data(wr_data[0]), .rd_addr(rd_addr[0]),
                .rd_data(rd_data[0]), .evt_tx_ok(e_tx[0]), .evt_rx_ok(e_rx[0]), .evt_err(e_err[0]), .evt_arb_lost(e_arb[0]),
                .can_rx(bus), .can_tx(ctx[0]));
    can_ctrl n1(.clk(clk0), .rst, .wr_en(wr_en[1]), .wr_addr(wr_addr[1]), .wr_data(wr_data[1]), .rd_addr(rd_addr[1]),
                .rd_data(rd_data[1]), .evt_tx_ok(e_tx[1]), .evt_rx_ok(e_rx[1]), .evt_err(e_err[1]), .evt_arb_lost(e_arb[1]),
                .can_rx(bus), .can_tx(ctx[1]));
    can_ctrl n2(.clk(clk2), .rst, .wr_en(wr_en[2]), .wr_addr(wr_addr[2]), .wr_data(wr_data[2]), .rd_addr(rd_addr[2]),
                .rd_data(rd_data[2]), .evt_tx_ok(e_tx[2]), .evt_rx_ok(e_rx[2]), .evt_err(e_err[2]), .evt_arb_lost(e_arb[2]),
                .can_rx(bus), .can_tx(ctx[2]));

    int errors = 0, ntx[3] = '{0, 0, 0}, narb[3] = '{0, 0, 0}, nerr[3] = '{0, 0, 0};
    always @(posedge clk0) begin if (e_tx[0]) ntx[0]++; if (e_tx[1]) ntx[1]++; if (e_arb[0]) narb[0]++; if (e_arb[1]) narb[1]++;
                                 if (e_err[0]) nerr[0]++; end
    always @(posedge clk2) begin if (e_tx[2]) ntx[2]++; end

    function automatic logic nclk(int n); return n == 2 ? clk2 : clk0; endfunction
    task automatic tick(int n); if (n == 2) @(posedge clk2); else @(posedge clk0); endtask

    task automatic wr(int n, logic [3:0] a, logic [31:0] d);
        tick(n); #1; wr_en[n] = 1; wr_addr[n] = a; wr_data[n] = d;
        tick(n); #1; wr_en[n] = 0;
    endtask
    task automatic rd(int n, logic [2:0] a, output logic [31:0] d);
        tick(n); #1; rd_addr[n] = a; tick(n); tick(n); #1; d = rd_data[n];
    endtask

    typedef struct packed { logic [28:0] id; logic ide, rtr; logic [3:0] dlc; logic [63:0] data; } frame_t;

    task automatic load_tx(int n, frame_t f);
        wr(n, 2, {1'b0, f.rtr, f.ide, f.id});
        wr(n, 3, f.dlc);
        wr(n, 4, f.data[31:0]);
        wr(n, 5, f.data[63:32]);
    endtask

    function automatic int nbytes(frame_t f); return f.rtr ? 0 : (f.dlc > 8 ? 8 : f.dlc); endfunction

    // check the next frame popped from node n's FIFO
    task automatic expect_rx(int n, frame_t f, string tag);
        logic [31:0] st, a, b, c, d; logic [63:0] m;
        rd(n, 1, st);
        if (!st[0]) begin errors++; $display("%s: node %0d FIFO empty", tag, n); return; end
        wr(n, 7, 0); repeat (3) tick(n);
        rd(n, 3, a); rd(n, 4, b); rd(n, 5, c); rd(n, 6, d);
        m = '0; for (int i = 0; i < nbytes(f); i++) m[i*8 +: 8] = 8'hFF;
        if (a !== {1'b0, f.rtr, f.ide, f.ide ? f.id : {18'b0, f.id[10:0]}} || b[3:0] !== f.dlc ||
            ({d, c} & m) !== (f.data & m)) begin
            errors++;
            $display("%s: node %0d got id %h dlc %0d data %h, exp id %h ide %0d rtr %0d dlc %0d data %h",
                     tag, n, a, b, {d, c}, f.id, f.ide, f.rtr, f.dlc, f.data & m);
        end
    endtask
    task automatic expect_empty(int n, string tag);
        logic [31:0] st; rd(n, 1, st);
        if (st[0]) begin errors++; $display("%s: node %0d FIFO not empty (%0d)", tag, n, st[20:16]); end
    endtask

    // ---------------- reference bitstream (ISO 11898-1) and bus monitor ----------------
    logic refbits [0:255]; int reflen;
    function automatic void build_ref(frame_t f);
        logic raw [0:160]; int n, k, run; logic last; logic [14:0] crc;
        logic [28:0] id; logic [63:0] data; logic [3:0] dlc;
        id = f.id; data = f.data; dlc = f.dlc;
        n = 0;
        raw[n++] = 0;
        if (!f.ide) begin
            for (int i = 10; i >= 0; i--) raw[n++] = id[i];
            raw[n++] = f.rtr; raw[n++] = 0; raw[n++] = 0;
        end else begin
            for (int i = 28; i >= 18; i--) raw[n++] = id[i];
            raw[n++] = 1; raw[n++] = 1;
            for (int i = 17; i >= 0; i--) raw[n++] = id[i];
            raw[n++] = f.rtr; raw[n++] = 0; raw[n++] = 0;
        end
        for (int i = 3; i >= 0; i--) raw[n++] = dlc[i];
        for (int byt = 0; byt < nbytes(f); byt++) for (int i = 7; i >= 0; i--) raw[n++] = data[byt*8 + i];
        crc = 0;
        for (int i = 0; i < n; i++) begin
            logic nxt; nxt = raw[i] ^ crc[14];
            crc = {crc[13:0], 1'b0};
            if (nxt) crc ^= 15'h4599;
        end
        for (int i = 14; i >= 0; i--) raw[n++] = crc[i];
        // stuffing
        k = 0; run = 0; last = 1'bx;
        for (int i = 0; i < n; i++) begin
            refbits[k++] = raw[i];
            if (raw[i] === last) run++; else begin run = 1; last = raw[i]; end
            if (run == 5) begin refbits[k++] = !last; last = !last; run = 1; end
        end
        refbits[k++] = 1; refbits[k++] = 0; refbits[k++] = 1;      // CRC delim, ACK, ACK delim
        for (int i = 0; i < 7; i++) refbits[k++] = 1;               // EOF
        reflen = k;
    endfunction

    logic mon_arm = 0, mon_busy = 0, prevbus = 1; int mon_t, mon_i, mon_bad = 0, mon_done = 0;
    always @(posedge clk0) begin
        prevbus <= bus;
        if (mon_arm && !mon_busy && prevbus && !bus) begin mon_busy <= 1; mon_t <= 1; mon_i <= 0; end
        else if (mon_busy) begin
            mon_t <= mon_t + 1;
            if (mon_t % 20 == 10) begin
                if (bus !== refbits[mon_i]) mon_bad++;
                mon_i <= mon_i + 1;
                if (mon_i + 1 == reflen) begin mon_busy <= 0; mon_done++; end
            end
        end
    end

    function automatic frame_t rand_frame();
        frame_t f;
        f.ide = $urandom % 2; f.rtr = ($urandom % 5) == 0; f.dlc = $urandom % 16;
        f.id = f.ide ? 29'($urandom) : 29'($urandom % 2048);
        case ($urandom % 3)
            0: f.data = {$urandom, $urandom};
            1: f.data = 64'h0;
            default: f.data = {32'hFFFF_FFFF, 8'h00, 8'h00, 16'($urandom)};
        endcase
        return f;
    endfunction

    task automatic wait_tx(int n, int cnt0, string tag);
        int t; t = 0;
        while (ntx[n] == cnt0 && t < 200000) begin tick(n); t++; end
        if (ntx[n] == cnt0) begin errors++; $display("%s: node %0d tx timeout", tag, n); end
        repeat (300) tick(n);       // let EOF / intermission finish
    endtask

    initial begin
        frame_t f, g, first, second;
        logic [31:0] v; int b0, mb;
        for (int n = 0; n < 3; n++) begin wr_en[n] = 0; wr_addr[n] = 0; wr_data[n] = 0; rd_addr[n] = 0; end
        repeat (5) @(posedge clk0); rst = 0;
        for (int n = 0; n < 3; n++) begin
            wr(n, 0, {14'b0, 2'd1, 1'b0, 3'd1, 4'd6, 8'd1});    // brp 2 clk, TSEG1 7 tq, TSEG2 2 tq, SJW 2
            wr(n, 1, 1);
        end
        repeat (400) @(posedge clk0);

        // ---- A: random frames from node 0, bus-level check
        for (int i = 0; i < 40; i++) begin
            f = rand_frame();
            build_ref(f);
            load_tx(0, f);
            mb = mon_bad; mon_arm = 1; b0 = ntx[0];
            wr(0, 6, 1);
            wait_tx(0, b0, "A");
            mon_arm = 0;
            if (mon_bad != mb || mon_busy) begin errors++; $display("A%0d: bus bitstream mismatch (%0d bits)", i, mon_bad - mb); end
            expect_rx(1, f, "A"); expect_rx(2, f, "A");
        end
        expect_empty(0, "A");

        // ---- B: from the drifting node 2
        for (int i = 0; i < 10; i++) begin
            f = rand_frame(); load_tx(2, f); b0 = ntx[2];
            wr(2, 6, 1); wait_tx(2, b0, "B");
            expect_rx(0, f, "B"); expect_rx(1, f, "B");
        end

        // ---- C: arbitration between nodes 0 and 1
        for (int i = 0; i < 12; i++) begin
            int a0, a1, b1;
            f = rand_frame(); g = rand_frame();
            if (i == 0) begin f.ide = 0; f.id = 29'h123; g.ide = 1; g.id = {11'h123, 18'h0}; end   // std vs ext
            if (i == 1) begin f.ide = 0; f.id = 29'h7FF; g.ide = 0; g.id = 29'h000; end
            if (f.ide == g.ide && f.id == g.id) g.id ^= 29'h1;
            load_tx(0, f); load_tx(1, g);
            a0 = narb[0]; a1 = narb[1]; b0 = ntx[0]; b1 = ntx[1];
            @(posedge clk0); #1;
            wr_en[0] = 1; wr_addr[0] = 6; wr_data[0] = 1; wr_en[1] = 1; wr_addr[1] = 6; wr_data[1] = 1;
            @(posedge clk0); #1; wr_en[0] = 0; wr_en[1] = 0;
            while (ntx[0] == b0) @(posedge clk0);
            while (ntx[1] == b1) @(posedge clk0);
            repeat (300) @(posedge clk0);
            // arbitration order: compare the transmitted (std: 11 bit, ext: 11+SRR+IDE+18) prefixes
            begin
                logic [31:0] kf, kg;
                kf = f.ide ? {f.id[28:18], 2'b11, f.id[17:0], f.rtr} : {f.id[10:0], f.rtr, 1'b0, 19'h7FFFF};
                kg = g.ide ? {g.id[28:18], 2'b11, g.id[17:0], g.rtr} : {g.id[10:0], g.rtr, 1'b0, 19'h7FFFF};
                if (kf < kg) begin first = f; second = g; if (narb[1] == a1) begin errors++; $display("C%0d: no arb loss on node 1", i); end end
                else begin first = g; second = f; if (narb[0] == a0) begin errors++; $display("C%0d: no arb loss on node 0", i); end end
            end
            expect_rx(2, first, "C"); expect_rx(2, second, "C");
            expect_rx(0, g, "C"); expect_rx(1, f, "C");
            expect_empty(0, "C"); expect_empty(1, "C"); expect_empty(2, "C");
        end

        // ---- D: acceptance filters on node 2: std IDs 0x120..0x12F, or ext ID 0x1ABCDE00..FF
        wr(2, 8,  {1'b1, 1'b0, 1'b0, 29'h120});        wr(2, 9,  {2'b0, 1'b1, 29'h7F0});
        wr(2, 10, {1'b1, 1'b0, 1'b1, 29'h1ABCDE00});   wr(2, 11, {2'b0, 1'b1, 29'h1FFFFF00});
        for (int i = 0; i < 16; i++) begin
            logic acc;
            f = rand_frame();
            case (i % 4)
                0: begin f.ide = 0; f.id = 29'h120 | (i & 15); end
                1: begin f.ide = 1; f.id = 29'h1ABCDE00 | i * 7; end
                2: begin f.ide = 1; f.id = 29'h120 | i; end              // ext with matching low bits: reject
                default: begin f.ide = 0; f.id = 29'h220 | i; end
            endcase
            acc = (i % 4) < 2;
            load_tx(0, f); b0 = ntx[0]; wr(0, 6, 1); wait_tx(0, b0, "D");
            expect_rx(1, f, "D");
            if (acc) expect_rx(2, f, "D"); else expect_empty(2, "D");
        end
        wr(2, 8, 0); wr(2, 10, 0);

        // ---- E: ACK errors with receivers disabled
        wr(1, 1, 0); wr(2, 1, 0);
        f = rand_frame(); load_tx(0, f);
        wr(0, 6, 1);
        begin
            int t; t = 0;
            while (nerr[0] < 20 && t < 400000) begin @(posedge clk0); t++; end
        end
        wr(0, 6, 2);                                   // abort
        repeat (4000) @(posedge clk0);
        rd(0, 2, v);
        rd(0, 1, v[31:0]);
        begin
            logic [31:0] ec, stt; rd(0, 2, ec); rd(0, 1, stt);
            if (ec[8:0] !== 9'd128 || !stt[2]) begin errors++; $display("E: tec %0d passive %0d (exp 128, 1)", ec[8:0], stt[2]); end
        end
        wr(1, 1, 1); wr(2, 1, 1); repeat (400) @(posedge clk0);
        f = rand_frame(); load_tx(0, f); b0 = ntx[0]; wr(0, 6, 1); wait_tx(0, b0, "E");
        expect_rx(1, f, "E"); expect_rx(2, f, "E");
        begin
            logic [31:0] ec; rd(0, 2, ec);
            if (ec[8:0] !== 9'd127) begin errors++; $display("E: tec after success %0d (exp 127)", ec[8:0]); end
        end

        // ---- F: stuff error injection
        f = rand_frame(); f.ide = 0; f.id = f.id % 2048; f.rtr = 0; f.dlc = 8; f.data = {$urandom, $urandom};
        load_tx(0, f); b0 = ntx[0];
        wr(0, 6, 1);
        while (bus) @(posedge clk0);
        repeat (20 * 30) @(posedge clk0);              // into the frame
        inject = 0; repeat (20 * 7) @(posedge clk0); inject = 1;
        wait_tx(0, b0, "F");
        expect_rx(1, f, "F"); expect_rx(2, f, "F");
        expect_empty(1, "F"); expect_empty(2, "F");
        begin
            logic [31:0] ec; rd(0, 2, ec);
            if (ec[8:0] !== 9'd134) begin errors++; $display("F: tec %0d (exp 127+8-1=134)", ec[8:0]); end
        end

        if (errors == 0) $display("PASS (A40 B10 C12 D16 E F, %0d monitored frames)", mon_done);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
