// Self-checking bench. A USB host with its own packet coder and decoder talks to the device over D+/D- and knows from a model of the
// device state what each packet must bring: nothing, ACK, NAK, STALL or a data packet with given bytes and toggle.
// Every transmission of the device is checked on the line: four clocks per bit, SYNC, stuffing, PID, CRC16, EOP of two bits SE0 and one bit J,
// start 2 to 6.5 bit times after the host's EOP, silence at all other times. The streams are compared byte by byte; whether an
// OUT packet meets a free buffer and an IN token a waiting packet is known from the beats seen at the streams.
// Environments: endpoint count, length of a bus reset, bit rate of the host against the device clock, jitter and skew of the edges differ.
// The default run takes a few minutes: every directed test, with fewer random transactions, a coarse reset sweep and three environments.
// EXTENDED = 1 runs all five at full length (about half an hour):
//   iverilog -g2012 -s tb_usb_fs_device -Ptb_usb_fs_device.EXTENDED=1 -o /tmp/usb.vvp tb_usb_fs_device.sv usb_fs_device.sv && vvp -n /tmp/usb.vvp
`timescale 1ps/1ps

module usb_env #(
    parameter int  NEP     = 2,
    parameter int  TBIT    = 83333,                                      // ps, nominal 83333
    parameter int  JIT     = 0,                                          // each edge moves by up to +-JIT ps
    parameter int  SKEW    = 0,                                          // D- after D+, ps
    parameter int  ROUNDS  = 1000,
    parameter int  SWEEP   = 0,                                          // step of the reset sweep in clocks, 0: none
    parameter int  SUSPEND = 144000,
    parameter int  RESET   = 120,
    parameter logic [15:0] VID = 16'h1209,
    parameter logic [15:0] PID = 16'h0001,
    parameter int  ID      = 0
) (
    output logic   finished,
    output integer errors, checks
);
    localparam int TC = 20833;                                           // 48 MHz
    localparam logic [3:0] OUT = 4'h1, IN = 4'h9, SOF = 4'h5, SETUP = 4'hD, DATA0 = 4'h3, DATA1 = 4'hB, ACK = 4'h2, NAK = 4'hA, STALL = 4'hE, NONE = 4'h0;
    logic                clk = 0, rst = 1;
    logic                hp = 1, hn = 0, dp_o, dn_o, oe;
    wire                 dp_i = oe === 1'b1 ? dp_o : hp;
    wire                 dn_i = oe === 1'b1 ? dn_o : hn;
    logic                bus_reset, suspended, configured, ep_reset, sof;
    logic [6:0]          address;
    logic [10:0]         frame;
    logic [NEP-1:0]      out_valid, out_last, out_keep, out_ready = 0, in_valid = 0, in_last = 0, in_keep = 0, in_ready;
    logic [NEP-1:0][7:0] out_data, in_data = 0;
    always #(TC/2) if (!finished) clk = ~clk;

    usb_fs_device #(.NEP(NEP), .VID(VID), .PID(PID), .RESET_CLKS(RESET), .SUSPEND_CLKS(SUSPEND)) dut (.*);

    integer seed, step;
    task automatic fail(input string what);
        errors = errors + 1;
        if (errors <= 20) $display("[%0d] ERROR t=%0t step %0d: %s", ID, $time, step, what);
        if (errors == 20) begin
            $display("FAIL: stopped after 20 errors");
            $finish;
        end
    endtask
    task automatic stop(input string what);                              // nothing useful can follow
        fail(what);
        $display("FAIL: stopped");
        $finish;
        #1;
    endtask
    function automatic integer rnd(input integer m);
        rnd = $unsigned($urandom(seed)) % m;
    endfunction

    // ============================================================================================ host transmitter
    logic [7:0] tb [0:255];                                              // bytes of the packet behind SYNC
    integer     tn;
    integer     o_noeop;                                                 // the packet breaks off: the line stays at J
    integer     o_sync, o_stuff, o_drib, o_se0, o_bits;                  // SYNC zeros; break the first stuffing; dribble bit; SE0 in ps; bits left out at the end (negative: added)
    time        t_eop;                                                   // end of SE0 of the host's last packet
    logic       lv [0:4095];
    integer     ln;

    task automatic defaults;
        o_sync = 7; o_stuff = 0; o_drib = 0; o_se0 = 2*TBIT; o_bits = 0; o_noeop = 0;
    endtask

    // checks of the standard, shifted with the highest power first
    function automatic logic [4:0] host_crc5(input logic [10:0] x);
        logic [4:0] r;
        r = 5'b11111;
        for (int i = 0; i < 11; i++) r = {r[3:0], 1'b0} ^ ((r[4] ^ x[i]) ? 5'b00101 : 5'b00000);
        host_crc5 = ~r;
    endfunction
    logic [15:0] hc;
    task automatic host_crc16(input integer from, input integer n);
        hc = 16'hffff;
        for (int k = from; k < from + n; k++)
            for (int i = 0; i < 8; i++) hc = {hc[14:0], 1'b0} ^ ((hc[15] ^ tb[k][i]) ? 16'h8005 : 16'h0000);
        hc = ~hc;
    endtask

    task automatic put(input logic x, inout logic cur, inout integer ones);
        if (!x) cur = !cur;
        ones = x ? ones + 1 : 0;
        lv[ln] = cur;
        ln = ln + 1;
        if (ones == 6) begin
            if (o_stuff != 0) o_stuff = 0;
            else cur = !cur;
            lv[ln] = cur;
            ln = ln + 1;
            ones = 0;
        end
    endtask

    task automatic drive(input logic p, input logic n);
        hp = p;
        hn <= #(SKEW) n;
    endtask

    task automatic send;
        logic   cur;
        integer ones;
        time    t0, t;
        ln = 0; cur = 1; ones = 0;
        for (int i = 0; i < o_sync; i++) put(0, cur, ones);
        put(1, cur, ones);
        for (int i = 0; i < 8*tn - o_bits; i++) put(tb[i/8][i%8], cur, ones);
        if (o_drib != 0) begin
            lv[ln] = cur;
            ln = ln + 1;
        end
        t0 = $time + JIT + 1;
        for (int i = 0; i < ln; i++) begin
            t = t0 + 64'(i)*TBIT;
            if (JIT != 0) t = t + rnd(2*JIT + 1) - JIT;
            #(t - $time);
            drive(lv[i], !lv[i]);
        end
        t = t0 + 64'(ln)*TBIT;
        #(t - $time);
        if (o_noeop == 0) begin
            drive(0, 0);
            #(o_se0);
        end
        drive(1, 0);
        t_eop = $time;
        #(TBIT);
        defaults;
    endtask

    task automatic token(input logic [3:0] pid, input logic [6:0] a, input logic [3:0] e);
        logic [4:0]  c;
        logic [15:0] w;
        c = host_crc5({e, a});
        w = {c[0], c[1], c[2], c[3], c[4], e, a};
        tb[0] = {~pid, pid}; tb[1] = w[7:0]; tb[2] = w[15:8];
        tn = 3;
    endtask
    task automatic send_token(input logic [3:0] pid, input logic [6:0] a, input logic [3:0] e);
        token(pid, a, e);
        send;
    endtask
    logic [7:0] hd [0:255];                                              // payload
    task automatic data(input logic [3:0] pid, input integer n);
        tb[0] = {~pid, pid};
        for (int i = 0; i < n; i++) tb[1 + i] = hd[i];
        host_crc16(1, n);
        for (int i = 0; i < 8; i++) begin
            tb[1 + n][i] = hc[15 - i];
            tb[2 + n][i] = hc[7 - i];
        end
        tn = n + 3;
    endtask
    task automatic send_ack;
        tb[0] = 8'hD2; tn = 1;
        send;
    endtask
    task automatic bits(input integer n);
        #(n*TBIT);
    endtask

    // ============================================================================================ host receiver
    logic [1:0] smp [0:8191];
    integer     sn;
    logic [3:0] r_pid;                                                   // last packet of the device
    integer     r_n, answers;
    logic [7:0] rb [0:255];
    logic       expected, oe_d;
    time        t_oe, t_dev;                                             // start of the device's transmission, end of its SE0
    initial begin
        sn = 0; expected = 0; oe_d = 0; answers = 0; r_pid = 0; r_n = 0;
    end
    always @(posedge clk) begin
        if (!rst && oe === 1'bx) fail("oe unknown");
        if (oe === 1'b1) begin
            if (!oe_d) begin
                t_oe = $time;
                if (!expected) fail("transmission without a reason");
            end
            if (sn < 8192) begin
                smp[sn] = {dp_o, dn_o};
                sn = sn + 1;
            end
        end else if (oe_d) begin
            t_dev = $time - TC - 4*TC;
            if (!rst && dut.rsti !== 1'b1 && !cut) decode;
            sn = 0;
            answers = answers + 1;
        end
        oe_d = oe === 1'b1;
    end
    logic cut = 0;                                                       // a reset fell into the transmission

    task automatic decode;
        integer      nb, ones, k;
        logic        cur, x;
        logic [15:0] r;
        nb = sn/4;
        if (sn % 4 != 0) fail("transmission is not a multiple of four clocks");
        for (int i = 0; i < 4*nb; i++) if (smp[i] !== smp[i - i % 4]) fail("bit not constant");
        if (smp[4*(nb-3)] !== 2'b00 || smp[4*(nb-2)] !== 2'b00 || smp[4*(nb-1)] !== 2'b10) fail("EOP");
        cur = 1; ones = 0; k = -8; r_n = 0; r_pid = 0;
        for (int i = 0; i < nb - 3; i++) begin
            if (smp[4*i] !== 2'b10 && smp[4*i] !== 2'b01) fail("line state inside a packet");
            x = smp[4*i][1] == cur;
            cur = smp[4*i][1];
            if (ones == 6) begin
                if (x) fail("stuffing");
                ones = 0;
            end else begin
                ones = x ? ones + 1 : 0;
                if (k < 0) begin
                    if (x != (k == -1)) fail("SYNC");
                end else if (k/8 < 256) rb[k/8][k%8] = x;
                k = k + 1;
            end
        end
        if (ones == 6) fail("no stuffing before the EOP");
        if (k < 8 || k % 8 != 0) fail("packet is not made of bytes");
        else begin
            r_pid = rb[0][3:0];
            r_n = k/8 - 1;
            if (rb[0][7:4] !== ~rb[0][3:0]) fail("PID check");
            if (r_pid == DATA0 || r_pid == DATA1) begin
                r = 16'hffff;
                for (int j = 8; j < k; j++) r = {r[14:0], 1'b0} ^ ((r[15] ^ rb[j/8][j%8]) ? 16'h8005 : 16'h0000);
                if (r !== 16'h800d) fail("CRC16");
                r_n = r_n - 2;
            end else if (r_n != 0) fail("bytes behind a handshake");
        end
    endtask

    // waits for an answer; r_pid = NONE if there is none
    task automatic answer;
        integer a, w;
        a = answers;
        w = 0;
        while (oe !== 1'b1 && w < 80) begin                              // 20 bit times
            @(posedge clk);
            #1;
            w = w + 1;
        end
        if (oe !== 1'b1) r_pid = NONE;
        else begin
            if ($time - t_eop < 2*TBIT || 2*($time - t_eop) > 13*TBIT) fail($sformatf("answer after %0d ps", $time - t_eop));
            w = 0;
            while (answers == a && w < 6000) begin
                @(posedge clk);
                #1;
                w = w + 1;
            end
            if (w == 6000) stop("transmission does not end");
            bits(1);
        end
        expected = 0;
    endtask

    task automatic expect_pid(input logic [3:0] p, input string what);
        checks = checks + 1;
        if (r_pid !== p) fail($sformatf("%s: answer %h, expected %h", what, r_pid, p));
    endtask

    // ============================================================================================ streams
    localparam int R = 8;                                                // slots of the packet rings
    logic [7:0] od [0:NEP*R*64-1], id [0:NEP*R*64-1];
    integer     ol [0:NEP*R-1], il [0:NEP*R-1];
    integer     o_w [0:NEP-1], o_r [0:NEP-1], o_f [0:NEP-1], o_p [0:NEP-1];  // packets accepted, read, buffers freed; byte position
    integer     i_c [0:NEP-1], i_s [0:NEP-1], i_p [0:NEP-1];             // packets committed, acknowledged; bytes of the open one
    integer     o_rate [0:NEP-1], i_rate [0:NEP-1], i_lp [0:NEP-1];      // of 128 clocks; a packet ends with chance 1/i_lp
    integer     i_low [0:NEP-1];                                         // clocks for which in_ready was low although a buffer is free
    logic [NEP-1:0]      was_stalled;
    logic [NEP-1:0][9:0] was;
    integer              bytes_out, bytes_in, zero_out, zero_in;
    logic                flushed;
    logic [31:0]         dice;
    initial begin
        was_stalled = 0; was = 0; bytes_out = 0; bytes_in = 0; zero_out = 0; zero_in = 0;
        for (int e = 0; e < NEP; e++) begin
            o_rate[e] = 0; i_rate[e] = 0; i_lp[e] = 20; i_low[e] = 0;
        end
        drop_all;
    end
    task automatic drop_all;
        for (int e = 0; e < NEP; e++) begin
            o_w[e] = 0; o_r[e] = 0; o_f[e] = 0; o_p[e] = 0; i_c[e] = 0; i_s[e] = 0; i_p[e] = 0;
        end
    endtask
    always @(posedge clk) begin
        flushed = rst || ep_reset === 1'b1;
        if (flushed) begin
            drop_all;
            was_stalled = 0;
        end
        for (int e = 0; e < NEP; e++) begin
            if (flushed && in_ready[e] !== 1'b0) fail("in_ready in a reset");
            i_low[e] = !flushed && configured === 1'b1 && i_c[e] - i_s[e] < 2 && in_ready[e] !== 1'b1 ? i_low[e] + 1 : 0;
            if (i_low[e] == 5) fail($sformatf("IN %0d: in_ready low although a buffer is free", e + 1));
            // from the host
            if (!flushed) begin
                if (out_valid[e] === 1'bx || in_ready[e] === 1'bx) fail("stream handshake unknown");
                if (in_ready[e] === 1'b1 && configured !== 1'b1) fail("in_ready without a configuration");
                if (was_stalled[e] && (out_valid[e] !== 1'b1 || {out_last[e], out_keep[e], out_data[e]} !== was[e])) fail("stream output changed while stalled");
                if (out_valid[e] === 1'b1) begin
                    if (!was_stalled[e] && out_last[e]) o_f[e] = o_f[e] + 1;
                    if (out_ready[e]) begin
                        checks = checks + 1;
                        if (out_keep[e]) begin
                            bytes_out = bytes_out + 1;
                            if (o_p[e] >= ol[e*R + o_r[e]%R]) fail("too many bytes in an OUT packet");
                            else if (out_data[e] !== od[(e*R + o_r[e]%R)*64 + o_p[e]]) fail($sformatf("OUT %0d byte %0d: %h", e + 1, o_p[e], out_data[e]));
                            o_p[e] = o_p[e] + 1;
                        end else zero_out = zero_out + 1;
                        if (out_last[e] !== (o_p[e] == ol[e*R + o_r[e]%R])) fail("out_last");
                        if (!out_keep[e] && ol[e*R + o_r[e]%R] != 0) fail("out_keep low");
                        if (out_last[e]) begin
                            o_r[e] = o_r[e] + 1;
                            o_p[e] = 0;
                        end
                    end
                end
                was_stalled[e] = out_valid[e] === 1'b1 && !out_ready[e];
                was[e] = {out_last[e], out_keep[e], out_data[e]};
            end
            dice = $urandom(seed);
            out_ready[e] <= dice[6:0] < o_rate[e];
            // to the host
            if (!flushed && in_valid[e] && in_ready[e] === 1'b1) begin
                if (in_keep[e]) begin
                    id[(e*R + i_c[e]%R)*64 + i_p[e]] = in_data[e];
                    i_p[e] = i_p[e] + 1;
                end
                if (in_last[e] || i_p[e] == 64) begin
                    il[e*R + i_c[e]%R] = i_p[e];
                    i_c[e] = i_c[e] + 1;
                    i_p[e] = 0;
                end
            end
            if (!in_valid[e] || in_ready[e] === 1'b1) begin
                in_valid[e] <= dice[13:7] < i_rate[e];
                if (dice[13:7] < i_rate[e]) begin
                    in_keep[e] <= dice[16:14] != 0;
                    in_last[e] <= dice[31:17] % i_lp[e] == 0;
                    in_data[e] <= dice[18:17] == 0 ? 8'hff : dice[26:19];
                end
            end
        end
    end

    // ============================================================================================ transactions and model
    logic [6:0]  m_addr;
    logic        m_conf;
    logic [15:0] m_tin, m_tout, m_hin, m_hout;                           // toggles and halts by endpoint number
    integer      seen_ack, seen_nak, seen_stall, seen_none, seen_data, seen_rep;
    task automatic m_reset;
        m_addr = 0; m_conf = 0; m_tin = 0; m_tout = 0; m_hin = 0; m_hout = 0;
    endtask

    // one IN transaction on a bulk endpoint; ack: the host has received the data
    task automatic bulk_in(input integer e, input bit ack);
        integer have0, have1, slot;
        logic [3:0] want;
        token(IN, m_addr, 4'(e));
        expected = 1;
        fork
            send;
            begin                                                        // the device looks at its buffers after the EOP
                #((8*tn + 7)*TBIT);
                have0 = m_conf && e <= NEP ? i_c[e-1] - i_s[e-1] : 0;
            end
        join
        answer;
        if (!m_conf || e > NEP || e == 0) begin
            expect_pid(NONE, "IN to an endpoint that does not exist");
            seen_none = seen_none + 1;
        end else if (m_hin[e]) begin
            expect_pid(STALL, "IN to a halted endpoint");
            seen_stall = seen_stall + 1;
        end else begin
            have1 = i_c[e-1] - i_s[e-1];
            if (r_pid == NAK) begin
                checks = checks + 1;
                seen_nak = seen_nak + 1;
                if (have0 > 0) fail("NAK although a packet waits");
            end else begin
                want = m_tin[e] ? DATA1 : DATA0;
                expect_pid(want, "bulk IN");
                if (have1 == 0) fail("data without a packet");
                slot = (e-1)*R + i_s[e-1]%R;
                seen_data = seen_data + 1;
                if (r_n == 0) zero_in = zero_in + 1;
                if (r_n != il[slot]) fail($sformatf("IN %0d: %0d bytes, expected %0d", e, r_n, il[slot]));
                else for (int i = 0; i < r_n; i++) begin
                    checks = checks + 1;
                    if (rb[1+i] !== id[slot*64 + i]) fail($sformatf("IN %0d byte %0d: %h, expected %h", e, i, rb[1+i], id[slot*64 + i]));
                end
                if (ack) begin
                    send_ack;
                    m_tin[e] = !m_tin[e];
                    i_s[e-1] = i_s[e-1] + 1;
                    bytes_in = bytes_in + r_n;
                end else begin
                    seen_rep = seen_rep + 1;
                    no_ack;
                end
            end
        end
    endtask

    // the ACK does not arrive: silence for the time after which a host gives up; a damaged ACK; another packet first, then an ACK
    task automatic no_ack;
        case (rnd(3))
            0: ;
            1: begin
                tb[0] = 8'hD2; tn = 1;
                case (rnd(3))
                    0: send_damaged(2);
                    1: send_damaged(6);
                    default: begin                                       // too many ones right behind the PID
                        tn = 2;
                        send_damaged(3);
                    end
                endcase
            end
            default: begin
                token(SOF, 7'(frame), 4'(frame >> 7));
                send;
                bits(2);
                send_ack;
            end
        endcase
        bits(20);
    endtask

    // one OUT transaction with n random bytes; old: the host repeats a packet (wrong toggle); damage: see send_damaged
    task automatic bulk_out(input integer e, input integer n, input bit old, input integer damage);
        integer free0, free1, slot;
        logic   t;
        t = m_tout[e] ^ old;
        slot = m_conf && e <= NEP && e > 0 ? (e-1)*R + o_w[e-1]%R : 0;
        for (int i = 0; i < n; i++) hd[i] = rnd(4) == 0 ? 8'hff : rnd(256);
        if (e > 0 && e <= NEP && !old && n <= 64 && damage == 0) begin
            for (int i = 0; i < n; i++) od[slot*64 + i] = hd[i];
            ol[slot] = n;
        end
        token(OUT, m_addr, 4'(e));
        fork
            send;
            begin
                #((8*tn + 7)*TBIT);
                free0 = m_conf && e <= NEP && e > 0 ? 2 - (o_w[e-1] - o_f[e-1]) : 0;
            end
        join
        repeat (6) @(posedge clk);
        free1 = m_conf && e <= NEP && e > 0 ? 2 - (o_w[e-1] - o_f[e-1]) : 0;
        bits(rnd(6));
        data(t ? DATA1 : DATA0, n);
        expected = 1;
        send_damaged(damage);
        answer;
        if (!m_conf || e > NEP || damage != 0 || n > 64) begin
            expect_pid(NONE, "OUT without an answer");
            seen_none = seen_none + 1;
        end else if (m_hout[e]) begin
            expect_pid(STALL, "OUT to a halted endpoint");
            seen_stall = seen_stall + 1;
        end else if (old) begin
            expect_pid(ACK, "repeated OUT packet");
            seen_rep = seen_rep + 1;
        end else if (r_pid == NAK) begin
            checks = checks + 1;
            seen_nak = seen_nak + 1;
            if (free0 > 0) fail("NAK although a buffer is free");
        end else begin
            expect_pid(ACK, "bulk OUT");
            seen_ack = seen_ack + 1;
            if (free1 <= 0) fail("ACK without a free buffer");
            o_w[e-1] = o_w[e-1] + 1;
            m_tout[e] = !m_tout[e];
        end
        for (int k = 0; k < NEP; k++) if (o_r[k] > o_w[k]) fail("a packet that was not accepted appeared");
    endtask

    // 0: as built; 1: one bit of the CRC or the bytes wrong; 2: PID check wrong; 3: stuffing error; 4: bits missing; 5: a byte short; 6: bits behind the CRC
    task automatic send_damaged(input integer kind);
        integer k;
        case (kind)
            1: begin
                k = 8 + rnd(8*tn - 8);
                tb[k/8][k%8] = !tb[k/8][k%8];
            end
            2: begin
                k = 4 + rnd(4);
                tb[0][k] = !tb[0][k];
            end
            3: begin
                tb[1] = 8'hff; tb[2] = 8'hff;                            // a run of ones, stuffed wrongly
                o_stuff = 1;
            end
            4: o_bits = 2 + rnd(6);                                      // 2 to 7 bits missing
            5: tn = tn - 1;
            6: begin                                                     // 2 to 7 bits more
                tb[tn] = rnd(256);
                o_bits = -2 - rnd(6);
            end
            default: ;
        endcase
        send;
    endtask

    // ---- control transfers
    logic [7:0] xd [0:255];
    integer     xl;
    logic       x_ok;
    task automatic x2(input logic [15:0] w, input integer n);
        xd[0] = w[7:0]; xd[1] = w[15:8]; xl = n;
        x_ok = 1;
    endtask
    task automatic xstr(input string s);
        xl = 2 + 2*s.len();
        xd[0] = xl; xd[1] = 3;
        for (int i = 0; i < s.len(); i++) begin
            xd[2 + 2*i] = s[i];
            xd[3 + 2*i] = 0;
        end
        x_ok = 1;
    endtask
    // what the device must answer, from the tables of chapter 9
    task automatic model_request(input logic [7:0] rt, input logic [7:0] rq, input logic [15:0] v, input logic [15:0] ix, input logic [15:0] len);
        logic [3:0] e;
        logic       ex;
        e  = ix[3:0];
        ex = m_conf && e != 0 && e <= NEP && (ix & 16'hff70) == 0;
        x_ok = 0; xl = 0;
        if (rt == 8'h80 && rq == 0) x2(0, 2);
        if (rt == 8'h81 && rq == 0 && m_conf && ix == 0) x2(0, 2);
        if (rt == 8'h82 && rq == 0 && (ix == 0 || ix == 16'h80)) x2(0, 2);
        if (rt == 8'h82 && rq == 0 && ex) x2(ix[7] ? m_hin[e] : m_hout[e], 2);
        if (rt == 8'h80 && rq == 8) x2(m_conf, 1);
        if (rt == 8'h81 && rq == 10 && m_conf && ix == 0) x2(0, 1);
        if (rt == 8'h80 && rq == 6) begin
            if (v == 16'h0100) begin
                xl = 18; x_ok = 1;
                xd[0] = 18; xd[1] = 1; xd[2] = 0; xd[3] = 2; xd[4] = 0; xd[5] = 0; xd[6] = 0; xd[7] = 8; xd[8] = VID % 256; xd[9] = VID / 256;
                xd[10] = PID % 256; xd[11] = PID / 256; xd[12] = 0; xd[13] = 1; xd[14] = 1; xd[15] = 2; xd[16] = 0; xd[17] = 1;
            end
            if (v == 16'h0200) begin
                xl = 9 + 9 + 2*NEP*7; x_ok = 1;
                xd[0] = 9; xd[1] = 2; xd[2] = xl; xd[3] = 0; xd[4] = 1; xd[5] = 1; xd[6] = 0; xd[7] = 8'h80; xd[8] = 50;
                xd[9] = 9; xd[10] = 4; xd[11] = 0; xd[12] = 0; xd[13] = 2*NEP; xd[14] = 255; xd[15] = 0; xd[16] = 0; xd[17] = 0;
                for (int k = 0; k < NEP; k++)
                    for (int d = 0; d < 2; d++) begin
                        xd[18 + 14*k + 7*d] = 7; xd[19 + 14*k + 7*d] = 5; xd[20 + 14*k + 7*d] = k + 1 + (d == 1 ? 128 : 0); xd[21 + 14*k + 7*d] = 2;
                        xd[22 + 14*k + 7*d] = 64; xd[23 + 14*k + 7*d] = 0; xd[24 + 14*k + 7*d] = 0;
                    end
            end
            if (v == 16'h0300) begin
                xl = 4; x_ok = 1;
                xd[0] = 4; xd[1] = 3; xd[2] = 9; xd[3] = 4;
            end
            if (v == 16'h0301) xstr("Loop Bridge");
            if (v == 16'h0302) xstr("USB FS device");
        end
        if (len == 0) begin
            if (rt == 8'h00 && rq == 5 && !m_conf && v < 128) x_ok = 1;
            if (rt == 8'h00 && rq == 9 && m_addr != 0 && v < 2) x_ok = 1;
            if (rt == 8'h01 && rq == 11 && m_conf && v == 0 && ix == 0) x_ok = 1;
            if (rt == 8'h02 && (rq == 1 || rq == 3) && v == 0 && ex) x_ok = 1;
        end
    endtask
    task automatic model_effect(input logic [7:0] rt, input logic [7:0] rq, input logic [15:0] v, input logic [15:0] ix);
        if (rt == 8'h00 && rq == 9) begin
            m_conf = v[0]; m_tin = 0; m_tout = 0; m_hin = 0; m_hout = 0;
        end
        if (rt == 8'h01 && rq == 11) begin
            m_tin = 0; m_tout = 0; m_hin = 0; m_hout = 0;
        end
        if (rt == 8'h02 && ix[7]) begin
            m_hin[ix[3:0]] = rq == 3;
            if (rq == 1) m_tin[ix[3:0]] = 0;
        end
        if (rt == 8'h02 && !ix[7]) begin
            m_hout[ix[3:0]] = rq == 3;
            if (rq == 1) m_tout[ix[3:0]] = 0;
        end
    endtask

    task automatic in0(input string what, input logic [3:0] want);
        expected = 1;
        send_token(IN, m_addr, 0);
        answer;
        expect_pid(want, what);
    endtask
    task automatic out0(input string what, input logic [3:0] pid, input integer n, input logic [3:0] want);
        send_token(OUT, m_addr, 0);
        bits(2);
        data(pid, n);
        expected = 1;
        send;
        answer;
        expect_pid(want, what);
    endtask
    task automatic setup_stage(input logic [7:0] rt, input logic [7:0] rq, input logic [15:0] v, input logic [15:0] ix, input logic [15:0] len);
        send_token(SETUP, m_addr, 0);
        bits(2);
        {hd[7], hd[6], hd[5], hd[4], hd[3], hd[2], hd[1], hd[0]} = {len, ix, v, rq, rt};
        data(DATA0, 8);
        expected = 1;
        send;
        answer;
        expect_pid(ACK, "SETUP");
    endtask

    integer lose, requests, refused;                                     // chance in percent that an ACK of the host is left out
    // whole transfer; stop: number of IN packets after which the host goes to the status stage early (-1: never)
    task automatic control(input logic [7:0] rt, input logic [7:0] rq, input logic [15:0] v, input logic [15:0] ix, input logic [15:0] len, input integer stop);
        integer pos, n, total, k;
        logic   t, last;
        model_request(rt, rq, v, ix, len);
        setup_stage(rt, rq, v, ix, len);
        requests = requests + 1;
        if ($test$plusargs("trace")) $display("[%0d] t=%0t step %0d request %h %h %h %h %h", ID, $time, step, rt, rq, v, ix, len);
        if (!x_ok) begin
            refused = refused + 1;
            if (rnd(2) == 0) in0("refused request, IN", STALL);
            out0("refused request, OUT", rnd(2) == 0 ? DATA1 : DATA0, rnd(9), STALL);
            in0("refused request, IN", STALL);
        end else if (rt[7] && len != 0) begin
            total = xl < len ? xl : len;
            pos = 0; t = 1; last = 0; k = 0;
            while (!last && k != stop) begin
                n = total - pos > 8 ? 8 : total - pos;
                in0("data stage", t ? DATA1 : DATA0);
                checks = checks + 1;
                if (r_n != n) fail($sformatf("data stage: %0d bytes at %0d, expected %0d", r_n, pos, n));
                for (int i = 0; i < n; i++) if (rb[1+i] !== xd[pos+i]) fail($sformatf("request %h %h %h, byte %0d: %h, expected %h", rt, rq, v, pos + i, rb[1+i], xd[pos+i]));
                if (rnd(100) >= lose) begin
                    send_ack;
                    pos = pos + n; t = !t; k = k + 1;
                    last = n < 8 || pos == len;
                end else no_ack;
            end
            if (last && rnd(2) == 0) in0("IN behind the data stage", STALL);
            out0("status stage", DATA1, 0, ACK);
            while (rnd(100) < lose) out0("status stage again", DATA1, 0, ACK);
            in0("IN behind the transfer", STALL);
        end else begin
            if (rnd(4) == 0) out0("OUT in place of an IN status", DATA1, 0, STALL);
            in0("status stage", DATA1);
            while (rnd(100) < lose) begin
                no_ack;
                in0("status stage again", DATA1);
            end
            if (r_n != 0) fail("status stage not empty");
            if (address !== m_addr) fail("address changed before the end of the status stage");
            send_ack;
            if (rt == 8'h00 && rq == 5) m_addr = v[6:0];
            bits(1);
        end
        if (x_ok && !(rt[7])) model_effect(rt, rq, v, ix);
        if (address !== m_addr || configured !== m_conf) fail("address or configured");
    endtask

    task automatic random_request;
        logic [7:0]  rt, rq;
        logic [15:0] v, ix, len;
        integer      k;
        k = rnd(16);
        v = 0; ix = 0; len = 0; rt = 0; rq = 0;
        case (k)
            0: begin rt = 8'h80 + rnd(3); len = 2; ix = rnd(2) == 0 ? 0 : (rnd(2)*128 + rnd(NEP + 2)); end
            1, 2, 3: begin rt = 8'h02; rq = 1; ix = rnd(2)*128 + rnd(NEP + 2); end
            4: begin rt = 8'h02; rq = 3; ix = rnd(2)*128 + rnd(NEP + 2); end
            5, 6: begin
                rt = 8'h80; rq = 6; v = (1 + rnd(3))*256 + (rnd(3) == 0 ? rnd(4) : 0);
                len = rnd(3) == 0 ? 255 : rnd(4) == 0 ? 16'h0100 << rnd(8) : rnd(90);
            end
            7: begin rt = 8'h80; rq = 8; len = 1 + rnd(3); end
            8: begin rt = 8'h81; rq = 10; len = 1; ix = rnd(3) == 0; end
            9: begin rt = 8'h01; rq = 11; v = rnd(5) == 0; ix = rnd(5) == 0; end
            10: begin rt = 8'h00; rq = 9; v = rnd(8) == 0 ? 2 : 1; end
            11: begin rt = 8'h00; rq = 5; v = rnd(200); end
            12: begin rt = 8'h02; rq = rnd(2)*2 + 1; v = rnd(2); ix = 1 + (rnd(2) == 0 ? 8 << rnd(4) : 256 << rnd(8)); end
            13: begin rt = 8'h02; rq = 3; ix = 1; len = 1 + rnd(8); end  // with a data stage: refused
            14: begin rt = rnd(256); rq = rnd(16); v = rnd(3); ix = rnd(3); len = rnd(2)*8; end
            default: begin rt = 8'h80; rq = 6; v = 16'h0100 << rnd(3); len = 0; end
        endcase
        control(rt, rq, v, ix, len, rnd(5) == 0 ? rnd(3) : -1);
    endtask

    // Check the same recipients before and after SET_CONFIGURATION. The
    // address remains active when the device returns to configuration zero.
    task automatic addressed_requests;
        control(8'h00, 9, 0, 0, 0, -1);
        control(8'h00, 5, 128, 0, 0, -1);        // first address outside the seven-bit range
        control(8'h00, 5, 127, 0, 0, -1);
        control(8'h82, 0, 0, 0, 2, -1);          // control endpoint still exists
        control(8'h82, 0, 0, 1, 2, -1);          // bulk endpoint is unavailable
        control(8'h81, 0, 0, 0, 2, -1);          // interface is unavailable
        control(8'h00, 9, 1, 0, 0, -1);
        control(8'h82, 0, 0, 1, 2, -1);
        control(8'h81, 0, 0, 0, 2, -1);
    endtask

    // Start configured, with bulk IN 1 available and its halt clear.
    task automatic endpoint_feature_requests;
        localparam logic [15:0] EP_IN1 = 16'h0081;
        control(8'h02, 3, 16'h0100, EP_IN1, 0, -1);   // unsupported SET_FEATURE
        control(8'h82, 0, 0, EP_IN1, 2, -1);          // halt remains clear
        control(8'h02, 3, 0, EP_IN1, 0, -1);
        control(8'h02, 1, 16'h0001, EP_IN1, 0, -1);   // unsupported CLEAR_FEATURE
        control(8'h82, 0, 0, EP_IN1, 2, -1);          // halt remains set

        setup_stage(8'h02, 1, 0, EP_IN1, 0);           // supported CLEAR_FEATURE
        requests = requests + 1;
        in0("CLEAR_FEATURE status", DATA1);
        if (r_n !== 0) fail("nonempty CLEAR_FEATURE status");
        bits(20);                                      // let the ACK window expire
        in0("CLEAR_FEATURE status retry", DATA1);
        if (r_n !== 0) fail("nonempty retried CLEAR_FEATURE status");
        send_ack;
        bits(2);
        model_effect(8'h02, 1, 0, EP_IN1);
        in0("IN after acknowledged CLEAR_FEATURE status", STALL);
        control(8'h82, 0, 0, EP_IN1, 2, -1);          // new SETUP succeeds with halt clear
    endtask

    task automatic check_in_ack;
        setup_stage(8'h80, 8'd8, 0, 0, 1);  // GET_CONFIGURATION
        for (int attempt = 0; attempt < 3; attempt++) begin
            in0($sformatf("GET_CONFIGURATION IN attempt %0d", attempt + 1), DATA1);
            checks = checks + 1;
            if (r_n !== 1 || rb[1] !== {7'd0, m_conf})
                fail("GET_CONFIGURATION returned the wrong length or configuration");
            if (attempt == 0) begin
                tb[0] = 8'hD2;
                tb[1] = 8'h5a;
                tn = 2;
                send;
            end else if (attempt == 1) begin
                tb[0] = {~NAK, NAK};  // Only ACK completes an IN transaction.
                tn = 1;
                send;
            end else send_ack;
            bits(2);
        end
        in0("GET_CONFIGURATION after valid ACK", STALL);
        out0("GET_CONFIGURATION status", DATA1, 0, ACK);
    endtask

    task automatic enumerate(input logic [6:0] a);
        control(8'h80, 6, 16'h0100, 0, 64, 1);
        control(8'h00, 5, a, 0, 0, -1);
        control(8'h80, 6, 16'h0100, 0, 18, -1);
        control(8'h80, 6, 16'h0200, 0, 9, -1);
        control(8'h80, 6, 16'h0200, 0, 255, -1);
        control(8'h00, 9, 1, 0, 0, -1);
    endtask
    task automatic rates(input integer o, input integer i, input integer lp);
        for (int e = 0; e < NEP; e++) begin
            o_rate[e] = o; i_rate[e] = i; i_lp[e] = lp;
        end
    endtask

    // ============================================================================================ tests
    integer sofs;
    initial sofs = 0;
    always @(posedge clk) if (!rst && sof === 1'b1) sofs = sofs + 1;

    task automatic frame_test(input logic [10:0] f, input integer damage);
        integer s;
        logic [10:0] f0;
        s = sofs; f0 = frame;
        token(SOF, f[6:0], f[10:7]);
        send_damaged(damage);
        bits(3);
        checks = checks + 1;
        if (sofs - s != (damage == 0 ? 1 : 0) || frame !== (damage == 0 ? f : f0)) fail($sformatf("SOF %h, damage %0d: %0d pulses, frame %h", f, damage, sofs - s, frame));
    endtask

    task automatic do_bus_reset(input integer clks);                     // SE0 for so many clocks
        time    t0;
        logic   up;
        up = 0;
        t0 = $time;
        drive(0, 0);
        fork
            #(clks*TC);
            while ($time - t0 < clks*TC) begin
                @(posedge clk);
                #1;
                if (bus_reset === 1'b1 && !up) begin
                    up = 1;
                    checks = checks + 1;
                    if ($time - t0 < RESET*TC || $time - t0 > (RESET + 9)*TC) fail($sformatf("bus_reset after %0d ps", $time - t0));
                end
                if (up && (bus_reset !== 1'b1 || ep_reset !== 1'b1)) fail("bus_reset or ep_reset falls during SE0");
            end
        join
        drive(1, 0);
        repeat (6) @(posedge clk);
        #1;
        checks = checks + 1;
        if (up != (clks > RESET + 5)) fail($sformatf("SE0 of %0d clocks: bus_reset %0d", clks, up));
        if (bus_reset !== 1'b0) fail("bus_reset does not end");
        if (up) begin
            m_reset;
            if (address !== 0 || configured !== 0 || frame !== 0 || out_valid !== 0) fail("state after a bus reset");
        end
    endtask

    // a SETUP while the data stage of another request is open: the new request counts; if its data are damaged, neither does
    task automatic interrupted;
        for (int k = 0; k < 6; k++) begin
            setup_stage(8'h80, 6, 16'h0200, 0, 255);
            for (int i = 0; i < k % 3; i++) begin
                in0("data stage to be interrupted", i % 2 == 0 ? DATA1 : DATA0);
                if (r_n != 8) fail("data stage to be interrupted: length");
                send_ack;
            end
            if (k >= 3) begin
                send_token(SETUP, m_addr, 0);
                bits(2);
                {hd[7], hd[6], hd[5], hd[4], hd[3], hd[2], hd[1], hd[0]} = 64'h0012_0000_0100_0680;
                data(DATA0, 8);
                expected = 1;
                send_damaged(1);
                answer;
                expect_pid(NONE, "damaged SETUP data");
                in0("IN after a damaged SETUP", STALL);
                out0("OUT after a damaged SETUP", DATA1, 0, STALL);
            end
            control(8'h80, k[0] ? 8 : 6, k[0] ? 0 : 16'h0301, 0, k[0] ? 1 : 24, -1);
        end
    endtask

    // a SETUP to an endpoint that is not a control endpoint gets no answer and leaves the open transfer of endpoint 0 alone
    task automatic setup_elsewhere(input logic [3:0] e);
        model_request(8'h80, 6, 16'h0100, 0, 18);
        setup_stage(8'h80, 6, 16'h0100, 0, 18);
        for (int k = 0; k < 3; k++) begin
            in0("data stage around a SETUP to another endpoint", k % 2 == 0 ? DATA1 : DATA0);
            checks = checks + 1;
            if (r_n != (k == 2 ? 2 : 8)) fail("data stage around a SETUP to another endpoint: length");
            else for (int i = 0; i < r_n; i++) if (rb[1+i] !== xd[8*k + i]) fail("data stage around a SETUP to another endpoint: bytes");
            send_ack;
            bits(2);
            if (k == 0) begin
                send_token(SETUP, m_addr, e);
                bits(2);
                {hd[7], hd[6], hd[5], hd[4], hd[3], hd[2], hd[1], hd[0]} = 64'h0001_0000_0000_0880;
                data(DATA0, 8);
                expected = 1;
                send;
                answer;
                expect_pid(NONE, "SETUP to a bulk endpoint");
            end
        end
        out0("status stage", DATA1, 0, ACK);
    endtask

    // SYNC and EOP with nothing between them, right behind a SOF packet: not a second SOF
    task automatic empty_packet;
        integer s;
        frame_test(11'h155, 0);
        s = sofs;
        tn = 0;
        send;
        bits(3);
        checks = checks + 1;
        if (sofs != s) fail("SOF seen in a packet without a PID");
    endtask

    // every bulk endpoint: halt and its end, with the toggle at DATA1 before; the other direction goes on
    task automatic halts;
        rates(128, 128, 12);
        for (int e = 1; e <= NEP; e++)
            for (int how = 0; how < 3; how++) begin                      // ended by CLEAR_FEATURE, SET_INTERFACE, SET_CONFIGURATION
                bits(60);
                while (!m_tin[e])  bulk_in(e, 1);
                while (!m_tout[e]) bulk_out(e, 9, 0, 0);
                control(8'h02, 1, 0, 128 + e, 0, -1);                    // not halted: the toggle starts again all the same
                control(8'h02, 1, 0, e, 0, -1);
                bits(60);
                bulk_in(e, 1);
                bulk_out(e, 9, 0, 0);
                control(8'h02, 3, 0, 128 + e, 0, -1);
                control(8'h82, 0, 0, 128 + e, 2, -1);
                control(8'h82, 0, 0, e, 2, -1);
                bulk_in(e, 1);
                bulk_out(e, 5, 0, 0);
                control(8'h02, 3, 0, e, 0, -1);
                control(8'h82, 0, 0, e, 2, -1);
                bulk_out(e, 5, 0, 0);
                bulk_out(e, 5, 1, 0);
                for (int k = 1; k <= NEP; k++) if (k != e) begin
                    bulk_in(k, 1);
                    bulk_out(k, 6, 0, 0);
                end
                if (how == 0) begin
                    control(8'h02, 1, 0, 128 + e, 0, -1);
                    bits(60);
                    bulk_in(e, 1);
                    bulk_out(e, 5, 0, 0);
                    control(8'h02, 1, 0, e, 0, -1);
                end else if (how == 1) control(8'h01, 11, 0, 0, 0, -1);
                else control(8'h00, 9, 1, 0, 0, -1);
                bits(60);
                bulk_in(e, 1);
                bulk_out(e, 5, 0, 0);
            end
    endtask

    // the ACK of the host w quarters of a bit time after the EOP of the data, or the data as long after a token: in time up to 16 bit times,
    // too late from a little above 18 on
    task automatic late(input integer w);
        rates(128, 128, 10);
        bits(60);
        send_token(IN, m_addr, 1);
        expected = 1;
        answer;
        expect_pid(m_tin[1] ? DATA1 : DATA0, "IN before a late ACK");
        #(t_dev + 64'(w)*TBIT/4 - $time - 1 - JIT);                       // send adds 1 + JIT
        send_ack;
        if (w <= 64) begin
            m_tin[1] = !m_tin[1];
            i_s[0] = i_s[0] + 1;
        end
        bulk_in(1, 1);
        send_token(OUT, m_addr, 1);
        #(t_eop + 64'(w)*TBIT/4 - $time - 1 - JIT);
        for (int i = 0; i < 5; i++) begin
            hd[i] = rnd(256);
            od[(o_w[0]%R)*64 + i] = hd[i];
        end
        ol[o_w[0]%R] = 5;
        data(m_tout[1] ? DATA1 : DATA0, 5);
        expected = 1;
        send;
        answer;
        expect_pid(w <= 64 ? ACK : NONE, "data late after the token");
        if (w <= 64) begin
            m_tout[1] = !m_tout[1];
            o_w[0] = o_w[0] + 1;
        end
        bulk_out(1, 7, 0, 0);
    endtask

    // a correct SOF packet inside another one that the receiver has given up must not be seen; the next one must
    task automatic framing;
        integer s;
        for (int k = 0; k < 9; k++) begin
            s = sofs;
            token(SOF, 7'(100 + k), 4'd5);
            if (k < 3) o_sync = k;                                       // SYNC too short, nothing else wrong
            else if (k < 6) begin                                        // the same, SYNC and SOF packet behind it
                for (int i = 2; i >= 0; i--) tb[i+1] = tb[i];
                tb[0] = 8'h80;
                tn = 4;
                o_sync = k - 3;
                if (k == 3) o_sync = 2;
                if (k == 4) o_sync = 1;
                if (k == 5) begin                                        // SYNC of 7 zeros, then a stuffing error
                    for (int i = 3; i >= 0; i--) tb[i+3] = tb[i];
                    tb[0] = 8'hC3; tb[1] = 8'hff; tb[2] = 8'h0f;
                    tn = 7;
                    o_sync = 7; o_stuff = 1;
                end
            end else if (k == 8) begin                                   // a stuffing error, SYNC and SOF packet directly behind it
                for (int i = 2; i >= 0; i--) tb[i+3] = tb[i];
                tb[0] = 8'hC3; tb[1] = 8'h0f; tb[2] = 8'h80;
                tn = 6;
                o_stuff = 1;
            end else begin                                               // the host stops inside a packet, without an EOP
                o_noeop = 1;
                tn = k - 5;
            end
            send;
            bits(k == 6 || k == 7 ? 16 : 3);
            checks = checks + 1;
            if (sofs != s) fail($sformatf("framing %0d: SOF seen", k));
            frame_test(11'(300 + k), 0);
        end
    endtask

    task automatic known_packets;                                        // recorded on real buses
        token(SETUP, 0, 0);
        if ({tb[0], tb[1], tb[2]} !== 24'h2D0010) fail("bench: SETUP token");
        token(SOF, 7'h01, 4'h0);
        if ({tb[0], tb[1], tb[2]} !== 24'hA501E8) fail($sformatf("bench: SOF 1 %h %h", tb[1], tb[2]));
        {hd[0], hd[1], hd[2], hd[3], hd[4], hd[5], hd[6], hd[7]} = 64'h8006000100004000;
        data(DATA0, 8);
        if ({tb[0], tb[9], tb[10]} !== 24'hC3DD94) fail($sformatf("bench: SETUP data %h %h", tb[9], tb[10]));
    endtask

    // packets that must leave no trace, between the packets of real transactions
    task automatic noise;
        integer s;
        logic [6:0] other;
        other = m_addr ^ 7'(1 << rnd(7));
        case (rnd(9))
            0: begin                                                     // a transaction of another device, with data and handshake
                send_token(OUT, other, 1);
                bits(2);
                hd[0] = rnd(256);
                data(rnd(2) == 0 ? DATA0 : DATA1, 1);
                send;
                bits(3);
                send_ack;
            end
            1: begin
                send_token(IN, other, 1);
                bits(3);
                data(rnd(2) == 0 ? DATA0 : DATA1, rnd(9));
                send;
                bits(2);
                send_ack;
            end
            2: begin
                token(rnd(2) == 0 ? IN : SETUP, m_addr, rnd(2));
                send_damaged(1 + rnd(6));
            end
            3: send_ack;
            4: begin
                data(m_tout[1] ? DATA1 : DATA0, 3);                      // data without a token
                send;
            end
            5: begin                                                     // OUT token, then something else than data, then data
                send_token(OUT, m_addr, 1);
                bits(2);
                if (rnd(2) == 0) send_ack;
                else begin
                    token(OUT, m_addr, 1);
                    send_damaged(1);
                end
                bits(2);
                data(m_tout[1] ? DATA1 : DATA0, 3);
                send;
            end
            8: begin                                                     // data PIDs of high-speed transfers
                send_token(OUT, m_addr, 1);
                bits(2);
                data(m_tout[1] ? 4'hF : 4'h7, 3);
                send;
            end
            6: begin                                                     // SETUP to a bulk endpoint, PRE, a reserved PID
                send_token(SETUP, m_addr, 1);
                bits(2);
                data(DATA0, 8);
                send;
                bits(2);
                tb[0] = rnd(2) == 0 ? 8'h3C : 8'hF0; tn = 1;
                send;
            end
            default: begin                                               // SETUP with a wrong toggle or length
                send_token(SETUP, m_addr, 0);
                bits(2);
                s = rnd(3);
                for (int i = 0; i < 9; i++) hd[i] = i == 0 ? 8'h00 : i == 1 ? 8'h09 : 8'h00;
                data(s == 0 ? DATA1 : DATA0, s == 1 ? 7 : s == 2 ? 9 : 8);
                send;
            end
        endcase
        bits(20);
    endtask

    task automatic options;                                              // shapes of a packet that must be accepted
        case (rnd(6))
            0: o_sync = 3 + rnd(4);
            1: o_drib = 1;
            2: o_se0 = TBIT + rnd(2*TBIT);
            default: ;
        endcase
    endtask

    task automatic traffic(input integer rounds);
        integer e, what;
        for (int i = 0; i < rounds; i++) begin
            step = step + 1;
            if (i % 40 == 0)
                for (int k = 0; k < NEP; k++) begin
                    o_rate[k] = rnd(4) == 0 ? 0 : rnd(3) == 0 ? 1 : 128;
                    i_rate[k] = rnd(4) == 0 ? 0 : rnd(3) == 0 ? 3 : 128;
                    i_lp[k]   = rnd(3) == 0 ? 2 : rnd(2) == 0 ? 30 : 300;
                end
            e = rnd(10) == 0 ? NEP + 1 + rnd(15 - NEP) : 1 + rnd(NEP);
            options;
            what = rnd(20);
            if ($test$plusargs("trace")) $display("[%0d] t=%0t step %0d kind %0d ep %0d tin %h tout %h options %0d %0d %0d", ID, $time, step, what, e, m_tin, m_tout, o_sync, o_drib, o_se0);
            case (what)
                0, 1, 2, 3, 4, 5, 6: bulk_in(e, rnd(100) >= lose);
                7, 8, 9, 10, 11, 12: bulk_out(e, rnd(5) == 0 ? 64 : rnd(3) == 0 ? rnd(4) : rnd(65), 0, 0);
                13: bulk_out(e, rnd(65), 1, 0);
                14: bulk_out(e, 2 + rnd(20), rnd(4) == 0, 1 + rnd(6));
                15: bulk_out(e, rnd(2) == 0 ? 65 + rnd(30) : 126 + rnd(66), 0, 0);
                16: frame_test(rnd(2048), rnd(3) == 0 ? 1 + rnd(6) : 0);
                17, 18: noise;
                default: random_request;
            endcase
            defaults;
            bits(rnd(3) == 0 ? 0 : rnd(30));
        end
    endtask

    // one clock of rst d clocks after the start of a sequence; then the device must behave like after power-up
    task automatic sweep(input integer kind, input integer d);
        integer a;
        rates(kind == 2 ? 0 : 128, 128, 6);
        step = step + 1;
        lose = 0;
        m_addr = 0;
        control(8'h00, 5, 16'h55, 0, 0, -1);
        control(8'h00, 9, 1, 0, 0, -1);
        frame_test(11'h2aa, 0);
        bits(20);
        bulk_in(1, 1);
        bulk_out(1, 3, 0, 0);
        control(8'h02, 3, 0, NEP, 0, -1);                                // halts
        control(8'h02, 3, 0, 128 + NEP, 0, -1);
        cut = 1;
        expected = 1;
        fork : both
            begin
                case (kind)
                    0: begin
                        send_token(SETUP, m_addr, 0);
                        bits(2);
                        {hd[7], hd[6], hd[5], hd[4], hd[3], hd[2], hd[1], hd[0]} = 64'h00ff_0000_0200_0680;
                        data(DATA0, 8);
                        send;
                        bits(30);
                        send_token(IN, m_addr, 0);
                        bits(120);
                    end
                    1: begin
                        send_token(IN, m_addr, 1);
                        bits(200);
                    end
                    3: begin                                             // SET_CONFIGURATION
                        send_token(SETUP, m_addr, 0);
                        bits(2);
                        {hd[7], hd[6], hd[5], hd[4], hd[3], hd[2], hd[1], hd[0]} = 64'h0000_0000_0001_0900;
                        data(DATA0, 8);
                        send;
                    end
                    4: send_token(SOF, 7'h33, 4'h2);
                    default: begin
                        send_token(OUT, m_addr, 1);
                        bits(2);
                        data(m_tout[1] ? DATA1 : DATA0, 10);
                        send;
                        bits(20);
                    end
                endcase
                bits(5000);                                              // until the reset
            end
            begin
                repeat (d) @(posedge clk);
                rst <= 1;
                @(posedge clk);
                rst <= 0;
                #1;
                m_reset;
            end
        join_any
        disable both;
        #1;
        hp = 1; hn <= #(SKEW + 1) 0;
        checks = checks + 1;
        @(negedge clk);
        if (address !== 0 || configured !== 0 || oe !== 0 || out_valid !== 0 || in_ready !== 0 || frame !== 0 || sof !== 0 ||
            ep_reset !== 0 || bus_reset !== 0 || suspended !== 0) fail("outputs after a reset");
        repeat (8) @(posedge clk);
        #1;
        if (d % 3 == 0) bits(20);
        cut = 0;
        expected = 0;
        defaults;
        rates(128, 128, 6);                                              // the packets behind the reset are read out
        if (d % 4 == 1) in0("IN after a reset", STALL);
        control(8'h00, 5, 16'h2a, 0, 0, -1);
        control(8'h00, 9, 1, 0, 0, -1);
        bulk_out(1, 4, 0, 0);
        bits(10);
        bulk_in(1, 1);
        bulk_out(NEP, 4, 0, 0);
        bulk_in(NEP, 1);
        checks = checks + 1;
        if (o_r[0] != o_w[0] || o_r[NEP-1] != o_w[NEP-1]) fail("a packet accepted after a reset did not appear");
        rst <= 1;
        @(posedge clk);
        rst <= 0;
        #1;
        m_reset;
    endtask

    task automatic pulse_rst;                                            // one clock, then the status outputs are low
        @(posedge clk);
        rst <= 1;
        @(posedge clk);
        rst <= 0;
        m_reset;
        @(negedge clk);
        checks = checks + 1;
        if (suspended !== 0 || bus_reset !== 0 || ep_reset !== 0) fail("status outputs after a reset");
    endtask

    // resets while the line is watched: the times for suspend and bus reset start again, and so does the search for a SYNC
    task automatic reset_line_state;
        logic early;
        early = 0;
        repeat (SUSPEND + 20) @(posedge clk);
        checks = checks + 1;
        if (suspended !== 1) fail("not suspended before the reset");
        pulse_rst;
        repeat (SUSPEND - 200) @(posedge clk);
        pulse_rst;
        repeat (SUSPEND - 20) begin
            @(negedge clk);
            if (suspended !== 0) early = 1;
        end
        checks = checks + 1;
        if (early) fail("time of J before a reset counts for suspend");
        repeat (40) @(posedge clk);
        checks = checks + 1;
        if (suspended !== 1) fail("not suspended after the reset");
        drive(0, 0);
        repeat (RESET + 20) @(posedge clk);
        checks = checks + 1;
        if (bus_reset !== 1) fail("no bus_reset before the reset");
        pulse_rst;
        repeat (RESET - 10) @(posedge clk);
        #1;
        checks = checks + 1;
        if (bus_reset !== 0) fail("time of SE0 before a reset counts for bus_reset");
        repeat (30) @(posedge clk);
        #1;
        checks = checks + 1;
        if (bus_reset !== 1) fail("no bus_reset after the reset");
        drive(1, 0);
        bits(20);
        tb[0] = 8'hA5; tn = 1;                                           // a SYNC of two zeros, then silence
        o_sync = 2; o_noeop = 1;
        send;
        pulse_rst;
        bits(2);
        frame_test(11'h2c1, 0);
    endtask

    time t0;
    initial begin
        errors = 0; checks = 0; finished = 0; seed = 11 + ID; step = 0; lose = 0; requests = 0; refused = 0;
        seen_ack = 0; seen_nak = 0; seen_stall = 0; seen_none = 0; seen_data = 0; seen_rep = 0;
        defaults;
        m_reset;
        known_packets;
        @(posedge clk);
        rst <= 0;
        #1;
        bits(3);
        bulk_in(1, 1);                                                   // not configured
        bulk_out(1, 5, 0, 0);
        in0("IN before the first SETUP", STALL);
        control(8'h00, 9, 1, 0, 0, -1);                                  // without an address: refused
        enumerate(7'h35);
        // every descriptor with every length from 0 to beyond its end
        for (int k = 0; k < 5; k++)
            for (int l = 0; l < 20; l++) control(8'h80, 6, k == 0 ? 16'h0100 : k == 1 ? 16'h0200 : 16'h0300 + (k - 2), 0, l, -1);
        for (int l = 20; l < 80; l += l == 23 || l == 24 || l == 31 ? 1 : 7) control(8'h80, 6, 16'h0200, 0, l, -1);
        control(8'h80, 6, 16'h0301, 0, 24, -1);                          // exactly as long as the string: no empty packet
        control(8'h80, 6, 16'h0301, 0, 25, -1);                          // one longer: an empty packet ends the stage
        control(8'h80, 6, 16'h0301, 0, 16'h0118, -1);                    // the high byte of wLength counts
        for (int w = 10; w < 63; w += 3) late(w);
        late(63); late(64); late(73); late(74); late(80); late(120);
        framing;
        halts;
        interrupted;
        setup_elsewhere(1);
        setup_elsewhere(15);
        empty_packet;
        lose = 25;
        step = 1000;
        traffic(ROUNDS / 2);
        do_bus_reset(RESET - 20);                                               // too short
        lose = 0;
        rates(128, 128, 20);
        bits(10);
        bulk_in(1, 1);
        bulk_out(1, 64, 0, 0);
        frame_test(11'h7ff, 0);
        do_bus_reset(RESET - 2);
        control(8'h02, 3, 0, 1, 0, -1);                                  // a halt that the bus reset must end
        do_bus_reset(RESET + 6);
        enumerate(7'h7f);
        bulk_out(1, 64, 0, 0);
        do_bus_reset(1000);
        bits(3);
        enumerate(7'h01);
        lose = 25;
        traffic(ROUNDS - ROUNDS / 2);
        // one beat per packet, one in eight without a byte, until an empty packet has been read
        lose = 0;
        rates(128, 128, 1);
        for (int k = 0; k < 100 && zero_in == 0; k++) begin
            bits(10);
            bulk_in(1, 1);
        end
        // reading out: everything that was accepted appears, everything that was sent in arrives
        lose = 0;
        control(8'h01, 11, 0, 0, 0, -1);
        rates(128, 0, 20);
        bits(1000);
        for (int e = 1; e <= NEP; e++) begin
            while (i_c[e-1] != i_s[e-1]) bulk_in(e, 1);
            bulk_in(e, 1);
            checks = checks + 1;
            if (r_pid !== NAK) fail("no NAK from an empty endpoint");
            if (o_r[e-1] != o_w[e-1]) fail("an accepted packet did not appear");
        end
        // suspend
        frame_test(11'h123, 0);
        t0 = $time;
        #(64'(SUSPEND - 20)*TC);
        if (suspended !== 1'b0) fail("suspended too early");
        #(40*TC);
        checks = checks + 1;
        if (suspended !== 1'b1) fail("not suspended");
        @(negedge clk);
        hp = 0; hn = 1;                                                  // resume: K, then a low-speed EOP
        repeat (3) @(posedge clk);                                       // two pad samples, then the registered status
        #1;
        checks = checks + 1;
        if (suspended !== 1'b0) fail($sformatf("suspended=%b at the third sampled K edge", suspended));
        #(6*TC);
        if (suspended !== 1'b0) fail("suspended during resume");
        #(1000*TC);
        hp = 0; hn = 0;
        #(16*TBIT);
        hp = 1; hn = 0;
        bits(5);
        frame_test(11'h124, 0);
        // GET_CONFIGURATION sends SETUP, IN and OUT tokens between SOFs.
        begin : frame_during_control
            bit transfer_done;
            transfer_done = 0;
            fork
                begin
                    control(8'h80, 8, 0, 0, 1, -1);
                    transfer_done = 1;
                end
                begin
                    wait (transfer_done || frame !== 11'h124 || sof !== 1'b0);
                    checks = checks + 1;
                    if (frame !== 11'h124 || sof !== 1'b0)
                        fail($sformatf("GET_CONFIGURATION: frame %h, expected 124, sof %b", frame, sof));
                end
            join
        end
        if (SWEEP != 0) begin
            rst <= 1;
            @(posedge clk);
            rst <= 0;
            #1;
            m_reset;
            for (int d = 1; d < 1750; d += SWEEP) sweep(0, d);
            for (int d = 1; d < 900; d += SWEEP) sweep(1, d);
            for (int d = 1; d < 1000; d += SWEEP) sweep(2, d);
            // every clock around the end of the packet
            for (int d = SWEEP > 3 ? 532 : 520; d < (SWEEP > 3 ? 545 : 580); d++) sweep(3, d);
            for (int d = SWEEP > 3 ? 127 : 120; d < (SWEEP > 3 ? 140 : 160); d++) sweep(4, d);
            reset_line_state;
        end
        // every bit of wIndex counts for the endpoint of a request
        if (SWEEP != 0) enumerate(7'h2b);
        for (int b = 0; b < 16; b++) begin
            control(8'h82, 0, 0, 16'd1 ^ (16'd1 << b), 2, -1);
            control(8'h02, 1, 0, 16'd1 ^ (16'd1 << b), 0, -1);
        end
        if (ID == 0) begin
            addressed_requests;
            endpoint_feature_requests;
        end
        // A frame number can look exactly like an endpoint-zero OUT token's address field.
        // The following data packet has no OUT token and must receive no handshake.
        frame_test({4'd0, m_addr}, 0);
        data(DATA1, 0);
        expected = 1;
        send;
        answer;
        expect_pid(NONE, "data following SOF with matching address");
        check_in_ack;
        if (seen_ack == 0 || seen_nak == 0 || seen_stall == 0 || seen_none == 0 || seen_data == 0 || seen_rep == 0 || refused == 0 || zero_out == 0 || zero_in == 0)
            fail("a kind of answer never occurred");
        $display("[%0d] NEP=%0d: checks=%0d errors=%0d OUT acked=%0d IN data=%0d NAK=%0d STALL=%0d silent=%0d repeated=%0d empty out/in=%0d/%0d requests=%0d refused=%0d SOF=%0d t=%0t",
                 ID, NEP, checks, errors, seen_ack, seen_data, seen_nak, seen_stall, seen_none, seen_rep, zero_out, zero_in, requests, refused, sofs, $time);
        finished = 1;
    end
endmodule

module tb_usb_fs_device #(parameter bit EXTENDED = 0);
    localparam int N = 5;
    logic   [N-1:0] done;
    integer errors [N];
    integer checks [N];
    // SUSPEND is the real 3 ms in environment 0 only
    usb_env #(.ID(0), .ROUNDS(EXTENDED ? 1500 : 300)) e0 (.finished(done[0]), .errors(errors[0]), .checks(checks[0]));
    usb_env #(.ID(2), .NEP(4), .TBIT(83541), .JIT(8000), .ROUNDS(EXTENDED ? 1500 : 200), .SUSPEND(3000), .VID(16'hA5C3), .PID(16'h7E81)) e2 (.finished(done[2]), .errors(errors[2]), .checks(checks[2]));
    usb_env #(.ID(4), .SWEEP(EXTENDED ? 3 : 100), .ROUNDS(100), .SUSPEND(3000)) e4 (.finished(done[4]), .errors(errors[4]), .checks(checks[4]));
    if (EXTENDED) begin : g_ext
        usb_env #(.ID(1), .NEP(1), .TBIT(83125), .JIT(8000), .ROUNDS(800), .SUSPEND(3000)) e1 (.finished(done[1]), .errors(errors[1]), .checks(checks[1]));
        usb_env #(.ID(3), .NEP(3), .SKEW(9000), .ROUNDS(800), .SUSPEND(3000), .RESET(200)) e3 (.finished(done[3]), .errors(errors[3]), .checks(checks[3]));
    end else begin : g_none
        assign done[1] = 1; assign errors[1] = 0; assign checks[1] = 0;
        assign done[3] = 1; assign errors[3] = 0; assign checks[3] = 0;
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
        #(64'd600000000000);                                              // 0.6 s, twice the run
        $display("FAIL: timeout");
        $finish;
    end
endmodule
