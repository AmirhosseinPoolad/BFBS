// USB 2.0 full-speed (12 Mb/s) device: serial interface engine, control endpoint 0 with the standard requests, and NEP pairs of
// bulk endpoints with byte streams on the user side. One clock of 48 MHz, four samples per bit.
//
//   D+/D- -> receiver -> packet check -> transactions <-> endpoint 0 (requests, descriptor ROM)
//         <- transmitter <-------------------+        <-> bulk OUT 1..NEP -> out streams
//                                                     <-> bulk IN  1..NEP <- in streams
//
// Line: dp_i/dn_i come from the receivers of the pads (any phase, two flip-flops inside), dp_o/dn_o are valid while oe = 1. The pull-up
//   on D+ is outside. Each edge sets the phase of the bit clock. SYNC is recognised from its last four bits. Stuffing errors, a wrong PID check, CRC5 or
//   CRC16 make the device ignore a packet; one extra (dribble) bit before the EOP is allowed. Answers start 2 to 6.5 bit times
//   after the EOP of the host. After its own data the device waits 16 to 18 bit times for the ACK, after an OUT or SETUP token as long for the data.
// Bus states: bus_reset is high while SE0 lasts longer than 2.5 us (RESET_CLKS); it clears address, configuration, endpoints and frame number.
//   suspended rises after SUSPEND_CLKS clocks of J (3 ms) and falls with the next activity. There is no remote wakeup.
//   sof pulses with every valid start-of-frame packet, frame holds its number.
// Endpoint 0: packets of 8 bytes. Requests: GET_STATUS, CLEAR_FEATURE and SET_FEATURE (halt of a bulk endpoint), SET_ADDRESS, GET_DESCRIPTOR
//   (device, configuration 0, strings 0 to 2), GET_CONFIGURATION, SET_CONFIGURATION (0, 1), GET_INTERFACE, SET_INTERFACE (0, 0). All
//   others, class and vendor requests, and host-to-device requests with data are answered with STALL until the next SETUP, and so
//   is anything outside a transfer. Fields that the standard fixes for a request (wValue, wIndex, wLength) are only
//   checked where they select something. The packet of an OUT status stage is accepted whatever it holds. A SETUP to any other
//   endpoint gets no answer and does not disturb the transfer under way.
// Bulk endpoints: 64 bytes, two buffers per endpoint and direction, active while configured = 1. CLEAR_FEATURE(halt) sets the data toggle to
//   DATA0 and keeps the buffers; SET_INTERFACE does so for all endpoints and ends every halt; SET_CONFIGURATION also empties them.
//   ep_reset is high for one clock then, and during bus_reset: packets not yet read or sent are lost, in_ready is low and streams start afresh.
// Streams: valid/ready, one bit or byte lane per endpoint, endpoint k + 1 at index k. A beat with keep = 0 carries no byte.
//   out: one packet of the host per last; an empty packet is one beat with keep = 0 and last = 1. Outputs hold while stalled (ep_reset excepted).
//   in:  last ends a packet, the 64th byte does so by itself. A beat with keep = 0 and last = 1 ends a packet without a further byte, or gives
//        an empty packet if there is no byte since the last one; the user sends it after a transfer whose length is a multiple of 64.
//
// Memories (clocked read): descriptor ROM, 128 bytes per bulk endpoint and direction.
// Parameters: NEP 1..4, VID, PID, RESET_CLKS (above 70: the SE0 that ends a resume is 64 clocks long) and SUSPEND_CLKS in clocks.

// ---------------------------------------------------------------------------------------------------------------- receiver

module usb_rx (
    input  logic       clk, rst,
    input  logic       dp, dn,
    input  logic       off,                                              // the device is driving the line
    output logic       se0,                                              // line, after synchronisation
    output logic       busy,                                             // a packet or its SYNC is coming in
    output logic       v,                                                // a byte
    output logic [7:0] d,
    output logic       eop, ok                                           // end of a packet; ok: complete, no stuffing error
);
    logic [1:0] s0, s1, s2, phase;
    logic       last, in_pkt, armed;
    logic [1:0] zeros;                                                   // of SYNC, up to 3
    logic [2:0] ones, cnt;
    logic [7:0] sh;
    wire        changed = s1 != s2;
    wire        sample  = phase == 2'd2 && !changed;
    wire        b       = s1[1] == last;                                 // NRZI: no change is a 1
    assign se0  = s1 == 2'b00;
    assign busy = in_pkt || zeros != 0;
    always_ff @(posedge clk) begin
        s0    <= {dp, dn};
        s1    <= s0;
        s2    <= s1;
        phase <= changed ? 2'd1 : phase + 2'd1;
        v     <= 1'b0;
        eop   <= 1'b0;
        if (sample) begin
            if (se0) begin
                eop    <= in_pkt;
                ok     <= cnt <= 3'd1;
                in_pkt <= 1'b0;
                armed  <= 1'b1;
                zeros  <= '0; ones <= '0;
                last   <= 1'b1;
            end else begin
                last <= s1[1];
                if (!in_pkt) begin
                    ones <= !b ? '0 : ones == 3'd7 ? 3'd7 : ones + 1'b1;
                    if (!b) begin
                        if (zeros != 2'd3 && armed) zeros <= zeros + 1'b1;
                    end else begin
                        zeros <= '0;
                        if (zeros == 2'd3) begin
                            in_pkt <= 1'b1;
                            ones   <= 3'd1;                              // the last bit of SYNC counts for the stuffing
                            cnt    <= '0;
                        end else if (zeros != 0) armed <= 1'b0;          // not a SYNC: wait for the end of what follows
                        else if (ones == 3'd7) armed <= 1'b1;
                    end
                end else if (ones == 3'd6) begin
                    ones <= '0;
                    if (b) begin                                         // seven ones
                        eop    <= 1'b1;
                        ok     <= 1'b0;
                        in_pkt <= 1'b0;
                        armed  <= 1'b0;
                    end
                end else begin
                    ones <= b ? ones + 1'b1 : '0;
                    sh   <= {b, sh[7:1]};
                    cnt  <= cnt + 1'b1;
                    if (cnt == 3'd7) begin
                        v <= 1'b1;
                        d <= {b, sh[7:1]};
                    end
                end
            end
        end
        if (rst || off) begin
            in_pkt <= 1'b0; armed <= 1'b1; zeros <= '0; ones <= '0; last <= 1'b1; v <= 1'b0; eop <= 1'b0;
        end
        if (rst) begin
            s0 <= 2'b10; s1 <= 2'b10; s2 <= 2'b10; phase <= '0;
        end
    end
endmodule

// ------------------------------------------------------------------------------------------------------------- transmitter

module usb_tx (
    input  logic       clk, rst,
    input  logic       start,
    input  logic [3:0] pid,
    input  logic       has_data,                                         // PID, bytes while d_avail, CRC16; otherwise the PID alone
    input  logic       d_avail,
    input  logic [7:0] d,
    output logic       d_next,                                           // d has been taken; the next one may come two clocks later
    output logic       active,
    output logic       dp, dn, oe
);
    typedef enum logic [2:0] {T_IDLE, T_SYNC, T_PID, T_DATA, T_CRC1, T_CRC2, T_EOP} tx_t;
    tx_t         st;
    logic [1:0]  div;
    logic [2:0]  cnt, ones;
    logic [7:0]  sh;
    logic [15:0] crc, crc_n;
    logic        data_q;
    wire         tick     = st != T_IDLE && div == 2'd0;
    wire         stuff    = ones == 3'd6;
    wire         byte_end = tick && !stuff && cnt == 3'd7;
    assign active = st != T_IDLE;
    assign crc_n  = {1'b0, crc[15:1]} ^ (crc[0] ^ sh[0] ? 16'hA001 : 16'h0000);
    assign d_next = byte_end && d_avail && ((st == T_PID && data_q) || st == T_DATA);
    always_ff @(posedge clk) begin
        div <= div + 1'b1;
        if (st == T_IDLE) begin
            if (start) begin
                st     <= T_SYNC;
                div    <= '0; cnt <= '0; ones <= '0;
                sh     <= 8'h80;
                crc    <= '1;
                data_q <= has_data;
            end
        end else if (tick) begin
            if (stuff) begin
                ones     <= '0;
                {dp, dn} <= {dn, dp};
            end else if (st == T_EOP) begin
                cnt      <= cnt + 1'b1;
                ones     <= '0;
                {dp, dn} <= cnt < 3'd2 ? 2'b00 : 2'b10;
                if (cnt == 3'd3) begin
                    oe <= 1'b0;
                    st <= T_IDLE;
                end
            end else begin
                oe   <= 1'b1;
                if (!sh[0]) {dp, dn} <= {dn, dp};
                ones <= sh[0] ? ones + 1'b1 : '0;
                cnt  <= cnt + 1'b1;
                sh   <= {1'b0, sh[7:1]};
                if (st == T_DATA) crc <= crc_n;
                if (cnt == 3'd7) begin
                    case (st)
                        T_SYNC: begin
                            st <= T_PID;
                            sh <= {~pid, pid};
                        end
                        T_PID: begin
                            st <= !data_q ? T_EOP : d_avail ? T_DATA : T_CRC1;
                            sh <= d_avail ? d : ~crc[7:0];
                        end
                        T_DATA: if (d_avail) sh <= d;
                        else begin
                            st <= T_CRC1;
                            sh <= ~crc_n[7:0];
                        end
                        T_CRC1: begin
                            st <= T_CRC2;
                            sh <= ~crc[15:8];
                        end
                        default: st <= T_EOP;
                    endcase
                end
            end
        end
        if (rst) begin
            st <= T_IDLE; oe <= 1'b0; dp <= 1'b1; dn <= 1'b0;
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------------------- bulk endpoints

// Host to device. A packet is written while it arrives and counts only after `accept`.
module usb_ep_out (
    input  logic       clk, rst,
    input  logic       we,
    input  logic [5:0] wa,
    input  logic [7:0] wd,
    input  logic       accept,
    input  logic [6:0] accept_len,
    input  logic       tog_clr,
    output logic       tog, room,
    output logic       out_valid, out_last, out_keep,
    output logic [7:0] out_data,
    input  logic       out_ready
);
    logic [7:0]      mem [128];
    logic [1:0][6:0] len;
    logic [1:0]      full;
    logic            wb, rb;
    logic [5:0]      rp;
    wire             load = full[rb] && (!out_valid || out_ready);
    wire             fin  = len[rb] <= {1'b0, rp} + 7'd1;
    assign room = !full[wb];
    always_ff @(posedge clk) begin
        if (we) mem[{wb, wa}] <= wd;
        if (load) out_data <= mem[{rb, rp}];
        if (load) begin
            out_valid <= 1'b1;
            out_last  <= fin;
            out_keep  <= len[rb] != 0;
            rp        <= fin ? '0 : rp + 1'b1;
            if (fin) begin
                full[rb] <= 1'b0;
                rb       <= !rb;
            end
        end else if (out_ready) out_valid <= 1'b0;
        if (accept) begin
            len[wb]  <= accept_len;
            full[wb] <= 1'b1;
            wb       <= !wb;
            tog      <= !tog;
        end
        if (tog_clr) tog <= 1'b0;
        if (rst) begin
            full <= '0; wb <= 1'b0; rb <= 1'b0; rp <= '0; tog <= 1'b0; out_valid <= 1'b0;
        end
    end
endmodule

// Device to host. The packet at the head stays until `ack`.
module usb_ep_in (
    input  logic       clk, rst,
    input  logic       in_valid, in_last, in_keep,
    input  logic [7:0] in_data,
    output logic       in_ready,
    input  logic       rewind,                                           // before every packet
    input  logic       next,
    output logic       d_avail,
    output logic [7:0] d,
    input  logic       ack,
    input  logic       tog_clr,
    output logic       tog, have
);
    logic [7:0]      mem [128];
    logic [1:0][6:0] len;
    logic [1:0]      full;
    logic            wb, rb;
    logic [5:0]      wp;
    logic [6:0]      rp;
    wire             take = in_valid && in_ready;
    assign in_ready = !full[wb] && !rst;
    assign have     = full[rb];
    assign d_avail  = rp != len[rb];
    always_ff @(posedge clk) begin
        if (take && in_keep) mem[{wb, wp}] <= in_data;
        d <= mem[{rb, rp[5:0]}];
        if (take) begin
            if (in_last || (in_keep && wp == 6'd63)) begin
                len[wb]  <= {1'b0, wp} + 7'(in_keep);
                full[wb] <= 1'b1;
                wb       <= !wb;
                wp       <= '0;
            end else if (in_keep) wp <= wp + 1'b1;
        end
        if (rewind)    rp <= '0;
        else if (next) rp <= rp + 1'b1;
        if (ack) begin
            full[rb] <= 1'b0;
            rb       <= !rb;
            tog      <= !tog;
        end
        if (tog_clr) tog <= 1'b0;
        if (rst) begin
            full <= '0; wb <= 1'b0; rb <= 1'b0; wp <= '0; tog <= 1'b0;
        end
    end
endmodule

// -------------------------------------------------------------------------------------------------------------- endpoint 0

module usb_ep0 #(parameter int NEP = 2, parameter logic [15:0] VID = 16'h1209, parameter logic [15:0] PID = 16'h0001) (
    input  logic         clk, rst,
    input  logic         setup_tok,                                      // a SETUP token: what was under way is over
    input  logic         sv,                                             // bytes of the SETUP packet
    input  logic [2:0]   sa,
    input  logic [7:0]   sd,
    input  logic         setup_ok,
    input  logic         rewind, next,
    output logic         d_avail,
    output logic [7:0]   d,
    input  logic         ack,                                            // of a packet to the host
    input  logic         out_ok,                                         // a valid packet from the host
    output logic         tog,
    output logic         in_stall, out_stall,
    output logic [6:0]   address,
    output logic         configured,
    output logic         flush,                                          // SET_CONFIGURATION
    output logic [NEP:1] halt_in, halt_out, tclr_in, tclr_out
);
    // ---- descriptors
    localparam int CFG_LEN = 18 + 14*NEP;
    localparam int S1_N = 11, S2_N = 13;                                 // characters
    localparam logic [8*S1_N-1:0] S1 = "Loop Bridge";
    localparam logic [8*S2_N-1:0] S2 = "USB FS device";
    localparam int A_CFG = 18, A_S0 = A_CFG + CFG_LEN, A_S1 = A_S0 + 4, A_S2 = A_S1 + 2 + 2*S1_N, ROM_N = A_S2 + 2 + 2*S2_N;
    function automatic logic [7:0] rom_byte(input int a);
        logic [18*8-1:0] dev, cfg;
        logic [7*8-1:0]  ep;
        int              k;
        dev = {8'd18, 8'd1, 16'h0002, 8'd0, 8'd0, 8'd0, 8'd8, VID[7:0], VID[15:8], PID[7:0], PID[15:8], 16'h0001, 8'd1, 8'd2, 8'd0, 8'd1};
        cfg = {8'd9, 8'd2, 8'(CFG_LEN), 8'd0, 8'd1, 8'd1, 8'd0, 8'h80, 8'd50, 8'd9, 8'd4, 8'd0, 8'd0, 8'(2*NEP), 8'hff, 8'd0, 8'd0, 8'd0};
        rom_byte = 8'd0;
        if (a < 18) rom_byte = dev[8*(17 - a) +: 8];
        else if (a < 36) rom_byte = cfg[8*(35 - a) +: 8];
        else if (a < A_S0) begin                                         // OUT 1, IN 1, OUT 2, IN 2 ...
            k  = (a - 36) / 7;
            ep = {8'd7, 8'd5, 8'((k & 1)*128 + k/2 + 1), 8'd2, 8'd64, 8'd0, 8'd0};
            rom_byte = ep[8*(6 - (a - 36) % 7) +: 8];
        end else if (a < A_S1) rom_byte = a == A_S0 ? 8'd4 : a == A_S0 + 1 ? 8'd3 : a == A_S0 + 2 ? 8'h09 : 8'h04;
        else if (a < A_S2) begin
            k = a - A_S1;
            rom_byte = k == 0 ? 8'(2 + 2*S1_N) : k == 1 ? 8'd3 : (k & 1) != 0 ? 8'd0 : S1[8*(S1_N - k/2) +: 8];
        end else if (a < ROM_N) begin
            k = a - A_S2;
            rom_byte = k == 0 ? 8'(2 + 2*S2_N) : k == 1 ? 8'd3 : (k & 1) != 0 ? 8'd0 : S2[8*(S2_N - k/2) +: 8];
        end
    endfunction
    logic [7:0] rom [256];
    initial for (int i = 0; i < 256; i++) rom[i] = rom_byte(i);

    // ---- request
    typedef enum logic [1:0] {C_STALL, C_DATA, C_SOUT, C_SIN} ctl_t;     // nothing or refused; data, status to and from the host
    ctl_t        st;
    logic [7:0]  rt, rq;
    logic [15:0] value, index, length;
    logic        dec;                                                    // the request is complete
    logic        ep_ok, good, from_rom;
    logic [7:0]  base, size;
    logic [15:0] word;                                                   // short answers
    wire  [3:0]  en    = index[3:0];
    wire         ep_nz = configured && en != 0 && 32'(en) <= NEP;
    logic        halted;
    always_comb begin
        halted = 1'b0;
        for (int i = 1; i <= NEP; i++) if (32'(en) == i) halted = index[7] ? halt_in[i] : halt_out[i];
        ep_ok    = index[15:8] == 0 && index[6:4] == 0 && (en == 0 || ep_nz);
        good     = 1'b0;
        from_rom = 1'b0;
        base     = '0;
        size     = 8'd2;
        word     = '0;
        case ({rt, rq})
            {8'h80, 8'd0}:  good = 1'b1;
            {8'h81, 8'd0}:  good = configured && index == 0;
            {8'h82, 8'd0}: begin
                good = ep_ok;
                word = {15'd0, halted};
            end
            {8'h02, 8'd1}, {8'h02, 8'd3}: good = ep_ok && ep_nz && value == 0;
            {8'h00, 8'd5}:  good = !configured && value < 16'd128;
            {8'h80, 8'd6}: begin
                from_rom = 1'b1;
                good     = 1'b1;
                case (value)
                    16'h0100: size = 8'd18;
                    16'h0200: begin
                        base = 8'(A_CFG);
                        size = 8'(CFG_LEN);
                    end
                    16'h0300: begin
                        base = 8'(A_S0);
                        size = 8'd4;
                    end
                    16'h0301: begin
                        base = 8'(A_S1);
                        size = 8'(2 + 2*S1_N);
                    end
                    16'h0302: begin
                        base = 8'(A_S2);
                        size = 8'(2 + 2*S2_N);
                    end
                    default: good = 1'b0;
                endcase
            end
            {8'h80, 8'd8}: begin
                good = 1'b1;
                size = 8'd1;
                word = {15'd0, configured};
            end
            {8'h00, 8'd9}:  good = address != 0 && value < 16'd2;
            {8'h81, 8'd10}: begin
                good = configured && index == 0;
                size = 8'd1;
            end
            {8'h01, 8'd11}: good = configured && index == 0 && value == 0;
            default: ;
        endcase
        if (!rt[7] && length != 0) good = 1'b0;
    end

    // ---- transfer
    logic [7:0]  ptr, left;                                              // of the packet at the head
    logic [3:0]  o;                                                      // bytes of it sent
    logic        rom_q, more;                                            // more: another packet follows, perhaps an empty one
    logic        exact;                                                  // the answer is as long as the host allows: no empty packet
    logic [7:0]  rom_d, word_d;
    logic [15:0] word_q;
    wire  [3:0]  n = left > 8'd8 ? 4'd8 : left[3:0];
    assign d_avail   = st == C_DATA && o != n;
    assign d         = rom_q ? rom_d : word_d;
    assign in_stall  = !(st == C_SIN || (st == C_DATA && more));
    assign out_stall = !(st == C_DATA || st == C_SOUT);
    always_ff @(posedge clk) begin
        rom_d    <= rom[ptr + 8'(o)];
        word_d   <= o[0] ? word_q[15:8] : word_q[7:0];
        dec      <= setup_ok;
        flush    <= 1'b0;
        tclr_in  <= '0;
        tclr_out <= '0;
        if (sv)
            case (sa)
                3'd0: rt            <= sd;
                3'd1: rq            <= sd;
                3'd2: value[7:0]    <= sd;
                3'd3: value[15:8]   <= sd;
                3'd4: index[7:0]    <= sd;
                3'd5: index[15:8]   <= sd;
                3'd6: length[7:0]   <= sd;
                default: length[15:8] <= sd;
            endcase
        if (rewind)    o <= '0;
        else if (next) o <= o + 1'b1;
        if (ack) begin
            tog <= !tog;
            if (st == C_SIN) begin
                st <= C_STALL;
                if (rq == 8'd5) address <= value[6:0];
            end else begin
                ptr  <= ptr + 8'(n);
                left <= left - 8'(n);
                more <= n == 4'd8 && !(left == 8'd8 && exact);
            end
        end
        if (out_ok && st == C_DATA) st <= C_SOUT;
        if (setup_tok) st <= C_STALL;
        if (dec) begin
            tog    <= 1'b1;
            ptr    <= base;
            left   <= {8'd0, size} < length ? size : length[7:0];
            exact  <= {8'd0, size} >= length;
            rom_q  <= from_rom;
            word_q <= word;
            more   <= 1'b1;
            st     <= !good ? C_STALL : rt[7] && length != 0 ? C_DATA : C_SIN;
            if (good && !rt[7])
                case (rq)
                    8'd1, 8'd3:
                        for (int i = 1; i <= NEP; i++)
                            if (32'(en) == i) begin
                                if (index[7]) begin
                                    halt_in[i] <= rq[1];
                                    tclr_in[i] <= !rq[1];
                                end else begin
                                    halt_out[i] <= rq[1];
                                    tclr_out[i] <= !rq[1];
                                end
                            end
                    8'd9: begin
                        configured <= value[0];
                        flush      <= 1'b1;
                        halt_in    <= '0; halt_out <= '0;
                    end
                    8'd11: begin
                        tclr_in <= '1; tclr_out <= '1;
                        halt_in <= '0; halt_out <= '0;
                    end
                    default: ;
                endcase
        end
        if (rst) begin
            st <= C_STALL; dec <= 1'b0; address <= '0; configured <= 1'b0; flush <= 1'b0; halt_in <= '0; halt_out <= '0; tclr_in <= '0; tclr_out <= '0;
        end
    end
endmodule

// --------------------------------------------------------------------------------------------------------------------- top

module usb_fs_device #(
    parameter int          NEP          = 2,
    parameter logic [15:0] VID          = 16'h1209,
    parameter logic [15:0] PID          = 16'h0001,
    parameter int          RESET_CLKS   = 120,
    parameter int          SUSPEND_CLKS = 144000
) (
    input  logic                clk, rst,
    input  logic                dp_i, dn_i,
    output logic                dp_o, dn_o, oe,
    output logic                bus_reset, suspended, configured, ep_reset,
    output logic [6:0]          address,
    output logic                sof,
    output logic [10:0]         frame,
    output logic [NEP-1:0]      out_valid, out_last, out_keep,
    output logic [NEP-1:0][7:0] out_data,
    input  logic [NEP-1:0]      out_ready,
    input  logic [NEP-1:0]      in_valid, in_last, in_keep,
    input  logic [NEP-1:0][7:0] in_data,
    output logic [NEP-1:0]      in_ready
);
    localparam logic [3:0] P_OUT = 4'h1, P_IN = 4'h9, P_SOF = 4'h5, P_SETUP = 4'hD, P_DATA0 = 4'h3, P_DATA1 = 4'hB, P_ACK = 4'h2, P_NAK = 4'hA, P_STALL = 4'hE;
    localparam int WAIT = 74;                                            // with the delays of the receiver 17 to 18 bit times after the EOP

    logic       rsti;                                                    // reset or bus reset
    logic       se0, rx_busy, rv, eop, rx_ok, tx_active;
    logic [7:0] rd;
    usb_rx u_rx (.clk, .rst(rsti), .dp(dp_i), .dn(dn_i), .off(tx_active || oe), .se0, .busy(rx_busy), .v(rv), .d(rd), .eop, .ok(rx_ok));

    // ---- bus state
    localparam int RW = $clog2(RESET_CLKS + 1), SW = $clog2(SUSPEND_CLKS + 1);
    logic [RW-1:0] rcnt;
    logic [SW-1:0] scnt;
    logic          s0p, s0n, s1p, s1n;                                   // own synchroniser: the receiver is held in reset by bus_reset
    wire           z = !s1p && !s1n, j = s1p && !s1n;
    assign rsti = rst || bus_reset;
    always_ff @(posedge clk) begin
        {s0p, s0n} <= {dp_i, dn_i};
        {s1p, s1n} <= {s0p, s0n};
        if (!z) rcnt <= '0;
        else if (rcnt != RW'(RESET_CLKS)) rcnt <= rcnt + 1'b1;
        bus_reset <= z && rcnt == RW'(RESET_CLKS);
        if (!j) scnt <= '0;
        else if (scnt != SW'(SUSPEND_CLKS)) scnt <= scnt + 1'b1;
        suspended <= j && scnt == SW'(SUSPEND_CLKS);
        if (rst) begin
            s0p <= 1'b1; s0n <= 1'b0; s1p <= 1'b1; s1n <= 1'b0; rcnt <= '0; scnt <= '0; bus_reset <= 1'b0; suspended <= 1'b0;
        end
    end

    // ---- packets: PID, up to 127 bytes behind it, both checks
    logic        have_pid, pid_ok;
    logic [3:0]  pid;
    logic [6:0]  n;                                                      // bytes behind the PID
    logic [4:0]  c5;
    logic [15:0] c16;
    logic [10:0] tok;
    function automatic logic [15:0] crc16(input logic [15:0] c, input logic [7:0] x);
        crc16 = c;
        for (int i = 0; i < 8; i++) crc16 = {1'b0, crc16[15:1]} ^ (crc16[0] ^ x[i] ? 16'hA001 : 16'h0000);
    endfunction
    function automatic logic [4:0] crc5(input logic [4:0] c, input logic [7:0] x);
        crc5 = c;
        for (int i = 0; i < 8; i++) crc5 = {1'b0, crc5[4:1]} ^ (crc5[0] ^ x[i] ? 5'h14 : 5'h00);
    endfunction
    wire good_tok  = eop && rx_ok && pid_ok && pid[1:0] == 2'b01 && n == 7'd2 && c5 == 5'h06;
    wire good_data = eop && rx_ok && pid_ok && pid[2:0] == 3'b011 && n >= 7'd2 && c16 == 16'hB001;
    wire good_ack  = eop && rx_ok && pid_ok && pid == P_ACK && n == 0;
    always_ff @(posedge clk) begin
        if (rv) begin
            if (!have_pid) begin
                have_pid <= 1'b1;
                pid      <= rd[3:0];
                pid_ok   <= rd[7:4] == ~rd[3:0];
                n        <= '0;
                c5       <= '1;
                c16      <= '1;
            end else begin
                if (n != '1) n <= n + 1'b1;
                c5  <= crc5(c5, rd);
                c16 <= crc16(c16, rd);
                if (n == 0) tok[7:0]  <= rd;
                if (n == 1) tok[10:8] <= rd[2:0];
            end
        end
        if (eop) begin
            have_pid <= 1'b0;
            pid_ok   <= 1'b0;                                            // a packet without a PID is not taken for the one before
        end
        if (rsti || tx_active) begin
            have_pid <= 1'b0; pid_ok <= 1'b0;
        end
    end

    // ---- transactions
    typedef enum logic [2:0] {S_IDLE, S_LOOK, S_DATA, S_GAP, S_TX, S_ACK} st_t;
    st_t         st;
    logic [3:0]  ep;
    logic        is_setup, is_in, take;                                  // take: there was room when the token came
    logic [3:0]  gap;                                                    // clocks since the last SE0
    logic [6:0]  timer;
    logic        tx_start, tx_has;
    logic [3:0]  tx_pid;
    logic        d_avail, d_next;
    logic [7:0]  d;
    wire  [6:0]  dlen = n - 7'd2;

    logic         e0_avail, e0_tog, e0_in_stall, e0_out_stall, flush;
    logic [7:0]   e0_d;
    logic [NEP:1] halt_in, halt_out, tclr_in, tclr_out, i_avail, i_tog, i_have, o_tog, o_room;
    logic [NEP:1][7:0] i_d;
    logic         s_tog_in, s_tog_out, s_have, s_room, s_halt_in, s_halt_out, exists;
    always_comb begin
        exists     = ep == 0;
        d_avail    = e0_avail;
        d          = e0_d;
        s_tog_in   = e0_tog;
        s_tog_out  = 1'b0;
        s_have     = 1'b1;
        s_room     = 1'b1;
        s_halt_in  = e0_in_stall;
        s_halt_out = e0_out_stall;
        for (int i = 1; i <= NEP; i++)
            if (32'(ep) == i) begin
                exists     = configured;
                d_avail    = i_avail[i];
                d          = i_d[i];
                s_tog_in   = i_tog[i];
                s_tog_out  = o_tog[i];
                s_have     = i_have[i];
                s_room     = o_room[i];
                s_halt_in  = halt_in[i];
                s_halt_out = halt_out[i];
            end
    end

    wire e0        = ep == 0;
    wire data_end  = st == S_DATA && good_data && dlen <= 7'd64;
    wire setup_ok  = data_end && is_setup && dlen == 7'd8 && !pid[3];
    wire out_ok    = data_end && !is_setup && !s_halt_out && (e0 || (pid[3] == s_tog_out && take));
    wire in_ack    = st == S_ACK && good_ack;
    wire setup_tok = st == S_LOOK && is_setup && e0;
    wire rewind    = st == S_GAP;
    wire byte_we   = st == S_DATA && rv && have_pid && n < 7'd64;

    always_ff @(posedge clk) begin
        sof      <= good_tok && pid == P_SOF;
        tx_start <= 1'b0;
        if (good_tok && pid == P_SOF) frame <= tok;
        if (se0) gap <= '0;
        else if (gap != '1) gap <= gap + 1'b1;
        if (!rx_busy) timer <= timer + 1'b1;
        case (st)
            S_LOOK:                                                      // the endpoint's state is on the s_ lines
                if (!exists || (is_setup && !e0)) st <= S_IDLE;
                else if (is_in) begin
                    st     <= S_GAP;
                    tx_has <= !s_halt_in && s_have;
                    tx_pid <= s_halt_in ? P_STALL : !s_have ? P_NAK : s_tog_in ? P_DATA1 : P_DATA0;
                end else begin
                    st    <= S_DATA;
                    take  <= s_room;
                    timer <= '0;
                end
            S_DATA:
                if (eop) begin
                    st     <= S_IDLE;
                    tx_has <= 1'b0;
                    if (setup_ok) begin
                        st     <= S_GAP;
                        tx_pid <= P_ACK;
                    end else if (data_end && !is_setup) begin
                        st     <= S_GAP;
                        tx_pid <= s_halt_out ? P_STALL : e0 || pid[3] != s_tog_out || take ? P_ACK : P_NAK;
                    end
                end else if (timer == 7'(WAIT)) st <= S_IDLE;
            S_GAP:
                if (gap >= 4'd6) begin
                    st       <= S_TX;
                    tx_start <= 1'b1;
                end
            S_TX:
                if (!tx_start && !tx_active) begin
                    st    <= tx_has ? S_ACK : S_IDLE;
                    timer <= 7'd4;                                       // the EOP has ended one bit ago
                end
            S_ACK:
                if (eop || timer == 7'(WAIT)) st <= S_IDLE;
            default: ;
        endcase
        if (good_tok && pid != P_SOF && tok[6:0] == address) begin       // a token ends whatever was waited for
            st       <= S_LOOK;
            ep       <= tok[10:7];
            is_setup <= pid == P_SETUP;
            is_in    <= pid == P_IN;
        end
        if (rsti) begin
            st <= S_IDLE; tx_start <= 1'b0; sof <= 1'b0; frame <= '0;
        end
    end

    usb_tx u_tx (.clk, .rst(rsti), .start(tx_start), .pid(tx_pid), .has_data(tx_has), .d_avail, .d, .d_next, .active(tx_active),
                 .dp(dp_o), .dn(dn_o), .oe);

    usb_ep0 #(.NEP(NEP), .VID(VID), .PID(PID)) u_ep0 (
        .clk, .rst(rsti), .setup_tok, .sv(byte_we && is_setup && n < 7'd8), .sa(n[2:0]), .sd(rd), .setup_ok,
        .rewind, .next(d_next && e0), .d_avail(e0_avail), .d(e0_d), .ack(in_ack && e0), .out_ok(out_ok && e0), .tog(e0_tog),
        .in_stall(e0_in_stall), .out_stall(e0_out_stall), .address, .configured, .flush, .halt_in, .halt_out, .tclr_in, .tclr_out);

    assign ep_reset = bus_reset || flush;
    for (genvar i = 1; i <= NEP; i++) begin : g_ep
        wire me = 32'(ep) == i;
        logic ready;
        assign in_ready[i-1] = ready && configured;
        usb_ep_out u_out (.clk, .rst(rsti || flush), .we(byte_we && me && take), .wa(n[5:0]), .wd(rd), .accept(out_ok && me), .accept_len(dlen),
                          .tog_clr(tclr_out[i]), .tog(o_tog[i]), .room(o_room[i]), .out_valid(out_valid[i-1]), .out_last(out_last[i-1]),
                          .out_keep(out_keep[i-1]), .out_data(out_data[i-1]), .out_ready(out_ready[i-1]));
        usb_ep_in u_in (.clk, .rst(rsti || flush), .in_valid(in_valid[i-1] && configured), .in_last(in_last[i-1]), .in_keep(in_keep[i-1]),
                        .in_data(in_data[i-1]), .in_ready(ready), .rewind, .next(d_next && me), .d_avail(i_avail[i]), .d(i_d[i]),
                        .ack(in_ack && me), .tog_clr(tclr_in[i]), .tog(i_tog[i]), .have(i_have[i]));
    end
endmodule
