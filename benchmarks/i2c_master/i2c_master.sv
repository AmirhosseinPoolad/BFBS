// I2C-bus master for multi-master buses, Standard-mode (100 kHz) and Fast-mode (400 kHz).
//
// Executes one transfer per command: START (or repeated START), 7-bit address + R/W, 0..255
// data bytes, then either STOP or "hold" (SCL kept low so the next command begins with a
// repeated START). Handles clock stretching by slaves, SCL synchronisation with other
// masters, arbitration, bus-free detection, a stuck-line timeout and the 9-clock bus clear.
//
// Command port (cmd_valid/cmd_ready): cmd_ready is high when idle or holding the bus.
//   cmd_addr, cmd_rnw  slave address and direction
//   cmd_len            number of data bytes; 0 sends the address only. Probe with a write: after
//                      a zero-length read the slave already drives its first data bit, and if
//                      that is 0 no STOP can be formed (TIMEOUT, then cmd_recover is needed).
//   cmd_stop           1: end with STOP, 0: hold the bus after a successful transfer
//   cmd_recover        1: ignore the other fields and issue 9 SCL pulses with SDA released,
//                      then STOP. Does not wait for the bus to be free.
//   10-bit addressing uses two commands: write 11110xx with the low address byte as first
//   data byte, then for a read a held command followed by a read of 11110xx.
// Write data (tx_valid/tx_ready): one byte is taken as each byte slot begins; SCL is held low
//   while none is available. After an error the bytes not yet sent are not taken.
// Read data (rx_valid/rx_ready, rx_last on the final byte of a command): one-byte buffer; SCL
//   is held low before the acknowledge while the previous byte is unread. The last byte may
//   still be waiting there when done pulses.
// Completion: done pulses for one clock; status and left stay valid until the next command.
//   left is the number of data bytes not transferred and acknowledged.
//   0 OK
//   1 ADDR_NACK  address not acknowledged; STOP sent, even if a hold was requested
//   2 DATA_NACK  written byte not acknowledged; STOP sent, even if a hold was requested
//   3 ARB_LOST   another master won; both lines released, the command must be reissued.
//                Of two masters issuing a repeated START together, the later one may lose.
//                A repeated START against another master's data 1 loses if cfg_low >= cfg_high.
//   4 BUS_ERR    START or STOP seen inside a data bit; both lines released
//   5 TIMEOUT    a line stayed low for 2^TMO_W clocks; both lines released
//
// Pins are open drain: *_oe = 1 pulls the line low, *_i is the line level.
//
// Timing, in clk periods (each phase lasts the configured value + 1):
//   cfg_hold  SCL falling to SDA change (data hold time)
//   cfg_low   SDA change to SCL release; also tBUF and the repeated-START set-up time
//   cfg_high  SCL high time, START hold time and STOP set-up time
//   The high time starts when the filtered SCL is seen high, so the SCL period is
//   about cfg_hold + cfg_low + cfg_high + FILT + 7 clocks plus the SCL rise time.
//   cfg_hold + cfg_low must exceed FILT + 5, and all three must be stable while a command runs.
//   At 100 MHz: Fast-mode 30/140/70, Standard-mode 30/510/440.
// The digital filter rejects pulses shorter than FILT clock periods (50 ns at 100 MHz
// by default). A pulse lasting FILT + 1 periods is recognised at any sampling phase.
// The bus counts as busy from a START, and from reset, until a STOP or until both lines have
// been high for 2^IDLE_W clocks, which must exceed the longest SCL high time on the bus.
//
// Not supported: slave operation, High-speed mode (Hs) and Fast-mode Plus slope control.

module i2c_master #(
    parameter int CFG_W  = 12,   // width of the timing settings
    parameter int FILT   = 5,    // spike rejection interval in clock periods, >= 1
    parameter int IDLE_W = 13,   // log2 of the quiet time that marks an idle bus
    parameter int TMO_W  = 22    // log2 of the stuck-line timeout; must exceed IDLE_W
) (
    input  logic             clk,
    input  logic             rst,          // synchronous, active high

    input  logic [CFG_W-1:0] cfg_low,
    input  logic [CFG_W-1:0] cfg_high,
    input  logic [CFG_W-1:0] cfg_hold,

    input  logic             cmd_valid,
    output logic             cmd_ready,
    input  logic [6:0]       cmd_addr,
    input  logic             cmd_rnw,
    input  logic [7:0]       cmd_len,
    input  logic             cmd_stop,
    input  logic             cmd_recover,

    input  logic             tx_valid,
    output logic             tx_ready,
    input  logic [7:0]       tx_data,

    output logic             rx_valid,
    input  logic             rx_ready,
    output logic [7:0]       rx_data,
    output logic             rx_last,

    output logic             done,
    output logic [2:0]       status,
    output logic [7:0]       left,
    output logic             bus_busy,

    input  logic             scl_i,
    output logic             scl_oe,
    input  logic             sda_i,
    output logic             sda_oe
);

    localparam logic [2:0] OK = 3'd0, ADDR_NACK = 3'd1, DATA_NACK = 3'd2,
                           ARB_LOST = 3'd3, BUS_ERR = 3'd4, TIMEOUT = 3'd5;

    typedef enum logic [3:0] {
        IDLE,       // bus released, no command
        WAIT_FREE,  // command waiting for a free bus
        START_HD,   // SDA pulled low, START hold time
        LOW_HOLD,   // SCL low, SDA still holds the previous bit
        LOW_SETUP,  // SCL low, SDA carries the next bit
        RISE,       // SCL released, waiting for the line to go high
        HIGH,       // SCL high
        STOP_REL,   // SDA released with SCL high, waiting for it to rise
        HOLD        // transfer finished, SCL kept low for a repeated START
    } state_t;
    state_t state;

    // What the current SCL pulse is for.
    typedef enum logic [1:0] {SEG_BIT, SEG_RESTART, SEG_STOP} seg_t;
    seg_t seg;

    // ---------------------------------------------------------------- line conditioning
    logic scl, sda, scl_q, sda_q;

    i2c_master_filter #(.LEN(FILT)) u_fscl (.clk, .rst, .d(scl_i), .q(scl));
    i2c_master_filter #(.LEN(FILT)) u_fsda (.clk, .rst, .d(sda_i), .q(sda));

    always_ff @(posedge clk)
        if (rst) {scl_q, sda_q} <= 2'b11;
        else     {scl_q, sda_q} <= {scl, sda};

    // ---------------------------------------------------------------- bus monitor
    // quiet counts clocks without a line edge; time this master itself holds SCL low is
    // excluded so that a slow data source or sink is not mistaken for a stuck line.
    logic [TMO_W:0] quiet;
    logic           stuck;

    always_ff @(posedge clk)
        if (rst || scl_oe || scl != scl_q || sda != sda_q) quiet <= '0;
        else if (!quiet[TMO_W])                            quiet <= quiet + 1'b1;

    assign stuck = quiet[TMO_W] && !(scl && sda);

    always_ff @(posedge clk)
        if (rst)                                 bus_busy <= 1'b1;
        else if (scl && scl_q && sda_q && !sda)  bus_busy <= 1'b1;   // START
        else if (scl && scl_q && !sda_q && sda)  bus_busy <= 1'b0;   // STOP
        else if (scl && sda && quiet[IDLE_W])    bus_busy <= 1'b0;

    // ---------------------------------------------------------------- transfer engine
    logic [CFG_W-1:0] tmr;
    logic [7:0] shift;       // byte being sent or received, MSB first
    logic [3:0] bit_cnt;     // 0..7 data bits, 8 acknowledge
    logic       data_ph;     // 0: address byte, 1: data bytes
    logic       rnw, stop, recover;
    logic       need_tx;     // the next byte has not been supplied yet
    logic       rx_pend;     // a received byte waits in shift for the rx buffer

    logic       reading, ack_slot, final_byte, tmr_end, sda_next, expect_high;

    assign reading    = data_ph && rnw;
    assign ack_slot   = bit_cnt[3];
    assign final_byte = (left == {7'd0, data_ph});   // nothing follows the current byte
    assign tmr_end    = (tmr == '0);

    // SDA drive for the coming SCL pulse. A bus clear runs as a read of one discarded byte.
    assign sda_next = (seg == SEG_RESTART) ? 1'b0
                    : (seg == SEG_STOP)    ? 1'b1
                    : ack_slot             ? (reading && !final_byte)
                                           : (!reading && !shift[7]);

    // SDA is released by this master and nobody else may pull it low: arbitration check.
    assign expect_high = !sda_oe && !recover
                       && (seg == SEG_RESTART || (seg == SEG_BIT && reading == ack_slot));

    assign cmd_ready = (state == IDLE) || (state == HOLD);
    assign tx_ready  = need_tx;

    // End the command and let go of both lines.
    `define FINISH(code) begin \
        state  <= IDLE; \
        scl_oe <= 1'b0; \
        sda_oe <= 1'b0; \
        tmr    <= cfg_low; \
        done   <= 1'b1; \
        status <= code; \
    end

    always_ff @(posedge clk)
        if (rst) begin
            state    <= IDLE;
            seg      <= SEG_BIT;
            scl_oe   <= 1'b0;
            sda_oe   <= 1'b0;
            tmr      <= '0;
            shift    <= '0;
            bit_cnt  <= '0;
            data_ph  <= 1'b0;
            rnw      <= 1'b0;
            stop     <= 1'b0;
            recover  <= 1'b0;
            need_tx  <= 1'b0;
            rx_pend  <= 1'b0;
            rx_valid <= 1'b0;
            rx_data  <= '0;
            rx_last  <= 1'b0;
            done     <= 1'b0;
            status   <= OK;
            left     <= '0;
        end else begin
            done <= 1'b0;
            if (!tmr_end) tmr <= tmr - 1'b1;

            if (rx_ready) rx_valid <= 1'b0;
            if (rx_pend && (!rx_valid || rx_ready)) begin
                rx_pend  <= 1'b0;
                rx_valid <= 1'b1;
                rx_data  <= shift;
                rx_last  <= final_byte;
            end
            if (need_tx && tx_valid) begin
                need_tx <= 1'b0;
                shift   <= tx_data;
            end

            case (state)
                IDLE, HOLD: begin
                    // While idle the timer measures the bus-free time.
                    if (state == IDLE && (bus_busy || !scl || !sda)) tmr <= cfg_low;
                    if (cmd_valid) begin
                        shift   <= {cmd_addr, cmd_rnw};
                        rnw     <= cmd_rnw || cmd_recover;
                        left    <= cmd_recover ? 8'd1 : cmd_len;
                        stop    <= cmd_stop || cmd_recover;
                        recover <= cmd_recover;
                        data_ph <= cmd_recover;
                        bit_cnt <= '0;
                        status  <= OK;
                        seg     <= cmd_recover ? SEG_BIT : SEG_RESTART;
                        if (state == HOLD || cmd_recover) begin
                            scl_oe <= 1'b1;
                            tmr    <= cfg_hold;
                            state  <= LOW_HOLD;
                        end else
                            state  <= WAIT_FREE;
                    end
                end

                WAIT_FREE:
                    if (bus_busy || !scl || !sda) begin
                        tmr <= cfg_low;
                        if (stuck) `FINISH(TIMEOUT)
                    end else if (tmr_end) begin
                        sda_oe <= 1'b1;
                        tmr    <= cfg_high;
                        state  <= START_HD;
                    end

                START_HD:
                    if (tmr_end || !scl) begin
                        scl_oe <= 1'b1;
                        tmr    <= cfg_hold;
                        seg    <= SEG_BIT;
                        state  <= LOW_HOLD;
                    end

                LOW_HOLD:
                    if (tmr_end && !need_tx && !rx_pend) begin
                        sda_oe <= sda_next;
                        tmr    <= cfg_low;
                        state  <= LOW_SETUP;
                    end

                LOW_SETUP:
                    if (tmr_end) begin
                        scl_oe <= 1'b0;
                        state  <= RISE;
                    end

                RISE:
                    if (scl) begin
                        tmr   <= (seg == SEG_RESTART) ? cfg_low : cfg_high;
                        state <= HIGH;
                        if (seg == SEG_BIT) shift <= {shift[6:0], sda};
                        if (expect_high && !sda) `FINISH(ARB_LOST)
                    end else if (stuck) `FINISH(TIMEOUT)

                HIGH:
                    case (seg)
                        SEG_RESTART:
                            if (!scl || !sda) `FINISH(ARB_LOST)
                            else if (tmr_end) begin
                                sda_oe <= 1'b1;
                                tmr    <= cfg_high;
                                state  <= START_HD;
                            end

                        SEG_STOP:
                            if (!scl) `FINISH(ARB_LOST)
                            else if (tmr_end) begin
                                sda_oe <= 1'b0;
                                state  <= STOP_REL;
                            end

                        default:
                            if (scl && sda != shift[0] && !recover) `FINISH(BUS_ERR)
                            else if (tmr_end || !scl) begin
                                // Another master may end the high time early.
                                scl_oe <= 1'b1;
                                tmr    <= cfg_hold;
                                state  <= LOW_HOLD;
                                if (!ack_slot) begin
                                    bit_cnt <= bit_cnt + 1'b1;
                                    rx_pend <= (bit_cnt == 4'd7) && reading && !recover;
                                end else begin
                                    bit_cnt <= '0;
                                    data_ph <= 1'b1;
                                    if (!reading && shift[0]) begin
                                        status <= data_ph ? DATA_NACK : ADDR_NACK;
                                        seg    <= SEG_STOP;
                                    end else begin
                                        if (data_ph) left <= left - 1'b1;
                                        if (!final_byte) need_tx <= !rnw;
                                        else if (stop)   seg     <= SEG_STOP;
                                        else begin
                                            state <= HOLD;
                                            done  <= 1'b1;
                                        end
                                    end
                                end
                            end
                    endcase

                STOP_REL:
                    if (!scl)       `FINISH(ARB_LOST)
                    else if (sda)   `FINISH(status)
                    else if (stuck) `FINISH(TIMEOUT)

                default: state <= IDLE;
            endcase
        end
    `undef FINISH

endmodule

// Two-stage synchroniser and spike filter. LEN + 1 consecutive samples span LEN full
// clock periods. Reset releases the line and discards any partial interval.
module i2c_master_filter #(
    parameter int LEN = 5
) (
    input  logic clk,
    input  logic rst,
    input  logic d,
    output logic q
);
    localparam int CW = $clog2(LEN + 1);
    logic [1:0]    sync;
    logic [CW-1:0] cnt;

    always_ff @(posedge clk)
        if (rst) begin
            sync <= 2'b11;
            cnt  <= '0;
            q    <= 1'b1;
        end else begin
            sync <= {sync[0], d};
            if (sync[1] == q) cnt <= '0;
            else if (cnt == CW'(LEN)) begin
                cnt <= '0;
                q   <= sync[1];
            end else cnt <= cnt + 1'b1;
        end
endmodule
