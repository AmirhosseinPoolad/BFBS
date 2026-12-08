// CAN 2.0A/B bus controller (ISO 11898-1 classic CAN data link layer).
// - Bit timing: prescaler, TSEG1/TSEG2 in time quanta, hard sync on SOF, resynchronization with
//   SJW on recessive-to-dominant edges.
// - Frames: standard (11-bit) and extended (29-bit) IDs, data and remote frames, DLC 0..15
//   (data length min(DLC,8)), bit stuffing/destuffing, CRC-15 (0x4599), ACK slot, EOF, intermission.
// - Transmitter: bitwise arbitration with loss detection and automatic retransmission, bit
//   monitoring; receiver drives ACK on correct CRC.
// - Error handling: bit, stuff, CRC, form and ACK errors; active/passive error flags + delimiter;
//   TEC/REC counters, error-passive and bus-off states, bus-off recovery (128 x 11 recessive bits).
// - 4 acceptance filters (code/mask over ID + IDE; none enabled = accept all).
// - 16-frame RX FIFO in BRAM; 32-bit host register interface.
//
// Register map (write):           Register map (read):
//   0 BTR  brp[7:0] tseg1-1[11:8]  0 BTR
//          tseg2-1[14:12] sjw-1[17:16]
//   1 CTRL bit0 enable             1 STATUS {rx_count[20:16], bus_off[3], err_passive[2],
//   2 TX_ID id[28:0] ide[29] rtr[30]          tx_pending[1], rx_avail[0]}
//   3 TX_DLC dlc[3:0]              2 ERRCNT {rec[23:16], tec[8:0]}
//   4 TX_DLO bytes 0..3 (byte0 [7:0])  3 RX_ID {rtr[30], ide[29], id[28:0]}
//   5 TX_DHI bytes 4..7            4 RX_DLC
//   6 TX_CMD bit0 request, bit1 abort  5 RX_DLO   6 RX_DHI
//   7 RX_CMD any write = pop into RX_* holding regs
//   8+2f filter code {en[31], ide[29], id[28:0]}; 9+2f filter mask {ide[29], id[28:0]} (1 = compare)
module can_ctrl (
    input  logic        clk,
    input  logic        rst,
    input  logic        wr_en,
    input  logic [3:0]  wr_addr,
    input  logic [31:0] wr_data,
    input  logic [2:0]  rd_addr,
    output logic [31:0] rd_data,
    output logic        evt_tx_ok,
    output logic        evt_rx_ok,
    output logic        evt_err,
    output logic        evt_arb_lost,
    input  logic        can_rx,
    output logic        can_tx
);
    // ------------------------------------------------------------------ host registers
    logic [7:0]  brp;   logic [3:0] tseg1; logic [2:0] tseg2; logic [1:0] sjw;
    logic        enable;
    logic [28:0] tx_id; logic tx_ide, tx_rtr; logic [3:0] tx_dlc; logic [63:0] tx_data;
    logic        tx_pending;
    logic [127:0] fcode, fmask;
    logic        pop_req;
    logic        tx_success, tx_abort_req;

    always_ff @(posedge clk) begin
        if (rst) begin
            brp <= 8'd1; tseg1 <= 4'd6; tseg2 <= 3'd1; sjw <= 2'd1; enable <= 1'b0;
            tx_pending <= 1'b0; fcode <= '0; fmask <= '0;
            tx_id <= '0; tx_ide <= 1'b0; tx_rtr <= 1'b0; tx_dlc <= '0; tx_data <= '0;
        end else begin
            if (tx_success) tx_pending <= 1'b0;
            if (wr_en) begin
                case (wr_addr)
                    4'd0: {sjw, tseg2, tseg1, brp} <= {wr_data[17:16], wr_data[14:12], wr_data[11:8], wr_data[7:0]};
                    4'd1: enable <= wr_data[0];
                    4'd2: {tx_rtr, tx_ide, tx_id} <= wr_data[30:0];
                    4'd3: tx_dlc <= wr_data[3:0];
                    4'd4: tx_data[31:0] <= wr_data;
                    4'd5: tx_data[63:32] <= wr_data;
                    4'd6: begin
                        if (wr_data[0]) tx_pending <= 1'b1;
                        if (wr_data[1]) tx_pending <= 1'b0;
                    end
                    4'd8:  fcode[0 +: 32] <= wr_data;  4'd9:  fmask[0 +: 32] <= wr_data;
                    4'd10: fcode[32 +: 32] <= wr_data;  4'd11: fmask[32 +: 32] <= wr_data;
                    4'd12: fcode[64 +: 32] <= wr_data;  4'd13: fmask[64 +: 32] <= wr_data;
                    4'd14: fcode[96 +: 32] <= wr_data;  4'd15: fmask[96 +: 32] <= wr_data;
                    default: ;
                endcase
            end
        end
    end
    assign pop_req = wr_en && wr_addr == 4'd7;

    // ------------------------------------------------------------------ bit timing
    logic [1:0] rx_sync;
    logic       rxb, rxb_d;
    always_ff @(posedge clk) begin
        rx_sync <= {rx_sync[0], can_rx};
        rxb     <= rx_sync[1];
        rxb_d   <= rxb;
    end
    wire fall_edge = rxb_d && !rxb;

    logic [7:0] pc;
    logic [4:0] tqc;                    // time quantum index within the bit (0 = sync segment)
    logic [2:0] ext1, short2;
    logic       sample_p, bit_start;
    logic       hard_sync_ok;
    logic       edge_done;              // one resync per bit
    wire  [4:0] t1    = {1'b0, tseg1} + 5'd1;
    wire  [4:0] t2    = {2'b0, tseg2} + 5'd1;
    wire  [2:0] sjwv  = {1'b0, sjw} + 3'd1;
    wire  [4:0] spos  = t1 + {2'b0, ext1};               // last tq of TSEG1 (sample after it)
    wire  [4:0] bend  = spos + t2 - {2'b0, short2};      // last tq of the bit
    wire        tq_tick = (pc == brp);
    wire        resync  = fall_edge && !edge_done && can_tx && tqc != 0;

    always_ff @(posedge clk) begin
        sample_p <= 1'b0; bit_start <= 1'b0;
        if (rst || !enable) begin
            pc <= '0; tqc <= '0; ext1 <= '0; short2 <= '0; edge_done <= 1'b0;
        end else if (fall_edge && hard_sync_ok) begin
            pc <= '0; tqc <= '0; ext1 <= '0; short2 <= '0; edge_done <= 1'b1;
        end else if (resync && tqc > spos && bend + 5'd1 - tqc <= {2'b0, sjwv}) begin
            // early edge within SJW: phase segment 2 ends now, the edge quantum is the new sync segment
            pc <= '0; tqc <= '0; ext1 <= '0; short2 <= '0; edge_done <= 1'b1; bit_start <= 1'b1;
        end else begin
            pc <= tq_tick ? 8'd0 : pc + 8'd1;
            if (resync) begin
                edge_done <= 1'b1;
                if (tqc <= spos) ext1 <= (tqc > {2'b0, sjwv}) ? sjwv : tqc[2:0];   // late edge: lengthen PS1
                else short2 <= sjwv;                                                // early edge: shorten PS2
            end
            if (tq_tick) begin
                if (tqc == spos) sample_p <= 1'b1;
                if (tqc >= bend) begin
                    tqc <= '0; ext1 <= '0; short2 <= '0; edge_done <= 1'b0; bit_start <= 1'b1;
                end else tqc <= tqc + 5'd1;
            end
        end
    end

    // ------------------------------------------------------------------ protocol engine
    typedef enum logic [3:0] {S_IDLE, S_FRAME, S_CRCDEL, S_ACK, S_ACKDEL, S_EOF, S_INTER,
                              S_ERRFLAG, S_ERRDEL, S_BUSOFF} st_t;
    st_t         st;
    logic        is_tx;             // transmitter of the current frame
    logic [6:0]  pos;               // destuffed bit index since SOF
    logic [2:0]  same_cnt;
    logic        last_bit;
    logic [14:0] crc;
    logic [101:0] txsh;
    logic [28:0] rid; logic rrtr, ride; logic [3:0] rdlc;
    logic [63:0] rdata; logic [7:0] rbyte; logic [2:0] rbyte_i;
    logic [6:0]  crc_start;
    logic        crc_ok;
    logic [3:0]  cnt;               // EOF / intermission / error-flag counters
    logic [8:0]  tec; logic [7:0] rec;
    logic [3:0]  bo_bits; logic [7:0] bo_seq;
    logic        sent_bit;          // bit we drove in the current bit time

    wire err_passive = tec >= 9'd128 || rec >= 8'd128;
    wire bus_off     = st == S_BUSOFF;
    assign hard_sync_ok = (st == S_IDLE || st == S_INTER) && !edge_done;

    // field helpers (pos = index of the bit being sampled)
    wire [6:0] hdr_end = ride ? 7'd39 : 7'd19;            // first data bit
    wire       in_arb  = (pos >= 7'd1 && pos <= 7'd13) || (ride && pos <= 7'd32);
    wire [14:0] crc_nxt = {crc[13:0], 1'b0} ^ ((rxb ^ crc[14]) ? 15'h4599 : 15'h0);
    wire [3:0]  dlc_nxt = {rdlc[2:0], rxb};
    wire [3:0]  nb_nxt  = rrtr ? 4'd0 : (dlc_nxt > 4'd8 ? 4'd8 : dlc_nxt);
    wire [6:0]  crc_start_nxt = (pos == hdr_end - 7'd1) ? hdr_end + {nb_nxt, 3'b0} : crc_start;

    // acceptance filter
    logic accept;
    always_comb begin : filt
        logic any_en; any_en = 1'b0; accept = 1'b0;
        for (int f = 0; f < 4; f++) if (fcode[f*32 + 31]) begin
            any_en = 1'b1;
            if ((({ride, rid} ^ fcode[f*32 +: 30]) & fmask[f*32 +: 30]) == '0) accept = 1'b1;
        end
        if (!any_en) accept = 1'b1;
    end

    // transmit header/data vector (MSB first, SOF excluded)
    wire [63:0] tx_stream = {tx_data[7:0], tx_data[15:8], tx_data[23:16], tx_data[31:24],
                             tx_data[39:32], tx_data[47:40], tx_data[55:48], tx_data[63:56]};
    wire [101:0] tx_vec = tx_ide ? {tx_id[28:18], 1'b1, 1'b1, tx_id[17:0], tx_rtr, 2'b00, tx_dlc, tx_stream}
                                 : {tx_id[10:0], tx_rtr, 1'b0, 1'b0, tx_dlc, tx_stream, 20'b0};

    // FIFO write interface
    logic        fifo_push;
    logic [98:0] fifo_wdata;

    // drive the bus at the start of every bit
    always_ff @(posedge clk) begin
        if (rst || !enable) begin can_tx <= 1'b1; sent_bit <= 1'b1; end
        else if (bit_start) begin : drv
            logic b; b = 1'b1;
            case (st)
                S_IDLE:    b = !(tx_pending && !bus_off);                 // SOF
                S_FRAME:   if (is_tx) b = (same_cnt == 3'd5) ? !last_bit : txsh[101];
                S_CRCDEL:  if (is_tx && same_cnt == 3'd5) b = !last_bit;  // trailing stuff bit
                S_ACK:     b = !(crc_ok && !is_tx);
                S_ERRFLAG: b = err_passive;
                default:   b = 1'b1;
            endcase
            can_tx <= b; sent_bit <= b;
        end
    end

`define GO_ERR begin st <= S_ERRFLAG; cnt <= '0; is_tx <= 1'b0; end

    always_ff @(posedge clk) begin
        evt_tx_ok <= 1'b0; evt_rx_ok <= 1'b0; evt_err <= 1'b0; evt_arb_lost <= 1'b0;
        tx_success <= 1'b0; fifo_push <= 1'b0;
        if (rst || !enable) begin
            st <= S_IDLE; is_tx <= 1'b0; pos <= '0; same_cnt <= '0; last_bit <= 1'b1; cnt <= '0;
            crc <= '0; crc_ok <= 1'b0;
            if (rst) begin tec <= '0; rec <= '0; end
            bo_bits <= '0; bo_seq <= '0;
        end else if (sample_p) begin
            case (st)
            // ---------------------------------------------------------------- idle / SOF
            S_IDLE, S_INTER: begin
                if (st == S_INTER && rxb) begin
                    cnt <= cnt + 4'd1;
                    if (cnt == 4'd2) begin st <= S_IDLE; cnt <= 4'd3; end
                end else if (!rxb) begin
                    // start of frame (ours or another node's); a pending transmission joins
                    st <= S_FRAME; pos <= 7'd1; same_cnt <= 3'd1; last_bit <= 1'b0;
                    crc <= 15'h0;                      // CRC of SOF (0) from zero state is 0
                    is_tx <= tx_pending; txsh <= tx_vec;
                    rid <= '0; ride <= 1'b0; rrtr <= 1'b0; rdlc <= '0; rdata <= '0;
                    rbyte_i <= '0; crc_start <= 7'd127; crc_ok <= 1'b0;
                end
            end
            // ---------------------------------------------------------------- stuffed region
            S_FRAME, S_CRCDEL: begin
                if (is_tx && rxb != sent_bit && !(in_arb && st == S_FRAME && sent_bit && !rxb && same_cnt != 3'd5)) begin
                    tec <= tec + 9'd8; evt_err <= 1'b1; `GO_ERR      // bit error
                end else if (is_tx && rxb != sent_bit) begin
                    is_tx <= 1'b0; evt_arb_lost <= 1'b1;                       // lost arbitration
                    // keep receiving this bit as a receiver
                    same_cnt <= (rxb == last_bit) ? same_cnt + 3'd1 : 3'd1;
                    last_bit <= rxb; pos <= pos + 7'd1; crc <= crc_nxt;
                    if (pos <= 7'd11 || (ride && pos >= 7'd14 && pos <= 7'd31)) rid <= {rid[27:0], rxb};
                    if (pos == 7'd12 && !ride) rrtr <= rxb;   // tentatively (ext: SRR)
                    if (pos == 7'd13) ride <= rxb;
                    if (ride && pos == 7'd32) rrtr <= rxb;
                end else if (same_cnt == 3'd5) begin
                    // stuff bit
                    if (rxb == last_bit) begin
                        if (!is_tx) rec <= rec + 8'd1;
                        else tec <= tec + 9'd8;
                        evt_err <= 1'b1; `GO_ERR
                    end else begin same_cnt <= 3'd1; last_bit <= rxb; end
                end else if (st == S_CRCDEL) begin
                    // CRC delimiter
                    if (!rxb) begin
                        if (!is_tx) rec <= rec + 8'd1; else tec <= tec + 9'd8;
                        evt_err <= 1'b1; `GO_ERR
                    end else begin
                        st <= S_ACK; crc_ok <= (crc == 15'h0);
                    end
                end else begin
                    same_cnt <= (rxb == last_bit) ? same_cnt + 3'd1 : 3'd1;
                    last_bit <= rxb;
                    pos <= pos + 7'd1;
                    crc <= crc_nxt;
                    crc_start <= crc_start_nxt;
                    if (is_tx) txsh <= {txsh[100:0], 1'b0};
                    // field capture
                    if (pos <= 7'd11 || (ride && pos >= 7'd14 && pos <= 7'd31)) rid <= {rid[27:0], rxb};
                    if (pos == 7'd12) rrtr <= rxb;                 // std RTR (ext: SRR, overwritten)
                    if (pos == 7'd13) ride <= rxb;
                    if (ride && pos == 7'd32) rrtr <= rxb;
                    if (pos >= hdr_end - 7'd4 && pos < hdr_end) rdlc <= dlc_nxt;
                    if (pos >= hdr_end && pos < crc_start) begin
                        rbyte <= {rbyte[6:0], rxb};
                        if (pos[2:0] == hdr_end[2:0] + 3'd7) begin
                            rdata[rbyte_i*8 +: 8] <= {rbyte[6:0], rxb};
                            rbyte_i <= rbyte_i + 3'd1;
                        end
                    end
                    // CRC field: load the transmitter's CRC right after the last data bit
                    if (pos >= hdr_end - 7'd1 && pos + 7'd1 == crc_start_nxt)
                        txsh[101:87] <= crc_nxt;
                    if (pos >= 7'd19 && pos == crc_start + 7'd14) st <= S_CRCDEL;
                end
            end
            // ---------------------------------------------------------------- ACK / EOF
            S_ACK: begin
                if (is_tx && rxb) begin
                    if (!err_passive) tec <= tec + 9'd8;          // passive ACK-error exception
                    evt_err <= 1'b1; `GO_ERR
                end else st <= S_ACKDEL;
            end
            S_ACKDEL: begin
                if (!rxb || (!is_tx && !crc_ok)) begin
                    if (is_tx) tec <= tec + 9'd8; else rec <= rec + 8'd1;
                    evt_err <= 1'b1; `GO_ERR
                end else begin st <= S_EOF; cnt <= '0; end
            end
            S_EOF: begin
                if (!rxb && cnt != 4'd6) begin
                    if (is_tx) tec <= tec + 9'd8; else rec <= rec + 8'd1;
                    evt_err <= 1'b1; `GO_ERR
                end else begin
                    cnt <= cnt + 4'd1;
                    if (cnt == 4'd5 && !is_tx) begin
                        if (rec != 0) rec <= (rec > 8'd127) ? 8'd120 : rec - 8'd1;
                        evt_rx_ok <= 1'b1;
                        if (accept) fifo_push <= 1'b1;
                    end
                    if (cnt == 4'd6) begin
                        if (is_tx) begin
                            if (tec != 0) tec <= tec - 9'd1;
                            evt_tx_ok <= 1'b1; tx_success <= 1'b1;
                        end
                        is_tx <= 1'b0; st <= S_INTER; cnt <= '0;
                    end
                end
            end
            // ---------------------------------------------------------------- error frames
            S_ERRFLAG: begin
                cnt <= cnt + 4'd1;
                if (cnt == 4'd5) begin
                    st <= S_ERRDEL; cnt <= '0;
                    if (tec >= 9'd256) st <= S_BUSOFF;
                end
            end
            S_ERRDEL: begin
                // wait for the first recessive bit, then 7 more
                if (rxb) begin
                    cnt <= cnt + 4'd1;
                    if (cnt == 4'd7) begin st <= S_INTER; cnt <= '0; end
                end else cnt <= '0;
                if (tec >= 9'd256) st <= S_BUSOFF;
            end
            S_BUSOFF: begin
                if (rxb) begin
                    bo_bits <= bo_bits + 4'd1;
                    if (bo_bits == 4'd10) begin
                        bo_bits <= '0; bo_seq <= bo_seq + 8'd1;
                        if (bo_seq == 8'd127) begin st <= S_IDLE; tec <= '0; rec <= '0; bo_seq <= '0; end
                    end
                end else bo_bits <= '0;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
    assign fifo_wdata = {rid, ride, rrtr, rdlc, rdata};

    // ------------------------------------------------------------------ RX FIFO (BRAM)
    logic [98:0] fmem [16];
    logic [3:0]  wp, rp;
    logic [4:0]  count;
    logic [98:0] frd;
    logic        pop_d;
    logic [98:0] hold;
    wire do_pop = pop_req && count != 0;
    always_ff @(posedge clk) begin
        if (fifo_push && count != 5'd16) fmem[wp] <= fifo_wdata;
        frd <= fmem[rp];
    end
    always_ff @(posedge clk) begin
        if (rst) begin wp <= '0; rp <= '0; count <= '0; pop_d <= 1'b0; hold <= '0; end
        else begin : fifo_ctl
            logic push_ok; push_ok = fifo_push && count != 5'd16;
            if (push_ok) wp <= wp + 4'd1;
            if (do_pop) rp <= rp + 4'd1;
            count <= count + {4'b0, push_ok} - {4'b0, do_pop};
            pop_d <= do_pop;
            if (pop_d) hold <= frd;
        end
    end

    // ------------------------------------------------------------------ host read mux
    always_ff @(posedge clk) begin
        case (rd_addr)
            3'd0: rd_data <= {14'b0, sjw, 1'b0, tseg2, tseg1, brp};
            3'd1: rd_data <= {11'b0, count, 12'b0, bus_off, err_passive, tx_pending, count != 0};
            3'd2: rd_data <= {8'b0, rec, 7'b0, tec};
            3'd3: rd_data <= {1'b0, hold[68], hold[69], hold[98:70]};
            3'd4: rd_data <= {28'b0, hold[67:64]};
            3'd5: rd_data <= hold[31:0];
            3'd6: rd_data <= hold[63:32];
            default: rd_data <= '0;
        endcase
    end
endmodule
`undef GO_ERR
