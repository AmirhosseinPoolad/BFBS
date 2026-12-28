// Polyphase separable video scaler: 3 x 10-bit colour, one pixel per clock in and out, independent
// horizontal and vertical ratios (up or down), run-time programmable geometry and filters.
//
//   s_* -> raster_fix -> horizontal FIR -> ring of LINES line buffers -> vertical FIR -> FIFO -> m_*
//
// Function (all indices from 0). For each axis with input size I and output size O:
//   pos(k) = INIT + k * STEP          (20 fraction bits)
//   c(k)   = floor(pos(k)),  phase(k) = top 6 fraction bits of pos(k) (truncated)
//   out(k) = sum over t = 0..TAPS-1 of coef[phase(k)][t] * in(clamp(c(k) - TAPS/2 + 1 + t, 0, I-1))
// The horizontal result is rounded to 2 fraction bits and saturated to a signed 14-bit value, so filter
// overshoot survives until the vertical filter; the vertical result is rounded (half up) to an integer
// and clipped to 0..1023. For the usual centre-aligned scaling STEP = I/O and INIT = (STEP - 1)/2;
// add 1/128 to INIT to round the phase to nearest instead of truncating it.
//
// Streams: AXI4-Stream video. Transfer on valid && ready; user marks the first pixel of a frame, last
// the final pixel of each line; data = {c2, c1, c0}. The scaler treats the three colours alike (4:4:4).
// The output frame is always complete and exactly O_W x O_H. Malformed input is repaired:
//   short line  (early last)            rest of the line repeats its last pixel      status[0]
//   long line   (last late or missing)  pixels up to and including last are dropped  status[1]
//   short frame (user inside a frame)   rest of the old frame repeats its last used pixel, then the
//                                       new frame starts                             status[2]
//   pixels between frames               dropped until the next user                  status[3]
//
// Configuration port: write when cfg_we; cfg_rdata returns register cfg_addr one clock later.
//   0x000 IN_SIZE   {height-1 [27:16], width-1 [11:0]}      0x001 OUT_SIZE  same layout
//   0x002 H_STEP    unsigned 4.20                           0x003 H_INIT    signed 5.20
//   0x004 V_STEP    unsigned 4.20                           0x005 V_INIT    signed 5.20
//   0x006 BANK      {V bank, H bank}
//   0x007 STATUS    [3:0] sticky flags above, write 1 to clear; [31:16] frames started since reset
//   0x800 + {axis (1 = V), bank, tap[2:0], phase[5:0]}  coefficient, signed 2.14, write only
// Registers are sampled when a frame starts, which can be some time after its first pixel was accepted
// into the input buffer; the count in STATUS tells when the settings of a frame may be overwritten.
// Each axis has two coefficient banks: load the one not in use, then switch BANK. Up to two frames can
// be in the pipeline, so a bank is free once the second frame after its last user has started, or
// when busy is low. busy is high from the second clock after a pixel is accepted while anything is in
// the input buffer or a frame is in the pipeline, up to the clock after the last output transfer.
//
// Throughput: with STEP = I/O the horizontal stage spends at most max(I_W, O_W) + TAPS_H + 2 clocks per
// input line and the vertical stage O_W clocks per output line, and both run concurrently if LINES is at
// least TAPS_V + 2; with TAPS_V + 1 a new line also waits for the vertical stage to release a buffer. Pixels are accepted while a line
// buffer is free; a frame can be filtered horizontally while the previous one is still leaving.
// Latency is set by the vertical window: the first output line needs lines 0..c(0)+TAPS_V/2.
//
// Limits: with TAPS taps the filter cannot band-limit reductions far beyond TAPS/2 : 1, which then alias
// (the arithmetic stays exact up to the maximum step of just under 16). MAX_W is a power of two <= 4096;
// TAPS_H and TAPS_V are even, 2..8; LINES >= TAPS_V + 1.
module scaler_poly #(
    parameter int MAX_W  = 4096,
    parameter int TAPS_H = 4,
    parameter int TAPS_V = 4,
    parameter int LINES  = 6
) (
    input  logic        clk,
    input  logic        rst,          // synchronous; clears registers, not the coefficient memories

    input  logic        cfg_we,
    input  logic [11:0] cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        busy,         // see below

    input  logic        s_valid,
    output logic        s_ready,
    input  logic [29:0] s_data,
    input  logic        s_user,
    input  logic        s_last,

    output logic        m_valid,
    input  logic        m_ready,
    output logic [29:0] m_data,
    output logic        m_user,
    output logic        m_last
);
    localparam int BPC = 10;                   // bits per colour
    localparam int IB  = 14;                   // intermediate sample: signed, 2 fraction bits
    localparam int CB  = 16;                   // coefficient: signed 2.14
    localparam int XW  = $clog2(MAX_W);
    localparam int YW  = 12;
    localparam int FR  = 20;                   // position fraction bits
    localparam int PB  = 6;                    // phase bits
    localparam int SLW = $clog2(LINES);

    logic frame_start, frame_ok;               // configuration is sampled on frame_start

    // ---------------------------------------------------------------- registers
    logic [XW-1:0]    r_iw, r_ow;
    logic [YW-1:0]    r_ih, r_oh;
    logic [FR+3:0]    r_hstep, r_vstep;
    logic [FR+4:0]    r_hinit, r_vinit;
    logic [1:0]       r_bank;
    logic [3:0]       status, status_set;
    logic [15:0]      frames;                  // frames started since reset
    wire              reg_we = cfg_we && !cfg_addr[11];
    wire              coef_we = cfg_we && cfg_addr[11];

    always_ff @(posedge clk) begin
        if (rst) begin
            r_iw <= '0; r_ih <= '0; r_ow <= '0; r_oh <= '0;
            r_hstep <= '0; r_vstep <= '0; r_hinit <= '0; r_vinit <= '0;
            r_bank <= '0; status <= '0; frames <= '0;
        end else begin
            if (reg_we) case (cfg_addr[10:0])
                11'd0: begin r_iw <= cfg_wdata[XW-1:0]; r_ih <= cfg_wdata[16 +: YW]; end
                11'd1: begin r_ow <= cfg_wdata[XW-1:0]; r_oh <= cfg_wdata[16 +: YW]; end
                11'd2: r_hstep <= cfg_wdata[FR+3:0];
                11'd3: r_hinit <= cfg_wdata[FR+4:0];
                11'd4: r_vstep <= cfg_wdata[FR+3:0];
                11'd5: r_vinit <= cfg_wdata[FR+4:0];
                11'd6: r_bank  <= cfg_wdata[1:0];
                default: ;
            endcase
            status <= (status & ~((reg_we && cfg_addr[10:0] == 11'd7) ? cfg_wdata[3:0] : 4'd0))
                      | status_set;
            if (frame_start) frames <= frames + 1'b1;
        end
        case (cfg_addr[2:0])
            3'd0:    cfg_rdata <= {4'd0, r_ih, 16'(r_iw)};
            3'd1:    cfg_rdata <= {4'd0, r_oh, 16'(r_ow)};
            3'd2:    cfg_rdata <= 32'(r_hstep);
            3'd3:    cfg_rdata <= 32'($signed(r_hinit));
            3'd4:    cfg_rdata <= 32'(r_vstep);
            3'd5:    cfg_rdata <= 32'($signed(r_vinit));
            3'd6:    cfg_rdata <= 32'(r_bank);
            default: cfg_rdata <= {frames, 12'd0, status};
        endcase
    end

    // ---------------------------------------------------------------- input raster
    logic          px_valid, px_ready;
    logic [29:0]   px_data;
    logic          fix_busy;
    logic [XW-1:0] a_iw, a_ow, b_ow;           // a_: frame in the horizontal stage, b_: vertical
    logic [YW-1:0] a_ih, a_oh, b_ih, b_oh;
    logic [FR+3:0] a_hstep, a_vstep, b_vstep;
    logic [FR+4:0] a_hinit, a_vinit, b_vinit;
    logic [1:0]    a_bank;
    logic          b_bank;

    raster_fix #(.XW(XW), .YW(YW)) u_fix (
        .clk, .rst, .s_valid, .s_ready, .s_data, .s_user, .s_last,
        .frame_ok, .frame_start, .w_m1(a_iw), .h_m1(a_ih),
        .px_valid, .px_ready, .px_data, .busy(fix_busy), .status_set);

    // a_ registers are handed to the vertical stage when it has finished the previous frame
    logic h_busy, v_busy, v_pend, v_go, v_load;
    wire  v_take = v_pend && !v_busy && !v_go;
    assign frame_ok = !v_pend && !h_busy;
    always_ff @(posedge clk) begin
        if (rst) begin
            v_pend <= 1'b0; v_go <= 1'b0;
        end else begin
            if (frame_start) v_pend <= 1'b1;
            else if (v_take) v_pend <= 1'b0;
            if (v_take)      v_go <= 1'b1;
            else if (v_load) v_go <= 1'b0;
        end
        if (frame_start) begin
            a_iw <= r_iw; a_ih <= r_ih; a_ow <= r_ow; a_oh <= r_oh;
            a_hstep <= r_hstep; a_hinit <= r_hinit; a_vstep <= r_vstep; a_vinit <= r_vinit;
            a_bank <= r_bank;
        end
        if (v_take) begin
            b_ih <= a_ih; b_ow <= a_ow; b_oh <= a_oh;
            b_vstep <= a_vstep; b_vinit <= a_vinit; b_bank <= a_bank[1];
        end
    end

    // ---------------------------------------------------------------- horizontal filter
    localparam int HL = 4 + $clog2(TAPS_H);    // emit to filtered pixel
    logic              h_load, h_shift, h_new, h_emit, h_last;
    logic [PB-1:0]     h_phase;
    logic              slot_free;
    logic [TAPS_H-1:0][29:0] hw, hw1, hw2;     // pixel window, [0] = leftmost
    logic [TAPS_H*CB-1:0]    hc;
    logic [HL-1:0]     hv_p, hl_p;
    logic [3*IB-1:0]   h_out;

    resample_ctl #(.TAPS(TAPS_H), .CW(XW), .FR(FR), .PB(PB)) u_hctl (
        .clk, .rst, .start_ok(slot_free), .n_in_m1(a_iw), .n_out_m1(a_ow),
        .init(a_hinit), .step(a_hstep),
        .item_valid(px_valid), .item_ready(px_ready), .load(h_load), .shift(h_shift), .shift_new(h_new),
        .emit_valid(h_emit), .emit_ready(1'b1), .emit_phase(h_phase), .emit_last(h_last), .busy(h_busy));

    always_ff @(posedge clk) begin
        if (h_load) hw <= {TAPS_H{px_data}};
        else if (h_shift) hw <= {h_new ? px_data : hw[TAPS_H-1], hw[TAPS_H-1:1]};
        hw1 <= hw;
        hw2 <= hw1;
        hl_p <= {hl_p[HL-2:0], h_last};
        if (rst) hv_p <= '0;
        else     hv_p <= {hv_p[HL-2:0], h_emit};
    end

    coef_ram #(.TAPS(TAPS_H), .CB(CB), .AW(PB+1)) u_hcoef (
        .clk, .we(coef_we && !cfg_addr[10]), .wtap(cfg_addr[8:6]),
        .waddr({cfg_addr[9], cfg_addr[5:0]}), .wdata(cfg_wdata[CB-1:0]),
        .raddr({a_bank[0], h_phase}), .coef(hc));

    for (genvar c = 0; c < 3; c++) begin : hf
        logic [TAPS_H*(BPC+1)-1:0] x;
        for (genvar t = 0; t < TAPS_H; t++) begin : tp
            assign x[t*(BPC+1) +: BPC+1] = {1'b0, hw2[t][c*BPC +: BPC]};
        end
        fir_dot #(.TAPS(TAPS_H), .DB(BPC+1), .CB(CB), .SH(12), .OB(IB),
                  .LO(-(1 << (IB-1))), .HI((1 << (IB-1)) - 1)) u_fir (
            .clk, .x, .c(hc), .y(h_out[c*IB +: IB]));
    end

    // ---------------------------------------------------------------- line buffers
    // Slots are allocated, filled and handed to the vertical window in ring order. A slot stays busy
    // from the start of its line in the horizontal stage until it leaves the vertical window.
    logic [LINES-1:0]  slot_busy, win_now, win_next;
    logic [SLW-1:0]    alloc_slot, fill_slot, next_slot;
    logic [XW-1:0]     fill_x;
    logic [SLW:0]      avail;                  // complete lines not yet in the vertical window
    logic              win_valid;
    logic [TAPS_V-1:0][SLW-1:0] vw, vw_next;   // slots of the vertical window, [0] = top
    logic              v_shift, v_new;
    logic              line_take;
    logic [XW-1:0]     vx;
    logic [LINES-1:0][3*IB-1:0] lb_q;
    wire               line_done = hv_p[HL-1] && hl_p[HL-1];

    function automatic logic [SLW-1:0] ring_inc(input logic [SLW-1:0] s);
        ring_inc = (s == SLW'(LINES - 1)) ? '0 : s + 1'b1;
    endfunction

    assign slot_free = !slot_busy[alloc_slot];
    assign vw_next = v_load ? {TAPS_V{next_slot}} : {v_new ? next_slot : vw[TAPS_V-1], vw[TAPS_V-1:1]};
    for (genvar l = 0; l < LINES; l++) begin : sl
        logic [TAPS_V-1:0] in_now, in_next;
        for (genvar t = 0; t < TAPS_V; t++) begin : tp
            assign in_now[t]  = vw[t] == SLW'(l);
            assign in_next[t] = vw_next[t] == SLW'(l);
        end
        assign win_now[l]  = win_valid && |in_now;
        assign win_next[l] = |in_next;

        logic [3*IB-1:0] mem [0:MAX_W-1];
        logic [3*IB-1:0] q;
        always_ff @(posedge clk) begin
            if (hv_p[HL-1] && fill_slot == SLW'(l)) mem[fill_x] <= h_out;
            q <= mem[vx];
        end
        assign lb_q[l] = q;

        always_ff @(posedge clk) begin
            if (rst) slot_busy[l] <= 1'b0;
            else if (h_load && alloc_slot == SLW'(l)) slot_busy[l] <= 1'b1;
            else if ((v_load || v_shift) && win_now[l] && !win_next[l]) slot_busy[l] <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            alloc_slot <= '0; fill_slot <= '0; next_slot <= '0; fill_x <= '0; avail <= '0;
            win_valid <= 1'b0;
        end else begin
            if (h_load) alloc_slot <= ring_inc(alloc_slot);
            if (hv_p[HL-1]) fill_x <= hl_p[HL-1] ? '0 : fill_x + 1'b1;
            if (line_done) fill_slot <= ring_inc(fill_slot);
            if (line_take) next_slot <= ring_inc(next_slot);
            avail <= avail + (SLW+1)'(line_done) - (SLW+1)'(line_take);
            if (v_load) win_valid <= 1'b1;
        end
        if (v_load || v_shift) vw <= vw_next;
    end

    // ---------------------------------------------------------------- vertical filter
    localparam int VL = 4 + $clog2(TAPS_V);    // read address to filtered pixel
    localparam int FA = 5;                     // output FIFO address bits
    logic              v_emit, v_last, v_first, line_ready;
    logic [PB-1:0]     v_phase;
    logic [FA:0]       credit;                 // FIFO places not yet promised to a pixel
    logic [TAPS_V-1:0][SLW-1:0]  vw1;
    logic [TAPS_V-1:0][3*IB-1:0] vt;
    logic [TAPS_V*CB-1:0]        vc;
    logic [VL-1:0]     vv_p, vu_p, vl_p;
    logic [29:0]       v_out;
    logic              fifo_rd;

    // one line pass per emitted position; the window moves on the last read of the pass
    wire v_issue = v_emit && credit != 0;
    wire vx_end  = vx == b_ow;

    resample_ctl #(.TAPS(TAPS_V), .CW(YW), .FR(FR), .PB(PB)) u_vctl (
        .clk, .rst, .start_ok(v_go), .n_in_m1(b_ih), .n_out_m1(b_oh),
        .init(b_vinit), .step(b_vstep),
        .item_valid(avail != 0), .item_ready(line_ready), .load(v_load), .shift(v_shift), .shift_new(v_new),
        .emit_valid(v_emit), .emit_ready(v_issue && vx_end), .emit_phase(v_phase), .emit_last(v_last),
        .busy(v_busy));
    assign line_take = line_ready && avail != 0;

    always_ff @(posedge clk) begin
        if (rst) begin
            vx <= '0; vv_p <= '0; credit <= (FA+1)'(1 << FA);
        end else begin
            if (v_issue) vx <= vx_end ? '0 : vx + 1'b1;
            vv_p <= {vv_p[VL-2:0], v_issue};
            credit <= credit + (FA+1)'(fifo_rd) - (FA+1)'(v_issue);
        end
        if (v_load) v_first <= 1'b1;
        else if (v_issue) v_first <= 1'b0;
        vu_p <= {vu_p[VL-2:0], v_first};
        vl_p <= {vl_p[VL-2:0], vx_end};
        vw1  <= vw;
        for (int t = 0; t < TAPS_V; t++) vt[t] <= lb_q[vw1[t]];
    end

    coef_ram #(.TAPS(TAPS_V), .CB(CB), .AW(PB+1)) u_vcoef (
        .clk, .we(coef_we && cfg_addr[10]), .wtap(cfg_addr[8:6]),
        .waddr({cfg_addr[9], cfg_addr[5:0]}), .wdata(cfg_wdata[CB-1:0]),
        .raddr({b_bank, v_phase}), .coef(vc));

    for (genvar c = 0; c < 3; c++) begin : vf
        logic [TAPS_V*IB-1:0] x;
        for (genvar t = 0; t < TAPS_V; t++) begin : tp
            assign x[t*IB +: IB] = vt[t][c*IB +: IB];
        end
        fir_dot #(.TAPS(TAPS_V), .DB(IB), .CB(CB), .SH(16), .OB(BPC), .LO(0), .HI((1 << BPC) - 1)) u_fir (
            .clk, .x, .c(vc), .y(v_out[c*BPC +: BPC]));
    end

    // ---------------------------------------------------------------- output FIFO
    logic [31:0]   fmem [0:(1<<FA)-1];
    logic [31:0]   fq;
    logic [FA-1:0] fwp, frp;
    logic [FA:0]   fcnt;
    assign fifo_rd = fcnt != 0 && (!m_valid || m_ready);
    always_ff @(posedge clk) begin
        if (vv_p[VL-1]) fmem[fwp] <= {vu_p[VL-1], vl_p[VL-1], v_out};
        if (fifo_rd) fq <= fmem[frp];
        if (rst) begin
            fwp <= '0; frp <= '0; fcnt <= '0; m_valid <= 1'b0;
        end else begin
            if (vv_p[VL-1]) fwp <= fwp + 1'b1;
            if (fifo_rd)    frp <= frp + 1'b1;
            fcnt <= fcnt + (FA+1)'(vv_p[VL-1]) - (FA+1)'(fifo_rd);
            m_valid <= fifo_rd || (m_valid && !m_ready);
        end
    end
    assign {m_user, m_last, m_data} = fq;

    always_ff @(posedge clk)
        busy <= !rst && (fix_busy || h_busy || v_pend || v_go || v_busy || !credit[FA] || m_valid);
endmodule

// Turns the input stream into frames of exactly (w_m1+1) x (h_m1+1) pixels, repairing malformed ones.
// frame_start pulses when the first pixel of a frame is at the head and frame_ok is high; the geometry
// inputs must be valid from the following clock until the last pixel has been taken.
module raster_fix #(
    parameter int XW = 12,
    parameter int YW = 12
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          s_valid,
    output logic          s_ready,
    input  logic [29:0]   s_data,
    input  logic          s_user,
    input  logic          s_last,
    input  logic          frame_ok,
    output logic          frame_start,
    input  logic [XW-1:0] w_m1,
    input  logic [YW-1:0] h_m1,
    output logic          px_valid,
    input  logic          px_ready,
    output logic [29:0]   px_data,
    output logic          busy,
    output logic [3:0]    status_set
);
    // two-entry input buffer, so that s_ready comes from a register
    logic [31:0] e0, e1;
    logic        v0, v1, pop;
    wire         push = s_valid && s_ready;
    assign s_ready = !v1;
    always_ff @(posedge clk) begin
        if (rst) begin
            v0 <= 1'b0; v1 <= 1'b0;
        end else if (pop || !v0) begin
            v0 <= v1 || push;
            v1 <= 1'b0;
        end else if (push) v1 <= 1'b1;
        if (pop || !v0) e0 <= v1 ? e1 : {s_user, s_last, s_data};
        if (push) e1 <= {s_user, s_last, s_data};
    end
    wire        h_user = e0[31];
    wire        h_last = e0[30];

    logic          active;                     // inside a frame
    logic          first;                      // next pixel is the first of the frame
    logic          pad;                        // repeating the last pixel to the end of the line
    logic          fill;                       // repeating the last pixel to the end of the frame
    logic          skip, skip_end;             // dropping the tail of a long line (of the last line)
    logic [29:0]   held;                       // last pixel passed on
    logic [XW-1:0] x;
    logic [YW-1:0] y;

    wire early_user = v0 && h_user && !first;
    wire use_held   = pad || fill || early_user;
    wire eol        = x == w_m1;
    wire eof        = eol && y == h_m1;
    wire taken      = px_valid && px_ready;
    wire long_line  = taken && !use_held && eol && !h_last;
    wire short_line = taken && !use_held && !eol && h_last;

    assign px_valid    = active && !skip && (use_held || v0);
    assign px_data     = use_held ? held : e0[29:0];
    assign frame_start = !active && v0 && h_user && frame_ok;
    assign pop         = v0 && (!active ? !h_user : skip ? !h_user : px_ready && !use_held);
    assign busy        = active || v0;
    assign status_set  = {!active && v0 && !h_user,
                          active && !skip && !pad && !fill && early_user && taken,
                          long_line, short_line};

    always_ff @(posedge clk) begin
        if (rst) begin
            active <= 1'b0; first <= 1'b0; pad <= 1'b0; fill <= 1'b0; skip <= 1'b0; skip_end <= 1'b0;
            x <= '0; y <= '0;
        end else if (!active) begin
            active <= frame_start;
            first  <= 1'b1;
            pad <= 1'b0; fill <= 1'b0; skip <= 1'b0; skip_end <= 1'b0;
            x <= '0; y <= '0;
        end else if (skip) begin
            if (v0 && (h_user || h_last)) begin
                skip <= 1'b0;
                if (skip_end) active <= 1'b0;
            end
        end else if (taken) begin
            first <= 1'b0;
            x     <= eol ? '0 : x + 1'b1;
            if (eol) y <= y + 1'b1;
            pad   <= !eol && (pad || short_line);
            if (early_user && !pad) fill <= 1'b1;
            if (long_line) begin
                skip <= 1'b1; skip_end <= eof;
            end else if (eof) active <= 1'b0;
        end
        if (taken) held <= px_data;
    end
endmodule

// Position control for one axis. Items (pixels of a line, or lines of a frame) enter a window of TAPS
// places whose right edge is item c + TAPS/2 for centre c; the owner of the window acts on load (all
// places take the item) and shift (move by one; the free place takes the item, or repeats its old
// content when shift_new is low). emit_valid says that the window fits the current output position; the
// window may move in the clock in which the emit is accepted. All n_in items are consumed, also those
// beyond the last output position. A window filled with the last item only fits every later position,
// so the control always terminates whatever init and step are.
module resample_ctl #(
    parameter int TAPS = 4,
    parameter int CW   = 12,
    parameter int FR   = 20,
    parameter int PB   = 6
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          start_ok,            // a new sequence may begin
    input  logic [CW-1:0] n_in_m1,
    input  logic [CW-1:0] n_out_m1,
    input  logic [FR+4:0] init,                // signed 5.FR
    input  logic [FR+3:0] step,                // unsigned 4.FR
    input  logic          item_valid,
    output logic          item_ready,
    output logic          load,
    output logic          shift,
    output logic          shift_new,
    output logic          emit_valid,
    input  logic          emit_ready,
    output logic [PB-1:0] emit_phase,
    output logic          emit_last,
    output logic          busy
);
    localparam int IW = CW + 6;                // integer part: up to 2^CW steps of 16, signed
    localparam int TW = $clog2(TAPS);

    logic                 run, all_in, out_done;
    logic signed [IW-1:0] edge_c;              // largest centre served by the window
    logic [IW+FR-1:0]     pos, pos_next;       // current and following output position
    logic [CW-1:0]        in_cnt, out_cnt;     // index of the newest item, of the current output
    logic [TW-1:0]        tail;                // repeats of the last item so far

    wire settled   = tail == TW'(TAPS - 1);
    wire fits      = settled || $signed(pos[FR +: IW]) <= edge_c;
    wire fits_next = settled || $signed(pos_next[FR +: IW]) <= edge_c;
    wire fire      = emit_valid && emit_ready;
    wire finished  = out_done || (fire && emit_last);
    wire more      = !finished && !(fire ? fits_next : fits);   // window must move for the next output
    wire take      = item_valid && item_ready;

    assign emit_valid = run && !out_done && fits;
    assign emit_phase = pos[FR-1 -: PB];
    assign emit_last  = out_cnt == n_out_m1;
    assign item_ready = run ? !all_in && (finished || more) : start_ok;
    assign load       = !run && take;
    assign shift_new  = run && take;
    assign shift      = shift_new || (run && all_in && more);
    assign busy       = run;

    wire [IW+FR-1:0] pos_base = load ? (IW+FR)'($signed(init)) : pos_next;
    always_ff @(posedge clk) begin
        if (load) begin
            edge_c  <= -IW'(TAPS / 2);
            in_cnt  <= '0;
            out_cnt <= '0;
            tail    <= '0;
            all_in  <= n_in_m1 == '0;
            out_done <= 1'b0;
        end else begin
            if (shift) edge_c <= edge_c + 1'b1;
            if (shift_new) begin
                in_cnt <= in_cnt + 1'b1;
                all_in <= in_cnt + 1'b1 == n_in_m1;
            end else if (shift) tail <= tail + 1'b1;
            if (fire) out_cnt <= out_cnt + 1'b1;
            if (fire && emit_last) out_done <= 1'b1;
        end
        if (load || fire) begin
            pos      <= pos_base;
            pos_next <= pos_base + (IW+FR)'(step);
        end
        if (rst) run <= 1'b0;
        else if (load) run <= 1'b1;
        else if (finished && (all_in || (take && in_cnt + 1'b1 == n_in_m1))) run <= 1'b0;
    end
endmodule

// One coefficient memory per tap, read together. Output two clocks after the address.
module coef_ram #(
    parameter int TAPS = 4,
    parameter int CB   = 16,
    parameter int AW   = 7
) (
    input  logic               clk,
    input  logic               we,
    input  logic [2:0]         wtap,
    input  logic [AW-1:0]      waddr,
    input  logic [CB-1:0]      wdata,
    input  logic [AW-1:0]      raddr,
    output logic [TAPS*CB-1:0] coef
);
    for (genvar t = 0; t < TAPS; t++) begin : tp
        logic [CB-1:0] mem [0:(1<<AW)-1];
        logic [CB-1:0] q, r;
        always_ff @(posedge clk) begin
            if (we && wtap == 3'(t)) mem[waddr] <= wdata;
            q <= mem[raddr];
            r <= q;
        end
        assign coef[t*CB +: CB] = r;
    end
endmodule

// y = saturate(round(sum x[t] * c[t] / 2^SH), LO, HI); signed inputs, rounding half up.
// Latency 2 + ceil(log2(TAPS)): product register, adder tree registered per level, output register.
module fir_dot #(
    parameter int TAPS = 4,
    parameter int DB   = 14,
    parameter int CB   = 16,
    parameter int SH   = 14,
    parameter int OB   = 14,
    parameter int LO   = 0,
    parameter int HI   = 1023
) (
    input  logic               clk,
    input  logic [TAPS*DB-1:0] x,
    input  logic [TAPS*CB-1:0] c,
    output logic [OB-1:0]      y
);
    localparam int LV = $clog2(TAPS);
    localparam int PW = DB + CB;
    localparam int SW = PW + LV;
    localparam int RW = SW + 1 - SH;

    for (genvar l = 0; l <= LV; l++) begin : lv
        localparam int N = (TAPS + (1 << l) - 1) >> l;       // terms left after l levels
        logic [N-1:0][PW+l-1:0] s;
        for (genvar i = 0; i < N; i++) begin : n
            if (l == 0) begin : mul
                wire signed [DB-1:0] xi = x[i*DB +: DB];
                wire signed [CB-1:0] ci = c[i*CB +: CB];
                always_ff @(posedge clk) s[i] <= xi * ci;
            end else begin : add
                wire signed [PW+l-2:0] a = lv[l-1].s[2*i];
                if (2*i + 1 < ((TAPS + (1 << (l-1)) - 1) >> (l-1))) begin : two
                    wire signed [PW+l-2:0] b = lv[l-1].s[2*i+1];
                    always_ff @(posedge clk) s[i] <= (PW+l)'(a) + (PW+l)'(b);
                end else begin : one
                    always_ff @(posedge clk) s[i] <= (PW+l)'(a);
                end
            end
        end
    end

    wire signed [SW-1:0] sum = lv[LV].s[0];
    wire signed [SW:0]   rnd = (SW+1)'(sum) + (SW+1)'(1 << (SH-1));
    wire signed [RW-1:0] r   = rnd[SW:SH];
    always_ff @(posedge clk)
        y <= r < RW'(LO) ? OB'(LO) : r > RW'(HI) ? OB'(HI) : r[OB-1:0];
endmodule
