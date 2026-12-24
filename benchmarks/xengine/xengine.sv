// xengine: X-engine (cross-multiply and accumulate stage) of an FX correlator for radio
// interferometry. For every frequency channel it forms the visibilities of all pairs of inputs,
//     V[i][j] = sum over time of x_i * conj(x_j),
// including the autocorrelations, and integrates them over acc_len frames. With the default
// parameters: 672 inputs (336 dual-polarization antennas), 226128 products per channel.
//
// Input stream (in_valid/in_ready, one beat = G samples, input g of the group in in_data[8g +: 8])
//   A sample is {re[7:4], im[3:0]}, two's complement, full range -8..7. The data are
//   corner-turned: T consecutive time samples of one group of G inputs (a window), then the next
//   group, ... M groups make a block (one channel), C blocks a frame:
//     for frame, for channel 0..C-1, for group 0..M-1, for time 0..T-1: beat
//   acc_len (0 means 65536) is sampled with the first beat of each integration.
// Output stream (out_valid/out_ready, one visibility per beat)
//   out_re, out_im: 32-bit signed sums; out_chan, out_i, out_j name the product x_i*conj(x_j).
//   Every unordered pair appears once per channel, in either orientation (out_i < out_j or >=).
//   The order is fixed by the hardware (tap, chain, block and group, cell); out_last marks the
//   last visibility of an integration.
//
// Architecture: windowed pipeline. Tap t = 0..(M-1)/2 correlates the group on the input with the
// group that came t windows earlier (one T-beat delay memory per tap). With M odd each pair of
// groups meets exactly once per block and all multipliers work on every beat. When fewer than t
// groups of the block have arrived, the tap still completes pairs of the previous block; the
// newer operand then comes from a delay memory of one whole block.
//   Tap 0 has G(G+1)/2 cells (products within a group), every other tap G*G.
//   Cell: a single real multiplier forms the complex product with packed operands
//     (a*2^16 + b) * (d*2^16 + c) = ad*2^32 + (ac+bd)*2^16 + bc      x_i = a+ib, x_j = c+id
//   Real part ac+bd is the middle field, imaginary part bc-ad the difference of the outer ones.
//   The packed product is accumulated over the window (the 16-bit fields hold up to 255 terms)
//   and copied to a shift register, chains of up to T cells emptying into one memory bank each.
//   Bank: unpacks the fields and adds them to the long-term accumulator memory. Two buffers:
//   one integrates while the other is read out.
// Timing: one beat per clock. An integration is complete only when the first (M-1)/2 windows of
//   the following frame have been supplied. If the output is not drained by the time a later
//   integration needs the buffer, in_ready stays low at that integration's first beat; no data
//   are lost. Sustained full rate needs acc_len*C*M*T clocks >= number of visibilities
//   (C*G*M*(G*M+1)/2): acc_len >= 85 with the defaults.
// rst (synchronous) restarts at frame 0; no beat is accepted during rst.
// Restrictions: G a power of 2, G >= 2; M odd, M >= 3; 2 <= T <= 255; C >= 1.

// One baseline: packed multiply, window accumulator, dump register
module xe_cell #(
    parameter int AW = 47
) (
    input  logic               clk,
    input  logic signed [20:0] p,
    input  logic signed [20:0] q,
    input  logic               en,        // the product register holds a valid product
    input  logic               first,     // ... which is the first one of a window
    input  logic               dump,
    input  logic [AW-1:0]      sh_in,
    output logic [AW-1:0]      sh_out
);
    logic signed [39:0]   prod;
    logic signed [AW-1:0] acc;
    always_ff @(posedge clk) begin
        prod <= p * q;
        if (en) acc <= first ? AW'(prod) : acc + AW'(prod);
        sh_out <= dump ? acc : sh_in;
    end
endmodule


// Long-term accumulator behind one chain of L cells; K windows per frame
module xe_bank #(
    parameter int AW = 47,
    parameter int L  = 128,
    parameter int K  = 84,
    parameter int RW = 14                 // width of the read address bus
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          dump,           // the chain is being loaded
    input  logic          k0,             // sampled with dump: first window of a frame,
    input  logic          keep,           //   result is to be used,
    input  logic          first,          //   overwrite instead of accumulate,
    input  logic          bufsel,         //   buffer
    input  logic [AW-1:0] sin,
    input  logic [1:0]    rd_sel,         // read-out owns the read port of buffer 0 / 1
    input  logic [RW-1:0] rd_addr,
    output logic [63:0]   rd_q0,
    output logic [63:0]   rd_q1
);
    localparam int D  = L * K;
    localparam int DW = $clog2(D);
    localparam int PW = $clog2(L + 1);

    // word counter: L consecutive words per window
    logic [PW-1:0] left;
    logic [DW-1:0] addr;
    logic          act, w_keep, w_first, w_buf;
    assign act = (left != 0);
    always_ff @(posedge clk) begin
        if (dump) begin
            left    <= PW'(L);
            addr    <= k0 ? '0 : addr + 1'b1;
            w_keep  <= keep;
            w_first <= first;
            w_buf   <= bufsel;
        end else if (act) begin
            left <= left - 1'b1;
            if (left != 1) addr <= addr + 1'b1;
        end
        if (rst) left <= '0;
    end

    // stage 1: offset all fields to non-negative so that they separate without borrows
    // stage 2: real and imaginary part, old sum; stage 3: new sum; stage 4: write
    logic [AW-1:0]        u;
    logic                 v1, v2, v3, f1, f2, b1, b2, b3;
    logic [DW-1:0]        a1, a2, a3;
    logic signed [15:0]   lo, mid;
    logic signed [AW-33:0] hi;
    logic signed [15:0]   re2;
    logic signed [16:0]   im2;
    logic [31:0]          re3, im3;
    logic [63:0]          q0, q1, old;
    assign lo  = {~u[15], u[14:0]};
    assign mid = {~u[31], u[30:16]};
    assign hi  = u[AW-1:32];
    assign old = f2 ? 64'd0 : b2 ? q1 : q0;
    always_ff @(posedge clk) begin
        u   <= sin + AW'(48'h0000_8000_8000);
        re2 <= mid;
        im2 <= 17'(lo) - 17'(hi);
        re3 <= old[63:32] + 32'(re2);
        im3 <= old[31:0]  + 32'(im2);
        a1 <= addr;    a2 <= a1; a3 <= a2;
        f1 <= w_first; f2 <= f1;
        b1 <= w_buf;   b2 <= b1; b3 <= b2;
        v1 <= act && w_keep && !rst;
        v2 <= v1 && !rst;
        v3 <= v2 && !rst;
    end

    logic [63:0] mem0 [0:D-1];
    logic [63:0] mem1 [0:D-1];
    logic [DW-1:0] ra0, ra1;
    assign ra0 = rd_sel[0] ? rd_addr[DW-1:0] : a1;
    assign ra1 = rd_sel[1] ? rd_addr[DW-1:0] : a1;
    always_ff @(posedge clk) begin
        if (v3 && !b3) mem0[a3] <= {re3, im3};
        q0 <= mem0[ra0];
    end
    always_ff @(posedge clk) begin
        if (v3 && b3) mem1[a3] <= {re3, im3};
        q1 <= mem1[ra1];
    end
    assign rd_q0 = q0;
    assign rd_q1 = q1;
endmodule


// Tap TAP of the pipeline; everything it passes on is delayed by one clock
module xe_tap #(
    parameter int TAP = 0,
    parameter int G   = 32,
    parameter int M   = 21,
    parameter int T   = 128,
    parameter int C   = 4,
    parameter int SW  = 5,
    parameter int TW  = 4,
    parameter int HW  = 3,
    parameter int RW  = 14
) (
    input  logic            clk,
    input  logic            rst,
    // beat: current samples, same input one block earlier, and TAP windows earlier
    input  logic            v_i,
    input  logic [G*8-1:0]  cur_i,
    input  logic [G*8-1:0]  blk_i,
    input  logic [G*8-1:0]  dly_i,
    input  logic [SW-1:0]   slot_i,       // group on cur_i
    input  logic            fb_i,         // first / last beat of the window
    input  logic            lb_i,
    input  logic            k0_i,         // first window of a frame
    input  logic [1:0]      cur_f_i,      // this block: {first frame of the integration, buffer}
    input  logic [3:0]      prv_f_i,      // block before: {exists, ends the integration, first, buffer}
    output logic            v_o,
    output logic [G*8-1:0]  cur_o,
    output logic [G*8-1:0]  blk_o,
    output logic [G*8-1:0]  dly_o,
    output logic [SW-1:0]   slot_o,
    output logic            fb_o,
    output logic            lb_o,
    output logic            k0_o,
    output logic [1:0]      cur_f_o,
    output logic [3:0]      prv_f_o,
    output logic            fin,          // the integration's last window for this tap is dumped
    // read-out request, and data returning two clocks behind it
    input  logic            rq_v_i,
    input  logic [TW-1:0]   rq_tap_i,
    input  logic [HW-1:0]   rq_ch_i,
    input  logic            rq_buf_i,
    input  logic [RW-1:0]   rq_addr_i,
    output logic            rq_v_o,
    output logic [TW-1:0]   rq_tap_o,
    output logic [HW-1:0]   rq_ch_o,
    output logic            rq_buf_o,
    output logic [RW-1:0]   rq_addr_o,
    input  logic            rt_v_i,
    input  logic [63:0]     rt_d_i,
    output logic            rt_v_o,
    output logic [63:0]     rt_d_o
);
    localparam int NCELL = (TAP == 0) ? G*(G+1)/2 : G*G;
    localparam int NCH   = (NCELL + T - 1) / T;
    localparam int AW    = 40 + $clog2(T);

    // ---------------------------------------------------------------- pipeline to the next tap
    always_ff @(posedge clk) begin
        v_o     <= v_i && !rst;
        cur_o   <= cur_i;
        blk_o   <= blk_i;
        slot_o  <= slot_i;
        fb_o    <= fb_i;
        lb_o    <= lb_i;
        k0_o    <= k0_i;
        cur_f_o <= cur_f_i;
        prv_f_o <= prv_f_i;
    end
    generate if (TAP < (M-1)/2) begin : g_dly
        logic [G*8-1:0]       dmem [0:T-1];
        logic [G*8-1:0]       dq;
        logic [$clog2(T)-1:0] dptr;
        always_ff @(posedge clk) begin
            if (v_i) dmem[dptr] <= dly_i;
            dq <= dmem[dptr];
            if (rst)      dptr <= '0;
            else if (v_i) dptr <= (dptr == T-1) ? '0 : dptr + 1'b1;
        end
        assign dly_o = dq;
    end else begin : g_nodly                   // nobody follows the last tap
        assign dly_o = '0;
    end endgenerate

    // ---------------------------------------------------------------- operand packing
    // a*2^16 + b with b sign-extended: upper field a - (b<0). Only 9 bits are distinct.
    logic           wrap;
    logic [8:0]     pa [0:G-1];
    logic [8:0]     pb [0:G-1];
    genvar g, n, h;
    generate
        if (TAP == 0) begin : g_nowrap
            assign wrap = 1'b0;
        end else begin : g_wrap
            assign wrap = (slot_i < TAP);
        end
        for (g = 0; g < G; g = g + 1) begin : g_op
            logic signed [3:0] a, b, c, d;
            logic [8:0]        pa_r, pb_r;
            assign {a, b} = wrap ? blk_i[8*g +: 8] : cur_i[8*g +: 8];
            assign {c, d} = dly_i[8*g +: 8];
            always_ff @(posedge clk) begin
                pa_r <= {5'(a) - 5'(b[3]), b};
                pb_r <= {5'(d) - 5'(c[3]), c};
            end
            assign pa[g] = pa_r;
            assign pb[g] = pb_r;
        end
    endgenerate

    // ---------------------------------------------------------------- window control
    logic       en1, en2, fb1, fb2, lb1, lb2, dump;
    logic [4:0] m1, m2, m3;                // {k0, exists, ends the integration, first, buffer}
    always_ff @(posedge clk) begin
        en1  <= v_i && !rst;
        en2  <= en1 && !rst;
        fb1  <= fb_i;
        fb2  <= fb1;
        lb1  <= lb_i;
        lb2  <= lb1;
        dump <= en2 && lb2 && !rst;
        m1   <= {k0_i, wrap ? prv_f_i : {2'b10, cur_f_i}};
        m2   <= m1;
        m3   <= m2;
    end
    logic slot_fin1, slot_fin2, slot_fin3;
    always_ff @(posedge clk) begin
        slot_fin1 <= (slot_i == SW'(TAP - 1));
        slot_fin2 <= slot_fin1;
        slot_fin3 <= slot_fin2;
    end
    assign fin = (TAP != 0) && dump && slot_fin3 && m3[3] && m3[2];

    // ---------------------------------------------------------------- cells
    // cell n of the tap: tap 0 n = r(r+1)/2 + c with c <= r, else n = r*G + c;
    // chain n/T, leaving the chain at position n%T
    wire [AW-1:0] sh [0:NCELL-1];
    genvar r, c;
    generate
        for (r = 0; r < G; r = r + 1) begin : g_r
            for (c = 0; c < ((TAP == 0) ? r + 1 : G); c = c + 1) begin : g_c
                localparam int N = (TAP == 0) ? r*(r+1)/2 + c : r*G + c;
                wire [AW-1:0] prev;
                if (N % T == T-1 || N == NCELL-1) begin : g_head
                    assign prev = '0;
                end else begin : g_link
                    assign prev = sh[N+1];
                end
                xe_cell #(.AW(AW)) u (
                    .clk(clk),
                    .p({pa[r][8:4], {12{pa[r][3]}}, pa[r][3:0]}),
                    .q({pb[c][8:4], {12{pb[c][3]}}, pb[c][3:0]}),
                    .en(en2), .first(fb2), .dump(dump), .sh_in(prev), .sh_out(sh[N]));
            end
        end
    endgenerate

    // ---------------------------------------------------------------- banks and read-out
    logic [1:0]    rd_sel;
    assign rd_sel = {rq_v_i && rq_buf_i, rq_v_i && !rq_buf_i};
    wire [63:0]    bq [0:NCH-1];
    logic          rbuf;
    generate for (h = 0; h < NCH; h = h + 1) begin : g_ch
        localparam int L = (h == NCH-1) ? NCELL - T*(NCH-1) : T;
        wire [63:0] q0, q1;
        xe_bank #(.AW(AW), .L(L), .K(C*M), .RW(RW)) u (
            .clk(clk), .rst(rst), .dump(dump), .k0(m3[4]), .keep(m3[3]), .first(m3[1]),
            .bufsel(m3[0]), .sin(sh[h*T]), .rd_sel(rd_sel), .rd_addr(rq_addr_i),
            .rd_q0(q0), .rd_q1(q1));
        assign bq[h] = rbuf ? q1 : q0;
    end endgenerate

    logic          hit;
    logic [HW-1:0] rch;
    logic [63:0]   bsel;
    always_comb begin
        bsel = '0;
        for (int i = 0; i < NCH; i++) if (rch == i) bsel = bsel | bq[i];
    end
    always_ff @(posedge clk) begin
        rq_v_o    <= rq_v_i && !rst;
        rq_tap_o  <= rq_tap_i;
        rq_ch_o   <= rq_ch_i;
        rq_buf_o  <= rq_buf_i;
        rq_addr_o <= rq_addr_i;
        hit       <= rq_v_i && (rq_tap_i == TAP) && !rst;
        rch       <= rq_ch_i;
        rbuf      <= rq_buf_i;
        rt_v_o    <= (hit || rt_v_i) && !rst;
        rt_d_o    <= hit ? bsel : rt_d_i;
    end
endmodule


// Read-out order: for tap, for chain, for window of the frame (channel, group), for position.
// One instance generates the memory addresses, a second one the tags at the output.
module xe_walk #(
    parameter int G  = 32,
    parameter int M  = 21,
    parameter int T  = 128,
    parameter int C  = 4,
    parameter int GW = 5,
    parameter int SW = 5,
    parameter int CW = 2,
    parameter int TW = 4,
    parameter int HW = 3,
    parameter int RW = 14
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          step,
    output logic [TW-1:0] tap,
    output logic [HW-1:0] ch,
    output logic [RW-1:0] addr,
    output logic [CW-1:0] chan,           // of the data: windows with grp < tap finish the block before
    output logic [SW-1:0] grp_i,
    output logic [SW-1:0] grp_j,
    output logic [GW-1:0] row,
    output logic [GW-1:0] col,
    output logic          last
);
    localparam int H    = (M - 1) / 2;
    localparam int N0   = G*(G+1)/2;
    localparam int N1   = G*G;
    localparam int NCH0 = (N0 + T - 1) / T;
    localparam int NCH1 = (N1 + T - 1) / T;
    localparam int LL0  = N0 - T*(NCH0-1);     // length of the last chain
    localparam int LL1  = N1 - T*(NCH1-1);
    localparam int PW   = $clog2(T);

    logic [PW-1:0] pos;
    logic [CW-1:0] blk;
    logic [SW-1:0] slot;
    logic [GW-1:0] row0, col0, row_n, col_n;   // first cell of the chain, next cell
    logic          t0, last_ch, last_pos, last_slot, last_blk, last_tap;

    assign t0        = (tap == 0);
    assign last_ch   = t0 ? (ch == NCH0-1) : (ch == NCH1-1);
    assign last_pos  = !last_ch ? (pos == T-1) : t0 ? (pos == LL0-1) : (pos == LL1-1);
    assign last_slot = (slot == M-1);
    assign last_blk  = (blk == C-1);
    assign last_tap  = (tap == H);
    assign last      = last_pos && last_slot && last_blk && last_ch && last_tap;
    always_comb begin
        row_n = row;
        col_n = col + 1'b1;
        if (col == (t0 ? row : GW'(G-1))) begin
            col_n = '0;
            row_n = row + 1'b1;                // wraps to 0 after the last cell
        end
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            tap  <= '0; ch   <= '0; addr <= '0;
            pos  <= '0; blk  <= '0; slot <= '0;
            row  <= '0; col  <= '0; row0 <= '0; col0 <= '0;
        end else if (step) begin
            pos  <= last_pos ? '0 : pos + 1'b1;
            addr <= addr + 1'b1;
            row  <= row_n;
            col  <= col_n;
            if (last_pos) begin
                slot <= last_slot ? '0 : slot + 1'b1;
                if (last_slot) blk <= last_blk ? '0 : blk + 1'b1;
                if (!(last_slot && last_blk)) begin
                    row <= row0;
                    col <= col0;
                end else begin
                    addr <= '0;
                    row0 <= row_n;
                    col0 <= col_n;
                    ch   <= last_ch ? '0 : ch + 1'b1;
                    if (last_ch) tap <= last_tap ? '0 : tap + 1'b1;
                end
            end
        end
    end

    logic wrap;
    assign wrap  = (slot < tap);
    assign chan  = !wrap ? blk : (blk == 0) ? CW'(C-1) : blk - 1'b1;
    assign grp_i = slot;
    assign grp_j = wrap ? SW'(slot + SW'(M) - tap) : SW'(slot - tap);
endmodule


module xengine #(
    parameter int G = 32,                 // inputs per beat
    parameter int M = 21,                 // groups
    parameter int T = 128,                // time samples per window
    parameter int C = 4,                  // frequency channels
    localparam int GW = $clog2(G),
    localparam int SW = $clog2(M),
    localparam int CW = (C > 1) ? $clog2(C) : 1
) (
    input  logic             clk,
    input  logic             rst,
    input  logic [15:0]      acc_len,
    input  logic             in_valid,
    output logic             in_ready,
    input  logic [G*8-1:0]   in_data,
    output logic             out_valid,
    input  logic             out_ready,
    output logic             out_last,
    output logic [CW-1:0]    out_chan,
    output logic [SW+GW-1:0] out_i,
    output logic [SW+GW-1:0] out_j,
    output logic [31:0]      out_re,
    output logic [31:0]      out_im
);
    localparam int H    = (M - 1) / 2;    // last tap
    localparam int TW   = $clog2(H + 1);
    localparam int NCHM = (G*G + T - 1) / T;
    localparam int HW   = (NCHM > 1) ? $clog2(NCHM) : 1;
    localparam int RW   = $clog2(T * M * C);
    localparam int PW   = $clog2(T);
    localparam int BW   = $clog2(M * T);

    // ---------------------------------------------------------------- input sequencing
    logic [PW-1:0] beat;
    logic [SW-1:0] slot;
    logic [CW-1:0] blk;
    logic [15:0]   frame, alen;
    logic          ibuf;                  // buffer of the integration being received
    logic          obuf;                  // buffer being read out, or next to be
    logic [1:0]    pend;                  // buffer holds an integration not yet read out
    logic          take, start, last_beat, last_slot, last_blk, last_frame, done;
    logic [15:0]   alen_now;

    assign last_beat  = (beat == T-1);
    assign last_slot  = (slot == M-1);
    assign last_blk   = (blk == C-1);
    assign start      = (beat == 0) && (slot == 0) && (blk == 0) && (frame == 0);
    assign alen_now   = start ? acc_len : alen;
    assign last_frame = (frame == alen_now - 16'd1);
    assign in_ready   = !rst && !(start && pend[ibuf]);
    assign take       = in_valid && in_ready;

    logic            v0, fb0, lb0, k00;
    logic [G*8-1:0]  x0, blkq;
    logic [SW-1:0]   slot0;
    logic [1:0]      cur_f;
    logic [3:0]      prv_f;
    logic [3:0]      prev;                // flags of the previous block
    logic [BW-1:0]   bptr;
    logic [G*8-1:0]  bmem [0:M*T-1];
    always_ff @(posedge clk) begin
        if (take) bmem[bptr] <= in_data;
        blkq <= bmem[bptr];
    end
    always_ff @(posedge clk) begin
        v0    <= take;
        x0    <= in_data;
        slot0 <= slot;
        fb0   <= (beat == 0);
        lb0   <= last_beat;
        k00   <= (slot == 0) && (blk == 0);
        cur_f <= {frame == 0, ibuf};
        prv_f <= prev;
        if (take) begin
            if (start) alen <= acc_len;
            bptr <= (bptr == M*T-1) ? '0 : bptr + 1'b1;
            beat <= last_beat ? '0 : beat + 1'b1;
            if (last_beat) slot <= last_slot ? '0 : slot + 1'b1;
            if (last_beat && last_slot) begin
                blk  <= last_blk ? '0 : blk + 1'b1;
                prev <= {1'b1, last_blk && last_frame, frame == 0, ibuf};
                if (last_blk) begin
                    frame <= last_frame ? '0 : frame + 1'b1;
                    if (last_frame) ibuf <= !ibuf;
                end
            end
        end
        for (int i = 0; i < 2; i++) begin
            if (take && last_beat && last_slot && last_blk && last_frame && ibuf == i) pend[i] <= 1'b1;
            else if (done && obuf == i) pend[i] <= 1'b0;
        end
        if (rst) begin
            v0    <= 1'b0;
            bptr  <= '0;
            beat  <= '0;
            slot  <= '0;
            blk   <= '0;
            frame <= '0;
            ibuf  <= 1'b0;
            prev  <= '0;
            pend  <= '0;
        end
    end

    // ---------------------------------------------------------------- taps
    wire            t_v   [0:H+1];
    wire [G*8-1:0]  t_cur [0:H+1];
    wire [G*8-1:0]  t_blk [0:H+1];
    wire [G*8-1:0]  t_dly [0:H+1];
    wire [SW-1:0]   t_slot[0:H+1];
    wire            t_fb  [0:H+1];
    wire            t_lb  [0:H+1];
    wire            t_k0  [0:H+1];
    wire [1:0]      t_cf  [0:H+1];
    wire [3:0]      t_pf  [0:H+1];
    wire            t_fin [0:H];
    wire            q_v   [0:H+1];
    wire [TW-1:0]   q_tap [0:H+1];
    wire [HW-1:0]   q_ch  [0:H+1];
    wire            q_buf [0:H+1];
    wire [RW-1:0]   q_addr[0:H+1];
    wire            r_v   [0:H+1];
    wire [63:0]     r_d   [0:H+1];

    assign t_v[0]    = v0;
    assign t_cur[0]  = x0;
    assign t_blk[0]  = blkq;
    assign t_dly[0]  = x0;
    assign t_slot[0] = slot0;
    assign t_fb[0]   = fb0;
    assign t_lb[0]   = lb0;
    assign t_k0[0]   = k00;
    assign t_cf[0]   = cur_f;
    assign t_pf[0]   = prv_f;
    assign r_v[0]    = 1'b0;
    assign r_d[0]    = '0;
    genvar t;
    generate for (t = 0; t <= H; t = t + 1) begin : g_tap
        xe_tap #(.TAP(t), .G(G), .M(M), .T(T), .C(C), .SW(SW), .TW(TW), .HW(HW), .RW(RW)) u (
            .clk(clk), .rst(rst),
            .v_i(t_v[t]), .cur_i(t_cur[t]), .blk_i(t_blk[t]), .dly_i(t_dly[t]), .slot_i(t_slot[t]),
            .fb_i(t_fb[t]), .lb_i(t_lb[t]), .k0_i(t_k0[t]), .cur_f_i(t_cf[t]), .prv_f_i(t_pf[t]),
            .v_o(t_v[t+1]), .cur_o(t_cur[t+1]), .blk_o(t_blk[t+1]), .dly_o(t_dly[t+1]), .slot_o(t_slot[t+1]),
            .fb_o(t_fb[t+1]), .lb_o(t_lb[t+1]), .k0_o(t_k0[t+1]), .cur_f_o(t_cf[t+1]), .prv_f_o(t_pf[t+1]),
            .fin(t_fin[t]),
            .rq_v_i(q_v[t]), .rq_tap_i(q_tap[t]), .rq_ch_i(q_ch[t]), .rq_buf_i(q_buf[t]), .rq_addr_i(q_addr[t]),
            .rq_v_o(q_v[t+1]), .rq_tap_o(q_tap[t+1]), .rq_ch_o(q_ch[t+1]), .rq_buf_o(q_buf[t+1]),
            .rq_addr_o(q_addr[t+1]),
            .rt_v_i(r_v[t]), .rt_d_i(r_d[t]), .rt_v_o(r_v[t+1]), .rt_d_o(r_d[t+1]));
    end endgenerate

    // ---------------------------------------------------------------- read-out
    // The last tap finishes an integration last. Its chains need T clocks to empty, the banks
    // four more to write. Requests are limited so that the output FIFO can take every answer.
    localparam int FD = 32;               // more than the read latency, H + 5 clocks
    localparam int FW = $clog2(FD);
    logic                 reading, wait_v, issue, rd_last;
    logic [$clog2(T+8)-1:0] wait_n;
    logic [FW:0]          credit;         // free FIFO entries not yet promised
    logic                 pop;
    logic [TW-1:0]        w_tap;
    logic [HW-1:0]        w_ch;
    logic [RW-1:0]        w_addr;

    assign issue = reading && (credit != 0);
    xe_walk #(.G(G), .M(M), .T(T), .C(C), .GW(GW), .SW(SW), .CW(CW), .TW(TW), .HW(HW), .RW(RW)) u_req (
        .clk(clk), .rst(rst), .step(issue), .tap(w_tap), .ch(w_ch), .addr(w_addr),
        .chan(), .grp_i(), .grp_j(), .row(), .col(), .last(rd_last));
    assign q_v[0]    = issue;
    assign q_tap[0]  = w_tap;
    assign q_ch[0]   = w_ch;
    assign q_buf[0]  = obuf;
    assign q_addr[0] = w_addr;

    always_ff @(posedge clk) begin
        if (t_fin[H]) begin
            wait_v <= 1'b1;
            wait_n <= '0;
        end else if (wait_v) begin
            wait_n <= wait_n + 1'b1;
            if (wait_n == T+6) begin
                wait_v  <= 1'b0;
                reading <= 1'b1;
            end
        end
        if (issue && rd_last) reading <= 1'b0;
        if (done) obuf <= !obuf;
        credit <= credit + (FW+1)'(pop) - (FW+1)'(issue);
        if (rst) begin
            wait_v  <= 1'b0;
            reading <= 1'b0;
            obuf    <= 1'b0;
            credit  <= (FW+1)'(FD);
        end
    end

    logic [63:0]   fifo [0:FD-1];
    logic [FW-1:0] fwp, frp;
    logic [FW:0]   fcnt;
    logic          push;
    assign push = r_v[H+1];
    assign pop  = (fcnt != 0) && (!out_valid || out_ready);
    always_ff @(posedge clk) begin
        if (push) fifo[fwp] <= r_d[H+1];
        if (pop) {out_re, out_im} <= fifo[frp];
        if (push) fwp <= fwp + 1'b1;
        if (pop)  frp <= frp + 1'b1;
        fcnt <= fcnt + (FW+1)'(push) - (FW+1)'(pop);
        if (pop)            out_valid <= 1'b1;
        else if (out_ready) out_valid <= 1'b0;
        if (rst) begin
            fwp       <= '0;
            frp       <= '0;
            fcnt      <= '0;
            out_valid <= 1'b0;
        end
    end

    logic          ostep;
    logic [SW-1:0] o_gi, o_gj;
    logic [GW-1:0] o_r, o_c;
    assign ostep = out_valid && out_ready;
    assign done  = ostep && out_last;
    xe_walk #(.G(G), .M(M), .T(T), .C(C), .GW(GW), .SW(SW), .CW(CW), .TW(TW), .HW(HW), .RW(RW)) u_tag (
        .clk(clk), .rst(rst), .step(ostep), .tap(), .ch(), .addr(),
        .chan(out_chan), .grp_i(o_gi), .grp_j(o_gj), .row(o_r), .col(o_c), .last(out_last));
    assign out_i = {o_gi, o_r};
    assign out_j = {o_gj, o_c};
endmodule
