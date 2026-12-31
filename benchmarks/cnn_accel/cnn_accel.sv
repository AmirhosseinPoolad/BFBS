// cnn_accel: int8 convolutional neural network accelerator that runs a program of layers from on-chip memories.
//
// Data are organized in words of CH channels (128 with the defaults). In each clock the accelerator reads one
// input word (one pixel, CH channels) and multiplies it with CH x CH weights: CH*CH = 16384 multiply-accumulates
// on 8192 multipliers. Results stay in CH accumulators (one per output channel) until the whole
// kernel window has been read, then they are requantized to int8 and written back as one output word.
//
// Layer operations (op), for output pixel (oy, ox), channel c = CH*og + i, window position (ky, kx):
//   input pixel     y = oy*stride_y - pad_t + ky*dil_y,  x = ox*stride_x - pad_l + kx*dil_x; outside of the
//                   in_h x in_w picture every channel reads pad_val (so right and bottom padding need no field)
//   0 convolution   acc = sum over ky, kx and all in_groups*CH input channels of w * in
//   1 grouped       same, but output group og sees input group og only; a depthwise layer is a grouped one
//                   with diagonal weights (w = 0 unless input channel = output channel)
//   2 sum pooling   acc = sum over ky, kx of in[channel c] (average pooling after requantization)
//   3 max pooling   acc = max over ky, kx of in[channel c]
//   output          out = min(act_max, max(act_min, out_zp + floor((acc + bias[c]) * M[c] / 2^S[c] + 1/2)))
//   Input zero points are not subtracted: with pad_val = zero point their effect is a constant that belongs into bias.
//   in, out, pad_val, out_zp, act_min, act_max: int8; w: -127..127 (-128 is not allowed);
//   bias: int32; M: 16 bits unsigned; S: 0..63; act_min <= act_max. acc + bias must fit into 32 bits (guaranteed for up to
//   2^17/CH input words per window if |bias| < 2^24).
//
// Memories, written through the host port (h_valid/h_ready, h_sel, h_addr, h_data) and kept over reset
//   h_sel 0  feature memory, FD words of CH bytes      h_addr = {word, bank}, bank = channels BC*bank + 0..BC-1
//   h_sel 1  weights, WD words per output channel      h_addr = {word, output channel i, bank}, bank as above
//   h_sel 2  bias/scale, QD entries per output channel h_addr = {entry, output channel i},
//                                                      h_data = {S[5:0], M[15:0], bias[31:0]}
//   h_sel 3  layer descriptors, 64 layers of 4 words   h_addr = {layer, word}, 64 bits each:
//     word 0  {24'b0, act_max[7:0], act_min[7:0], out_zp[7:0], pad_val[7:0], 6'b0, op[1:0]}
//     word 1  {q_base[15:0], w_base[15:0], out_base[15:0], in_base[15:0]}
//     word 2  {out_h[15:0], out_w[15:0], in_h[15:0], in_w[15:0]}                             1..4095 each
//     word 3  {16'b0, pad_t[3:0], pad_l[3:0], dil_y[3:0], dil_x[3:0], stride_y[3:0], stride_x[3:0], kh[3:0], kw[3:0],
//              out_groups[7:0], in_groups[7:0]}                         sizes, strides, dilations >= 1
//   Feature word of (y, x, group g): in_base + (y*in_w + x)*in_groups + g, same form for the output with out_groups.
//   Weights: word w_base + ((og*kh + ky)*kw + kx)*in_groups + ig (grouped: w_base + (og*kh + ky)*kw + kx).
//   bias, M, S of group og: entry q_base + og. For op 1..3 in_groups must equal out_groups.
//   Word and entry numbers wrap around at the size of the memory. The output words of a layer must not overlap its input words.
//   All memories may be written while layers run, as long as the running layers do not use the
//   addresses. A feature write waits (h_ready low) while the array writes to the same bank.
// Running: start (accepted while busy is low) executes layers first..last in order (63 is followed by 0). done is high for one clock
//   when the last result has been written; busy falls in the same clock. Everything accepted by the host port before
//   start is in effect.
// Reading (rd_valid/rd_ready, rd_addr = {word, bank}): the data follow on rd_data with rd_dvalid in the fourth clock after the
//   request was accepted. Requests wait while the array reads the feature memory. A feature write is seen by reads accepted from the
//   next clock on in which h_ready is high.
// Timing: a layer takes out_h*out_w*out_groups*kh*kw*n + 48 + log2(CH/8) + CH/BC clocks,
//   n = in_groups for op 0 and n = 1 for the other operations.
//
// Architecture: the output channels are divided into CH/BC columns of BC lanes. Input words and control
//   move from column to column with one register each, results are written by each column into its own
//   bank of the feature memory. One multiplier serves two lanes: (w1*2^18 + w0) * x holds both products, and sums of
//   eight of them, in separate fields.
// rst (synchronous) aborts a run; out words of the running layer may have been written. Host writes accepted
//   before rst are completed, reads are dropped.
// Restrictions: CH, BC, FD, WD, QD powers of 2; BC >= 8; CH >= 2*BC; 2 <= FD, WD, QD <= 65536.

// Signed adder tree over N = 2^k terms, one register per level
module cnn_tree #(
    parameter int N  = 8,
    parameter int IW = 18,
    parameter int OW = IW + $clog2(N)
) (
    input  logic                 clk,
    input  logic [N*IW-1:0]      d,
    output logic signed [OW-1:0] q
);
    generate if (N == 1) begin : g_leaf
        assign q = d;
    end else begin : g_node
        logic signed [OW-2:0] a, b;
        cnn_tree #(.N(N/2), .IW(IW)) lo (.clk(clk), .d(d[0        +: (N/2)*IW]), .q(a));
        cnn_tree #(.N(N/2), .IW(IW)) hi (.clk(clk), .d(d[(N/2)*IW +: (N/2)*IW]), .q(b));
        always_ff @(posedge clk) q <= OW'(a) + OW'(b);
    end endgenerate
endmodule


// Two input channels of two lanes: two multipliers, each forming (w1*2^18 + w0) * x
module cnn_mul2 (
    input  logic               clk,
    input  logic [15:0]        w1,         // weights of the upper lane
    input  logic [15:0]        w0,         // weights of the lower lane
    input  logic [15:0]        x,          // one clock after the weights
    output logic signed [34:0] a
);
    logic signed [25:0] wa, wb;
    logic signed [33:0] ma, mb;
    wire signed [7:0]   xa = x[7:0];
    wire signed [7:0]   xb = x[15:8];
    always_ff @(posedge clk) begin         // a negative lower field borrows one from the upper field
        wa <= {w1[7:0]  - 8'(w0[7]),  {10{w0[7]}},  w0[7:0]};
        wb <= {w1[15:8] - 8'(w0[15]), {10{w0[15]}}, w0[15:8]};
        ma <= wa * xa;
        mb <= wb * xb;
        a  <= ma + mb;
    end
endmodule


// Eight input channels of two lanes: weight memories, eight multipliers, both partial dot products
module cnn_dot8 #(
    parameter int WAW = 9
) (
    input  logic               clk,
    input  logic               we0,
    input  logic               we1,
    input  logic [WAW-1:0]     waddr,
    input  logic [63:0]        wdata,
    input  logic [WAW-1:0]     raddr,
    input  logic [63:0]        x,          // two clocks after raddr
    output logic signed [17:0] s0,         // seven clocks after raddr
    output logic signed [17:0] s1
);
    logic [63:0] mem0 [0:(1<<WAW)-1];
    logic [63:0] mem1 [0:(1<<WAW)-1];
    logic [63:0] q0, q1;
    always_ff @(posedge clk) begin
        if (we0) mem0[waddr] <= wdata;
        q0 <= mem0[raddr];
    end
    always_ff @(posedge clk) begin
        if (we1) mem1[waddr] <= wdata;
        q1 <= mem1[raddr];
    end

    wire signed [34:0]  a0, a1, a2, a3;    // sum1*2^18 + sum0, |sum0| < 2^17 up to the last level
    logic signed [35:0] b0, b1, sum;
    cnn_mul2 u0 (.clk(clk), .w1(q1[15:0]),  .w0(q0[15:0]),  .x(x[15:0]),  .a(a0));
    cnn_mul2 u1 (.clk(clk), .w1(q1[31:16]), .w0(q0[31:16]), .x(x[31:16]), .a(a1));
    cnn_mul2 u2 (.clk(clk), .w1(q1[47:32]), .w0(q0[47:32]), .x(x[47:32]), .a(a2));
    cnn_mul2 u3 (.clk(clk), .w1(q1[63:48]), .w0(q0[63:48]), .x(x[63:48]), .a(a3));
    always_ff @(posedge clk) begin
        b0  <= a0 + a1;
        b1  <= a2 + a3;
        sum <= b0 + b1;
        s0  <= sum[17:0];
        s1  <= sum[35:18] + 18'(sum[17]);
    end
endmodule


// Accumulator and requantization of one output channel
module cnn_lane #(
    parameter int DW  = 22,
    parameter int QAW = 8
) (
    input  logic                 clk,
    input  logic [1:0]           op,
    input  logic signed [7:0]    zp,
    input  logic signed [7:0]    amin,
    input  logic signed [7:0]    amax,
    // stage A: term of the window
    input  logic                 v,
    input  logic                 first,
    input  logic signed [DW-1:0] dot,
    input  logic signed [7:0]    x,
    input  logic [QAW-1:0]       qraddr,
    // scale memory write
    input  logic                 qwe,
    input  logic [QAW-1:0]       qwaddr,
    input  logic [53:0]          qwdata,
    output logic [7:0]           y          // ten clocks after the last term
);
    logic [53:0] qmem [0:(1<<QAW)-1];
    logic [53:0] qq;
    always_ff @(posedge clk) begin
        if (qwe) qmem[qwaddr] <= qwdata;
        qq <= qmem[qraddr];
    end

    logic signed [31:0] acc, term;
    assign term = op[1] ? 32'(x) : 32'(dot);
    always_ff @(posedge clk)
        if (v) begin
            if (first)            acc <= term;
            else if (op == 2'd3)  acc <= (term > acc) ? term : acc;
            else                  acc <= acc + term;
        end

    logic signed [31:0] s;
    logic [15:0]        m1;
    logic [5:0]         sh1, sh2, sh3;
    logic [2:0]         sh4;
    logic signed [32:0] ph, pl;             // s = sh*2^16 + sl, two products
    logic signed [47:0] p;
    logic signed [48:0] a, b, r;            // one fraction bit
    logic signed [9:0]  c;
    logic signed [10:0] d;
    logic               fits;
    assign fits = (r[48:10] == '0) || (r[48:10] == '1);
    always_ff @(posedge clk) begin
        s   <= acc + $signed(qq[31:0]);
        m1  <= qq[47:32];
        sh1 <= qq[53:48];
        ph  <= $signed(s[31:16]) * $signed({1'b0, m1});
        pl  <= $signed({1'b0, s[15:0]}) * $signed({1'b0, m1});
        sh2 <= sh1;
        p   <= 48'({ph, 16'd0}) + 48'(pl);
        sh3 <= sh2;
        a   <= $signed({p, 1'b0}) >>> {sh3[5:3], 3'b000};
        sh4 <= sh3[2:0];
        b   <= a >>> sh4;
        r   <= b + 1'b1;                    // cannot overflow: b is even when it is not shifted
        c   <= fits ? r[10:1] : {r[48], {9{~r[48]}}};
        d   <= 11'(c) + 11'(zp);
        y   <= (d < 11'(amin)) ? amin : (d > 11'(amax)) ? amax : d[7:0];
    end
endmodule


// One column: BC lanes with all their weights
module cnn_column #(
    parameter int COL = 0,
    parameter int CH  = 128,
    parameter int BC  = 16,
    parameter int FAW = 16,
    parameter int WAW = 9,
    parameter int QAW = 8,
    parameter int LW  = 7,
    parameter int HAW = 19
) (
    input  logic                clk,
    input  logic                rst,
    input  logic [1:0]          op,
    input  logic [7:0]          zp,
    input  logic [7:0]          amin,
    input  logic [7:0]          amax,
    // input word and control, passed on to the next column
    input  logic [CH*8-1:0]     x_i,
    input  logic [3:0]          f_i,        // {last of the layer, last, first of the window, valid}
    input  logic [WAW-1:0]      wa_i,
    input  logic [QAW-1:0]      qa_i,
    input  logic [FAW-1:0]      oa_i,
    output logic [CH*8-1:0]     x_o,
    output logic [3:0]          f_o,
    output logic [WAW-1:0]      wa_o,
    output logic [QAW-1:0]      qa_o,
    output logic [FAW-1:0]      oa_o,
    // weight and scale writes, passed on
    input  logic [1:0]          hv_i,       // {scale, weight}
    input  logic [HAW-1:0]      ha_i,
    input  logic [BC*8-1:0]     hd_i,
    output logic [1:0]          hv_o,
    output logic [HAW-1:0]      ha_o,
    output logic [BC*8-1:0]     hd_o,
    // results
    output logic                y_v,
    output logic                y_fin,
    output logic [FAW-1:0]      y_a,
    output logic [BC*8-1:0]     y_d
);
    localparam int NB = CH / BC;                    // banks per weight word
    localparam int NW = $clog2(NB);
    localparam int CW = $clog2(BC);
    localparam int TD = 7 + $clog2(CH/8);           // input register to complete dot product
    localparam int TY = TD + 10;                    // ... to the result byte
    genvar i, j, k;

    logic [CH*8-1:0]  x1, x2;
    logic             we_w, we_q;
    logic [HAW-1:0]   wra;
    logic [BC*8-1:0]  wrd;
    wire  [LW-1:0]    wlane = ha_o[NW +: LW];       // output channel of a weight write
    wire  [LW-1:0]    qlane = ha_o[0 +: LW];
    always_ff @(posedge clk) begin
        x_o  <= x_i;
        f_o  <= rst ? 4'd0 : f_i;
        wa_o <= wa_i;
        qa_o <= qa_i;
        oa_o <= oa_i;
        hv_o <= hv_i;                              // no reset: what was accepted is written
        ha_o <= ha_i;
        hd_o <= hd_i;
        x1   <= x_o;
        x2   <= x1;
        we_w <= hv_o[0] && (wlane >> CW) == COL;
        we_q <= hv_o[1] && (qlane >> CW) == COL;
        wra  <= ha_o;
        wrd  <= hd_o;
    end

    // control, delayed; index = clocks after the input register
    logic [TY:0]    vq, lq, zq;                     // valid, last of the window, last of the layer
    logic [TD:0]    fq;
    wire [FAW-1:0]  oaq [0:TY];
    wire [QAW-1:0]  qaq [0:TD];
    assign oaq[0] = oa_o;
    assign qaq[0] = qa_o;
    always_ff @(posedge clk) begin
        vq[TY:1] <= rst ? '0 : vq[TY-1:0];
        lq[TY:1] <= rst ? '0 : lq[TY-1:0];
        zq[TY:1] <= rst ? '0 : zq[TY-1:0];
        fq[TD:1] <= fq[TD-1:0];
    end
    assign vq[0] = f_o[0];
    assign fq[0] = f_o[1];
    assign lq[0] = f_o[2];
    assign zq[0] = f_o[3];
    generate
        for (i = 1; i <= TY; i = i + 1) begin : g_oa
            logic [FAW-1:0] r;
            always_ff @(posedge clk) r <= oaq[i-1];
            assign oaq[i] = r;
        end
        for (i = 1; i <= TD; i = i + 1) begin : g_qa
            logic [QAW-1:0] r;
            always_ff @(posedge clk) r <= qaq[i-1];
            assign qaq[i] = r;
        end
    endgenerate
    assign y_v   = vq[TY] && lq[TY];
    assign y_fin = zq[TY];
    assign y_a   = oaq[TY];

    generate
        for (i = 0; i < BC/2; i = i + 1) begin : g_pair
            wire [CH/8*18-1:0]           d0, d1;
            wire signed [18+TD-8:0]      dot0, dot1;
            for (j = 0; j < CH/8; j = j + 1) begin : g_d
                localparam int BK = j / (BC/8);     // bank and byte group of these eight channels
                localparam int BG = j % (BC/8);
                wire sel = (wra[0 +: NW] == BK) && (wra[NW+1 +: CW-1] == i);
                wire signed [17:0] s0, s1;
                cnn_dot8 #(.WAW(WAW)) u (
                    .clk(clk), .we0(we_w && sel && !wra[NW]), .we1(we_w && sel && wra[NW]),
                    .waddr(wra[NW+LW +: WAW]), .wdata(wrd[64*BG +: 64]),
                    .raddr(wa_o), .x(x2[64*j +: 64]), .s0(s0), .s1(s1));
                assign d0[18*j +: 18] = s0;
                assign d1[18*j +: 18] = s1;
            end
            cnn_tree #(.N(CH/8), .IW(18)) u_t0 (.clk(clk), .d(d0), .q(dot0));
            cnn_tree #(.N(CH/8), .IW(18)) u_t1 (.clk(clk), .d(d1), .q(dot1));
            for (k = 0; k < 2; k = k + 1) begin : g_lane
                localparam int L = 2*i + k;
                // the lane's own channel for pooling
                logic [TD*8-1:0] xd;
                always_ff @(posedge clk) xd <= {xd[TD*8-9:0], x_o[8*(COL*BC + L) +: 8]};
                cnn_lane #(.DW(18+TD-7), .QAW(QAW)) u (
                    .clk(clk), .op(op), .zp(zp), .amin(amin), .amax(amax),
                    .v(vq[TD]), .first(fq[TD]), .dot(k == 0 ? dot0 : dot1), .x(xd[TD*8-1 -: 8]), .qraddr(qaq[TD]),
                    .qwe(we_q && wra[0 +: CW] == L), .qwaddr(wra[LW +: QAW]), .qwdata(wrd[53:0]),
                    .y(y_d[8*L +: 8]));
            end
        end
    endgenerate
endmodule


module cnn_accel #(
    parameter int CH = 128,                 // channels per word = output channels computed in parallel
    parameter int BC = 16,                  // channels per bank and column
    parameter int FD = 65536,               // feature memory, words of CH bytes
    parameter int WD = 512,                 // weight words per output channel
    parameter int QD = 256,                 // bias/scale entries per output channel
    localparam int NB  = CH / BC,
    localparam int NW  = $clog2(NB),
    localparam int LW  = $clog2(CH),
    localparam int FAW = $clog2(FD),
    localparam int WAW = $clog2(WD),
    localparam int QAW = $clog2(QD),
    localparam int H1  = (FAW > WAW + LW) ? FAW + NW : WAW + LW + NW,
    localparam int H2  = (QAW + LW > 8) ? QAW + LW : 8,
    localparam int HAW = (H1 > H2) ? H1 : H2
) (
    input  logic                clk,
    input  logic                rst,

    input  logic                h_valid,
    output logic                h_ready,
    input  logic [1:0]          h_sel,
    input  logic [HAW-1:0]      h_addr,
    input  logic [BC*8-1:0]     h_data,

    input  logic                rd_valid,
    output logic                rd_ready,
    input  logic [FAW+NW-1:0]   rd_addr,
    output logic                rd_dvalid,
    output logic [BC*8-1:0]     rd_data,

    input  logic                start,
    input  logic [5:0]          first,
    input  logic [5:0]          last,
    output logic                busy,
    output logic                done
);
    genvar g;

    // ------------------------------------------------------------------ host write port
    logic             hv;
    logic [1:0]       hs;
    logic [HAW-1:0]   ha;
    logic [BC*8-1:0]  hd;
    logic             hgo;
    wire  [NB-1:0]    yv;                           // array writes per bank
    wire              hfb = hv && hs == 2'd0;
    wire  [NB-1:0]    hbank = NB'(1) << ha[NW-1:0]; // bank of a feature write
    assign hgo     = !(hfb && |(yv & hbank));
    assign h_ready = !rst && (!hv || hgo);
    always_ff @(posedge clk) begin
        if (h_ready) begin
            hv <= h_valid;
            hs <= h_sel;
            ha <= h_addr;
            hd <= h_data;
        end
        if (rst) hv <= hv && !hgo;                  // an accepted write that has to wait is not lost
    end

    // ------------------------------------------------------------------ layer control
    logic [63:0] dmem [0:255];
    logic [63:0] dq;
    logic [5:0]  layer, layer_end;
    logic [4:0]  cnt;
    always_ff @(posedge clk) begin
        if (hv && hs == 2'd3) dmem[ha[7:0]] <= hd[63:0];
        dq <= dmem[{layer, cnt[1:0]}];
    end

    typedef enum logic [2:0] {S_IDLE, S_FETCH, S_SETUP, S_ORIGIN, S_RUN, S_WAIT} state_t;
    state_t state;
    logic        fin;                               // last result of the layer is being written

    logic [1:0]  op;
    logic [7:0]  pad_val, zp, amin, amax, ig_n, og_n;
    logic [15:0] in_base, out_base, w_base, q_base;
    logic [11:0] in_w, in_h, out_w, out_h;
    logic [3:0]  kw, kh, str_x, str_y, dil_x, dil_y, pad_l, pad_t;

    // address steps, computed one after the other on one multiplier; modulo the memory size
    logic [2:0]     mop;                            // which product
    logic [1:0]     mph;                            // operands, product, store
    logic [15:0]    ma, mb, mp;
    logic [FAW-1:0] line, step_x, step_y, dstep_x, dstep_y, org_x, org_y;

    // loop counters: input group, window, output group, output pixel
    logic [7:0]         ig, og;
    logic [3:0]         kx, ky;
    logic [11:0]        ox, oy;
    logic signed [16:0] x, y, x0, y0;               // input coordinates: current, window origin
    logic [FAW-1:0]     a_kx, a_ky, a_win, a_row;   // word of (y, x), of (y, x0), of (y0, x0), of (y0, first x0)
    logic [WAW-1:0]     wa;
    logic [FAW-1:0]     oa;
    logic               l_ig, l_kx, l_ky, l_og, l_ox, l_oy, wfirst;
    assign l_ig = (op != 2'd0) || (ig == ig_n - 1'b1);
    assign l_kx = (kx == kw - 1'b1);
    assign l_ky = (ky == kh - 1'b1);
    assign l_og = (og == og_n - 1'b1);
    assign l_ox = (ox == out_w - 1'b1);
    assign l_oy = (oy == out_h - 1'b1);
    wire run = (state == S_RUN);
    wire wend = l_ig && l_kx && l_ky;               // last word of a window
    wire signed [16:0] xs = -17'(pad_l);
    wire signed [16:0] ys = -17'(pad_t);

    always_ff @(posedge clk) begin
        done <= 1'b0;
        case (state)
            S_IDLE: begin
                layer     <= first;
                layer_end <= last;
                cnt       <= '0;
                if (start) state <= S_FETCH;
            end
            S_FETCH: begin                          // word cnt-1 is on dq
                cnt <= cnt + 1'b1;
                case (cnt)
                    5'd1: {amax, amin, zp, pad_val, op} <= {dq[39:8], dq[1:0]};
                    5'd2: {q_base, w_base, out_base, in_base} <= dq;
                    5'd3: {out_h, out_w, in_h, in_w} <= {dq[59:48], dq[43:32], dq[27:16], dq[11:0]};
                    5'd4: begin
                        {pad_t, pad_l, dil_y, dil_x, str_y, str_x, kh, kw, og_n, ig_n} <= dq[47:0];
                        state <= S_SETUP;
                    end
                    default: ;
                endcase
                mop <= '0;
                mph <= '0;
            end
            S_SETUP: begin
                mph <= (mph == 2'd2) ? 2'd0 : mph + 1'b1;
                if (mph == 2'd2) begin
                    mop <= mop + 1'b1;
                    case (mop)
                        3'd0: line    <= FAW'(mp);
                        3'd1: step_x  <= FAW'(mp);
                        3'd2: dstep_x <= FAW'(mp);
                        3'd3: org_x   <= FAW'(mp);
                        3'd4: step_y  <= FAW'(mp);
                        3'd5: dstep_y <= FAW'(mp);
                        default: begin
                            org_y <= FAW'(mp);
                            state <= S_ORIGIN;
                        end
                    endcase
                end
                a_row <= FAW'(in_base) - org_x;
            end
            S_ORIGIN: begin
                a_row <= a_row - org_y;
                a_win <= a_row - org_y;
                a_ky  <= a_row - org_y;
                a_kx  <= a_row - org_y;
                x     <= xs;
                x0    <= xs;
                y     <= ys;
                y0    <= ys;
                wa    <= WAW'(w_base);
                oa    <= FAW'(out_base);
                {ig, og, kx, ky, ox, oy} <= '0;
                wfirst <= 1'b1;
                state <= S_RUN;
            end
            S_RUN: begin
                wa     <= wa + 1'b1;
                wfirst <= wend;
                ig     <= l_ig ? '0 : ig + 1'b1;
                if (l_ig) begin
                    kx <= l_kx ? '0 : kx + 1'b1;
                    if (!l_kx) begin
                        x    <= x + 17'(dil_x);
                        a_kx <= a_kx + dstep_x;
                    end else begin
                        ky <= l_ky ? '0 : ky + 1'b1;
                        x  <= x0;
                        if (!l_ky) begin
                            y    <= y + 17'(dil_y);
                            a_ky <= a_ky + dstep_y;
                            a_kx <= a_ky + dstep_y;
                        end else begin              // window complete
                            oa   <= oa + 1'b1;
                            og   <= l_og ? '0 : og + 1'b1;
                            y    <= y0;
                            a_ky <= a_win;
                            a_kx <= a_win;
                            if (l_og) begin         // next output pixel
                                wa <= WAW'(w_base);
                                ox <= l_ox ? '0 : ox + 1'b1;
                                if (!l_ox) begin
                                    x     <= x0 + 17'(str_x);
                                    x0    <= x0 + 17'(str_x);
                                    a_win <= a_win + step_x;
                                    a_ky  <= a_win + step_x;
                                    a_kx  <= a_win + step_x;
                                end else begin
                                    oy    <= oy + 1'b1;
                                    x     <= xs;
                                    x0    <= xs;
                                    y     <= y0 + 17'(str_y);
                                    y0    <= y0 + 17'(str_y);
                                    a_row <= a_row + step_y;
                                    a_win <= a_row + step_y;
                                    a_ky  <= a_row + step_y;
                                    a_kx  <= a_row + step_y;
                                    if (l_oy) state <= S_WAIT;
                                end
                            end
                        end
                    end
                end
            end
            default: begin                          // S_WAIT: results are on their way
                cnt <= '0;
                if (fin) begin
                    layer <= layer + 1'b1;
                    state <= S_FETCH;
                    if (layer == layer_end) begin
                        state <= S_IDLE;
                        done  <= 1'b1;
                    end
                end
            end
        endcase
        if (rst) begin
            state <= S_IDLE;
            done  <= 1'b0;
        end
    end
    assign busy = (state != S_IDLE);

    always_ff @(posedge clk) begin
        case (mop)
            3'd0:    {ma, mb} <= {4'd0, in_w,   8'd0, ig_n};
            3'd1:    {ma, mb} <= {12'd0, str_x, 8'd0, ig_n};
            3'd2:    {ma, mb} <= {12'd0, dil_x, 8'd0, ig_n};
            3'd3:    {ma, mb} <= {12'd0, pad_l, 8'd0, ig_n};
            3'd4:    {ma, mb} <= {12'd0, str_y, 16'(line)};
            3'd5:    {ma, mb} <= {12'd0, dil_y, 16'(line)};
            default: {ma, mb} <= {12'd0, pad_t, 16'(line)};
        endcase
        mp <= ma * mb;
    end

    // ------------------------------------------------------------------ feature memory read
    // stage 0: address; 1: address register of the memory, shared with the host; 2, 3: data; then column 0
    logic [3:0]     f0, f1, f2, f3;
    logic           p0, p1, p2, p3;                 // padding instead of data
    logic [FAW-1:0] ra0, ra1, oa0, oa1, oa2, oa3;
    logic [WAW-1:0] wa0, wa1, wa2, wa3;
    logic [QAW-1:0] qa0, qa1, qa2, qa3;
    logic           rv1, rv2, rv3;
    logic [NW-1:0]  rb1, rb2, rb3;
    wire [CH*8-1:0] fq;
    logic [BC*8-1:0] rsel;
    assign rd_ready = !rst && !(f0[0] && !p0);
    always_ff @(posedge clk) begin
        f0  <= (run && !rst) ? {wend && l_og && l_ox && l_oy, wend, wfirst, 1'b1} : 4'd0;
        p0  <= (x < 0) || (y < 0) || (x >= $signed({5'd0, in_w})) || (y >= $signed({5'd0, in_h}));
        ra0 <= a_kx + ((op == 2'd0) ? FAW'(ig) : FAW'(og));
        wa0 <= wa;
        qa0 <= QAW'(q_base) + QAW'(og);
        oa0 <= oa;
        ra1 <= (f0[0] && !p0) ? ra0 : rd_addr[NW +: FAW];
        {f1, p1, wa1, qa1, oa1} <= {rst ? 4'd0 : f0, p0, wa0, qa0, oa0};
        {f2, p2, wa2, qa2, oa2} <= {rst ? 4'd0 : f1, p1, wa1, qa1, oa1};
        {f3, p3, wa3, qa3, oa3} <= {rst ? 4'd0 : f2, p2, wa2, qa2, oa2};
        rv1 <= rd_valid && rd_ready;
        rv2 <= rv1 && !rst;
        rv3 <= rv2 && !rst;
        rb1 <= rd_addr[NW-1:0];
        rb2 <= rb1;
        rb3 <= rb2;
        rd_dvalid <= rv3 && !rst;
        rd_data   <= rsel;
    end
    always_comb begin
        rsel = '0;
        for (int i = 0; i < NB; i++)
            if (rb3 == i) rsel = rsel | fq[i*BC*8 +: BC*8];
    end

    // ------------------------------------------------------------------ columns and feature memory banks
    wire [CH*8-1:0]  xc  [0:NB];
    wire [3:0]       fc  [0:NB];
    wire [WAW-1:0]   wac [0:NB];
    wire [QAW-1:0]   qac [0:NB];
    wire [FAW-1:0]   oac [0:NB];
    wire [1:0]       hvc [0:NB];
    wire [HAW-1:0]   hac [0:NB];
    wire [BC*8-1:0]  hdc [0:NB];
    wire [NB-1:0]    yfin;
    assign xc[0]  = p3 ? {CH{pad_val}} : fq;
    assign fc[0]  = f3;
    assign wac[0] = wa3;
    assign qac[0] = qa3;
    assign oac[0] = oa3;
    assign hvc[0] = {hv && hs == 2'd2, hv && hs == 2'd1};
    assign hac[0] = ha;
    assign hdc[0] = hd;
    assign fin    = yfin[NB-1];
    generate for (g = 0; g < NB; g = g + 1) begin : g_col
        wire [FAW-1:0]  ya;
        wire [BC*8-1:0] yd;
        cnn_column #(.COL(g), .CH(CH), .BC(BC), .FAW(FAW), .WAW(WAW), .QAW(QAW), .LW(LW), .HAW(HAW)) u (
            .clk(clk), .rst(rst), .op(op), .zp(zp), .amin(amin), .amax(amax),
            .x_i(xc[g]),   .f_i(fc[g]),   .wa_i(wac[g]),   .qa_i(qac[g]),   .oa_i(oac[g]),
            .x_o(xc[g+1]), .f_o(fc[g+1]), .wa_o(wac[g+1]), .qa_o(qac[g+1]), .oa_o(oac[g+1]),
            .hv_i(hvc[g]),   .ha_i(hac[g]),   .hd_i(hdc[g]),
            .hv_o(hvc[g+1]), .ha_o(hac[g+1]), .hd_o(hdc[g+1]),
            .y_v(yv[g]), .y_fin(yfin[g]), .y_a(ya), .y_d(yd));

        // bank g: channels g*BC .. g*BC+BC-1 of every feature word
        logic [BC*8-1:0] mem [0:FD-1];
        logic [BC*8-1:0] q, q2;
        wire             we  = yv[g] || (hfb && hbank[g]);
        wire [FAW-1:0]   wad = yv[g] ? ya : ha[NW +: FAW];
        wire [BC*8-1:0]  wdt = yv[g] ? yd : hd;
        always_ff @(posedge clk) begin
            if (we) mem[wad] <= wdt;
            q  <= mem[ra1];
            q2 <= q;
        end
        assign fq[g*BC*8 +: BC*8] = q2;
    end endgenerate
endmodule
