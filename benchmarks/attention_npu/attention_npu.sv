// attention_npu: int8 multi-head self-attention layer (pre-LN transformer block, attention half).
//
//   N  = LayerNorm(X)                                      X: up to C tokens x D features, int8
//   Qh = N Wq_h,  Kh = N Wk_h,  Vh = N Wv_h                h = 0..H-1, head dimension C, D = C*H
//   Ah = softmax_row(Qh Kh^T * scale), optional causal mask and sequence-length mask
//   Y  = X + concat_h(Ah Vh) Wo                            Y overwrites X
//
// The default layer processes windows of up to 32 tokens, each with 128 features. Four heads of
// dimension 32 run in lockstep on four 32x32 arrays (4096 int8 MACs). The weights persist between
// windows: configuring the four matrices takes 8192 host writes, plus 128 norm and seven scale
// writes. Each full window takes 512 input writes, 1284 compute clocks and 512 output reads.
// Both causal and length-masked windows use the same schedule.
//
// Architecture
//   Each head owns one CxC array that is reused for five products: Q, K, V, S = Q K^T, Z = A V, and
//   for its share Z_h Wo_h of the output projection, H tiles of C output features. V is computed
//   transposed (weights from the left, activations from the top) so that it lands in memory by token.
//   Everything is banked in C lanes. Lane i executes the control word of lane 0 delayed by i clocks,
//   so the RAM banks themselves produce the diagonal operand wavefront and take the results back
//   without skew or deskew registers.
//   Rows drain to the right while zeros shift in on the left. Column c is empty, and zero, exactly
//   when the first operand of the next product reaches it, so products of K terms start every K + C
//   clocks with no clear and no shadow accumulator.
//
// Number formats (all scale factors are run-time configuration)
//   requantize   q = sat8(round(acc * M / 2^(8+s))), M: 16-bit unsigned, s: 0..31, round half up
//   scores       t = sat16(round(acc * M / 2^(8+s))), Q8.8 in units of log2, so M absorbs both the
//                quantizer scales, 1/sqrt(C) and log2(e)
//   softmax      p approximates 2^(t - tmax) as a Q1.15 integer code. Shift the 256-entry
//                fraction table right by the whole-octave difference, truncating. Masked p = 0.
//                With r = floor(2^31 / sum(p)), a = min(127, (p*r + 2^23) >> 24), Q0.7.
//   layer norm   z = (D x - sum x) * floor(2^28 / floor(sqrt(D sum x^2 - (sum x)^2))) / 2^16   (Q.12)
//                n = sat8(round(z * gamma + beta)), gamma, beta: signed Q8.8 per feature, including
//                the 1/output scale. A constant token has zero centered numerator, so z = 0 and
//                the output is the rounded, saturated beta term.
//   output       y = sat8(round(o + x * Mx / 2^8)), o = sat24(round(acc * M / 2^(8+s))) in Q.8,
//                Mx: unsigned Q8.8
//
// Host port (64 bit, one access per clock, ignored while busy)
//   wr_sel 0  weights   wr_addr = {head, word, lane/8}, byte b = lane 8*(lane/8) + b
//                       word 0..D-1: Wq[d][lane], D..2D-1: Wk[d][lane], 2D..3D-1: Wv[d][lane],
//                       3D + C*t + k: Wo[head*C + k][t*C + lane]
//   wr_sel 1  X         wr_addr = {token, d/8}, byte b = feature 8*(d/8) + b
//   wr_sel 2  LN        wr_addr = d, wr_data[31:0] = {beta, gamma}
//   wr_sel 3  scales    wr_addr = 0..5 (Q K V S Z O): wr_data[20:0] = {s, M}; 6: wr_data[15:0] = Mx
//   rd_en/rd_addr = {token, d/8} returns X/Y on rd_data with rd_valid in the third clock after rd_en.
//   start (while idle) latches causal and seq_len (1..C); busy rises the next clock, done pulses in
//   the clock where busy falls. Tokens >= seq_len are excluded from every softmax and keep their X.
//   rst aborts a run; RAM contents survive but X may be partly updated.
//
// Limits: attention half only (no feed-forward half), no bias terms, at most C tokens, no KV cache.
// Parameters: C and H powers of two, C >= 8, H >= 2, D = C*H >= 32.

// ---------------------------------------------------------------- processing element
module attn_pe #(parameter int AW = 26) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic signed [7:0]    a_i,      // from the left
    input  logic signed [7:0]    b_i,      // from the top
    input  logic                 en,       // registered product is a valid term
    input  logic                 sh,       // drain: take the left neighbour's accumulator
    input  logic signed [AW-1:0] acc_i,
    output logic signed [7:0]    a_o,
    output logic signed [7:0]    b_o,
    output logic signed [AW-1:0] acc_o
);
    logic signed [15:0] p;
    always_ff @(posedge clk) begin
        a_o <= a_i;
        b_o <= b_i;
        p   <= a_o * b_o;
        if (rst)     acc_o <= '0;
        else if (en) acc_o <= acc_o + p;
        else if (sh) acc_o <= acc_i;
    end
endmodule

// ---------------------------------------------------------------- C x C output-stationary array
module attn_array #(parameter int C = 64, parameter int AW = 26) (
    input  logic                       clk,
    input  logic                       rst,
    input  logic [C-1:0][7:0]          a_i,     // row operands, lane i skewed by i
    input  logic [C-1:0][7:0]          b_i,     // column operands, lane c skewed by c
    input  logic [2*C-2:0]             en,      // term valid per anti-diagonal i + c
    input  logic [C-1:0]               sh,      // drain enable per row
    output logic [C-1:0][AW-1:0]       acc_o    // last column
);
    for (genvar i = 0; i < C; i++) begin : g_r
        for (genvar c = 0; c < C; c++) begin : g_c
            wire signed [7:0]    a_w, b_w, a_q, b_q;
            wire signed [AW-1:0] acc_w, acc_q;
            if (c == 0) begin : g_a0
                assign a_w = a_i[i];
                assign acc_w = '0;
            end else begin : g_an
                assign a_w = g_r[i].g_c[c-1].a_q;
                assign acc_w = g_r[i].g_c[c-1].acc_q;
            end
            if (i == 0) begin : g_b0 assign b_w = b_i[c]; end
            else        begin : g_bn assign b_w = g_r[i-1].g_c[c].b_q; end
            attn_pe #(.AW(AW)) u_pe (.clk, .rst, .a_i(a_w), .b_i(b_w), .en(en[i+c]), .sh(sh[i]),
                                     .acc_i(acc_w), .a_o(a_q), .b_o(b_q), .acc_o(acc_q));
        end
        assign acc_o[i] = g_c[C-1].acc_q;
    end
endmodule

// ---------------------------------------------------------------- scale, round, saturate (3 clocks)
module attn_requant #(parameter int IW = 26, parameter int OW = 16) (
    input  logic                 clk,
    input  logic signed [IW-1:0] din,
    input  logic [15:0]          m,        // with din
    input  logic [4:0]           s,        // one clock after din
    input  logic                 wide,     // two clocks after din: saturate to OW bits instead of 8
    output logic signed [OW-1:0] q
);
    localparam int PW = IW + 17;
    logic signed [PW-1:0] prod;
    logic signed [PW-8:0] part;            // product / 2^(7+s): one fraction bit left for rounding
    wire  signed [PW-8:0] rnd = (part + 2'sd1) >>> 1;
    wire fits_w = (rnd[PW-8:OW-1] == '0) || (&rnd[PW-8:OW-1]);
    wire fits_8 = (rnd[PW-8:7] == '0) || (&rnd[PW-8:7]);
    always_ff @(posedge clk) begin
        prod <= din * $signed({1'b0, m});
        part <= $signed(prod[PW-1:7]) >>> s;
        if (wide) q <= fits_w ? rnd[OW-1:0] : {rnd[PW-8], {(OW-1){~rnd[PW-8]}}};
        else      q <= fits_8 ? rnd[OW-1:0] : {{(OW-7){rnd[PW-8]}}, {7{~rnd[PW-8]}}};
    end
endmodule

// ---------------------------------------------------------------- softmax over one row of scores
// Scores arrive on t_v/t in any order and are buffered while the maximum is tracked. Pass B turns
// them into p = 2^(t - max) and sums; the divider forms r = 2^31 / sum; pass D emits p * r.
module attn_softmax #(parameter int C = 64, parameter int LC = $clog2(C)) (
    input  logic              clk,
    input  logic              t_v, t_first, t_mask,
    input  logic [LC-1:0]     t_j,
    input  logic signed [15:0] t,
    input  logic [LC-1:0]     rd_j,        // pass B / D read index
    input  logic              b_clr,       // pass B, stage 3 of its first element
    input  logic              b_mask,      // pass B, stage 3
    input  logic              b_we,        // pass B, stage 4
    input  logic [LC-1:0]     b_wj,        // pass B, stage 4
    input  logic              div_init, div_run,
    output logic [7:0]        a            // pass D, stage 3
);
    `include "exp2_rom.svh"
    localparam int SW = 16 + LC;

    logic [15:0] sbuf [0:C-1];
    logic [15:0] sq, e, p;
    logic signed [15:0] tmax;
    logic [16:0] u;
    logic [4:0]  ish;
    logic [SW-1:0] sum, rem;
    logic [16:0] r;
    logic [32:0] pr;
    wire signed [15:0] tbase = t_first ? 16'sh8000 : tmax;
    wire [SW:0]        rem2  = {rem, 1'b0};
    wire               ge    = rem2 >= {1'b0, sum};
    wire [9:0]         ar    = 10'((pr[32:23] + 1'b1) >> 1);

    always_ff @(posedge clk) begin
        if (t_v)       sbuf[t_j]  <= t;
        else if (b_we) sbuf[b_wj] <= p;
        sq <= sbuf[rd_j];
    end
    always_ff @(posedge clk) begin
        if (t_v) tmax <= (!t_mask && t > tbase) ? t : tbase;
        // pass B: u = max - t >= 0 for every unmasked score
        u   <= 17'(tmax) - 17'($signed(sq));
        e   <= exp2_neg(u[7:0]);
        ish <= (u[16:12] != '0) ? 5'd16 : {1'b0, u[11:8]};
        p   <= b_mask ? 16'd0 : (e >> ish);
        if (b_clr)     sum <= '0;
        else if (b_we) sum <= sum + p;
        // r = floor(2^31 / sum), 17 quotient bits; sum >= 2^15 because the maximum contributes 1.0
        if (div_init)     rem <= SW'(1 << 14);
        else if (div_run) begin
            rem <= ge ? SW'(rem2 - {1'b0, sum}) : rem2[SW-1:0];
            r   <= {r[15:0], ge};
        end
        // pass D
        pr <= sq * r;
        a  <= (ar > 10'd127) ? 8'd127 : ar[7:0];
    end
endmodule

// ---------------------------------------------------------------- per head and lane: RAM banks,
// requantizer, softmax unit
module attn_head_lane #(parameter int C = 64, parameter int LC = 6, parameter int LD = 10,
                        parameter int AW = 26) (
    input  logic                 clk,
    // weight load
    input  logic                 w_we,
    input  logic [LD+1:0]        w_wa,
    input  logic [7:0]           w_wd,
    // operand read (issue stage) and select (one clock later)
    input  logic [LD+1:0]        wa,
    input  logic [1:0]           l_bank,
    input  logic                 t_bank,
    input  logic                 v1,
    input  logic [2:0]           op1,
    input  logic [7:0]           xn,       // normalized activation, common to all heads
    output logic [7:0]           a_o, b_o,
    // drained accumulator
    input  logic signed [AW-1:0] acc,
    input  logic [15:0]          m,
    input  logic [4:0]           s1,
    input  logic                 wide2,
    input  logic                 q_v3,
    input  logic [2:0]           q_op3,
    input  logic [LC-1:0]        q_j3,
    input  logic                 q_mask3, q_first3,
    // softmax passes
    input  logic [LC-1:0]        sm_j0, sm_j3, sm_j4,
    input  logic                 b_clr3, b_v4, b_mask3, d_v3, div_init, div_run
);
    localparam logic [2:0] OP_Q = 0, OP_K = 1, OP_V = 2, OP_S = 3, OP_Z = 4;
    logic [7:0] wmem [0:(4<<LD)-1];        // Wq, Wk, Wv, Wo
    logic [7:0] lmem [0:(4<<LC)-1];        // banks Q, A, Z: operands that enter from the left
    logic [7:0] tmem [0:(2<<LC)-1];        // banks K, V: operands that enter from the top
    logic [7:0] wq, lq, tq, sa;
    logic signed [15:0] rq;

    wire l_we = d_v3 || (q_v3 && (q_op3 == OP_Q || q_op3 == OP_Z));
    wire t_we = q_v3 && (q_op3 == OP_K || q_op3 == OP_V);
    wire [LC+1:0] l_wa = d_v3 ? {2'd1, sm_j3} : {(q_op3 == OP_Z) ? 2'd2 : 2'd0, q_j3};
    always_ff @(posedge clk) begin
        if (w_we) wmem[w_wa] <= w_wd;
        wq <= wmem[wa];
    end
    always_ff @(posedge clk) begin
        if (l_we) lmem[l_wa] <= d_v3 ? sa : rq[7:0];
        lq <= lmem[{l_bank, wa[LC-1:0]}];
    end
    always_ff @(posedge clk) begin
        if (t_we) tmem[{q_op3 == OP_V, q_j3}] <= rq[7:0];
        tq <= tmem[{t_bank, wa[LC-1:0]}];
    end

    always_comb begin
        a_o = '0; b_o = '0;
        if (v1) case (op1)
            OP_Q, OP_K: begin a_o = xn; b_o = wq; end
            OP_V:       begin a_o = wq; b_o = xn; end
            OP_S, OP_Z: begin a_o = lq; b_o = tq; end
            default:    begin a_o = lq; b_o = wq; end
        endcase
    end

    attn_requant #(.IW(AW), .OW(16)) u_rq (.clk, .din(acc), .m, .s(s1), .wide(wide2), .q(rq));
    attn_softmax #(.C(C)) u_sm (.clk, .t_v(q_v3 && q_op3 == OP_S), .t_first(q_first3), .t_mask(q_mask3),
        .t_j(q_j3), .t(rq), .rd_j(sm_j0), .b_clr(b_clr3), .b_mask(b_mask3), .b_we(b_v4), .b_wj(sm_j4),
        .div_init, .div_run, .a(sa));
endmodule

// ---------------------------------------------------------------- per token lane, common to all
// heads: X bank, layer norm, normalized-activation bank, head summation and residual add
module attn_token_lane #(parameter int H = 16, parameter int LH = 4, parameter int LD = 10,
                         parameter int AW = 26, parameter int RW = 24) (
    input  logic                 clk,
    // host
    input  logic                 h_we,
    input  logic [LD-4:0]        h_wa,
    input  logic [63:0]          h_wd,
    input  logic [LD-4:0]        h_ra,
    output logic [63:0]          x_q,
    // layer norm
    input  logic                 ln_v0, ln1_v1, ln1_v2, ln_first1, ln_first2, ln2_v5,
    input  logic [LD-1:0]        ln_d0, ln_d5,
    input  logic                 sq_init, sq_run, rd_init, rd_run,
    input  logic signed [15:0]   gamma3, beta4,
    // normalized activations
    input  logic [LD-1:0]        xn_ra,
    output logic [7:0]           xn_q,
    // output projection: head accumulators, scale, residual
    input  logic [H-1:0][AW-1:0] acc,
    input  logic [15:0]          m_o,      // LH clocks after acc
    input  logic [4:0]           s_o,      // LH + 1
    input  logic [15:0]          mx,
    input  logic                 res_v,    // LH + 1
    input  logic [LD-1:0]        res_d,    // LH + 1
    input  logic                 y_we,     // LH + 5
    input  logic [LD-1:0]        y_d       // LH + 5
);
    // X, eight byte banks per lane: the host writes and reads 8 features of a token per clock
    logic [2:0] sel;
    logic [7:0] y;
    wire [LD-1:0] rd_d = res_v ? res_d : ln_d0;
    wire [LD-4:0] ra   = (res_v || ln_v0) ? rd_d[LD-1:3] : h_ra;
    for (genvar b = 0; b < 8; b++) begin : g_x
        logic [7:0] xmem [0:(1<<(LD-3))-1];
        logic [7:0] q;
        wire we = h_we || (y_we && y_d[2:0] == 3'(b));
        always_ff @(posedge clk) begin
            if (we) xmem[h_we ? h_wa : y_d[LD-1:3]] <= h_we ? h_wd[8*b +: 8] : y;
            q <= xmem[ra];
        end
        assign x_q[8*b +: 8] = q;
    end
    always_ff @(posedge clk) sel <= rd_d[2:0];
    wire signed [7:0] x = x_q[8*sel +: 8];

    // layer norm, pass 1: sum x, sum x^2, then root = floor(sqrt(D sum x^2 - (sum x)^2))
    localparam int RB = LD + 8;            // root bits
    localparam int ZW = LD / 2 + 15;       // z: |z| < 1.2 sqrt(D), 12 fraction bits
    logic signed [LD+7:0]  sum;
    logic [14:0]           xx;
    logic [LD+14:0]        ssq;
    logic [2*LD+15:0]      sum2;
    logic [2*RB-1:0]       vsh;
    logic [RB-1:0]         root;
    logic [RB+1:0]         rem;
    wire  [RB+1:0]         remn = {rem[RB-1:0], vsh[2*RB-1 -: 2]};
    wire  [RB+1:0]         tri_v = {root, 2'b01};
    wire                   sge  = remn >= tri_v;
    // reciprocal floor(2^28 / root), RW quotient bits
    logic [RB-1:0]         drem;
    logic [RW-1:0]         rcp;
    wire  [RB:0]           drem2 = {drem, 1'b0};
    wire                   dge   = drem2 >= {1'b0, root};
    always_ff @(posedge clk) begin
        xx <= 15'(x * x);
        if (ln1_v1) sum <= ln_first1 ? (LD+8)'(x) : sum + x;
        if (ln1_v2) ssq <= ln_first2 ? (LD+15)'(xx) : ssq + xx;
        sum2 <= (2*LD+16)'(sum * sum);
        if (sq_init) begin
            vsh  <= (2*RB)'({ssq, {LD{1'b0}}}) - (2*RB)'(sum2);
            root <= '0;
            rem  <= '0;
        end else if (sq_run) begin
            vsh  <= vsh << 2;
            rem  <= sge ? remn - tri_v : remn;
            root <= {root[RB-2:0], sge};
        end
        if (rd_init) drem <= RB'(1 << (28 - RW));
        else if (rd_run) begin
            drem <= dge ? RB'(drem2 - {1'b0, root}) : drem2[RB-1:0];
            rcp  <= {rcp[RW-2:0], dge};
        end
    end

    // pass 2: num -> z -> z * gamma -> + beta, round, saturate
    logic signed [LD+8:0]    num;
    logic signed [ZW-1:0]    z;
    logic signed [ZW+15:0]   zg;
    logic signed [7:0]       n;
    wire  signed [LD+RW+9:0] zfull = num * $signed({1'b0, rcp});
    wire  signed [ZW+16:0]   nfull = (zg + $signed({beta4, 12'd0}) + $signed(21'h080000)) >>> 20;
    always_ff @(posedge clk) begin
        num <= $signed({x, {LD{1'b0}}}) - sum;
        z   <= zfull[ZW+15:16];
        zg  <= z * gamma3;
        n   <= (nfull > 127) ? 8'sd127 : (nfull < -128) ? -8'sd128 : nfull[7:0];
    end
    logic [7:0] xnmem [0:(1<<LD)-1];
    always_ff @(posedge clk) begin
        if (ln2_v5) xnmem[ln_d5] <= n;
        xn_q <= xnmem[xn_ra];
    end

    // sum of the head contributions, LH registered levels (heap order: node k = 2k + 2k+1)
    localparam int SW = AW + LH;
    wire signed [SW-1:0] node [1:2*H-1];
    for (genvar k = 0; k < H; k++) begin : g_leaf
        assign node[H+k] = SW'($signed(acc[k]));
    end
    for (genvar k = 1; k < H; k++) begin : g_add
        logic signed [SW-1:0] s;
        always_ff @(posedge clk) s <= node[2*k] + node[2*k+1];
        assign node[k] = s;
    end
    logic signed [23:0] o;
    logic signed [23:0] xm;
    logic signed [24:0] ysum;
    wire  signed [25:0] yr = (ysum + 26'sd128) >>> 8;
    attn_requant #(.IW(SW), .OW(24)) u_rq (.clk, .din(node[1]), .m(m_o), .s(s_o), .wide(1'b1), .q(o));
    always_ff @(posedge clk) begin
        xm   <= 24'(x * $signed({1'b0, mx}));
        ysum <= o + xm;
        y    <= (yr > 127) ? 8'd127 : (yr < -128) ? 8'h80 : yr[7:0];
    end
endmodule

// ---------------------------------------------------------------- top: control, lanes, arrays
module attention_npu #(
    parameter int C  = 32,                 // array size = tokens = head dimension
    parameter int H  = 4,                 // heads
    localparam int LC = $clog2(C),
    localparam int LH = $clog2(H),
    localparam int LD = LC + LH,           // D = C * H features
    localparam int HAW = LH + LD + 2 + LC - 3
) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 wr_en,
    input  logic [1:0]           wr_sel,
    input  logic [HAW-1:0]       wr_addr,
    input  logic [63:0]          wr_data,
    input  logic                 rd_en,
    input  logic [LC+LD-4:0]     rd_addr,
    output logic                 rd_valid,
    output logic [63:0]          rd_data,
    input  logic                 start,
    input  logic                 causal,
    input  logic [LC:0]          seq_len,
    output logic                 busy,
    output logic                 done
);
    localparam int D  = C * H;
    localparam int AW = 16 + LD;           // accumulator: D products of up to 2^14
    localparam int RW = 29 - LD / 2;       // LN reciprocal bits
    localparam int RB = LD + 8;            // LN square-root bits
    localparam logic [2:0] OP_Q = 0, OP_K = 1, OP_V = 2, OP_S = 3, OP_Z = 4, OP_O = 5;

    // ------------------------------------------------ host port
    logic                 hw_v;
    logic [1:0]           hw_sel;
    logic [HAW-1:0]       hw_a;
    logic [63:0]          hw_d;
    logic [2:0]           hr_v;
    logic [LC+LD-4:0]     hr_a;
    logic [LC-1:0]        hr_lane;
    logic [C-1:0][63:0]   x_q;
    logic [15:0]          mx;
    logic [5:0][20:0]     scale;
    logic [31:0]          gbmem [0:D-1];
    always_ff @(posedge clk) begin
        hw_v <= wr_en && !busy && !rst;
        hw_sel <= wr_sel; hw_a <= wr_addr; hw_d <= wr_data;
        hr_v <= rst ? '0 : {hr_v[1:0], rd_en && !busy};
        hr_a <= rd_addr;
        hr_lane <= hr_a[LD-3 +: LC];
        rd_data <= x_q[hr_lane];
        if (hw_v && hw_sel == 2'd3) begin
            for (int k = 0; k < 6; k++) if (hw_a[2:0] == 3'(k)) scale[k] <= hw_d[20:0];
            if (hw_a[2:0] == 3'd6) mx <= hw_d[15:0];
        end
    end
    assign rd_valid = hr_v[2];

    // ------------------------------------------------ control pipelines: entry k is the lane-0
    // control delayed by k, so stage p of lane i reads entry i + p
    localparam int NP = C + LH + 6;
    logic [2*C+1:0]          is_v;         // operand issue
    logic [NP-1:0][2:0]      is_op;
    logic [NP-1:0][LD+1:0]   is_wa;
    logic [NP-1:0]           dr_v;         // accumulator drain
    logic [NP-1:0][2:0]      dr_op;
    logic [NP-1:0][LH-1:0]   dr_tile;
    logic [NP-1:0][LC-1:0]   dr_j;
    logic [NP-1:0][20:0]     dr_scale;
    logic [NP-1:0]           sb_v, sb_first, sd_v, dv_init, dv_run;   // softmax passes, divider
    logic [NP-1:0][LC-1:0]   sm_j;
    logic [NP-1:0]           l1_v, l1_first, l2_v, sq_init, sq_run, rd_init, rd_run;  // layer norm
    logic [NP-1:0][LD-1:0]   ln_d;
    logic [NP-1:0][31:0]     gb;           // {beta, gamma}; entry 0 is one clock behind ln_d[0]

    // ------------------------------------------------ Schedule
    //   LN1 (D)  serial sqrt/reciprocal (RB + RW + 4)  LN2 (D, overlapped by Q)
    //   Q, K, V (D + C each)  S (C + 2C + 5)  softmax: B (C)  divide (22)  D (C + 4)
    //   Z (C + 2C + 5)  O (H tiles, 2C each)
    typedef enum logic [3:0] {IDLE, LN1, LNS, GAP, ISSUE, SMB, SMR, SMD, FIN} state_t;
    state_t state, nxt;
    logic [LD:0]   cnt, l2cnt;
    logic [LC+2:0] gap;
    logic [2:0]    op;
    logic [LH-1:0] tile;
    logic          l2run, cz;
    logic [LC:0]   len;
    logic          dw_act;                 // drain start delay
    logic [LC:0]   dw;
    logic [2:0]    dw_op;
    logic [LH-1:0] dw_tile;

    wire long_op  = (op <= OP_V);
    wire last_cnt = (cnt == (long_op ? (LD+1)'(D - 1) : (LD+1)'(C - 1)));
    always_ff @(posedge clk) begin
        // shift the pipelines; entry 0 defaults to idle
        is_v     <= {is_v[2*C:0], 1'b0};
        is_op    <= {is_op[NP-2:0], op};
        is_wa    <= {is_wa[NP-2:0], (LD+2)'(0)};
        dr_v     <= {dr_v[NP-2:0], dr_v[0]};
        dr_op    <= {dr_op[NP-2:0], dr_op[0]};
        dr_tile  <= {dr_tile[NP-2:0], dr_tile[0]};
        dr_j     <= {dr_j[NP-2:0], dr_j[0] - 1'b1};
        dr_scale <= {dr_scale[NP-2:0], dr_scale[0]};
        sb_v     <= {sb_v[NP-2:0], 1'b0};
        sb_first <= {sb_first[NP-2:0], 1'b0};
        sd_v     <= {sd_v[NP-2:0], 1'b0};
        dv_init  <= {dv_init[NP-2:0], 1'b0};
        dv_run   <= {dv_run[NP-2:0], 1'b0};
        sm_j     <= {sm_j[NP-2:0], cnt[LC-1:0]};
        l1_v     <= {l1_v[NP-2:0], 1'b0};
        l1_first <= {l1_first[NP-2:0], 1'b0};
        l2_v     <= {l2_v[NP-2:0], 1'b0};
        sq_init  <= {sq_init[NP-2:0], 1'b0};
        sq_run   <= {sq_run[NP-2:0], 1'b0};
        rd_init  <= {rd_init[NP-2:0], 1'b0};
        rd_run   <= {rd_run[NP-2:0], 1'b0};
        ln_d     <= {ln_d[NP-2:0], l2run ? l2cnt[LD-1:0] : cnt[LD-1:0]};

        // drain sequencer: the last column finishes C + 2 clocks after the last issue
        if (dr_v[0] && dr_j[0] == '0) dr_v[0] <= 1'b0;
        if (dw_act) begin
            dw <= dw - 1'b1;
            if (dw == '0) begin
                dw_act     <= 1'b0;
                dr_v[0]    <= 1'b1;
                dr_op[0]   <= dw_op;
                dr_tile[0] <= dw_tile;
                dr_j[0]    <= LC'(C - 1);
                dr_scale[0] <= scale[dw_op];
            end
        end

        // LN pass 2 runs on its own counter, Q starts behind it
        if (l2run) begin
            l2_v[0] <= 1'b1;
            l2cnt   <= l2cnt + 1'b1;
            if (l2cnt == (LD+1)'(D - 1)) l2run <= 1'b0;
        end

        done <= 1'b0;
        case (state)
            IDLE: if (start) begin
                state <= LN1; busy <= 1'b1; cz <= causal; len <= seq_len; cnt <= '0;
            end
            LN1: begin
                l1_v[0] <= 1'b1; l1_first[0] <= (cnt == '0);
                cnt <= cnt + 1'b1;
                if (cnt == (LD+1)'(D - 1)) begin state <= LNS; cnt <= '0; end
            end
            LNS: begin
                cnt <= cnt + 1'b1;
                sq_init[0] <= (cnt == 2);
                sq_run[0]  <= (cnt >= 3) && (cnt < 3 + RB);
                rd_init[0] <= (cnt == 3 + RB);
                rd_run[0]  <= (cnt >= 4 + RB) && (cnt < 4 + RB + RW);
                if (cnt == 3 + RB + RW) begin
                    l2run <= 1'b1; l2cnt <= '0;
                    op <= OP_Q; tile <= '0;
                    gap <= (LC+3)'(7); state <= GAP; nxt <= ISSUE;
                end
            end
            GAP: begin
                gap <= gap - 1'b1; cnt <= '0;
                if (gap == '0) state <= nxt;
            end
            ISSUE: begin
                is_v[0]  <= 1'b1;
                is_wa[0] <= (op == OP_O) ? {2'd3, tile, cnt[LC-1:0]} : {op[1:0], cnt[LD-1:0]};
                cnt <= cnt + 1'b1;
                if (last_cnt) begin
                    dw_act <= 1'b1; dw <= (LC+1)'(C + 2); dw_op <= op; dw_tile <= tile;
                    state <= GAP; nxt <= ISSUE; gap <= (LC+3)'(C - 1);
                    case (op)
                        OP_S: begin nxt <= SMB; gap <= (LC+3)'(2*C + 4); end
                        OP_Z: begin op <= OP_O; gap <= (LC+3)'(2*C + 4); end
                        OP_O: begin
                            tile <= tile + 1'b1;
                            if (tile == LH'(H - 1)) begin nxt <= FIN; gap <= (LC+3)'(3*C + LH + 7); end
                        end
                        default: op <= op + 1'b1;
                    endcase
                end
            end
            SMB: begin
                sb_v[0] <= 1'b1; sb_first[0] <= (cnt == '0);
                cnt <= cnt + 1'b1;
                if (last_cnt) begin state <= SMR; cnt <= '0; end
            end
            SMR: begin
                cnt <= cnt + 1'b1;
                dv_init[0] <= (cnt == 4);
                dv_run[0]  <= (cnt >= 5) && (cnt < 22);
                if (cnt == 21) begin state <= SMD; cnt <= '0; end
            end
            SMD: begin
                sd_v[0] <= 1'b1;
                cnt <= cnt + 1'b1;
                if (last_cnt) begin op <= OP_Z; state <= GAP; nxt <= ISSUE; gap <= (LC+3)'(3); end
            end
            default: begin state <= IDLE; busy <= 1'b0; done <= 1'b1; end     // FIN
        endcase

        if (rst) begin
            state <= IDLE; busy <= 1'b0; done <= 1'b0; l2run <= 1'b0; dw_act <= 1'b0;
            is_v <= '0; dr_v <= '0; sb_v <= '0; sb_first <= '0; sd_v <= '0; dv_init <= '0; dv_run <= '0;
            l1_v <= '0; l1_first <= '0; l2_v <= '0; sq_init <= '0; sq_run <= '0; rd_init <= '0; rd_run <= '0;
        end
    end

    always_ff @(posedge clk) begin
        if (hw_v && hw_sel == 2'd2) gbmem[hw_a[LD-1:0]] <= hw_d[31:0];
        gb[0] <= gbmem[ln_d[0]];
        gb[NP-1:1] <= gb[NP-2:0];
    end

    logic [C-1:0][7:0]         xn_q;
    logic [C-1:0]              mask_t, mask_b;       // score / pass-B element is masked (stage 3)

    // ------------------------------------------------ heads
    for (genvar h = 0; h < H; h++) begin : g_head
        logic [C-1:0][7:0] a_w, b_w;
        wire  [C-1:0][AW-1:0] acc_w;       // last array column, drained by row
        for (genvar i = 0; i < C; i++) begin : g_lane
            attn_head_lane #(.C(C), .LC(LC), .LD(LD), .AW(AW)) u_lane (
                .clk,
                .w_we(hw_v && hw_sel == 2'd0 && hw_a[HAW-1 -: LH] == LH'(h) && (hw_a & HAW'(C / 8 - 1)) == HAW'(i / 8)),
                .w_wa(hw_a[LC-3 +: LD+2]), .w_wd(hw_d[8*(i%8) +: 8]),
                .wa(is_wa[i]), .l_bank((is_op[i] == OP_S) ? 2'd0 : (is_op[i] == OP_Z) ? 2'd1 : 2'd2),
                .t_bank(is_op[i] == OP_Z), .v1(is_v[i+1]), .op1(is_op[i+1]), .xn(xn_q[i]),
                .a_o(a_w[i]), .b_o(b_w[i]),
                .acc(acc_w[i]), .m(dr_scale[i][15:0]), .s1(dr_scale[i+1][20:16]), .wide2(dr_op[i+2] == OP_S),
                .q_v3(dr_v[i+3]), .q_op3(dr_op[i+3]), .q_j3(dr_j[i+3]), .q_mask3(mask_t[i]),
                .q_first3(dr_j[i+3] == LC'(C - 1)),
                .sm_j0(sm_j[i]), .sm_j3(sm_j[i+3]), .sm_j4(sm_j[i+4]),
                .b_clr3(sb_first[i+3]), .b_v4(sb_v[i+4]), .b_mask3(mask_b[i]), .d_v3(sd_v[i+3]),
                .div_init(dv_init[i]), .div_run(dv_run[i]));
        end
        attn_array #(.C(C), .AW(AW)) u_arr (.clk, .rst, .a_i(a_w), .b_i(b_w),
            .en(is_v[3 +: 2*C-1]), .sh(dr_v[C-1:0]), .acc_o(acc_w));
    end

    // ------------------------------------------------ token lanes
    for (genvar i = 0; i < C; i++) begin : g_tok
        wire [H-1:0][AW-1:0] acc_h;
        for (genvar h = 0; h < H; h++) begin : g_acc assign acc_h[h] = g_head[h].acc_w[i]; end
        always_ff @(posedge clk) begin
            mask_t[i] <= (cz && dr_j[i+2] > LC'(i)) || ({1'b0, dr_j[i+2]} >= len);
            mask_b[i] <= (cz && sm_j[i+2] > LC'(i)) || ({1'b0, sm_j[i+2]} >= len);
        end
        attn_token_lane #(.H(H), .LH(LH), .LD(LD), .AW(AW), .RW(RW)) u_lane (
            .clk,
            .h_we(hw_v && hw_sel == 2'd1 && hw_a[LD-3 +: LC] == LC'(i)), .h_wa(hw_a[LD-4:0]), .h_wd(hw_d),
            .h_ra(hr_a[LD-4:0]), .x_q(x_q[i]),
            .ln_v0(l1_v[i] || l2_v[i]), .ln1_v1(l1_v[i+1]), .ln1_v2(l1_v[i+2]), .ln_first1(l1_first[i+1]), .ln_first2(l1_first[i+2]),
            .ln2_v5(l2_v[i+5]), .ln_d0(ln_d[i]), .ln_d5(ln_d[i+5]),
            .sq_init(sq_init[i]), .sq_run(sq_run[i]), .rd_init(rd_init[i]), .rd_run(rd_run[i]),
            .gamma3(gb[i+2][15:0]), .beta4(gb[i+3][31:16]),
            .xn_ra(is_wa[i][LD-1:0]), .xn_q(xn_q[i]),
            .acc(acc_h), .m_o(dr_scale[i+LH][15:0]), .s_o(dr_scale[i+LH+1][20:16]), .mx,
            .res_v(dr_v[i+LH+1] && dr_op[i+LH+1] == OP_O), .res_d({dr_tile[i+LH+1], dr_j[i+LH+1]}),
            .y_we(dr_v[i+LH+5] && dr_op[i+LH+5] == OP_O && (LC+1)'(i) < len),
            .y_d({dr_tile[i+LH+5], dr_j[i+LH+5]}));
    end
endmodule
