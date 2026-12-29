// tfhe_pbs: programmable bootstrapping for TFHE / FHEW (fully homomorphic encryption), sixteen ciphertexts at a time, exact arithmetic.
//
// Function
//   Input: an LWE sample (a_0 .. a_{n-1}, b) of dimension n = NLWE under a binary key s, and the number of one of four tables
//   v_0 .. v_1023 (residues modulo Q). Result: an LWE sample modulo Q of dimension 1024 of the message f(phase), phase = b - sum a_i s_i:
//       modulus switch    a~ = round(2048 a), b~ = round(2048 b)
//       blind rotation    ACC = X^(-b~) * (0, v);  for i = 0 .. n-1: ACC = ACC + BK_i [*] ((X^(a~_i) - 1) * ACC)
//       extraction        coefficient 0 of ACC as an LWE sample: a'_0 = A_0, a'_j = -A_{1024-j}, b' = B_0
//   with polynomials modulo X^1024 + 1 and modulo the prime Q = 2^26 - 2^12 + 1 = 67104769. BK_i is the RGSW encryption of s_i (L levels, base
//   2^7) and [*] the external product: every coefficient of the two polynomials of the difference is written as sum over l of
//   d_l 2^(19 - 7 l) with L signed digits, and the 2 L digit polynomials are multiplied by the 2 L rows of BK_i. So the phase b' - sum a'_j k_j
//   of the result is v[p] for p = b~ - sum a~_i s_i mod 2048 below 1024 and -v[p - 1024] above, plus the noise that the key brings in. The
//   arithmetic is exact and adds none; only the part below the last digit is dropped, which is small against it.
//   There is no key switch: the result is under the key k_0 .. k_1023 that the coefficients of the ring key form. The defaults are n = 630,
//   N = 1024, L = 3, base 2^7. With key errors of standard deviation 3.2 the result has about 2^17.8, against Q / 32 = 2^21
//   for sixteen message values.
//
// Interface. Residues are two's complement words of 26 bits between -(Q-1)/2 and (Q-1)/2.
//   cfg:  one word per clock, always taken. cfg_sel = 0: key word, cfg_addr = {i[9:0], row polynomial p, level l[1:0] (0 = weight 2^19),
//         output polynomial o, j[9:0]} (p, o: 0 = mask A, 1 = body B). cfg_sel = 1: table word v_j, cfg_addr[11:0] = {table, j[9:0]}.
//         Addresses that do not exist are ignored. Tables and keys must not change while a sample that uses them is inside (idle = 0).
//         The key is loaded as spectrum: for a row polynomial c(X), word j = c(psi^(2 r + 1)) / 1024 mod Q, r = j with its ten bits
//         reversed, psi = 53465886 (psi^1024 = -1). This is the order in which a transform with in-place butterflies leaves it.
//   s:    s_valid & s_ready take the n + 1 words a_0 .. a_{n-1}, b of a sample, in units of 1/4096 turn (the top twelve bits of a 32-bit
//         torus word; the others have no influence on the modulus switch). s_table is taken with b.
//   m:    1025 words a'_0 .. a'_1023, b' per sample, m_last with b'; samples come out in the order in which they went in.
//         Words that are not taken wait; samples in the slots go on until they are finished.
//   idle: no sample is inside and none has been started.
//   rst:  synchronous, one clock is enough; drops all samples. Key and tables stay.
//
// Structure
//   Sixteen slots hold one sample each. A slot has a turn of 16 clocks in every 256: it does the initial rotation, one step i or
//   the copy to the output buffer. The datapath is one pipeline that never stops: 128 coefficients per clock, polynomial A in clocks 0..7 of
//   the turn and B in 8..15. The accumulator is written back before the next turn of the slot, so sixteen bootstraps take 256 (n + 2)
//   clocks plus the unloading. A result has 1025 words, and the next one waits for the turn of its slot: 1296 clocks each if m_ready is high.
//   With the output free, the first word of a result comes 256 (n + 1) to 256 (n + 2) clocks, plus about 30, after the last word of its sample.
//   Coefficient j = 8 u + t is processed in clock t on lane u. A rotation by any amount then needs one address of the accumulator and a
//   rotation of the 128 lanes. L forward transforms (one per level), 2 L x 128 products with the key and one inverse transform follow.
//   The transforms have ten stages of 64 butterflies. In the first seven of the forward one the partners are lanes of the same clock and the
//   factors are constants; transpositions of 8 x 8 words bring the eight clocks together for the other three.
//   Memories, all with clocked reads: key 16 n x 6656 L bits, accumulators 256 x 3328 (two read ports), the value to add to
//   (256 x 3328), partial sums, tables, rotation amounts, output buffer. The transpositions are registers.
//
// Arithmetic modulo Q: all products are 26 x 26 bits, signed. 2^26 = 2^12 - 1 mod Q, so a product is folded twice (tfhe_fold), which leaves
// at most 1.4 Q / 2, and a sum of two such words is centred by one addition of 0 or +-Q.
package tfhe_q;
    `include "tfhe_tw.vh"
    localparam int Q = 67104769, HALF = (Q - 1) / 2;
    // |x| <= HALF + Q -> residue
    function automatic logic [25:0] centre(input logic signed [27:0] x);
        centre = 26'(x > 28'(HALF) ? x - 28'(Q) : x < -28'(HALF) ? x + 28'(Q) : x);
    endfunction
    // word n of eight, as multiplexers: tables this small are better kept out of memories
    function automatic logic [25:0] pick(input logic [207:0] w, input logic [2:0] n);
        logic [103:0] w4;
        logic [51:0]  w2;
        w4 = n[2] ? w[207:104] : w[103:0];
        w2 = n[1] ? w4[103:52] : w4[51:0];
        return n[0] ? w2[51:26] : w2[25:0];
    endfunction
endpackage

// r = p mod Q, not centred: |r| <= 2^25 + 4095 (1 + |p| / 2^40), at most 46134272, 2 clocks
module tfhe_fold (
    input  logic               clk,
    input  logic signed [53:0] p,                 // |p| <= 3 * 2^50
    output logic signed [26:0] r
);
    logic signed [38:0] x;                        // at most 3 * 2^24 * 4095 + 2^26
    logic signed [27:0] h;
    logic signed [12:0] g;                        // at most 3072
    assign h = p[53:26];
    assign g = $signed(x[38:26]) + $signed({12'd0, x[25]});
    always_ff @(posedge clk) begin
        x <= $signed({13'd0, p[25:0]}) + (39'(h) <<< 12) - 39'(h);
        r <= 27'($signed(x[25:0])) + (27'(g) <<< 12) - 27'(g);
    end
endmodule

// Forward butterfly, 5 clocks: y0 = a + w b, y1 = a - w b
module tfhe_ct (
    input  logic               clk,
    input  logic signed [25:0] a, b, w,
    output logic        [25:0] y0, y1
);
    logic signed [51:0] p;
    logic signed [26:0] r;
    logic signed [27:0] s0, s1;
    logic [2:0][25:0]   ad;
    tfhe_fold u_fold (.clk, .p(54'(p)), .r);
    always_ff @(posedge clk) begin
        p  <= b * w;
        ad <= {ad[1:0], a};
        s0 <= 28'($signed(ad[2])) + 28'(r);
        s1 <= 28'($signed(ad[2])) - 28'(r);
        y0 <= tfhe_q::centre(s0);
        y1 <= tfhe_q::centre(s1);
    end
endmodule

// Inverse butterfly, 6 clocks: y0 = a + b, y1 = (a - b) w. w belongs to the clock two after a and b.
module tfhe_gs (
    input  logic               clk,
    input  logic signed [25:0] a, b, w,
    output logic        [25:0] y0, y1
);
    logic signed [27:0] s0, s1;
    logic signed [25:0] d;
    logic signed [51:0] p;
    logic signed [26:0] r;
    logic [4:0][25:0]   sd;
    tfhe_fold u_fold (.clk, .p(54'(p)), .r);
    assign y0 = sd[4];
    logic [25:0] sc;
    assign sc = tfhe_q::centre(s0);
    always_ff @(posedge clk) begin
        s0 <= 28'(a) + 28'(b);
        s1 <= 28'(a) - 28'(b);
        sd <= {sd[3:0], sc};
        d  <= tfhe_q::centre(s1);
        p  <= d * w;
        y1 <= tfhe_q::centre(28'(r));
    end
endmodule

// Transposes blocks of 8 x 8 words without gaps: word d[j] of clock t leaves as q[t] in clock j of the next block. dir changes with
// every block; the array is filled by rows while the block before leaves by rows, then the same by columns.
module tfhe_transpose #(parameter int W = 26) (
    input  logic              clk,
    input  logic              dir,
    input  logic [7:0][W-1:0] d,
    output logic [7:0][W-1:0] q
);
    logic [7:0][7:0][W-1:0] r;                    // [row][column]
    assign q = dir ? {r[0][7], r[1][7], r[2][7], r[3][7], r[4][7], r[5][7], r[6][7], r[7][7]}
                   : {r[7][0], r[7][1], r[7][2], r[7][3], r[7][4], r[7][5], r[7][6], r[7][7]};
    always_ff @(posedge clk)
        if (dir) r <= {r[7][6:0], d[0], r[6][6:0], d[1], r[5][6:0], d[2], r[4][6:0], d[3],
                       r[3][6:0], d[4], r[2][6:0], d[5], r[1][6:0], d[6], r[0][6:0], d[7]};
        else     r <= {r[6:0], {d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]}};
endmodule

// Factor of the butterflies whose lanes differ in bit B only and have the number G in the bits above it.
// SPAN = 0: the lanes are the upper seven bits of the position in the polynomial, the factor is constant.
// SPAN = 1: the lanes are bits 9..6 and 2..0 of the position, bits 5..3 are the clock c, so the factor changes.
//           c belongs to the clock before the one in which w is used.
module tfhe_factor #(parameter int B = 6, G = 0, INV = 0, SPAN = 0) (
    input  logic               clk,
    input  logic [2:0]         c,
    output logic signed [25:0] w
);
    genvar m;
    generate
        if (SPAN == 0) begin : g_const
            localparam int K = (64 >> B) + G;
            assign w = INV ? tfhe_q::ZI[26*K +: 26] : tfhe_q::ZF[26*K +: 26];
        end else begin : g_table
            // position bits above the pair: {lane bits 6..3, c, lane bits 2..B+1}
            localparam int LOW = 2 - B, K0 = (128 << LOW) + ((G >> LOW) << (3 + LOW)) + (G & ((1 << LOW) - 1));
            logic [207:0] rom;
            for (m = 0; m < 8; m++) begin : g_rom
                localparam int K = K0 + (m << LOW);
                assign rom[26*m +: 26] = INV ? tfhe_q::ZI[26*K +: 26] : tfhe_q::ZF[26*K +: 26];
            end
            always_ff @(posedge clk) w <= tfhe_q::pick(rom, c);
        end
    endgenerate
endmodule

// Forward transform, 58 clocks. In: clock t, lane u: coefficient 8 u + t. Out: clock c, lane {v[3:0], t[2:0]}: word {v, c, t}.
// ph = {odd block, t} belongs to x. The words between the stages are nets of their own, one per lane, not slices of a wide vector.
module tfhe_fwd (
    input  logic               clk,
    input  logic [3:0]         ph,
    input  logic [127:0][25:0] x,
    output logic [127:0][25:0] y
);
    logic [3:0] ph_t;
    assign ph_t = ph - 4'(35);
    genvar s, g, m;
    generate
        for (s = 0; s < 12; s++) begin : g_s          // inputs of the stages 0..6, transposition, inputs of 8..10, result
            for (g = 0; g < 128; g++) begin : g_n
                logic [25:0] w;
            end
        end
        for (g = 0; g < 128; g++) begin : g_in
            assign g_s[0].g_n[g].w = x[g];
        end
        for (s = 0; s < 7; s++) begin : g_lane
            localparam int B = 6 - s;
            for (g = 0; g < (64 >> B); g++) begin : g_group
                logic signed [25:0] w;
                tfhe_factor #(.B(B), .G(g), .INV(0), .SPAN(0)) u_w (.clk, .c(3'd0), .w);
                for (m = 0; m < (1 << B); m++) begin : g_pair
                    localparam int J = (g << (B + 1)) + m, JP = J + (1 << B);
                    tfhe_ct u_b (.clk, .a(g_s[s].g_n[J].w), .b(g_s[s].g_n[JP].w), .w, .y0(g_s[s+1].g_n[J].w), .y1(g_s[s+1].g_n[JP].w));
                end
            end
        end
        for (g = 0; g < 16; g++) begin : g_t
            logic [7:0][25:0] d, q;
            for (m = 0; m < 8; m++) begin : g_w
                assign d[m] = g_s[7].g_n[8*g+m].w;
                assign g_s[8].g_n[8*g+m].w = q[m];
            end
            tfhe_transpose u_t (.clk, .dir(ph_t[3]), .d, .q);
        end
        for (s = 0; s < 3; s++) begin : g_time
            localparam int B = 2 - s;
            for (g = 0; g < (64 >> B); g++) begin : g_group
                logic signed [25:0] w;
                tfhe_factor #(.B(B), .G(g), .INV(0), .SPAN(1)) u_w (.clk, .c(3'(ph - 4'(42 + 5 * s))), .w);
                for (m = 0; m < (1 << B); m++) begin : g_pair
                    localparam int J = (g << (B + 1)) + m, JP = J + (1 << B);
                    tfhe_ct u_b (.clk, .a(g_s[8+s].g_n[J].w), .b(g_s[8+s].g_n[JP].w), .w, .y0(g_s[9+s].g_n[J].w), .y1(g_s[9+s].g_n[JP].w));
                end
            end
        end
        for (g = 0; g < 16; g++) begin : g_out
            logic [7:0][25:0] r;
            for (m = 0; m < 8; m++) begin : g_w
                assign r[m] = g_s[11].g_n[8*g+m].w;
            end
        end
    endgenerate
    assign y = {g_out[15].r, g_out[14].r, g_out[13].r, g_out[12].r, g_out[11].r, g_out[10].r, g_out[9].r, g_out[8].r,
                g_out[7].r, g_out[6].r, g_out[5].r, g_out[4].r, g_out[3].r, g_out[2].r, g_out[1].r, g_out[0].r};
endmodule

// Inverse transform without the factor 1/1024, 68 clocks, the mirror image. ph = {odd block, c} belongs to x.
module tfhe_inv (
    input  logic               clk,
    input  logic [3:0]         ph,
    input  logic [127:0][25:0] x,
    output logic [127:0][25:0] y
);
    logic [3:0] ph_t;
    assign ph_t = ph - 4'(18);
    genvar s, g, m;
    generate
        for (s = 0; s < 12; s++) begin : g_s          // inputs of the stages 0..2, transposition, inputs of 4..10, result
            for (g = 0; g < 128; g++) begin : g_n
                logic [25:0] w;
            end
        end
        for (g = 0; g < 128; g++) begin : g_in
            assign g_s[0].g_n[g].w = x[g];
        end
        for (s = 0; s < 3; s++) begin : g_time
            localparam int B = s;
            for (g = 0; g < (64 >> B); g++) begin : g_group
                logic signed [25:0] w;
                tfhe_factor #(.B(B), .G(g), .INV(1), .SPAN(1)) u_w (.clk, .c(3'(ph - 4'(1 + 6 * s))), .w);
                for (m = 0; m < (1 << B); m++) begin : g_pair
                    localparam int J = (g << (B + 1)) + m, JP = J + (1 << B);
                    tfhe_gs u_b (.clk, .a(g_s[s].g_n[J].w), .b(g_s[s].g_n[JP].w), .w, .y0(g_s[s+1].g_n[J].w), .y1(g_s[s+1].g_n[JP].w));
                end
            end
        end
        for (g = 0; g < 16; g++) begin : g_t
            logic [7:0][25:0] d, q;
            for (m = 0; m < 8; m++) begin : g_w
                assign d[m] = g_s[3].g_n[8*g+m].w;
                assign g_s[4].g_n[8*g+m].w = q[m];
            end
            tfhe_transpose u_t (.clk, .dir(ph_t[3]), .d, .q);
        end
        for (s = 0; s < 7; s++) begin : g_lane
            localparam int B = s;
            for (g = 0; g < (64 >> B); g++) begin : g_group
                logic signed [25:0] w;
                tfhe_factor #(.B(B), .G(g), .INV(1), .SPAN(0)) u_w (.clk, .c(3'd0), .w);
                for (m = 0; m < (1 << B); m++) begin : g_pair
                    localparam int J = (g << (B + 1)) + m, JP = J + (1 << B);
                    tfhe_gs u_b (.clk, .a(g_s[4+s].g_n[J].w), .b(g_s[4+s].g_n[JP].w), .w, .y0(g_s[5+s].g_n[J].w), .y1(g_s[5+s].g_n[JP].w));
                end
            end
        end
        for (g = 0; g < 16; g++) begin : g_out
            logic [7:0][25:0] r;
            for (m = 0; m < 8; m++) begin : g_w
                assign r[m] = g_s[11].g_n[8*g+m].w;
            end
        end
    endgenerate
    assign y = {g_out[15].r, g_out[14].r, g_out[13].r, g_out[12].r, g_out[11].r, g_out[10].r, g_out[9].r, g_out[8].r,
                g_out[7].r, g_out[6].r, g_out[5].r, g_out[4].r, g_out[3].r, g_out[2].r, g_out[1].r, g_out[0].r};
endmodule

// Lane u takes word u + n STEP of 128. Words from beyond lane 127 come from the front with their flag neg inverted.
module tfhe_turn #(parameter int W = 26, STEP = 1) (
    input  logic                  clk,
    input  logic [1:0]            n,
    input  logic [127:0][W-1:0]   d,
    input  logic [127:0]          neg,
    output logic [127:0][W-1:0]   q,
    output logic [127:0]          qneg
);
    localparam int S2 = 2 * STEP, S3 = STEP == 64 ? STEP : 3 * STEP;     // STEP = 64 is used with n = 0, 1 only
    always_ff @(posedge clk)
        case (n)
            2'd0:    begin q <= d;                               qneg <= neg; end
            2'd1:    begin q <= {d[STEP-1:0], d[127:STEP]};      qneg <= {~neg[STEP-1:0], neg[127:STEP]}; end
            2'd2:    begin q <= {d[S2-1:0], d} >> (S2 * W);      qneg <= {~neg[S2-1:0], neg} >> S2; end
            default: begin q <= {d[S3-1:0], d[127:S3]};          qneg <= {~neg[S3-1:0], neg[127:S3]}; end
        endcase
endmodule

// One word of the spectrum of one output polynomial: products with the key, summed over the levels and folded. 4 clocks.
module tfhe_dot #(parameter int L = 3) (
    input  logic                clk,
    input  logic [L-1:0][25:0]  d, k,
    output logic signed [26:0]  r
);
    logic [L-1:0][51:0] p;
    logic signed [53:0] s, sum;
    always_comb begin
        s = '0;
        for (int l = 0; l < L; l++) s = s + 54'($signed(p[l]));
    end
    genvar g;
    generate
        for (g = 0; g < L; g++) begin : g_mul
            always_ff @(posedge clk) p[g] <= $signed(d[g]) * $signed(k[g]);
        end
    endgenerate
    always_ff @(posedge clk) sum <= s;
    tfhe_fold u_fold (.clk, .p(sum), .r);
endmodule

module tfhe_pbs #(
    parameter int NLWE = 630,                     // dimension of the input samples, 2 .. 1023
    parameter int L    = 3                        // levels of the decomposition, 1 .. 3
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        cfg_valid,
    input  logic        cfg_sel,
    input  logic [23:0] cfg_addr,
    input  logic [25:0] cfg_data,

    input  logic        s_valid,
    output logic        s_ready,
    input  logic [11:0] s_data,
    input  logic [1:0]  s_table,

    output logic        m_valid,
    input  logic        m_ready,
    output logic [25:0] m_data,
    output logic        m_last,

    output logic        idle
);
    localparam int AW = 26, BGB = 7;
    localparam int KD = 16 * NLWE, KAW = $clog2(KD), MD = 16 * NLWE, MAW = $clog2(MD);

    typedef logic [127:0][AW-1:0] row_t;          // 128 coefficients of one clock
    typedef enum logic [1:0] {OP_NONE, OP_INIT, OP_STEP, OP_UNLOAD} op_t;
    typedef enum logic [2:0] {S_FREE, S_LOAD, S_READY, S_RUN, S_DONE} slot_t;

    // ---------------------------------------------------------------- slots and turns
    logic [7:0]            tick;                  // {slot, polynomial, t} of the vector that enters the pipeline
    logic [15:0][2:0]      st;
    logic [15:0][9:0]      iter;                  // next step
    logic [15:0][9:0]      kiter;                 // step under way
    logic [15:0][10:0]     bbar;
    logic [15:0][1:0]      tsel;
    logic [3:0]            wslot, uslot, nslot;   // slot to load, to unload, with the next turn
    logic [9:0]            wcnt;
    logic                  take, obusy, odone, decide;
    op_t                   nop, dop, cop;         // operation of the next turn: chosen, held; of this turn
    logic [10:0]           crot;                  // rotation of this turn
    logic [1:0]            ctab;
    logic [MAW-1:0]        mwa, mra;
    logic [10:0]           mask [MD];
    logic [10:0]           mask_q, s_round;

    assign s_ready = st[wslot] == S_FREE || st[wslot] == S_LOAD;
    assign take    = s_valid && s_ready;
    assign s_round = s_data[11:1] + 11'(s_data[0]);
    assign nslot   = tick[7:4] + 4'd1;
    assign decide  = tick[3:0] == 4'd12;
    always_comb begin
        nop = OP_NONE;
        if (st[nslot] == S_READY) nop = OP_INIT;
        if (st[nslot] == S_RUN)   nop = OP_STEP;
        if (st[nslot] == S_DONE && nslot == uslot && !obusy) nop = OP_UNLOAD;
    end

    always_ff @(posedge clk)
        if (rst) begin
            tick <= '0; wslot <= '0; uslot <= '0; wcnt <= '0; mwa <= '0;
            dop <= OP_NONE; cop <= OP_NONE; obusy <= 1'b0; idle <= 1'b1;
            for (int i = 0; i < 16; i++) st[i] <= S_FREE;
        end else begin
            tick <= tick + 1'b1;
            idle <= !take && !obusy && st == {16{S_FREE}};
            if (take) begin
                st[wslot] <= S_LOAD;
                wcnt <= wcnt + 1'b1;
                if (wcnt == 10'(NLWE)) begin
                    st[wslot] <= S_READY; wcnt <= '0; wslot <= wslot + 1'b1;
                end else mwa <= mwa == MAW'(MD - 1) ? '0 : mwa + 1'b1;
            end
            if (odone) obusy <= 1'b0;
            if (decide) begin
                dop <= nop;
                case (nop)
                    OP_INIT:   st[nslot] <= S_RUN;
                    OP_STEP:   if (iter[nslot] == 10'(NLWE - 1)) st[nslot] <= S_DONE;
                    OP_UNLOAD: begin st[nslot] <= S_FREE; uslot <= uslot + 1'b1; obusy <= 1'b1; end
                    default: ;
                endcase
            end
            if (tick[3:0] == 4'd15) cop <= dop;
        end

    logic [15:0][MAW-1:0] mbase;                   // rotation amounts of slot i start at i * NLWE
    genvar gi;
    generate
        for (gi = 0; gi < 16; gi++) begin : g_mbase
            assign mbase[gi] = MAW'(gi * NLWE);
        end
    endgenerate
    always_ff @(posedge clk) begin
        if (take && wcnt == 10'(NLWE)) begin bbar[wslot] <= s_round; tsel[wslot] <= s_table; end
        if (take && wcnt != 10'(NLWE)) mask[mwa] <= s_round;
        mask_q <= mask[mra];
        if (decide) begin
            mra <= mbase[nslot] + MAW'(iter[nslot]);
            kiter[nslot] <= nop == OP_STEP ? iter[nslot] : '0;      // the other turns read a row that exists
            iter[nslot] <= nop == OP_STEP ? iter[nslot] + 1'b1 : '0;
        end
        if (tick[3:0] == 4'd15) begin
            crot <= dop == OP_INIT ? -bbar[nslot] : mask_q;
            ctab <= tsel[nslot];
        end
    end

    // operations along the pipeline: opd[d] belongs to the vector that entered d clocks ago, vector number tick - d
    logic [152:1][1:0] opd;
    always_ff @(posedge clk)
        if (rst) opd <= '0;
        else     opd <= {opd[151:1], cop};
    logic [7:0] v5, v6, v65, w149, w152;
    assign v5   = tick - 8'd5;
    assign v6   = tick - 8'd6;
    assign v65  = tick - 8'd65;
    assign w149 = tick - 8'd149;                  // here the number is {slot, output polynomial, t}
    assign w152 = tick - 8'd152;

    // ---------------------------------------------------------------- accumulators, tables, rotation
    row_t        acc [256];
    row_t        tab [32];
    row_t        acc_a, acc_b, tab_q, acc_wd, rot1;
    logic        acc_we, cwe_t;
    logic [7:0]  acc_wa;
    logic [10:0] rd0;                             // t - rotation: {lane offset with sign, address}
    logic [7:0]  re1, re2, re3, re4;
    logic [4:0]  cta;
    logic [6:0]  ctl;
    logic [AW-1:0] ctd;
    logic        p1;
    row_t        x2, x3, x4, x5, r6, d8;
    logic [127:0][AW:0] d7, d9;                   // one bit more: differences, digits of the largest residues
    logic [127:0] n2, n3, n4, n5;                  // coefficients to be negated
    assign rd0 = 11'(tick[2:0]) - crot;
    always_ff @(posedge clk) begin
        if (acc_we) acc[acc_wa] <= acc_wd;
        if (cop != OP_NONE)    acc_a <= acc[{tick[7:3], rd0[2:0]}];       // no reads for turns without an operation
        if (opd[5] != OP_NONE) acc_b <= acc[v5];
        cwe_t <= cfg_valid && cfg_sel;
        cta <= {cfg_addr[11:10], cfg_addr[2:0]}; ctl <= cfg_addr[9:3];
        ctd <= cfg_data;
        if (cwe_t) tab[cta][ctl] <= ctd;
        if (cop == OP_INIT) tab_q <= tab[{ctab, rd0[2:0]}];
        re1 <= rd0[10:3]; p1 <= tick[3];
        re2 <= re1; re3 <= re2; re4 <= re3;
    end
    // lane u takes lane u + e of the row, negated beyond lane 127: X^1024 = -1
    assign rot1 = opd[1] == OP_INIT ? (p1 ? tab_q : '0) : acc_a;
    tfhe_turn #(.W(AW), .STEP(1))  u_t1  (.clk, .n(re1[1:0]),       .d(rot1), .neg({128{re1[7]}}), .q(x2), .qneg(n2));
    tfhe_turn #(.W(AW), .STEP(4))  u_t4  (.clk, .n(re2[3:2]),       .d(x2),   .neg(n2),            .q(x3), .qneg(n3));
    tfhe_turn #(.W(AW), .STEP(16)) u_t16 (.clk, .n(re3[5:4]),       .d(x3),   .neg(n3),            .q(x4), .qneg(n4));
    tfhe_turn #(.W(AW), .STEP(64)) u_t64 (.clk, .n({1'b0, re4[6]}), .d(x4),   .neg(n4),            .q(x5), .qneg(n5));

    // difference and digits: the constant holds half an LSB of the last digit and 64 for every digit, which makes them signed.
    // The first digit goes from -64 to 64, the others to 63.
    function automatic logic [AW:0] digit_offset();
        digit_offset = (AW+1)'(1) << (AW - BGB * L - 1);
        for (int l = 1; l <= L; l++) digit_offset = digit_offset + ((AW+1)'(1) << (AW - BGB * l + BGB - 1));
    endfunction
    localparam logic [AW:0] DOFF = digit_offset();
    row_t r5_w, d7_w;
    logic [127:0][AW:0] d6_w, d8_w;
    always_comb
        for (int u = 0; u < 128; u++) begin
            r5_w[u] = n5[u] ? -x5[u] : x5[u];
            d6_w[u] = (AW+1)'($signed(r6[u])) - (AW+1)'($signed(acc_b[u]));
            d7_w[u] = tfhe_q::centre(28'($signed(d7[u])));
            d8_w[u] = (AW+1)'($signed(d8[u])) + DOFF;
        end
    always_ff @(posedge clk) begin
        r6 <= r5_w;
        d7 <= d6_w;
        d8 <= d7_w;
        d9 <= opd[8] == OP_STEP ? d8_w : {128{DOFF}};
    end

    // what the product is added to: the accumulator itself or, at the start, the rotated table
    row_t base [256];
    row_t base_q;
    always_ff @(posedge clk) begin
        base[v6] <= opd[6] == OP_INIT ? r6 : acc_b;
        if (opd[149] != OP_NONE) base_q <= base[w149];
    end

    // ---------------------------------------------------------------- forward transforms and products with the key
    logic [KAW-1:0]                      kra;
    logic                                cwe_k;
    logic [KAW-1:0]                      cka;
    logic [1:0]                          ckl;
    logic                                cko;
    logic [6:0]                          ckn;
    logic [AW-1:0]                       ckd;
    always_ff @(posedge clk) begin
        if (opd[65] != OP_NONE) kra <= KAW'({kiter[v65[7:4]], v65[3:0]});
        cwe_k <= cfg_valid && !cfg_sel && cfg_addr[23:14] < 10'(NLWE);
        cka   <= KAW'({cfg_addr[23:13], cfg_addr[5:3]});
        cko   <= cfg_addr[10]; ckl <= cfg_addr[12:11];
        ckn   <= {cfg_addr[9:6], cfg_addr[2:0]};
        ckd   <= cfg_data;
    end
    function automatic row_t digits(input logic [127:0][AW:0] d, input int l);      // digits of level l
        for (int u = 0; u < 128; u++)
            digits[u] = l == 0 ? AW'($signed(9'(d[u] >> (AW - BGB)) - 9'd64)) : AW'($signed(7'(d[u] >> (AW - BGB * (l + 1))) ^ 7'h40));
    endfunction
    genvar g, h, m, o;
    generate
        for (g = 0; g < L; g++) begin : g_lev
            row_t x, f;
            assign x = digits(d9, g);
            tfhe_fwd u_fwd (.clk, .ph(tick[3:0] - 4'(9)), .x, .y(f));
            for (o = 0; o < 2; o++) begin : g_out
                row_t key [KD];
                row_t key_q;
                always_ff @(posedge clk) begin
                    if (cwe_k && ckl == 2'(g) && cko == 1'(o)) key[cka][ckn] <= ckd;
                    key_q <= key[kra];
                end
            end
        end
    endgenerate

    // ---------------------------------------------------------------- sums over levels and over the two row polynomials
    // The sums of polynomial A (first eight clocks of a turn) wait for those of B. Of the two results the one for A leaves at once, the one
    // for B eight clocks later.
    logic [1:0][127:0][26:0] r71, half_q;
    logic [1:0][127:0][27:0] s72;
    logic [1:0][127:0][26:0] half [8];
    row_t                    y73a, y73b, late_q, y;
    row_t                    late [8];
    logic [3:0]              ph71, ph73;
    logic [2:0]              ph70, ph80;
    assign ph71 = tick[3:0] - 4'(71);
    assign ph73 = tick[3:0] - 4'(73);
    assign ph70 = ph71[2:0] + 3'd1;
    assign ph80 = ph73[2:0] + 3'd1;
    generate
        for (h = 0; h < 16; h++) begin : g_dot8       // lanes 8 h .. 8 h + 7
            for (o = 0; o < 2; o++) begin : g_o
                logic [7:0][26:0] r;
                for (m = 0; m < 8; m++) begin : g_dot
                    logic [L-1:0][AW-1:0] d, k;
                    for (g = 0; g < L; g++) begin : g_l
                        assign d[g] = g_lev[g].f[8*h+m];
                        assign k[g] = g_lev[g].g_out[o].key_q[8*h+m];
                    end
                    tfhe_dot #(.L(L)) u_dot (.clk, .d, .k, .r(r[m]));
                end
            end
        end
    endgenerate
    assign r71[0] = {g_dot8[15].g_o[0].r, g_dot8[14].g_o[0].r, g_dot8[13].g_o[0].r, g_dot8[12].g_o[0].r, g_dot8[11].g_o[0].r,
                     g_dot8[10].g_o[0].r, g_dot8[9].g_o[0].r, g_dot8[8].g_o[0].r, g_dot8[7].g_o[0].r, g_dot8[6].g_o[0].r,
                     g_dot8[5].g_o[0].r, g_dot8[4].g_o[0].r, g_dot8[3].g_o[0].r, g_dot8[2].g_o[0].r, g_dot8[1].g_o[0].r,
                     g_dot8[0].g_o[0].r};
    assign r71[1] = {g_dot8[15].g_o[1].r, g_dot8[14].g_o[1].r, g_dot8[13].g_o[1].r, g_dot8[12].g_o[1].r, g_dot8[11].g_o[1].r,
                     g_dot8[10].g_o[1].r, g_dot8[9].g_o[1].r, g_dot8[8].g_o[1].r, g_dot8[7].g_o[1].r, g_dot8[6].g_o[1].r,
                     g_dot8[5].g_o[1].r, g_dot8[4].g_o[1].r, g_dot8[3].g_o[1].r, g_dot8[2].g_o[1].r, g_dot8[1].g_o[1].r,
                     g_dot8[0].g_o[1].r};
    logic [1:0][127:0][27:0] s71_w;
    row_t                    y72a_w, y72b_w;
    always_comb
        for (int u = 0; u < 128; u++) begin
            s71_w[0][u] = 28'($signed(half_q[0][u])) + 28'($signed(r71[0][u]));
            s71_w[1][u] = 28'($signed(half_q[1][u])) + 28'($signed(r71[1][u]));
            y72a_w[u] = tfhe_q::centre(s72[0][u]);
            y72b_w[u] = tfhe_q::centre(s72[1][u]);
        end
    always_ff @(posedge clk) begin
        if (!ph71[3]) half[ph71[2:0]] <= r71;
        half_q <= half[ph70];
        s72 <= s71_w;
        y73a <= y72a_w; y73b <= y72b_w;
        if (ph73[3]) late[ph73[2:0]] <= y73b;
        late_q <= late[ph80];
        y <= ph73[3] ? y73a : late_q;             // vector {o, c} of the turn, 82 clocks after the one with this number
    end

    // ---------------------------------------------------------------- inverse transform, write back
    row_t z, acc_c;
    logic [127:0][27:0] acc_s, acc_sw;
    tfhe_inv u_inv (.clk, .ph(tick[3:0] - 4'(82)), .x(y), .y(z));
    always_comb
        for (int u = 0; u < 128; u++) begin
            acc_sw[u] = 28'($signed(base_q[u])) + 28'($signed(z[u]));
            acc_c[u]  = tfhe_q::centre(acc_s[u]);
        end
    always_ff @(posedge clk) begin acc_s <= acc_sw; acc_wd <= acc_c; end
    assign acc_wa = w152;
    assign acc_we = opd[152] == OP_INIT || opd[152] == OP_STEP;

    // ---------------------------------------------------------------- output: buffer of one accumulator, read word by word
    row_t        obuf [16];
    row_t        obuf_q;
    logic        orun, ov1, ov2, on1, on2, ol1, ol2, adv;
    logic [10:0] ocnt;                            // word of the result; coefficient 0, 1023 .. 1 of A, 0 of B
    logic [9:0]  oj;
    logic [6:0]  ou1;
    logic [AW-1:0] ow2;
    assign adv = !m_valid || m_ready;
    assign oj  = ocnt[10] ? 10'd0 : -ocnt[9:0];
    assign odone = m_valid && m_ready && m_last;
    always_ff @(posedge clk) begin
        if (opd[6] == OP_UNLOAD) obuf[v6[3:0]] <= acc_b;
        if (adv) begin
            obuf_q <= obuf[{ocnt[10], oj[2:0]}];
            ou1 <= oj[9:3]; on1 <= !ocnt[10] && ocnt[9:0] != '0; ol1 <= ocnt[10];
            ow2 <= obuf_q[ou1]; on2 <= on1; ol2 <= ol1;
            m_data <= on2 ? -ow2 : ow2; m_last <= ol2;
        end
        if (rst) begin
            orun <= 1'b0; ov1 <= 1'b0; ov2 <= 1'b0; m_valid <= 1'b0; ocnt <= '0;
        end else begin
            if (adv) begin
                ov1 <= orun; ov2 <= ov1; m_valid <= ov2;
                if (orun) begin
                    ocnt <= ocnt[10] ? '0 : ocnt + 1'b1;
                    if (ocnt[10]) orun <= 1'b0;
                end
            end
            if (opd[6] == OP_UNLOAD && v6[3:0] == 4'd15) orun <= 1'b1;
        end
    end
endmodule
