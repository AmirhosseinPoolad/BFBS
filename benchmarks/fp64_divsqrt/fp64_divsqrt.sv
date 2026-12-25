// fp64_divsqrt: IEEE 754 binary64 division and square root, radix-4 SRT, one digit per clock.
//
//   operands -> classify -> normalise a, b -> 28 digits -> remainder -> normalise, denormalise, round -> result
//
// Operation (valid/ready): in_op 0: in_a / in_b, 1: square root of in_a (in_b is ignored). One operation at a time;
//   in_ready is high when the unit is empty.
//   in_rm   rounding mode, RISC-V codes: 0 nearest, ties to even; 1 to zero; 2 down; 3 up; 4 nearest, ties away
//           from zero; 5 to 7 are taken as 0
// Result (valid/ready): out_data and out_flags hold until they are taken.
//   out_flags  [4] invalid, [3] division by zero, [2] overflow, [1] underflow, [0] inexact
//   Subnormal operands and results are fully supported. Underflow: result tiny after rounding, and inexact. Every NaN
//   result is 7ff8000000000000; a signalling NaN operand sets invalid.
// Latency: out_valid rises 37 clocks after the operands are taken, 2 clocks if one operand decides the result (NaN,
//   infinity, zero, negative radicand). in_ready is high again in the clock after the result is taken.
// Reset (rst): synchronous, active high, one clock is enough at any time; the operation in progress is dropped.
//
// Recurrence: w[j+1] = 4 w[j] - F, with the residual w as a sum of two words. A digit s in -2..2 comes from an estimate
//   of 4 w (7 bits, error below 1/8) and 3 bits of d.
//     division     d = mb / 2, w[0] = ma / 8,             F = s d,                            Q[28] = ma / (4 mb)
//     square root  S[0] = 1,   w[0] = (x - 1) / 2,        F = s S[j] + s^2 4^-(j+1) / 2,      x in [1/4, 1)
//   S[j] takes the place of d, which gives |w| <= 2/3 d in both cases and one table of digits.
//   The quotient is kept as Q and QM = Q - 4^-j, so negative digits need no carry.

// ------------------------------------------------------------------------- digit from the estimate, in 1/16
module srt4_select (
    input  logic signed [6:0] est,
    input  logic        [2:0] ip, in,               // interval of the divisor for est >= 0 and for est < 0
    output logic              two, one, neg         // digit 2 or -2, digit 1 or -1, digit below 0
);
    logic signed [6:0] m2, m1, m0, mm;              // least estimate for the digits 2, 1, 0, -1
    always_comb begin
        case (ip)
            3'd0:    begin m2 = 7'sd12; m1 = 7'sd4; end
            3'd1:    begin m2 = 7'sd14; m1 = 7'sd4; end
            3'd2:    begin m2 = 7'sd15; m1 = 7'sd4; end
            3'd3:    begin m2 = 7'sd16; m1 = 7'sd4; end
            3'd4:    begin m2 = 7'sd18; m1 = 7'sd6; end
            3'd5:    begin m2 = 7'sd20; m1 = 7'sd6; end
            3'd6:    begin m2 = 7'sd20; m1 = 7'sd8; end
            default: begin m2 = 7'sd24; m1 = 7'sd8; end
        endcase
        case (in)
            3'd0:    begin m0 = -7'sd4; mm = -7'sd13; end
            3'd1:    begin m0 = -7'sd6; mm = -7'sd15; end
            3'd2:    begin m0 = -7'sd6; mm = -7'sd16; end
            3'd3:    begin m0 = -7'sd6; mm = -7'sd18; end
            3'd4:    begin m0 = -7'sd6; mm = -7'sd20; end
            3'd5:    begin m0 = -7'sd8; mm = -7'sd20; end
            3'd6:    begin m0 = -7'sd8; mm = -7'sd22; end
            default: begin m0 = -7'sd8; mm = -7'sd24; end
        endcase
        neg = est[6] && est < m0;
        two = est[6] ? est < mm : est >= m2;
        one = est[6] ? est < m0 && est >= mm : est >= m1 && est < m2;
    end
endmodule


// ------------------------------------------------------------------------- recurrence and quotient
module srt4_core (
    input  logic        clk,
    input  logic        load,                       // the first digit is found in the next clock
    input  logic        run,
    input  logic        root,
    input  logic [52:0] ma, mb,                     // 1.f; mb must hold during the operation
    input  logic        odd,                        // root: radicand ma / 2 instead of ma / 4
    output logic        last,                       // the last digit is found in this clock
    output logic [56:0] q, qm,                      // 56 fraction bits
    output logic [57:0] ws, wc                      // residual, 57 fraction bits, sum of both modulo 2
);
    logic [56:0]       m;                           // weight of the digit, 4^-(j+1)
    logic [59:0]       ws4, wc4, f, x, m60, maj;
    logic signed [6:0] est;
    logic [2:0]        ip, in;
    logic              two, one, neg;
    assign ws4  = {ws, 2'b00};
    assign wc4  = {wc, 2'b00};
    assign est  = ws4[59:53] + wc4[59:53];
    assign last = m[0];
    // Root: the digits above 0 go by S, those below by S - 4^-j. This keeps a root that lies on the border of two
    // intervals inside the bounds of both. The first two steps have too few bits for that and get fixed ones.
    assign ip = root ? q[54:52] : mb[51:49];
    assign in = root ? {qm[54] | m[54], qm[53] | m[52], qm[52] | m[52] | m[54]} : mb[51:49];
    srt4_select u_sel (.est(est), .ip(ip), .in(in), .two(two), .one(one), .neg(neg));

    // multiple to subtract (digit above 0) or to add (below 0)
    assign m60 = {3'd0, m};
    always_comb begin
        if (!root)    f = two ? {2'd0, mb, 5'd0} : {3'd0, mb, 4'd0};
        else if (neg) f = two ? {1'b0, qm, 2'd0} | (m60 << 3) | (m60 << 2)
                              : {2'd0, qm, 1'b0} | (m60 << 2) | (m60 << 1) | m60;
        else          f = two ? {1'b0, q, 2'd0} | (m60 << 2) : {2'd0, q, 1'b0} | m60;
        x = !(one || two) ? 60'd0 : neg ? f : ~f;
        maj = (ws4 & wc4) | (ws4 & x) | (wc4 & x);
    end
    always_ff @(posedge clk) begin
        if (load) begin
            m  <= 57'd1 << 54;
            q  <= {root, 56'd0};
            qm <= {!root, 56'd0};
            wc <= '0;
            ws <= !root ? {3'd0, ma, 2'd0} : odd ? {2'b11, ma, 3'd0} : {3'b110, ma, 2'd0};
        end else if (run) begin
            m  <= m >> 2;
            ws <= 58'(ws4 ^ wc4 ^ x);
            wc <= {maj[56:0], (one || two) && !neg};
            q  <= neg ? qm | (one ? (m << 1) | m : m << 1) : q | (two ? m << 1 : one ? m : 57'd0);
            qm <= (one || two) && !neg ? q | (two ? m : 57'd0)
                                       : qm | (neg ? (one ? m << 1 : m) : (m << 1) | m);
        end
    end
endmodule


// ------------------------------------------------------------------------- top
module fp64_divsqrt (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic        in_op,
    input  logic [2:0]  in_rm,
    input  logic [63:0] in_a, in_b,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [63:0] out_data,
    output logic [4:0]  out_flags
);
    typedef enum logic [3:0] {IDLE, CLASS, NORM_A, NORM_B, LOAD, DIGIT, REM, QUOT, DENORM, ROUND, DONE} state_t;
    state_t             st;
    logic               op;
    logic [2:0]         rm;
    logic [63:0]        a, b;
    logic               sign;
    logic [52:0]        ma, mb;
    logic signed [12:0] ea, eb, e;                  // biased exponents, below 1 for subnormal numbers
    assign in_ready  = (st == IDLE);
    assign out_valid = (st == DONE);

    // ------------------------------------------------------------ operands that decide the result
    logic        a_nan, b_nan, a_inf, b_inf, a_zero, b_zero, snan, special;
    logic [63:0] sp_data;
    logic [4:0]  sp_flags;
    localparam logic [63:0] QNAN = 64'h7ff8_0000_0000_0000;
    always_comb begin
        a_nan  = (&a[62:52]) && a[51:0] != 0;
        a_inf  = (&a[62:52]) && a[51:0] == 0;
        a_zero = (a[62:0] == 0);
        b_nan  = !op && (&b[62:52]) && b[51:0] != 0;
        b_inf  = !op && (&b[62:52]) && b[51:0] == 0;
        b_zero = !op && b[62:0] == 0;
        snan   = (a_nan && !a[51]) || (b_nan && !b[51]);
        special  = 1'b1;
        sp_data  = QNAN;
        sp_flags = 5'd0;
        if (a_nan || b_nan)                                 sp_flags[4] = snan;
        else if (op && a[63] && !a_zero)                    sp_flags[4] = 1'b1;
        else if ((a_inf && b_inf) || (a_zero && b_zero))    sp_flags[4] = 1'b1;
        else if (a_inf || b_zero) begin
            sp_data     = {a[63] ^ (b[63] && !op), 11'h7ff, 52'd0};
            sp_flags[3] = !a_inf;
        end else if (a_zero || b_inf)                       sp_data = {a[63] ^ (b[63] && !op), 63'd0};
        else                                                special = 1'b0;
    end

    // ------------------------------------------------------------ normaliser, used for a and then for b
    logic [52:0]        n_in, n_out;
    logic [5:0]         n_lz;
    logic signed [12:0] n_e;
    always_comb begin
        n_in = (st == NORM_A) ? ma : mb;
        n_lz = '0;
        for (int i = 0; i < 53; i++) if (n_in[i]) n_lz = 6'(52 - i);
        n_out = n_in << n_lz;
        n_e   = ((st == NORM_A) ? ea : eb) - 13'(n_lz);
    end

    // ------------------------------------------------------------ digits
    logic        last;
    logic [56:0] q, qm;
    logic [57:0] ws, wc, rem;
    srt4_core u_core (.clk(clk), .load(st == LOAD), .run(st == DIGIT), .root(op), .ma(ma), .mb(mb), .odd(!ea[0]),
                      .last(last), .q(q), .qm(qm), .ws(ws), .wc(wc));

    // ------------------------------------------------------------ result
    logic [56:0]        qf;                         // quotient rounded down
    logic [53:0]        v;                          // significand and round bit
    logic               stk;                        // something behind them
    logic [53:0]        v_sh, v_lost;
    logic [5:0]         sh;
    logic               up, inf_up, ovf;
    logic [62:0]        pack;
    assign qf = rem[57] ? qm : q;

    function automatic logic round_up(input logic [2:0] mode, input logic s, lsb, half, rest);
        case (mode)
            3'd1:    round_up = 1'b0;
            3'd2:    round_up = s && (half || rest);
            3'd3:    round_up = !s && (half || rest);
            3'd4:    round_up = half;
            default: round_up = half && (rest || lsb);
        endcase
    endfunction
    // A quotient of two 53-bit numbers never rounds up to a power of two. So a result that is tiny before rounding is
    // tiny after it, and rounding cannot cause an overflow.
    always_comb begin
        sh      = (e < -13'sd54) ? 6'd55 : 6'(13'sd1 - e);
        v_sh    = v >> sh;
        v_lost  = v & ~(~54'd0 << sh);
        up      = round_up(rm, sign, v[1], v[0], stk);
        pack    = {(e < 13'sd1) ? 11'd0 : e[10:0], v[52:1]} + 63'(up);
        ovf     = (e > 13'sd2046);
        inf_up  = !(rm == 3'd1 || (rm == 3'd2 && !sign) || (rm == 3'd3 && sign));
    end

    always_ff @(posedge clk) begin
        case (st)
            IDLE: if (in_valid) begin
                op <= in_op;
                rm <= in_rm;
                a  <= in_a;
                b  <= in_b;
                st <= CLASS;
            end
            CLASS: begin
                sign <= !op && (a[63] ^ b[63]);
                ma   <= {a[62:52] != 0, a[51:0]};
                mb   <= {b[62:52] != 0, b[51:0]};
                ea   <= (a[62:52] == 0) ? 13'sd1 : $signed({2'b00, a[62:52]});
                eb   <= (b[62:52] == 0) ? 13'sd1 : $signed({2'b00, b[62:52]});
                out_data  <= sp_data;
                out_flags <= sp_flags;
                st   <= special ? DONE : NORM_A;
            end
            NORM_A: begin
                ma <= n_out;
                ea <= n_e;
                st <= NORM_B;
            end
            NORM_B: begin
                mb <= n_out;
                eb <= n_e;
                st <= LOAD;
            end
            LOAD: begin
                e  <= op ? (ea + 13'sd1023) >>> 1 : ea - eb + 13'sd1023;
                st <= DIGIT;
            end
            DIGIT: if (last) st <= REM;
            REM: begin
                rem <= ws + wc;
                st  <= QUOT;
            end
            // Leading one at 1/2 (root), 1/4 or 1/8. An exact result has no more than 53 bits, so the remainder alone
            // tells whether anything follows the round bit.
            QUOT: begin
                if (op)          {v, stk} <= {qf[55:2], rem != 0};
                else if (qf[54]) {v, stk} <= {qf[54:1], rem != 0};
                else begin
                    {v, stk} <= {qf[53:0], rem != 0};
                    e <= e - 13'sd1;
                end
                st <= DENORM;
            end
            DENORM: begin
                if (e < 13'sd1) begin
                    v   <= v_sh;
                    stk <= stk || v_lost != 0;
                end
                st <= ROUND;
            end
            ROUND: begin
                out_data  <= {sign, !ovf ? pack : inf_up ? {11'h7ff, 52'd0} : {11'h7fe, ~52'd0}};
                out_flags <= {2'b00, ovf, e < 13'sd1 && (v[0] || stk), ovf || v[0] || stk};
                st <= DONE;
            end
            default: if (out_ready) st <= IDLE;     // DONE
        endcase
        if (rst) st <= IDLE;
    end
endmodule
