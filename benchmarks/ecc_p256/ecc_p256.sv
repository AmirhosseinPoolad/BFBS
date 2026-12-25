// Scalar multiplication Q = k * P on the elliptic curve NIST P-256 (secp256r1), constant time.
//
// The operation behind ECDH shared secrets, public key generation and ECDSA nonce points:
// y^2 = x^3 - 3x + b over GF(p), p = 2^256 - 2^224 + 2^192 + 2^96 - 1, group of prime order n.
//
// Input (s_valid/s_ready, 32-bit words, least significant word first):
//   s_gen = 0: 24 words k, x, y. P = (x, y).
//   s_gen = 1: 8 words k. P is the standard base point G.
//   s_gen is taken with the first word of a request and ignored in the others.
//   k is any 256-bit number, values of n and above are not reduced and need not be.
// Output (m_valid/m_ready, 16 words, m_last with the last): x, y of Q, least significant word first.
//   m_inf  Q is the point at infinity (k is a multiple of n); x and y are 0.
//   m_err  P was refused: x >= p, y >= p, or not on the curve; x and y are 0.
//   Both flags are valid with m_valid and the same for all words of a result.
//   While m_ready is low the word waits. One request at a time: s_ready is low from the last input
//   word to the last output word.
//
// Method: Montgomery ladder over all 256 bits of k, with the complete addition and doubling
// formulas of Renes, Costello and Batina (2015, algorithms 4 and 6, a = -3) in homogeneous
// coordinates. They have no exceptional cases: the point at infinity, equal and opposite points
// need no special treatment. The result is made affine by Z^(p-2).
//   Two field units work in lockstep, unit 0 on the addition and unit 1 on the doubling. Each
// has a Montgomery multiplier (R = 2^256, 256 x 32 bits per clock, a product every 8 clocks), a
// pipelined adder/subtractor and a register file. They run a fixed microcode, generated and
// checked by gen_ucode.py, which also explains the schedule.
//   The ladder keeps S = R0 + R1 and D = the last doubling. The next doubling takes D if the
// scalar bit equals the one before and S otherwise; this choice is the only use of k.
//
// Timing: a ladder step takes 122 clocks. m_valid rises 35065 clocks after the last word of a
// request with s_gen = 0 is taken, 2 clocks later with s_gen = 1, for every k and every valid P. A
// request that fails the range check is answered after 1 clock, one off the curve after 59.
//
// Reset is synchronous and drops a request in progress. s_ready is not gated by it; a word offered
// while rst is high is dropped. The curve constants are power-up contents of the register files.
//
// Limits: only the clock count is independent of k. A register file address bit follows the scalar
// bits and the coordinates are not randomized, so there is no protection against power or EM
// analysis. Intermediate values stay in the register files after a result, and after a reset.

module ecc_p256 (
    input  logic        clk,
    input  logic        rst,

    input  logic        s_valid,
    output logic        s_ready,
    input  logic [31:0] s_data,
    input  logic        s_gen,

    output logic        m_valid,
    input  logic        m_ready,
    output logic [31:0] m_data,
    output logic        m_last,
    output logic        m_inf,
    output logic        m_err
);
    localparam logic [255:0] P  = 256'hffffffff_00000001_00000000_00000000_00000000_ffffffff_ffffffff_ffffffff;
    localparam logic [255:0] GX = 256'h6b17d1f2_e12c4247_f8bce6e5_63a440f2_77037d81_2deb33a0_f4a13945_d898c296;
    localparam logic [255:0] GY = 256'h4fe342e2_fe1a7f9b_8ee7eb4a_7c0f9e16_2bce3357_6b315ece_cbb64068_37bf51f5;
    localparam logic [4:0] A_X = 5'd11, A_Y = 5'd12;    // register file places of the input point

    typedef enum logic [2:0] {LOAD, GENX, GENY, RUN, DRAIN, SEND} state_t;
    state_t       state;
    logic [4:0]   cnt;          // words of the request or result
    logic         gen;
    logic         below;        // the words so far are less than those of p
    logic         x_bad;
    logic         x_full, y_full;
    logic [255:0] isr;          // coordinate being received
    logic [255:0] k;            // next scalar bit on top
    logic         k_prev;
    logic [511:0] osr;
    logic         err;
    logic         zero;         // last zero test: curve equation, later Z of the result

    assign s_ready = state == LOAD;
    assign m_valid = state == SEND;
    assign m_data  = osr[31:0];
    assign m_last  = cnt == 5'd15;
    assign m_err   = err;
    assign m_inf   = zero && !err;

    // ---- program sequencer: segments of microcode, each repeated rep + 1 times ----
    logic [8:0]  pc;
    logic [5:0]  seg_no;
    logic [7:0]  pass;
    logic        seg_end;
    logic [8:0]  seg_first, seg_last;
    logic [7:0]  seg_rep;
    logic        drained;
    logic        uv;            // the microcode word at the ROM output is to be executed
    logic [47:0] uw;

    p256_segments segments (.no(seg_no), .seg({seg_end, seg_first, seg_last, seg_rep}));
    p256_ucode    ucode (.clk, .pc(seg_first + pc), .word(uw));

    // ---- control ----
    wire s_take = s_valid && s_ready;
    wire [31:0] p_word = P[32*cnt[2:0] +: 32];
    wire below_nx = s_data < p_word || (s_data == p_word && below && cnt[2:0] != 0);

    wire u_zero_test = uv && uw[44];
    wire u_k_shift   = uv && uw[45];
    wire u_out_x     = uv && uw[46];
    wire u_out_y     = uv && uw[47];

    logic [255:0] res0, res1;

    always_ff @(posedge clk) begin
        x_full <= 1'b0;
        y_full <= 1'b0;
        uv     <= state == RUN;

        case (state)
            LOAD: if (s_take) begin
                cnt   <= cnt + 5'd1;
                below <= below_nx;
                if (cnt < 5'd8) k <= {s_data, k[255:32]};
                else            isr <= {s_data, isr[255:32]};
                if (cnt == 5'd0) begin
                    gen    <= s_gen;
                    k_prev <= 1'b0;
                    err    <= 1'b0;
                end
                if (cnt == 5'd7 && gen) state <= GENX;
                if (cnt == 5'd15) begin
                    x_full <= 1'b1;
                    x_bad  <= !below_nx;
                end
                if (cnt == 5'd23) begin
                    y_full <= 1'b1;
                    cnt    <= 5'd0;
                    state  <= RUN;
                    if (x_bad || !below_nx) begin
                        err   <= 1'b1;
                        osr   <= '0;
                        state <= SEND;
                    end
                end
            end
            GENX: state <= GENY;
            GENY: begin
                cnt   <= 5'd0;
                state <= RUN;
            end
            RUN: begin
                pc <= pc + 9'd1;
                if (pc == seg_last) begin
                    pc   <= 9'd0;
                    pass <= pass + 8'd1;
                    if (pass == seg_rep) begin
                        pass   <= 8'd0;
                        seg_no <= seg_no + 6'd1;
                        // the result of the curve check is awaited after segment 0
                        if (seg_no == 6'd0 || seg_end) state <= DRAIN;
                    end
                end
            end
            DRAIN: begin
                drained <= 1'b1;
                if (drained) begin
                    drained <= 1'b0;
                    state   <= RUN;
                    if (seg_no != 6'd1) state <= SEND;
                    else if (!zero) begin
                        err   <= 1'b1;
                        osr   <= '0;
                        state <= SEND;
                    end
                    if (seg_no != 6'd1 || !zero) seg_no <= 6'd0;
                end
            end
            default: if (m_ready) begin             // SEND
                osr <= osr >> 32;
                cnt <= cnt + 5'd1;
                if (m_last) begin
                    cnt   <= 5'd0;
                    state <= LOAD;
                end
            end
        endcase

        if (u_k_shift) begin
            k      <= k << 1;                       // zeros follow, so the last flip selects R0
            k_prev <= k[255];
        end
        if (u_zero_test) zero <= res1 == '0;
        if (u_out_x) osr[255:0]   <= res0;
        if (u_out_y) osr[511:256] <= res1;

        if (rst) begin
            state   <= LOAD;
            cnt     <= '0;
            pc      <= '0;
            seg_no  <= '0;
            pass    <= '0;
            drained <= 1'b0;
            uv      <= 1'b0;
        end
    end

    // ---- field units ----
    // Both register files have the same layout. Input coordinates and results marked `bc` are
    // written to both of them, everything else stays in its unit. The program of unit 0 never uses
    // its two flip bits, only the doubling chooses between D and S.
    wire flip = k[255] ^ k_prev;

    wire         in_we = x_full || y_full || state == GENX || state == GENY;
    wire         in_y  = y_full || state == GENY;
    wire [255:0] in_d  = !gen ? isr : in_y ? GY : GX;

    wire bc0 = uv && uw[5],  we0 = uv && uw[7];
    wire bc1 = uv && uw[27], we1 = uv && uw[29];

    p256_field_unit unit0 (
        .clk,
        .ra(uw[17:13]), .rb(uw[12:8]), .flip_a(uw[20] && flip), .flip_b(uw[21] && flip),
        .mul_load(uw[19]), .sub(uw[18]), .res_mul(uw[6]), .res(res0),
        .we(we0), .wa(uw[4:0]),
        .xwe(in_we || bc1), .xwa(in_we ? (in_y ? A_Y : A_X) : uw[26:22]), .xwd(in_we ? in_d : res1));

    p256_field_unit unit1 (
        .clk,
        .ra(uw[39:35]), .rb(uw[34:30]), .flip_a(uw[42] && flip), .flip_b(uw[43] && flip),
        .mul_load(uw[41]), .sub(uw[40]), .res_mul(uw[28]), .res(res1),
        .we(we1), .wa(uw[26:22]),
        .xwe(in_we || bc0), .xwa(in_we ? (in_y ? A_Y : A_X) : uw[4:0]), .xwd(in_we ? in_d : res0));
endmodule

// Arithmetic modulo p on 256-bit values below p, results below p.
//
// Clock t:     register numbers ra, rb (flip toggles bit 2: S and D of the ladder change places)
// Clock t+1:   operands a, b read; `sub` chooses a - b or a + b, `mul_load` starts a * b / 2^256
// Clock t+3:   res = sum or difference, for one clock (a new one can start every clock)
// Clock t+13:  res = product if res_mul, until the next product is finished. Products can start
//              every 8 clocks.
// we writes res to register wa. xwe writes xwd to xwa; the two never come together.
// The pipeline has no reset: whatever is in it when a program is dropped is gone or overwritten
// before the next program can use a result.
module p256_field_unit (
    input  logic         clk,
    input  logic [4:0]   ra, rb,
    input  logic         flip_a, flip_b,
    input  logic         mul_load,
    input  logic         sub,
    input  logic         res_mul,
    output logic [255:0] res,
    input  logic         we,
    input  logic [4:0]   wa,
    input  logic         xwe,
    input  logic [4:0]   xwa,
    input  logic [255:0] xwd
);
    localparam logic [255:0] P = 256'hffffffff_00000001_00000000_00000000_00000000_ffffffff_ffffffff_ffffffff;

    logic [255:0] a, b;
    wire          rf_we = we || xwe;
    wire [4:0]    rf_wa = we ? wa : xwa;
    wire [255:0]  rf_wd = we ? res : xwd;
    p256_regfile rf_a (.clk, .ra({ra[4:3], ra[2] ^ flip_a, ra[1:0]}), .rd(a), .we(rf_we), .wa(rf_wa), .wd(rf_wd));
    p256_regfile rf_b (.clk, .ra({rb[4:3], rb[2] ^ flip_b, rb[1:0]}), .rd(b), .we(rf_we), .wa(rf_wa), .wd(rf_wd));

    // ---- add/subtract, then bring the result back below p ----
    logic [256:0] s1;           // sum, or difference with its sign on top
    logic         s1_sub;
    logic [255:0] s2;
    wire  [256:0] s1_fix = s1_sub ? s1 + {1'b0, P} : s1 - {1'b0, P};
    always_ff @(posedge clk) begin
        s1     <= sub ? {1'b0, a} - {1'b0, b} : {1'b0, a} + {1'b0, b};
        s1_sub <= sub;
        // a sum below p leaves s1_fix negative, a difference is corrected if it is negative
        s2     <= (s1_sub ? s1[256] : !s1_fix[256]) ? s1_fix[255:0] : s1[255:0];
    end

    // ---- Montgomery multiplier, 32 bits of b per clock ----
    // a is cut into 11 limbs of 24 bits, the digit of b into two halves: 22 products of 24 x 16.
    logic [263:0]            ma;
    logic [255:0]            mb;
    logic [3:0]              left;              // digits still to be multiplied
    logic                    d1, d2, d3;        // digit valid in ma/mb, pp, row
    logic                    f1, f2, f3;        // first digit of a product
    logic [3:0]              left2, left3;
    logic                    fin;               // t holds a finished product
    logic [10:0][39:0]       pp_lo_nx, pp_hi_nx;    // limbs times lower and upper half of the digit
    logic [10:0][39:0]       pp_lo, pp_hi;
    logic [287:0]            row, row_nx;
    logic [257:0]            t;
    logic [255:0]            prod;

    assign d1 = left != 4'd0;

    always_comb
        for (int i = 0; i < 11; i++) begin
            pp_lo_nx[i] = ma[24*i +: 24] * mb[15:0];
            pp_hi_nx[i] = ma[24*i +: 24] * mb[31:16];
        end

    // products of even and odd limbs do not overlap, which leaves two rows per half
    logic [287:0] even_lo, odd_lo, even_hi, odd_hi;
    always_comb begin
        even_lo = '0;
        odd_lo  = '0;
        even_hi = '0;
        odd_hi  = '0;
        for (int i = 0; i < 11; i += 2) begin
            even_lo[24*i +: 40] = pp_lo[i];
            even_hi[24*i +: 40] = pp_hi[i];
        end
        for (int i = 1; i < 11; i += 2) begin
            odd_lo[24*i +: 40] = pp_lo[i];
            odd_hi[24*i +: 40] = pp_hi[i];
        end
        row_nx = (even_lo + odd_lo) + ((even_hi + odd_hi) << 16);
    end

    // Add the row, then a multiple q * p that clears the low 32 bits, and drop these. As
    // p = -1 modulo 2^32, q is the low word itself, and
    // (u + q * p) / 2^32 = u / 2^32 + q * (2^224 - 2^192 + 2^160 + 2^64) without a multiplier.
    logic [288:0] u;
    logic [31:0]  q;
    logic [63:0]  qh;
    logic [257:0] t_nx;
    always_comb begin
        u    = {1'b0, row} + (f3 ? 289'd0 : {31'd0, t});
        q    = u[31:0];
        qh   = {q, 32'd0} - {32'd0, q};
        t_nx = {1'b0, u[288:32]} + {2'b0, qh, q, 64'd0, q, 64'd0};
    end

    // t < a + p < 2p after the last digit
    wire [256:0] t_red = t[256:0] - {1'b0, P};

    always_ff @(posedge clk) begin
        if (mul_load) begin
            ma   <= {8'd0, a};
            mb   <= b;
            left <= 4'd8;
        end else begin
            mb   <= mb >> 32;
            if (d1) left <= left - 4'd1;
        end
        f1 <= mul_load;
        pp_lo <= pp_lo_nx;
        pp_hi <= pp_hi_nx;
        {d2, f2} <= {d1, f1};
        row <= row_nx;
        {d3, f3} <= {d2, f2};
        if (d3) t <= t_nx;
        fin  <= d3 && left3 == 4'd1;
        left2 <= left;
        left3 <= left2;
        if (fin) prod <= t_red[256] ? t[255:0] : t_red[255:0];
    end

    assign res = res_mul ? prod : s2;
endmodule

// 32 registers of 256 bits, one read and one write port, synchronous read. Registers 3 and 7..10
// hold constants from power-up and are never written.
module p256_regfile (
    input  logic         clk,
    input  logic [4:0]   ra,
    output logic [255:0] rd,
    input  logic         we,
    input  logic [4:0]   wa,
    input  logic [255:0] wd
);
    logic [255:0] mem [32];
    initial begin
        for (int i = 0; i < 32; i++) mem[i] = '0;
        mem[7]  = 256'd1;
        mem[8]  = 256'hdc30061d_04874834_e5a220ab_f7212ed6_acf005cd_78843090_d89cdf62_29c4bddf;     // b * R mod p
        mem[9]  = 256'h00000000_fffffffe_ffffffff_ffffffff_ffffffff_00000000_00000000_00000001;     // R mod p
        mem[10] = 256'h00000004_fffffffd_ffffffff_fffffffe_fffffffb_ffffffff_00000000_00000003;     // R^2 mod p
    end
    always_ff @(posedge clk) begin
        rd <= mem[ra];
        if (we) mem[wa] <= wd;
    end
endmodule

// Program: {last segment, first word, offset of the last word, passes - 1}.
module p256_segments (
    input  logic [5:0]  no,
    output logic [26:0] seg
);
    always_comb begin
        seg = '0;
        case (no)
            // BEGIN SEGMENTS (written by gen_ucode.py)
            6'd0: seg = {1'b0, 9'd1, 9'd55, 8'd0};
            6'd1: seg = {1'b0, 9'd57, 9'd121, 8'd255};
            6'd2: seg = {1'b0, 9'd179, 9'd5, 8'd0};
            6'd3: seg = {1'b0, 9'd185, 9'd13, 8'd0};
            6'd4: seg = {1'b0, 9'd199, 9'd13, 8'd0};
            6'd5: seg = {1'b0, 9'd213, 9'd13, 8'd0};
            6'd6: seg = {1'b0, 9'd227, 9'd13, 8'd0};
            6'd7: seg = {1'b0, 9'd241, 9'd13, 8'd0};
            6'd8: seg = {1'b0, 9'd255, 9'd13, 8'd1};
            6'd9: seg = {1'b0, 9'd269, 9'd13, 8'd0};
            6'd10: seg = {1'b0, 9'd283, 9'd13, 8'd0};
            6'd11: seg = {1'b0, 9'd255, 9'd13, 8'd4};
            6'd12: seg = {1'b0, 9'd297, 9'd13, 8'd0};
            6'd13: seg = {1'b0, 9'd311, 9'd13, 8'd0};
            6'd14: seg = {1'b0, 9'd255, 9'd13, 8'd1};
            6'd15: seg = {1'b0, 9'd325, 9'd13, 8'd0};
            6'd16: seg = {1'b0, 9'd339, 9'd13, 8'd0};
            6'd17: seg = {1'b0, 9'd255, 9'd13, 8'd13};
            6'd18: seg = {1'b0, 9'd353, 9'd13, 8'd0};
            6'd19: seg = {1'b0, 9'd367, 9'd13, 8'd0};
            6'd20: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd21: seg = {1'b0, 9'd381, 9'd13, 8'd0};
            6'd22: seg = {1'b0, 9'd395, 9'd13, 8'd0};
            6'd23: seg = {1'b0, 9'd255, 9'd13, 8'd30};
            6'd24: seg = {1'b0, 9'd409, 9'd13, 8'd0};
            6'd25: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd26: seg = {1'b0, 9'd255, 9'd13, 8'd126};
            6'd27: seg = {1'b0, 9'd423, 9'd13, 8'd0};
            6'd28: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd29: seg = {1'b0, 9'd255, 9'd13, 8'd30};
            6'd30: seg = {1'b0, 9'd423, 9'd13, 8'd0};
            6'd31: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd32: seg = {1'b0, 9'd255, 9'd13, 8'd28};
            6'd33: seg = {1'b0, 9'd437, 9'd13, 8'd0};
            6'd34: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd35: seg = {1'b0, 9'd255, 9'd13, 8'd0};
            6'd36: seg = {1'b0, 9'd409, 9'd13, 8'd0};
            6'd37: seg = {1'b1, 9'd451, 9'd27, 8'd0};
            // END SEGMENTS
            default: ;
        endcase
    end
endmodule

// Microcode ROM. Word: [47] take y, [46] take x, [45] next scalar bit, [44] zero test of unit 1,
// [43:22] unit 1, [21:0] unit 0. Per unit: [21] flip_b, [20] flip_a, [19] mul_load, [18] sub,
// [17:13] ra, [12:8] rb, [7] we, [6] res_mul, [5] write to both units, [4:0] wa.
module p256_ucode (
    input  logic        clk,
    input  logic [8:0]  pc,
    output logic [47:0] word
);
    always_ff @(posedge clk)
        case (pc)
            // BEGIN UCODE (written by gen_ucode.py)
            9'd1: word <= 48'h006280016a00;
            9'd2: word <= 48'h020000092300;
            9'd3: word <= 48'h000000006300;
            9'd4: word <= 48'h000000012300;
            9'd5: word <= 48'h0000000063a2;
            9'd6: word <= 48'h0000000000a4;
            9'd7: word <= 48'h0000000000a5;
            9'd8: word <= 48'h0000000000a6;
            9'd14: word <= 48'h0000000000e0;
            9'd15: word <= 48'h000038400000;
            9'd16: word <= 48'h020000000000;
            9'd19: word <= 48'h000023400000;
            9'd20: word <= 48'h006800000000;
            9'd23: word <= 48'h000863400000;
            9'd24: word <= 48'h020000000000;
            9'd28: word <= 48'h000033800000;
            9'd31: word <= 48'h007000000000;
            9'd32: word <= 48'h020000000000;
            9'd36: word <= 48'h000033800000;
            9'd44: word <= 48'h000033c00000;
            9'd45: word <= 48'h007b40000000;
            9'd46: word <= 48'h010000000000;
            9'd48: word <= 48'h000023400000;
            9'd49: word <= 48'h006a00000000;
            9'd52: word <= 48'h000023400000;
            9'd53: word <= 48'h006b80000000;
            9'd54: word <= 48'h010000000000;
            9'd56: word <= 48'h100000000000;
            9'd57: word <= 48'h0c2180000400;
            9'd58: word <= 48'h020000080200;
            9'd59: word <= 48'h000000008600;
            9'd60: word <= 48'h000000000100;
            9'd61: word <= 48'h00000000858d;
            9'd62: word <= 48'h00000000228e;
            9'd63: word <= 48'h00000000a68f;
            9'd64: word <= 48'h000000000090;
            9'd65: word <= 48'h0c3180004691;
            9'd66: word <= 48'h020000080092;
            9'd70: word <= 48'h0000334000d3;
            9'd71: word <= 48'h006b40027300;
            9'd73: word <= 48'h0c210001ae00;
            9'd74: word <= 48'h02002348008d;
            9'd76: word <= 48'h00000001b300;
            9'd78: word <= 48'h0000338000cd;
            9'd79: word <= 48'h007380026d8e;
            9'd80: word <= 48'h00000001ad00;
            9'd81: word <= 48'h004380010d00;
            9'd82: word <= 48'h020023c80094;
            9'd83: word <= 48'h000000000095;
            9'd84: word <= 48'h0073c002ad00;
            9'd86: word <= 48'h0000338000d5;
            9'd87: word <= 48'h0073a3c2b496;
            9'd88: word <= 48'h00000005d600;
            9'd89: word <= 48'h004340042500;
            9'd90: word <= 48'h02002408008e;
            9'd91: word <= 48'h000000000094;
            9'd92: word <= 48'h008380000000;
            9'd94: word <= 48'h0000340000d5;
            9'd95: word <= 48'h00836441d500;
            9'd96: word <= 48'h018bc0040000;
            9'd97: word <= 48'h0d2980010e00;
            9'd98: word <= 48'h02002348008e;
            9'd99: word <= 48'h000024000000;
            9'd100: word <= 48'h006b4001ce00;
            9'd102: word <= 48'h0000344000d5;
            9'd103: word <= 48'h008be4827597;
            9'd104: word <= 48'h01934002ad00;
            9'd105: word <= 48'h0c294001f000;
            9'd106: word <= 48'h02002349d78d;
            9'd107: word <= 48'h000023c0008e;
            9'd108: word <= 48'h006b80000000;
            9'd109: word <= 48'h01000000008f;
            9'd110: word <= 48'h00003342afd0;
            9'd111: word <= 48'h006b63861600;
            9'd112: word <= 48'h00738006af00;
            9'd113: word <= 48'h0c214002328f;
            9'd114: word <= 48'h020023480090;
            9'd115: word <= 48'h000024400091;
            9'd116: word <= 48'h007440021300;
            9'd117: word <= 48'h000000040000;
            9'd118: word <= 48'h0000338000d0;
            9'd119: word <= 48'h0073e4420d92;
            9'd120: word <= 48'h0173c0065200;
            9'd121: word <= 48'h006b80022f00;
            9'd122: word <= 48'h02002388008d;
            9'd123: word <= 48'h000023c00090;
            9'd124: word <= 48'h000000021200;
            9'd126: word <= 48'h0000348000d0;
            9'd127: word <= 48'h009480020e92;
            9'd128: word <= 48'h000000040000;
            9'd129: word <= 48'h0073c0029200;
            9'd130: word <= 48'h020023c8008e;
            9'd134: word <= 48'h0000348000d0;
            9'd135: word <= 48'h009480000000;
            9'd137: word <= 48'h0073c001d200;
            9'd138: word <= 48'h020023880000;
            9'd140: word <= 48'h007380000000;
            9'd142: word <= 48'h0000338000d2;
            9'd143: word <= 48'h000029821200;
            9'd145: word <= 48'h00844001b100;
            9'd146: word <= 48'h0200000800a1;
            9'd150: word <= 48'h000033c000d0;
            9'd153: word <= 48'h006c4001cf00;
            9'd154: word <= 48'h020000080000;
            9'd158: word <= 48'h0000334000ce;
            9'd159: word <= 48'h00000001d000;
            9'd160: word <= 48'h007340040000;
            9'd161: word <= 48'h00000001b400;
            9'd162: word <= 48'h0000000800a0;
            9'd163: word <= 48'h000029400000;
            9'd166: word <= 48'h0000334000cd;
            9'd167: word <= 48'h007b40000000;
            9'd168: word <= 48'h010000000000;
            9'd170: word <= 48'h000029000000;
            9'd174: word <= 48'h0000000000ce;
            9'd175: word <= 48'h00000001ae00;
            9'd178: word <= 48'h2000000000a2;
            9'd179: word <= 48'h0420c0000000;
            9'd180: word <= 48'h0428c0000000;
            9'd181: word <= 48'h0430c0000000;
            9'd182: word <= 48'h00002b400000;
            9'd183: word <= 48'h00002b800000;
            9'd184: word <= 48'h10002bc00000;
            9'd185: word <= 48'h00000001ef00;
            9'd186: word <= 48'h000000080000;
            9'd198: word <= 48'h0000000000d0;
            9'd199: word <= 48'h000000020f00;
            9'd200: word <= 48'h000000080000;
            9'd212: word <= 48'h0000000000d1;
            9'd213: word <= 48'h000000023100;
            9'd214: word <= 48'h000000080000;
            9'd226: word <= 48'h0000000000d0;
            9'd227: word <= 48'h000000020f00;
            9'd228: word <= 48'h000000080000;
            9'd240: word <= 48'h0000000000d2;
            9'd241: word <= 48'h000000025200;
            9'd242: word <= 48'h000000080000;
            9'd254: word <= 48'h0000000000d0;
            9'd255: word <= 48'h000000021000;
            9'd256: word <= 48'h000000080000;
            9'd268: word <= 48'h0000000000d0;
            9'd269: word <= 48'h000000021200;
            9'd270: word <= 48'h000000080000;
            9'd282: word <= 48'h0000000000d3;
            9'd283: word <= 48'h000000027300;
            9'd284: word <= 48'h000000080000;
            9'd296: word <= 48'h0000000000d0;
            9'd297: word <= 48'h000000021300;
            9'd298: word <= 48'h000000080000;
            9'd310: word <= 48'h0000000000d4;
            9'd311: word <= 48'h000000029400;
            9'd312: word <= 48'h000000080000;
            9'd324: word <= 48'h0000000000d0;
            9'd325: word <= 48'h000000021200;
            9'd326: word <= 48'h000000080000;
            9'd338: word <= 48'h0000000000d5;
            9'd339: word <= 48'h00000002b500;
            9'd340: word <= 48'h000000080000;
            9'd352: word <= 48'h0000000000d0;
            9'd353: word <= 48'h000000021500;
            9'd354: word <= 48'h000000080000;
            9'd366: word <= 48'h0000000000d6;
            9'd367: word <= 48'h00000002d600;
            9'd368: word <= 48'h000000080000;
            9'd380: word <= 48'h0000000000d0;
            9'd381: word <= 48'h000000021100;
            9'd382: word <= 48'h000000080000;
            9'd394: word <= 48'h0000000000d7;
            9'd395: word <= 48'h00000002f700;
            9'd396: word <= 48'h000000080000;
            9'd408: word <= 48'h0000000000d0;
            9'd409: word <= 48'h000000020f00;
            9'd410: word <= 48'h000000080000;
            9'd422: word <= 48'h0000000000d0;
            9'd423: word <= 48'h000000021700;
            9'd424: word <= 48'h000000080000;
            9'd436: word <= 48'h0000000000d0;
            9'd437: word <= 48'h000000021600;
            9'd438: word <= 48'h000000080000;
            9'd450: word <= 48'h0000000000d0;
            9'd451: word <= 48'h000000020700;
            9'd452: word <= 48'h000000080000;
            9'd464: word <= 48'h0000000000ef;
            9'd465: word <= 48'h0073c001af00;
            9'd466: word <= 48'h020000080000;
            9'd478: word <= 48'hc00010000040;
            // END UCODE
            default: word <= '0;
        endcase
endmodule
