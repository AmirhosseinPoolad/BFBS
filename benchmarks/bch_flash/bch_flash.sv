// BCH codec for NAND flash sectors: binary code over GF(2^14), corrects up to T bit errors per sector, 32 bits per clock in both directions.
//
// Code: field polynomial x^14 + x^5 + x^3 + x + 1; the generator polynomial is the product of the minimal polynomials of a, a^3, .. a^(2T-1) and has
//   degree 14 T. A stored sector is D data words and PW = ceil(14 T / 32) parity words (T = 40: 560 bits, 18 words), 1 <= D <= 511 - PW, so a
//   sector of 1 KiB with 16 bytes of metadata has D = 260 and is 278 words long. Bit 31 of the first word is the highest power. The last parity word
//   ends in 32 PW - 14 T pad bits (16 for T = 40), written as zeros and ignored by the decoder.
//
// Encoder and decoder are independent. All four streams are valid/ready with a last flag; the outputs hold while ready is low.
// Encoder: data words in, the same words and the parity words out. enc_out_err comes with the last parity word when there were more than 511 - PW data
//   words; such a sector cannot be decoded. No input is taken while parity goes out.
// Decoder: stored sectors in, data words out, in the same order. dec_out_status and dec_out_nerr are valid with every word of a sector, the first included:
//   0  corrected, nerr bits were wrong, parity bits included (0 .. T)
//   1  not correctable: the data words come out as they were read, nerr = 0
//   2  erased: at most T zeros in the whole sector, pad bits aside. All data words are ones, nerr is the number of zeros. This goes before 0 and 1.
//   3  sector shorter than PW + 1 or longer than 511 words: one word of zeros comes out, nerr = 0
//   As with any bounded distance decoder, more than T errors can also end next to another code word and then give status 0.
//
// Decoder pipeline, up to four sectors inside: syndromes while the sector arrives; key equation, 4 T + 4 clocks (inversionless Berlekamp-Massey in
//   the form for binary codes, two banks of T + 1 multipliers); search for the error positions, 32 per clock; output. Sectors of
//   equal length L are taken at one word per clock without a break if L >= 4 T + 4 (T < 14: 4 T + 11 - PW) and the output is not stalled. Shorter
//   sectors behind a long one can wait for its search, which takes L clocks.
//   With the pipeline empty the first data word is at the output 2 L + 4 T + 13 clocks after the first word of the sector was taken.
//   Syndromes come out relative to the last bit. They are multiplied by powers of a^-(32 L - 1), which moves the reference to the first bit, so that the
//   search runs from the first word on for any length.
//
// Reset: synchronous, one clock; sectors inside are dropped.
// Memories: sector buffer 2048 x 32, error list 256 x 41 and a ROM of 512 x 14, all with clocked reads. Everything else is registers and logic.
// Parameter: T, 4 .. 64.

module bch_flash #(
    parameter int T = 40
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        enc_in_valid,
    output logic        enc_in_ready,
    input  logic [31:0] enc_in_data,
    input  logic        enc_in_last,
    output logic        enc_out_valid,
    input  logic        enc_out_ready,
    output logic [31:0] enc_out_data,
    output logic        enc_out_last,
    output logic        enc_out_err,

    input  logic        dec_in_valid,
    output logic        dec_in_ready,
    input  logic [31:0] dec_in_data,
    input  logic        dec_in_last,
    output logic        dec_out_valid,
    input  logic        dec_out_ready,
    output logic [31:0] dec_out_data,
    output logic        dec_out_last,
    output logic [1:0]  dec_out_status,
    output logic [6:0]  dec_out_nerr
);
    bch_encoder #(.T(T)) u_enc (
        .clk, .rst,
        .in_valid(enc_in_valid), .in_ready(enc_in_ready), .in_data(enc_in_data), .in_last(enc_in_last),
        .out_valid(enc_out_valid), .out_ready(enc_out_ready), .out_data(enc_out_data), .out_last(enc_out_last), .out_err(enc_out_err));

    bch_decoder #(.T(T)) u_dec (
        .clk, .rst,
        .in_valid(dec_in_valid), .in_ready(dec_in_ready), .in_data(dec_in_data), .in_last(dec_in_last),
        .out_valid(dec_out_valid), .out_ready(dec_out_ready), .out_data(dec_out_data), .out_last(dec_out_last),
        .out_status(dec_out_status), .out_nerr(dec_out_nerr));
endmodule

// ---------------------------------------------------------------------- encoder
module bch_encoder #(
    parameter int T = 40
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [31:0] in_data,
    input  logic        in_last,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [31:0] out_data,
    output logic        out_last,
    output logic        out_err
);
    localparam logic [13:0] POLY = 14'h002B;                    // x^14 = x^5 + x^3 + x + 1
    localparam int R  = 14 * T;
    localparam int PW = (R + 31) / 32;

    // arithmetic of the field, for constants only
    function automatic logic [13:0] gmul(input logic [13:0] a, input logic [13:0] b);
        logic [13:0] m;
        m = a;
        gmul = '0;
        for (int k = 0; k < 14; k++) begin
            if (b[k]) gmul ^= m;
            m = {m[12:0], 1'b0} ^ (m[13] ? POLY : 14'd0);
        end
    endfunction

    function automatic logic [13:0] gpow(input int e);          // a^e, e >= 0
        logic [13:0] s;
        int k;
        gpow = 14'd1;
        s = 14'd2;
        for (k = 0; k < 14; k++) begin
            if ((((e % 16383) >> k) & 1) != 0) gpow = gmul(gpow, s);
            s = gmul(s, s);
        end
    endfunction

    // generator polynomial without its leading term
    function automatic logic [R-1:0] generator();
        logic [R:0] g, h;
        logic [14*15-1:0] m;                                    // coefficient k in the bits 14k+13 .. 14k
        logic [13:0] b;
        int j, c, k;
        g = 1;
        for (j = 1; j < 2 * T; j += 2) begin
            m = 1;                                              // minimal polynomial: product of x + b over the 14 conjugates
            b = gpow(j);
            for (c = 0; c < 14; c++) begin
                for (k = 14; k > 0; k--) m[14*k +: 14] = m[14*(k-1) +: 14] ^ gmul(m[14*k +: 14], b);
                m[13:0] = gmul(m[13:0], b);
                b = gmul(b, b);
            end
            h = '0;
            for (k = 0; k < 15; k++) if (m[14*k]) h ^= g << k;
            g = h;
        end
        generator = g[R-1:0];
    endfunction
    localparam logic [R-1:0] G = generator();

    // x^(R + k) modulo the generator, k = 0 .. 31; bit b of all of them in the bits 32b+31 .. 32b
    function automatic logic [32*R-1:0] table32();
        logic [R-1:0] v;
        v = G;
        for (int k = 0; k < 32; k++) begin
            for (int b = 0; b < R; b++) table32[32*b + k] = v[b];
            v = (v << 1) ^ (v[R-1] ? G : '0);
        end
    endfunction
    localparam logic [32*R-1:0] XT = table32();

    logic [R-1:0] state, folded;
    logic         parity, too_long;
    logic [4:0]   pcnt;
    logic [8:0]   dcnt;                                         // data words taken, stops at 511
    wire  en   = !out_valid || out_ready;
    wire  take = in_valid && in_ready;
    wire [31:0] fb = state[R-1 -: 32] ^ in_data;
    assign in_ready = en && !parity;

    for (genvar b = 0; b < R; b++) begin : g_fold
        localparam logic [31:0] ROW = XT[32*b +: 32];
        if (b < 32) begin : g_low
            assign folded[b] = ^(fb & ROW);
        end else begin : g_high
            assign folded[b] = state[b-32] ^ ^(fb & ROW);
        end
    end

    always_ff @(posedge clk) begin
        if (en) begin
            out_valid <= take || parity;
            out_last  <= 1'b0;
            out_err   <= 1'b0;
            if (parity) begin
                out_data <= state[R-1 -: 32];
                state    <= state << 32;                        // empty again after the last parity word
                pcnt     <= pcnt + 1'b1;
                if (pcnt == 5'(PW - 1)) begin
                    out_last <= 1'b1;
                    out_err  <= too_long;
                    parity   <= 1'b0;
                    pcnt     <= '0;
                    dcnt     <= '0;
                end
            end else if (take) begin
                out_data <= in_data;
                state    <= folded;
                parity   <= in_last;
                too_long <= dcnt >= 9'(511 - PW);
                if (dcnt != '1) dcnt <= dcnt + 1'b1;
            end
        end
        if (rst) begin
            out_valid <= 1'b0;
            parity    <= 1'b0;
            pcnt      <= '0;
            dcnt      <= '0;
            state     <= '0;
        end
    end
endmodule

// ---------------------------------------------------------------------- decoder
module bch_decoder #(
    parameter int T = 40
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [31:0] in_data,
    input  logic        in_last,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [31:0] out_data,
    output logic        out_last,
    output logic [1:0]  out_status,
    output logic [6:0]  out_nerr
);
    localparam logic [13:0] POLY = 14'h002B;                    // x^14 = x^5 + x^3 + x + 1
    localparam int R   = 14 * T;
    localparam int PW  = (R + 31) / 32;
    localparam int PAD = 32 * PW - R;
    localparam logic [31:0] LASTMASK = 32'hFFFF_FFFF << PAD;    // code bits of the last word
    localparam int NG  = (T + 3) / 4;                           // groups of four locator coefficients in the search

    // arithmetic of the field
    function automatic logic [13:0] gmul(input logic [13:0] a, input logic [13:0] b);
        logic [13:0] m;
        m = a;
        gmul = '0;
        for (int k = 0; k < 14; k++) begin
            if (b[k]) gmul ^= m;
            m = {m[12:0], 1'b0} ^ (m[13] ? POLY : 14'd0);
        end
    endfunction

    function automatic logic [13:0] gpow(input int e);          // a^e, e >= 0
        logic [13:0] s;
        int k;
        gpow = 14'd1;
        s = 14'd2;
        for (k = 0; k < 14; k++) begin
            if ((((e % 16383) >> k) & 1) != 0) gpow = gmul(gpow, s);
            s = gmul(s, s);
        end
    endfunction

    // matrices of products with constants, row b in the bits of the same number
    function automatic logic [14*14-1:0] times(input int e);    // field element -> element * a^e: column k is a^(e + k)
        logic [13:0] c;
        int k, b;
        c = gpow(e);
        for (k = 0; k < 14; k++) begin
            for (b = 0; b < 14; b++) times[14*b + k] = c[b];
            c = {c[12:0], 1'b0} ^ (c[13] ? POLY : 14'd0);
        end
    endfunction
    function automatic logic [14*56-1:0] four(input int e, input int s);    // four elements -> sum of element q * a^(e + q s)
        logic [14*14-1:0] m;
        int q, b;
        for (q = 0; q < 4; q++) begin
            m = times(e + q * s);
            for (b = 0; b < 14; b++) four[56*b + 14*q +: 14] = m[14*b +: 14];
        end
    endfunction
    function automatic logic [14*32-1:0] evaluate(input int e); // word -> sum of bit k * a^(e k)
        logic [13:0] c, q;
        int k, b;
        c = 14'd1;
        q = gpow(e);
        for (k = 0; k < 32; k++) begin
            for (b = 0; b < 14; b++) evaluate[32*b + k] = c[b];
            c = gmul(c, q);
        end
    endfunction

    // what goes along with a sector
    typedef struct packed {
        logic [1:0] slot;
        logic [8:0] len;                                        // words
        logic       bad;
        logic       erased;
        logic [6:0] zeros;
    } info_t;

    // ------------------------------------------------------------------ A: input, sector buffer, syndromes
    // word -> a1 (register) -> a2 (contributions of the word) -> syn (Horner's rule) -> final in `syn` while a3_last
    logic [1:0]  slot_in, slot_out;
    logic [2:0]  used;                                          // sector buffers in use, the one being filled included
    logic        filling;                                       // between the first and the last word of a sector
    logic [8:0]  cnt_in;                                        // words before this one, stops at 511
    logic        a1_v, a1_first, a1_last, a2_v, a2_first, a2_last, a3_last;
    logic [31:0] a1_d;
    logic [8:0]  a1_len, a2_len;
    logic        a1_bad, a2_bad;
    logic [1:0]  a1_slot, a2_slot;
    logic [5:0]  a2_zeros;
    info_t       a3;
    logic [13:0] zeros;                                         // up to 511 x 32
    logic [T-1:0][13:0] a2_x, syn;
    logic        key_load, release_slot;
    wire a_en   = !a3_last || key_load;
    wire take   = in_valid && in_ready;
    assign in_ready = a_en && (filling || used != 3'd4);

    logic [31:0] a1_masked;                                     // pad bits read as ones do not count as zeros
    assign a1_masked = a1_last ? a1_d | ~LASTMASK : a1_d;
    logic [31:0] a1_code;
    assign a1_code   = a1_last ? a1_d & LASTMASK : a1_d;
    logic [5:0] a1_zeros;
    always_comb begin
        a1_zeros = '0;
        for (int k = 0; k < 32; k++) a1_zeros += 6'(!a1_masked[k]);
    end
    wire [13:0] zeros_n = (a2_first ? 14'd0 : zeros) + 14'(a2_zeros);

    always_ff @(posedge clk) begin
        if (a_en) begin
            a1_v     <= take;
            a1_d     <= in_data;
            a1_first <= !filling;
            a1_last  <= in_last;
            a1_len   <= cnt_in + 9'd1;
            a1_bad   <= cnt_in < 9'(PW) || cnt_in == 9'd511;
            a1_slot  <= slot_in;
            a2_v     <= a1_v;
            a2_first <= a1_first;
            a2_last  <= a1_last;
            a2_len   <= a1_len;
            a2_bad   <= a1_bad;
            a2_slot  <= a1_slot;
            a2_zeros <= a1_zeros;
            a3_last  <= a2_v && a2_last;
            if (a2_v) begin
                zeros <= zeros_n;
                a3    <= {a2_slot, a2_len, a2_bad, zeros_n <= 14'(T), zeros_n[6:0]};
            end
        end
        if (take) begin
            filling <= !in_last;
            cnt_in <= in_last ? '0 : cnt_in == '1 ? cnt_in : cnt_in + 1'b1;
            if (in_last) slot_in <= slot_in + 1'b1;
        end
        used <= used + 3'(take && !filling) - 3'(release_slot);
        if (release_slot) slot_out <= slot_out + 1'b1;
        if (rst) begin
            {a1_v, a2_v, a3_last} <= '0;
            filling  <= 1'b0;
            cnt_in   <= '0;
            slot_in  <= '0;
            slot_out <= '0;
            used     <= '0;
        end
    end

    for (genvar j = 0; j < T; j++) begin : g_syn                // syndrome of a^(2j+1)
        localparam logic [14*32-1:0] MX = evaluate(2*j + 1);
        localparam logic [14*14-1:0] MS = times(32 * (2*j + 1));
        logic [13:0] x, y;
        always_comb
            for (int b = 0; b < 14; b++) begin
                x[b] = ^(a1_code & MX[32*b +: 32]);
                y[b] = ^(syn[j] & MS[14*b +: 14]);
            end
        always_ff @(posedge clk) if (a_en) begin
            a2_x[j] <= x;
            if (a2_v) syn[j] <= a2_first ? a2_x[j] : a2_x[j] ^ y;
        end
    end

    logic [31:0] buffer [0:2047];
    logic [31:0] buf_q;
    logic [10:0] buf_ra;
    logic        out_en;
    always_ff @(posedge clk) begin
        if (take) buffer[{slot_in, cnt_in}] <= in_data;
        if (out_en) buf_q <= buffer[buf_ra];
    end

    // ------------------------------------------------------------------ B: key equation
    // Step r = 0 .. T-1 with the discrepancy d of syndrome 2r+1 (every second step of the general algorithm has none in a binary code):
    //   loc <- g loc + d aux;   d != 0 and len <= r:  aux <- x^2 loc, len <- 2r+1 - len, g <- d;   else aux <- x^2 aux
    // win[i] is syndrome 2r+1-i. The next two enter per step: 2r+3 from the shifted raw syndromes, 2r+2 as the square of r+1.
    logic              k_busy, k_done, k_go;                    // k_done: result waits for the search
    logic [1:0]        k_pre;                                   // clocks before the first step
    logic [1:0]        ph;
    logic [5:0]        r;
    info_t             ki;
    logic [T-1:0][13:0] raw;
    logic [T:0][13:0]  win, loc, aux, m1, m2;
    logic [13:0]       beta, beta2, pw, s_odd, s_even, g, d, d_n;
    logic [6:0]        len;
    logic [13:0]       beta_rom [0:511];                        // a^-(32 L - 1)
    localparam logic [13:0] BACK = gpow(16383 - 32);
    initial begin
        logic [13:0] v;
        v = gpow(16383 - 31);
        beta_rom[0] = '0;
        for (int i = 1; i < 512; i++) begin
            beta_rom[i] = v;
            v = gmul(v, BACK);
        end
    end
    always_ff @(posedge clk) if (key_load) beta <= beta_rom[a3.len];

    logic search_free;
    assign k_go     = k_done && search_free;
    assign key_load = a3_last && !k_busy && (!k_done || k_go);
    always_comb begin
        d_n = '0;
        for (int i = 0; i <= T; i++) d_n ^= m1[i];
    end
    wire longer = d != '0 && len <= 7'(r);
    always_ff @(posedge clk) begin
        if (k_go) k_done <= 1'b0;
        if (key_load) begin
            k_busy <= 1'b1;
            k_pre  <= 2'd3;
            ph     <= '0;
            r      <= '0;
            ki     <= a3;
            raw    <= syn;
        end else if (k_busy && k_pre != '0) begin
            k_pre <= k_pre - 1'b1;
            if (k_pre == 2'd3) begin
                pw    <= beta;
                beta2 <= gmul(beta, beta);
            end
            if (k_pre == 2'd2) begin
                s_odd <= gmul(raw[0], pw);
                pw    <= gmul(pw, beta2);
                raw   <= raw >> 14;
            end
            if (k_pre == 2'd1) begin
                win <= (14*(T+1))'(s_odd);
                loc <= (14*(T+1))'(1);
                aux <= (14*(T+1))'(1) << 14;
                g   <= 14'd1;
                len <= '0;
            end
        end else if (k_busy) begin
            ph <= ph + 1'b1;
            case (ph)
                2'd0: begin
                    s_odd  <= gmul(raw[0], pw);
                    pw     <= gmul(pw, beta2);
                    raw    <= raw >> 14;
                    s_even <= win[r];
                end
                2'd1: begin
                    d      <= d_n;
                    s_even <= gmul(s_even, s_even);
                end
                2'd3: begin
                    loc <= m1 ^ m2;
                    if (longer) begin
                        aux <= loc << 28;
                        len <= {r, 1'b1} - len;
                        g   <= d;
                    end else aux <= aux << 28;
                    win <= {win[T-2:0], s_even, s_odd};
                    r   <= r + 1'b1;
                    if (r == 6'(T - 1)) begin
                        k_busy <= 1'b0;
                        k_done <= 1'b1;
                    end
                end
                default: ;
            endcase
        end
        if (rst) begin
            k_busy <= 1'b0;
            k_done <= 1'b0;
        end
    end
    for (genvar i = 0; i <= T; i++) begin : g_mul
        always_ff @(posedge clk) if (k_busy) begin
            m1[i] <= gmul(loc[i], ph[1] ? g : win[i]);
            m2[i] <= gmul(aux[i], d);
        end
    end

    // ------------------------------------------------------------------ C: search
    // Bit 31 - p of word w is wrong when loc(a^(32 w + p)) = 0. c0: coefficients times a^(32 w i); c1: sums over four coefficients; c2: sums; c3: zeros
    logic               c0_v, c1_v, c2_v, c3_v, c0_end, c1_end, c2_end, c3_end, c4_v;
    logic [T:0][13:0]   co;
    logic [8:0]         c0_w, c1_w, c2_w, c3_w;
    info_t              c0, c1, c2, c3, c4;
    logic [6:0]         c0_len, c1_len, c2_len, c3_len, c4_len;
    logic [13:0]        c1_one;                                 // coefficient 0
    logic [31:0]        c3_hit;
    logic [5:0]         c3_n;
    logic [6:0]         roots, entries;
    assign c0_end      = c0_w == c0.len - 1'b1;
    assign search_free = !c0_v || c0_end;

    for (genvar i = 0; i <= T; i++) begin : g_co
        localparam logic [14*14-1:0] MC = times(32 * i);
        logic [13:0] x;
        always_comb for (int b = 0; b < 14; b++) x[b] = ^(co[i] & MC[14*b +: 14]);
        always_ff @(posedge clk) if (k_go || c0_v) co[i] <= k_go ? loc[i] : x;
    end
    wire [56*NG-1:0] up = (56*NG)'(co[T:1]);                    // coefficients 1 .. T, zeros above them
    for (genvar p = 0; p < 32; p++) begin : g_pos
        logic [NG-1:0][13:0] c1_s;
        logic [13:0]         sum, c2_s;
        for (genvar n = 0; n < NG; n++) begin : g_grp           // coefficients 4n + 1 .. 4n + 4
            localparam logic [14*56-1:0] MP = four((4*n + 1) * p, p);
            wire [55:0] v = up[56*n +: 56];
            logic [13:0] x;
            for (genvar b = 0; b < 14; b++) begin : g_bit
                localparam logic [55:0] ROW = MP[56*b +: 56];
                assign x[b] = ^(v & ROW);
            end
            always_ff @(posedge clk) c1_s[n] <= x;
        end
        always_comb begin
            sum = c1_one;
            for (int n = 0; n < NG; n++) sum ^= c1_s[n];
        end
        always_ff @(posedge clk) begin
            c2_s <= sum;
            c3_hit[31-p] <= c2_s == '0 && (!c2_end || p < 32 - PAD);
        end
    end
    always_comb begin
        c3_n = '0;
        for (int k = 0; k < 32; k++) c3_n += 6'(c3_hit[k]);
    end

    // error list: per sector up to T entries of word number and mask, in the order of the words
    logic [40:0] errlist [0:255];
    logic [40:0] list_q;
    logic [7:0]  list_ra;
    always_ff @(posedge clk) begin
        if (c3_v && c3_hit != '0) errlist[{c3.slot, entries[5:0]}] <= {c3_w, c3_hit};
        if (out_en) list_q <= errlist[list_ra];
    end

    logic [3:0]       ready;                                    // per sector buffer: result known
    logic [3:0][8:0]  res_len;
    logic [3:0][1:0]  res_status;
    logic [3:0][6:0]  res_nerr, res_entries;
    logic [6:0]       c4_roots, c4_entries;
    always_ff @(posedge clk) begin
        if (k_go) begin
            c0     <= ki;
            c0_len <= len;
            c0_w   <= '0;
        end else c0_w <= c0_w + 1'b1;
        c0_v   <= k_go || (c0_v && !c0_end);
        c1_one <= co[0];
        c1_v   <= c0_v;    c2_v   <= c1_v;    c3_v   <= c2_v;
        c1_end <= c0_end;  c2_end <= c1_end;  c3_end <= c2_end;
        c1_w   <= c0_w;    c2_w   <= c1_w;    c3_w   <= c2_w;
        c1     <= c0;      c2     <= c1;      c3     <= c2;
        c1_len <= c0_len;  c2_len <= c1_len;  c3_len <= c2_len;
        if (c3_v) begin
            roots   <= c3_end ? '0 : roots + 7'(c3_n);
            entries <= c3_end ? '0 : entries + 7'(c3_hit != '0);
        end
        c4_v       <= c3_v && c3_end;
        c4         <= c3;
        c4_len     <= c3_len;
        c4_roots   <= roots + 7'(c3_n);
        c4_entries <= entries + 7'(c3_hit != '0);
        if (release_slot) ready[slot_out] <= 1'b0;
        if (c4_v) begin
            ready[c4.slot]       <= 1'b1;
            res_len[c4.slot]     <= c4.len;
            res_entries[c4.slot] <= '0;
            res_nerr[c4.slot]    <= '0;
            if (c4.bad) res_status[c4.slot] <= 2'd3;
            else if (c4.erased) begin
                res_status[c4.slot] <= 2'd2;
                res_nerr[c4.slot]   <= c4.zeros;
            end else if (c4_roots != c4_len) res_status[c4.slot] <= 2'd1;    // also for lengths above T: loc has at most T roots
            else begin
                res_status[c4.slot]  <= 2'd0;
                res_nerr[c4.slot]    <= c4_len;
                res_entries[c4.slot] <= c4_entries;
            end
        end
        if (rst) begin
            {c0_v, c1_v, c2_v, c3_v, c4_v} <= '0;
            roots   <= '0;
            entries <= '0;
            ready   <= '0;
        end
    end

    // ------------------------------------------------------------------ D: output
    // o0: word o_w and a list entry are being read; o1: buf_q and list_q hold them, list_q is entry o_e; then the output register
    logic        o1_v, o1_last;
    logic [8:0]  o_w, o1_w;
    logic [6:0]  o_e, e_n, o1_entries, o1_nerr;
    logic [1:0]  o1_status;
    wire         o0_v    = ready[slot_out];
    wire  [1:0]  status  = res_status[slot_out];
    wire         o0_last = status == 2'd3 || o_w == res_len[slot_out] - 9'(PW + 1);
    wire         hit     = o1_v && o_e < o1_entries && list_q[40:32] == o1_w;
    assign out_en       = !out_valid || out_ready;
    assign e_n          = o_w == '0 ? 7'd0 : o_e + 7'(hit);
    assign buf_ra       = {slot_out, o_w};
    assign list_ra      = {slot_out, e_n[5:0]};
    assign release_slot = out_en && o0_v && o0_last;
    always_ff @(posedge clk) begin
        if (out_en) begin
            if (o0_v) o_w <= o0_last ? '0 : o_w + 1'b1;
            o1_v       <= o0_v;
            o1_last    <= o0_last;
            o1_w       <= o_w;
            o_e        <= e_n;
            o1_entries <= res_entries[slot_out];
            o1_status  <= status;
            o1_nerr    <= res_nerr[slot_out];
            out_valid  <= o1_v;
            out_last   <= o1_last;
            out_status <= o1_status;
            out_nerr   <= o1_nerr;
            case (o1_status)
                2'd2:    out_data <= '1;
                2'd3:    out_data <= '0;
                default: out_data <= buf_q ^ (hit ? list_q[31:0] : 32'd0);
            endcase
        end
        if (rst) begin
            o_w       <= '0;
            o1_v      <= 1'b0;
            out_valid <= 1'b0;
        end
    end
endmodule
