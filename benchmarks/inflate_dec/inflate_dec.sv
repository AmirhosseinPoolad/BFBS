// inflate_dec: DEFLATE decompressor (RFC 1951) with zlib (RFC 1950) and gzip (RFC 1952) framing.
//
//   32-bit words -> bit buffer -> block parser and Huffman decoder -> command queue
//                -> copy engine with 32 KB window -> 64-bit words
//
// Decoder       Canonical codes: the next 15 bits are compared with the upper limit of every code
//               length at once; the shortest length that fits gives the position in a table of
//               symbols sorted by code. A second limit per length tells literals from the rest, so
//               literals are decoded at one per clock. A length/distance pair takes 4 clocks.
// Stored blocks 4 bytes per clock if the bytes lie on whole words of the bit buffer, else 4 bytes in two
//               clocks (it takes a new word when at most 32 of its 64 bits are in use).
// Tables        Stored, fixed and dynamic blocks. Tables of a dynamic block are ready about
//               390 clocks after its code lengths are read (2 clocks per code), those of a fixed block
//               after about 680 clocks, or at once if the previous tables were the fixed ones.
// Copy engine   up to 8 bytes per clock for every distance 1..32768, also when source and
//               destination overlap: the last 8 bytes come from registers, all others from the window
//               (8 banks of 4096 bytes).
// Checks        those of zlib's inflate, with the same decision to accept or refuse a stream, except
//               that the gzip header CRC is skipped and not compared.
//
// Input (valid/ready): one stream after the other; in_data holds in_bytes bytes (1..4, 0 stands for
//   4), first byte in [7:0]; words before the last one (in_last) are full. in_mode, taken with the
//   first word: 0 or 3 raw DEFLATE, 1 zlib, 2 gzip (first member only). Bytes after the end of the
//   compressed data are read and ignored.
// Output (valid/ready): out_data holds out_bytes bytes, first byte in [7:0], unused bytes are 0.
//   Every word but the one with out_last is full; a stream has exactly one out_last word, with 0 bytes
//   only if the stream is empty. out_err is valid with out_last; the bytes decoded before an error are
//   delivered:
//     0 none
//     1 the input ends too early                  5 bits that are no code, or a reserved symbol
//     2 zlib or gzip header (also preset          6 distance beyond the start of the data
//       dictionary, reserved flags)               7 checksum or length in the trailer
//     3 reserved block type, or stored length
//     4 code lengths of a dynamic block
//   Bits after the end of the input count as 0 when a code is looked up.
// Reset (rst): synchronous, active high, one clock is enough at any time. A stream in progress is dropped with its
//   output; the next word taken is the first one of a new stream.

// ------------------------------------------------------------------------- CRC-32 and Adler-32 of words
module inf_check (
    input  logic        clk,
    input  logic        clear,
    input  logic        word,                       // 8 bytes
    input  logic        bytev,                      // 1 byte, d[7:0]
    input  logic [63:0] d,
    output logic [31:0] crc,
    output logic [31:0] adler                       // valid 3 clocks after the last input
);
    function automatic logic [31:0] crc8(input logic [31:0] c, input logic [7:0] b);
        logic [31:0] x;
        x = c ^ {24'd0, b};
        for (int i = 0; i < 8; i++) x = x[0] ? (x >> 1) ^ 32'hEDB88320 : x >> 1;
        return x;
    endfunction
    // 8 bytes at once: every bit of the next value is the parity of some bits of x = d ^ c
    typedef logic [32*64-1:0] parity_t;
    function automatic parity_t parity_masks(input logic [31:0] poly);
        parity_t     m;
        logic [31:0] y;
        m = '0;
        for (int k = 0; k < 64; k++) begin          // effect of bit k alone
            y = 32'd1;
            for (int n = k; n < 64; n++) y = y[0] ? (y >> 1) ^ poly : y >> 1;
            for (int j = 0; j < 32; j++) m[64*j+k] = y[j];
        end
        return m;
    endfunction
    localparam parity_t MASK = parity_masks(32'hEDB88320);
    logic [31:0] c, c_n;
    logic [63:0] x;
    assign x = d ^ {32'd0, c};
    for (genvar j = 0; j < 32; j++) begin : g_crc
        assign c_n[j] = ^(x & MASK[64*j +: 64]);
    end
    assign crc = ~c;

    // a' = a + sum b_i,  b' = b + 8 a + sum (8 - i) b_i,  modulo 65521 (65536 = 15 modulo 65521)
    localparam logic [17:0] M = 18'd65521;
    logic [15:0] a, b;
    logic [11:0] s;
    logic [13:0] w;
    logic [16:0] a_n;
    logic [19:0] t;
    logic [16:0] t2;
    logic        t_v, t2_v;
    logic [17:0] b_n;
    always_comb begin
        s = '0;
        w = '0;
        for (int i = 0; i < 8; i++) if (word || i == 0) begin
            s = s + 12'(d[8*i +: 8]);
            w = w + 14'(s);                         // counts the first byte 8 times, the last one once
        end
        a_n = 17'(a) + 17'(s);
        b_n = 18'(b) + 18'(t2);
    end
    always_ff @(posedge clk) begin
        if (word) c <= c_n;
        else if (bytev) c <= crc8(c, d[7:0]);
        if (word || bytev) a <= (a_n >= M[16:0]) ? 16'(a_n - M[16:0]) : a_n[15:0];
        t    <= (word ? {1'b0, a, 3'd0} : {4'd0, a}) + 20'(w);
        t_v  <= word || bytev;
        t2   <= {1'b0, t[15:0]} + {9'd0, t[19:16], 4'd0} - 17'(t[19:16]);
        t2_v <= t_v;
        if (t2_v) b <= (b_n >= 2*M) ? 16'(b_n - 2*M) : (b_n >= M) ? 16'(b_n - M) : b_n[15:0];
        if (clear) begin
            c    <= '1;
            a    <= 16'd1;
            b    <= '0;
            t_v  <= 1'b0;
            t2_v <= 1'b0;
        end
    end
    assign adler = {b, a};
endmodule


// ------------------------------------------------------------------------- copy engine and output
module inf_copy (
    input  logic        clk,
    input  logic        rst,
    input  logic        c_v,
    output logic        c_r,
    input  logic [1:0]  c_kind,                     // 0 bytes, 1 copy, 2 end of the stream
    input  logic [8:0]  c_len,                      // bytes: 1..4, copy: 3..258
    input  logic [31:0] c_data,                     // bytes, or distance, or {error, mode}
    input  logic [31:0] want_sum, want_size,        // trailer, stable from the end command to done
    output logic        done,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [63:0] out_data,
    output logic [3:0]  out_bytes,
    output logic        out_last,
    output logic [2:0]  out_err
);
    // ------------------------------------------------------------ issue: one chunk of up to 8 bytes
    logic               v, issue, fin;
    logic [1:0]         kind;
    logic [8:0]         rem;
    logic [31:0]        data;
    logic [3:0]         n;
    logic [14:0]        ipos, src;
    logic               e_v, e_go, e_lit;
    logic [3:0]         e_n;
    logic [31:0]        e_data;
    logic [2:0]         e_src;
    assign n     = (rem > 9'd8) ? 4'd8 : rem[3:0];
    assign issue = v && !kind[1] && (!e_v || e_go);
    assign fin   = issue && (rem <= 9'd8);
    assign c_r   = !v || fin || done;
    assign src   = ipos - data[14:0];
    always_ff @(posedge clk) begin
        if (c_r) begin
            v    <= c_v;
            kind <= c_kind;
            rem  <= c_len;
            data <= c_data;
        end else if (issue) rem <= rem - 9'(n);
        if (issue) ipos <= ipos + 15'(n);
        if (issue) begin
            e_v    <= 1'b1;
            e_lit  <= !kind[0];
            e_n    <= n;
            e_data <= data;
            e_src  <= src[2:0];
        end else if (e_go) e_v <= 1'b0;
        if (rst || done) begin
            v    <= 1'b0;
            e_v  <= 1'b0;
            ipos <= '0;
        end
    end

    // ------------------------------------------------------------ window
    logic [14:0]        wpos;
    logic [7:0][7:0]    rq, lane, d, hist;          // hist[0] is the last byte
    logic [7:0]         lane_v;
    for (genvar b = 0; b < 8; b++) begin : g_bank
        logic [7:0]  m [0:4095];
        logic [11:0] ra, wa;
        assign ra = src[14:3] + 12'(3'(b) < src[2:0]);
        assign wa = wpos[14:3] + 12'(3'(b) < wpos[2:0]);
        always_ff @(posedge clk) begin
            if (e_go && lane_v[b]) m[wa] <= lane[b];
            if (issue) rq[b] <= m[ra];
        end
    end

    // ------------------------------------------------------------ commit
    logic [2:0]         md;                         // distance below 8
    logic               near;
    logic               full, crosses;
    assign near = (e_data[15:3] == 0);
    assign md   = e_data[2:0];
    always_comb begin
        for (int j = 0; j < 8; j++) begin
            logic [2:0]  k;                         // j modulo the distance
            logic [15:0] back;                      // 1: the last byte written
            k = 3'(j);
            if (near) case (md)
                3'd1:    k = 3'd0;
                3'd2:    k = 3'(j % 2);
                3'd3:    k = 3'(j % 3);
                3'd4:    k = 3'(j % 4);
                3'd5:    k = 3'(j % 5);
                3'd6:    k = 3'(j % 6);
                default: k = 3'(j % 7);
            endcase
            back = e_data[15:0] - 16'(k);
            if (e_lit) d[j] = (j < 4) ? e_data[8*(j % 4) +: 8] : 8'd0;
            else if (back <= 16'd8) d[j] = hist[3'(back - 1'b1)];
            else d[j] = rq[3'(e_src + 3'(j))];
        end
        for (int b = 0; b < 8; b++) begin
            lane[b]   = d[3'(3'(b) - wpos[2:0])];
            lane_v[b] = {1'b0, 3'(3'(b) - wpos[2:0])} < e_n;
        end
    end
    logic [7:0][7:0]    part, whole;                // the word in progress
    logic [3:0]         low;
    assign low     = {1'b0, wpos[2:0]} + e_n;
    assign crosses = low[3];                        // completes a word
    always_comb for (int b = 0; b < 8; b++) whole[b] = (3'(b) < wpos[2:0]) ? part[b] : lane[b];

    // ------------------------------------------------------------ output: h is held until it is known
    // whether it is the last word
    typedef enum logic [2:0] { F_RUN, F_TAIL, F_SUM, F_WAIT, F_OUT } fstate_t;
    fstate_t            fs;
    logic               h_v, o_free, tail_go;
    logic [63:0]        h, tail;
    logic [3:0]         h_n, tn;
    logic [31:0]        total, crc, adler;
    logic               bad;
    assign o_free = !out_valid || out_ready;
    assign full   = h_v && !o_free;                 // a new word would have no place
    assign e_go   = e_v && !(crosses && full);
    assign tail_go = !(h_v && wpos[2:0] != 0 && !o_free);
    assign bad    = (data[1:0] == 2'd1 && {adler[7:0], adler[15:8], adler[23:16], adler[31:24]} != want_sum)
                 || (data[1:0] == 2'd2 && (crc != want_sum || total != want_size));
    assign done   = (fs == F_OUT) && o_free;
    logic               s_v;                        // s: the last word, on its way to the checksums
    logic [63:0]        s;
    always_ff @(posedge clk) begin
        s_v <= e_go && crosses && !rst;
        s   <= whole;
    end
    inf_check u_check (.clk(clk), .clear(rst || done), .word(s_v), .bytev(fs == F_SUM && tn != 0),
                       .d((fs == F_SUM) ? tail : s), .crc(crc), .adler(adler));
    always_ff @(posedge clk) begin
        if (out_ready) out_valid <= 1'b0;
        if (e_go) begin
            wpos  <= wpos + 15'(e_n);
            total <= total + 32'(e_n);
            for (int b = 0; b < 8; b++) if (lane_v[b]) part[b] <= lane[b];
            for (int i = 0; i < 8; i++)
                hist[i] <= (4'(i) < e_n) ? d[3'(e_n - 4'(i) - 1'b1)] : hist[3'(4'(i) - e_n)];
        end
        if (e_go && crosses) begin
            h   <= whole;
            h_n <= 4'd8;
            h_v <= 1'b1;
            if (h_v) begin
                out_valid <= 1'b1;
                out_data  <= h;
                out_bytes <= 4'd8;
                out_last  <= 1'b0;
                out_err   <= '0;
            end
        end
        case (fs)
            F_RUN: if (v && kind[1] && !e_v) fs <= F_TAIL;
            F_TAIL: if (tail_go) begin               // the bytes of an incomplete word, or an empty stream
                if (wpos[2:0] != 0 || !h_v) begin
                    for (int b = 0; b < 8; b++) h[8*b +: 8] <= (3'(b) < wpos[2:0]) ? part[b] : 8'd0;
                    h_n <= {1'b0, wpos[2:0]};
                    if (h_v) begin
                        out_valid <= 1'b1;
                        out_data  <= h;
                        out_bytes <= 4'd8;
                        out_last  <= 1'b0;
                        out_err   <= '0;
                    end
                end
                tail <= part;
                tn   <= {1'b0, wpos[2:0]};
                fs   <= F_SUM;
            end
            F_SUM: begin
                tail <= tail >> 8;
                tn   <= tn - 1'b1;
                if (tn == 0) fs <= F_WAIT;
            end
            F_WAIT: fs <= F_OUT;                    // the Adler-32 sum is complete
            default: if (o_free) begin
                out_valid <= 1'b1;
                out_data  <= h;
                out_bytes <= h_n;
                out_last  <= 1'b1;
                out_err   <= (data[4:2] != 0) ? data[4:2] : bad ? 3'd7 : 3'd0;
                fs        <= F_RUN;
            end
        endcase
        if (rst || done) begin
            wpos  <= '0;
            total <= '0;
            h_v   <= 1'b0;
            fs    <= F_RUN;
        end
        if (rst) out_valid <= 1'b0;
    end
endmodule


// ------------------------------------------------------------------------- top: parser and decoder
module inflate_dec (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [31:0] in_data,
    input  logic [1:0]  in_bytes,
    input  logic        in_last,
    input  logic [1:0]  in_mode,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [63:0] out_data,
    output logic [3:0]  out_bytes,
    output logic        out_last,
    output logic [2:0]  out_err
);
    typedef enum logic [4:0] {
        S_HEAD, S_GZ1, S_GZ2, S_XLEN, S_XSKIP, S_NAME, S_COMM, S_HCRC,          // framing
        S_BLOCK, S_ALIGN, S_SLEN, S_STORED, S_DYN, S_CLEN, S_FIXED,             // block headers
        S_LIMIT, S_SORT, S_CODE, S_CSYM, S_REP,                                 // code tables
        S_SYM, S_LEN, S_DIST, S_DSYM,                                           // data
        S_TALIGN, S_SUM, S_SIZE, S_END, S_WAIT } state_t;
    state_t             st;
    logic               done, room;
    logic               done_q, restart;            // done_q: the copy engine is through with the stream
    logic               lit_v;                      // sq_l is a decoded literal

    // ------------------------------------------------------------ bit buffer
    logic [63:0]        bb;
    logic [6:0]         bn;                         // bits in it; a multiple of 8 plus the rest of a byte
    logic               got_last, first, take_in;
    logic [5:0]         use_n;                      // bits used in this clock
    logic               ok15, ok32, short_;
    logic [5:0]         in_n;
    logic [1:0]         mode;
    assign in_n     = (in_bytes == 0) ? 6'd32 : {1'b0, in_bytes, 3'd0};
    assign in_ready = (bn <= 7'd32) && !got_last;
    assign take_in  = in_valid && in_ready;
    assign ok15     = (bn >= 7'd15) || got_last;
    assign ok32     = (bn >= 7'd32) || got_last;
    assign short_   = (7'(use_n) > bn);
    always_ff @(posedge clk) begin
        bb <= (bb >> use_n) | (take_in ? 64'(in_data & (32'hffffffff >> (6'd32 - in_n))) << (bn - 7'(use_n)) : 64'd0);
        bn <= short_ ? 7'd0 : bn - 7'(use_n) + (take_in ? 7'(in_n) : 7'd0);
        if (take_in) begin
            first    <= 1'b0;
            got_last <= in_last;
            if (first) mode <= in_mode;
        end
        if (rst || restart) begin
            bb       <= '0;
            bn       <= '0;
            got_last <= 1'b0;
            first    <= 1'b1;
        end else if (st == S_WAIT || st == S_END) bn <= '0;         // drop the rest of the input
    end
    assign restart = (st == S_WAIT) && done_q && got_last;
    always_ff @(posedge clk) done_q <= !rst && !restart && (done_q || done);

    // ------------------------------------------------------------ command queue
    logic [3:0][42:0]   q;                          // {kind, length, data}, q[0] is the oldest
    logic [2:0]         q_n;
    logic               c_v, c_r, pop, push;
    logic [42:0]        cmd;
    logic [31:0]        t_sum, t_size;              // trailer
    logic [6:0]         h31;                        // zlib header modulo 31, folded: 32 = 1 modulo 31
    logic               fcheck;
    assign h31    = 7'(bb[12:8]) + 7'({bb[1:0], bb[15:13]}) + 7'(bb[6:2]) + 7'(bb[7]);
    assign fcheck = (h31 == 7'd31 || h31 == 7'd62 || h31 == 7'd93);
    assign c_v  = (q_n != 0);
    assign pop  = c_v && c_r;
    assign room = q_n + 3'(lit_v) < 3'd4;           // for one more command besides the literal on its way
    always_ff @(posedge clk) begin
        if (pop) q <= {43'd0, q[3:1]};
        for (int k = 0; k < 4; k++) if (push && 3'(k) == q_n - 3'(pop)) q[k] <= cmd;
        q_n <= rst ? 3'd0 : q_n + 3'(push) - 3'(pop);
    end
    inf_copy u_copy (.clk(clk), .rst(rst), .c_v(c_v), .c_r(c_r), .c_kind(q[0][42:41]), .c_len(q[0][40:32]),
                     .c_data(q[0][31:0]), .want_sum(t_sum), .want_size(t_size), .done(done),
                     .out_valid(out_valid), .out_ready(out_ready), .out_data(out_data), .out_bytes(out_bytes),
                     .out_last(out_last), .out_err(out_err));

    // ------------------------------------------------------------ code tables
    // _l literals and lengths, _d distances (also used for the code of the code lengths)
    logic [15:1][15:0]  lim_l, lit_l, lim_d;        // limits, left aligned to 15 bits
    logic [15:1][8:0]   del_l;                      // position in the table minus first code
    logic [15:1][4:0]   del_d;
    logic [15:1][8:0]   cnt_l, cnt_i, ptr;          // codes per length; those of literals; next position
    logic [15:1][5:0]   cnt_d;
    logic [8:0]         sym_l [0:511];
    logic [4:0]         sym_d [0:31];
    logic [3:0]         len_m [0:511];              // code lengths
    logic [8:0]         sq_l;
    logic [4:0]         sq_d;

    logic [14:0]        rev;                        // next bits, first one on top
    logic [15:1]        lt_l, lt_d, oh_l, oh_d;
    logic [3:0]         cl_l, cl_d;                 // code length found
    logic [8:0]         ix_l;
    logic [4:0]         ix_d;
    logic               hit_l, hit_d, is_lit;
    always_comb begin
        for (int i = 0; i < 15; i++) rev[14-i] = bb[i];
        for (int l = 1; l <= 15; l++) begin
            lt_l[l] = {1'b0, rev} < lim_l[l];
            lt_d[l] = {1'b0, rev} < lim_d[l];
        end
        oh_l   = lt_l & ~{lt_l[14:1], 1'b0};        // limits never decrease with the length
        oh_d   = lt_d & ~{lt_d[14:1], 1'b0};
        cl_l   = '0;
        cl_d   = '0;
        ix_l   = '0;
        ix_d   = '0;
        is_lit = 1'b0;
        for (int l = 1; l <= 15; l++) begin
            if (oh_l[l]) begin
                cl_l   = cl_l | 4'(l);
                ix_l   = ix_l | (9'(rev >> (15 - l)) + del_l[l]);
                is_lit = is_lit | ({1'b0, rev} < lit_l[l]);
            end
            if (oh_d[l]) begin
                cl_d = cl_d | 4'(l);
                ix_d = ix_d | (5'(rev >> (15 - l)) + del_d[l]);
            end
        end
    end
    assign hit_l = lt_l[15];
    assign hit_d = lt_d[15];

    // ------------------------------------------------------------ parser
    logic               final_b, fixed_ok;          // fixed_ok: the tables are those of fixed blocks
    logic [1:0]         bt;                         // table built: 0 code lengths, 1 literals, 2 distances
    logic [8:0]         nl, tot, i, i1, last_i;
    logic [5:0]         nd;
    logic [4:0]         nc;
    logic [3:0]         prev, l, rq;
    logic [7:0]         rep;
    logic [15:0]        slen, code;
    logic [3:0]         flg;                        // gzip: comment, name, extra, header CRC
    logic               eob, i1_v;
    logic [2:0]         err;
    logic               lw;                         // write a code length
    logic [3:0]         lv;
    logic [8:0]         la;
    logic [8:0]         c_l, c_i, mlen;
    logic [16:0]        top;                        // end of the codes of length l, as a code
    logic [15:0]        seen;                       // bytes decoded, up to 32768
    logic [2:0]         sb, have;
    logic [2:0]         lx;
    logic [3:0]         dx;
    logic [8:0]         lbase;
    logic [15:0]        dbase, offs;
    logic [4:0]         li;

    function automatic logic [15:0] add_seen(input logic [15:0] s, input logic [8:0] n);
        logic [16:0] x;
        x = 17'(s) + 17'(n);
        return (x > 17'd32768) ? 16'd32768 : x[15:0];
    endfunction
    function automatic logic [4:0] order(input logic [4:0] k);
        case (k)
            5'd0: return 5'd16;   5'd1: return 5'd17;   5'd2: return 5'd18;   5'd3: return 5'd0;    5'd4: return 5'd8;
            5'd5: return 5'd7;    5'd6: return 5'd9;    5'd7: return 5'd6;    5'd8: return 5'd10;   5'd9: return 5'd5;
            5'd10: return 5'd11;  5'd11: return 5'd4;   5'd12: return 5'd12;  5'd13: return 5'd3;   5'd14: return 5'd13;
            5'd15: return 5'd2;   5'd16: return 5'd14;  5'd17: return 5'd1;   default: return 5'd15;
        endcase
    endfunction

    // length and distance symbols: base value and number of extra bits
    assign li    = 5'(sq_l - 9'd257);
    assign lx    = (li < 5'd8 || li == 5'd28) ? 3'd0 : li[4:2] - 1'b1;
    assign lbase = (li < 5'd8) ? 9'd3 + 9'(li) : (li == 5'd28) ? 9'd258 : 9'd3 + (9'({1'b1, li[1:0]}) << lx);
    assign dx    = (sq_d < 5'd4) ? 4'd0 : sq_d[4:1] - 1'b1;
    assign dbase = (sq_d < 5'd4) ? 16'd1 + 16'(sq_d) : 16'd1 + (16'({1'b1, sq_d[0]}) << dx);
    assign offs  = dbase + (bb[15:0] & ~(16'hffff << dx));

    // bytes skipped or stored in this clock: up to 4, and no more than there are at the end of the input
    assign have = (bn >= 7'd32) ? 3'd4 : {1'b0, bn[4:3]};
    assign sb   = (slen < 16'(have)) ? slen[2:0] : have;
    assign tot  = nl + 9'(nd);

    // commands
    always_comb begin
        push = 1'b0;
        cmd  = {2'd0, 9'd1, 24'd0, sq_l[7:0]};
        if (lit_v) push = 1'b1;
        else if (st == S_STORED) begin
            push = ok32 && room && sb != 0;
            cmd  = {2'd0, 9'(sb), bb[31:0]};
        end else if (st == S_DSYM) begin
            push = ok15 && room && !short_ && sq_d <= 5'd29 && offs <= seen;
            cmd  = {2'd1, mlen, 16'd0, offs};
        end else if (st == S_END) begin
            push = room;
            cmd  = {2'd2, 9'd0, 27'd0, err, mode};
        end
    end
    always_ff @(posedge clk) begin
        if (st == S_HEAD) seen <= '0;
        else if (st == S_SYM && ok15 && room && is_lit) seen <= add_seen(seen, 9'd1);
        else if (push && !lit_v && !cmd[42]) seen <= add_seen(seen, cmd[40:32]);
    end
    always_comb begin
        use_n = '0;
        case (st)
            S_HEAD:   if (ok32 && !first && (mode == 2'd1 || mode == 2'd2)) use_n = (mode == 2'd1) ? 6'd16 : 6'd32;
            S_GZ1:    if (ok32) use_n = 6'd32;
            S_GZ2:    if (ok32) use_n = 6'd16;
            S_XLEN:   if (flg[2] && ok32) use_n = 6'd16;
            S_XSKIP:  if (ok32) use_n = {sb, 3'd0};
            S_NAME:   if (flg[1] && ok15) use_n = 6'd8;
            S_COMM:   if (flg[0] && ok15) use_n = 6'd8;
            S_HCRC:   if (flg[3] && ok32) use_n = 6'd16;
            S_BLOCK:  if (ok15) use_n = 6'd3;
            S_ALIGN, S_TALIGN: use_n = 6'(bn[2:0]);
            S_SLEN, S_SUM, S_SIZE: if (ok32) use_n = 6'd32;
            S_STORED: if (ok32 && room) use_n = {sb, 3'd0};
            S_DYN:    if (ok15) use_n = 6'd14;
            S_CLEN:   if (ok15 && i[4:0] < nc) use_n = 6'd3;
            S_CODE:   if (ok15) use_n = 6'(cl_d);
            S_CSYM:   if (ok15) use_n = (sq_d[4] == 0) ? 6'd0 : (sq_d[1:0] == 0) ? 6'd2 : (sq_d[1:0] == 1) ? 6'd3 : 6'd7;
            S_SYM:    if (ok15 && room) use_n = 6'(cl_l);
            S_LEN:    if (ok15) use_n = (sq_l == 9'd256 || sq_l > 9'd285) ? 6'd0 : 6'(lx);
            S_DIST:   if (ok15) use_n = 6'(cl_d);
            S_DSYM:   if (ok15 && room && sq_d <= 5'd29) use_n = 6'(dx);
            default: ;
        endcase
    end

    // code lengths written: the code of the code lengths, fixed codes, or decoded ones
    always_comb begin
        lw = 1'b0;
        lv = '0;
        la = i;
        case (st)
            S_CLEN: begin
                lw = ok15;
                la = 9'(order(i[4:0]));
                lv = (i[4:0] < nc) ? {1'b0, bb[2:0]} : 4'd0;
            end
            S_FIXED: begin
                lw = 1'b1;
                lv = (i < 9'd144) ? 4'd8 : (i < 9'd256) ? 4'd9 : (i < 9'd280) ? 4'd7 : (i < 9'd288) ? 4'd8 : 4'd5;
            end
            S_CSYM: begin
                lw = ok15 && !sq_d[4];
                lv = sq_d[3:0];
            end
            S_REP: begin
                lw = (i != tot);
                lv = prev;
            end
            default: ;
        endcase
    end

    always_comb begin
        c_l = '0;
        c_i = '0;
        for (int k = 1; k <= 15; k++) if (l == 4'(k)) begin
            c_l = c_l | ((bt == 2'd1) ? cnt_l[k] : 9'(cnt_d[k]));
            c_i = c_i | cnt_i[k];
        end
    end
    assign top = 17'(code) + 17'(c_l);

    logic               long_c;                     // a code of 2 or more bits exists
    logic [8:0]         pos;                        // table position of the first code of length l
    logic [8:0]         ptr_q;
    logic               sort_w;
    assign sort_w = i1_v && rq != 0;
    always_comb begin
        ptr_q = '0;
        for (int k = 1; k <= 15; k++) if (rq == 4'(k)) ptr_q = ptr_q | ptr[k];
    end
    assign last_i = (bt == 2'd0) ? 9'd18 : (bt == 2'd1) ? nl - 1'b1 : tot - 1'b1;

    always_ff @(posedge clk) begin
        if (lw) len_m[la] <= lv;
        rq   <= len_m[i];
        if (st == S_SYM) sq_l <= sym_l[ix_l];                   // kept while the next step waits
        if (st == S_CODE || st == S_DIST) sq_d <= sym_d[ix_d];
        if (sort_w && bt == 2'd1) sym_l[ptr_q] <= i1;
        if (sort_w && bt != 2'd1) sym_d[ptr_q[4:0]] <= 5'(bt == 2'd0 ? i1 : i1 - nl);
    end

    always_ff @(posedge clk) begin
        lit_v <= 1'b0;
        i1_v  <= 1'b0;
        i1    <= i;
        if (lw && lv != 0)
            for (int k = 1; k <= 15; k++) if (lv == 4'(k)) begin
                if (st != S_CLEN && i < nl) begin
                    cnt_l[k] <= cnt_l[k] + 1'b1;
                    if (i < 9'd256) cnt_i[k] <= cnt_i[k] + 1'b1;
                end else cnt_d[k] <= cnt_d[k] + 1'b1;
            end
        if (lw && st != S_CLEN && i == 9'd256) eob <= (lv != 0);

        if (st != S_LIMIT) begin
            l      <= 4'd1;
            code   <= '0;
            pos    <= '0;
            long_c <= 1'b0;
        end
        case (st)
            // ---------------------------------------------------- framing
            S_HEAD: if (ok32 && !first) begin
                if (mode == 2'd1) begin
                    if (bb[3:0] != 4'd8 || bb[7:4] > 4'd7 || !fcheck || bb[13]) begin
                        err <= 3'd2;
                        st  <= S_END;
                    end else st <= S_BLOCK;
                end else if (mode == 2'd2) begin
                    flg <= {bb[25], bb[26], bb[27], bb[28]};
                    if (bb[23:0] != 24'h088b1f || bb[31:29] != 0) begin
                        err <= 3'd2;
                        st  <= S_END;
                    end else st <= S_GZ1;
                end else st <= S_BLOCK;
            end
            S_GZ1:   if (ok32) st <= S_GZ2;
            S_GZ2:   if (ok32) st <= S_XLEN;
            S_XLEN:  if (!flg[2]) st <= S_NAME;
                     else if (ok32) begin
                         slen <= bb[15:0];
                         st   <= S_XSKIP;
                     end
            S_XSKIP: if (ok32) begin
                slen <= slen - 16'(sb);
                if (slen == 16'(sb)) st <= S_NAME;
                else if (sb == 0) begin
                    err <= 3'd1;
                    st  <= S_END;
                end
            end
            S_NAME:  if (!flg[1] || (ok15 && bb[7:0] == 0)) st <= S_COMM;
            S_COMM:  if (!flg[0] || (ok15 && bb[7:0] == 0)) st <= S_HCRC;
            S_HCRC:  if (!flg[3] || ok32) st <= S_BLOCK;

            // ---------------------------------------------------- block headers
            S_BLOCK: if (ok15) begin
                final_b <= bb[0];
                i       <= '0;
                case (bb[2:1])
                    2'd0: st <= S_ALIGN;
                    2'd1: begin
                        nl <= 9'd288;
                        nd <= 6'd32;
                        st <= fixed_ok ? S_SYM : S_FIXED;
                        if (!fixed_ok) begin
                            cnt_l <= '0;
                            cnt_i <= '0;
                            cnt_d <= '0;
                        end
                    end
                    2'd2: begin
                        cnt_d    <= '0;
                        fixed_ok <= 1'b0;
                        st       <= S_DYN;
                    end
                    default: begin
                        err <= 3'd3;
                        st  <= S_END;
                    end
                endcase
            end
            S_ALIGN: st <= S_SLEN;
            S_SLEN: if (ok32) begin
                slen <= bb[15:0];
                if (bb[15:0] != ~bb[31:16]) begin
                    err <= 3'd3;
                    st  <= S_END;
                end else st <= S_STORED;
            end
            S_STORED: if (ok32 && room) begin
                slen <= slen - 16'(sb);
                if (slen == 16'(sb)) st <= final_b ? S_TALIGN : S_BLOCK;
                else if (sb == 0) begin
                    err <= 3'd1;
                    st  <= S_END;
                end
            end
            S_DYN: if (ok15) begin
                nl <= 9'd257 + 9'(bb[4:0]);
                nd <= 6'd1 + 6'(bb[9:5]);
                nc <= 5'd4 + 5'(bb[13:10]);
                if (bb[4:0] > 5'd29 || bb[9:5] > 5'd29) begin
                    err <= 3'd4;
                    st  <= S_END;
                end else st <= S_CLEN;
            end
            S_CLEN: if (ok15) begin
                i <= i + 1'b1;
                if (i == 9'd18) begin
                    bt <= 2'd0;
                    st <= S_LIMIT;
                end
            end
            S_FIXED: begin
                i <= i + 1'b1;
                if (i == 9'd319) begin
                    bt <= 2'd1;
                    st <= S_LIMIT;
                end
            end

            // ---------------------------------------------------- code tables
            S_LIMIT: begin
                for (int k = 1; k <= 15; k++) if (l == 4'(k)) begin
                    if (bt == 2'd1) begin
                        lim_l[k] <= 16'(top << (15 - k));
                        lit_l[k] <= 16'((17'(code) + 17'(c_i)) << (15 - k));
                        del_l[k] <= pos - 9'(code);
                    end else begin
                        lim_d[k] <= 16'(top << (15 - k));
                        del_d[k] <= 5'(pos - 9'(code));
                    end
                    ptr[k] <= pos;
                end
                if (l != 4'd1 && c_l != 0) long_c <= 1'b1;
                pos  <= pos + c_l;
                code <= 16'(top << 1);
                l    <= l + 1'b1;
                if (top > (17'd1 << l)) begin                       // more codes than fit
                    err <= 3'd4;
                    st  <= S_END;
                end else if (l == 4'd15) begin
                    i  <= (bt == 2'd2) ? nl : '0;
                    st <= S_SORT;
                    if (top != 17'h8000 && (bt == 2'd0 || long_c || c_l != 0)) begin
                        err <= 3'd4;                                // incomplete, and not a single 1-bit code
                        st  <= S_END;
                    end
                end
            end
            S_SORT: begin                           // symbols in the order of their codes
                i1_v <= (i <= last_i);
                i    <= i + 1'b1;
                if (sort_w)
                    for (int k = 1; k <= 15; k++) if (rq == 4'(k)) ptr[k] <= ptr[k] + 1'b1;
                if (i > last_i && !i1_v) begin
                    i <= '0;
                    if (bt == 2'd0) begin
                        cnt_l <= '0;
                        cnt_i <= '0;
                        cnt_d <= '0;
                        prev  <= '0;
                        st    <= S_CODE;
                    end else if (bt == 2'd1) begin
                        bt <= 2'd2;
                        st <= S_LIMIT;
                    end else begin
                        fixed_ok <= (nd == 6'd32);
                        st       <= S_SYM;
                    end
                end
            end
            S_CODE: if (ok15) st <= S_CSYM;         // this code is complete: no invalid codes
            S_CSYM: if (ok15) begin
                if (!sq_d[4]) begin
                    prev <= sq_d[3:0];
                    i    <= i + 1'b1;
                    st   <= S_CODE;
                    if (i + 1'b1 == tot) begin          // there must be a code for the end of the block
                        bt <= 2'd1;
                        st <= eob ? S_LIMIT : S_END;
                        if (!eob) err <= 3'd4;
                    end
                end else begin
                    rep <= (sq_d[1:0] == 0) ? 8'd3 + 8'(bb[1:0]) : (sq_d[1:0] == 1) ? 8'd3 + 8'(bb[2:0]) : 8'd11 + 8'(bb[6:0]);
                    if (sq_d[1:0] != 0) prev <= '0;
                    st  <= S_REP;
                    if (sq_d[1:0] == 0 && i == 0) begin             // nothing to repeat
                        err <= 3'd4;
                        st  <= S_END;
                    end
                end
            end
            S_REP: begin
                i   <= i + 1'b1;
                rep <= rep - 1'b1;
                if (i == tot) begin                                 // too many lengths
                    err <= 3'd4;
                    st  <= S_END;
                end else if (rep == 8'd1) begin
                    st <= S_CODE;
                    if (i + 1'b1 == tot) begin          // there must be a code for the end of the block
                        bt <= 2'd1;
                        st <= eob ? S_LIMIT : S_END;
                        if (!eob) err <= 3'd4;
                    end
                end
            end

            // ---------------------------------------------------- data
            S_SYM: if (ok15 && room) begin
                if (!hit_l) begin
                    err <= 3'd5;
                    st  <= S_END;
                end else if (is_lit) lit_v <= !short_;
                else st <= S_LEN;
            end
            S_LEN: if (ok15) begin
                mlen <= lbase + 9'(bb[4:0] & ~(5'h1f << lx));
                if (sq_l == 9'd256) st <= final_b ? S_TALIGN : S_BLOCK;
                else if (sq_l > 9'd285) begin
                    err <= 3'd5;
                    st  <= S_END;
                end else st <= S_DIST;
            end
            S_DIST: if (ok15) begin
                if (!hit_d) begin
                    err <= 3'd5;
                    st  <= S_END;
                end else st <= S_DSYM;
            end
            S_DSYM: if (ok15 && room) begin
                st <= S_SYM;
                if (sq_d > 5'd29) begin
                    err <= 3'd5;
                    st  <= S_END;
                end else if (offs > seen && !short_) begin
                    err <= 3'd6;
                    st  <= S_END;
                end
            end

            // ---------------------------------------------------- trailer
            S_TALIGN: st <= (mode == 2'd1 || mode == 2'd2) ? S_SUM : S_END;
            S_SUM: if (ok32) begin
                t_sum <= bb[31:0];
                st    <= (mode == 2'd2) ? S_SIZE : S_END;
            end
            S_SIZE: if (ok32) begin
                t_size <= bb[31:0];
                st     <= S_END;
            end
            S_END: if (room) st <= S_WAIT;
            default: ;                              // S_WAIT, until restart
        endcase

        if (use_n != 0 && short_) begin
            err <= 3'd1;
            st  <= S_END;
        end
        if (rst || restart) begin
            st       <= S_HEAD;
            err      <= '0;
            lit_v    <= 1'b0;
            i1_v     <= 1'b0;
            fixed_ok <= 1'b0;
        end
    end
endmodule
