// jpegls_codec: lossless JPEG-LS encoder (ITU-T T.87, the LOCO-I method) for 8-bit grey images, one pixel per clock. Encoder only.
//
// The output is a complete file: SOI, frame header SOF55, scan header, coded data with bit stuffing, EOI. Any JPEG-LS decoder can read it.
//   Supported: one component of 8 bits, lossless (NEAR = 0), the default thresholds 3, 7, 21 and RESET = 64. Not supported: near-lossless
//   coding, several components, restart intervals, mapping tables, parameter segments, decoding.
//
// Input (in_valid, in_ready): the pixels row by row. in_width (1 to MAXW) and in_height (1 to 65535) are taken with the first pixel.
// Output (out_valid, out_ready): one byte per transfer; out_last marks the last byte of a file.
// Rate: one pixel per clock as long as the code needs no more than one byte per clock on average and the output is not blocked; 512
//   codewords are buffered, after that in_ready goes low. The next image waits until the context memory is
//   cleared: in_ready rises 367 clocks after the last byte of the file appears at the output.
// Reset (rst): synchronous, active high, one clock is enough. The image in work is dropped; in_ready rises 367 clocks after it.
//   in_ready is not gated by rst: a pixel offered in a clock with rst high is lost, whatever in_ready shows.
//
// Method: the pixel x is predicted from its neighbours a (left), b (above), c (above left), d (above right). As the coding is lossless these are
//   input pixels, so gradients, context number and prediction are found in a pipeline ahead. Only the statistics of the context depend on the
//   pixel before; they are read, used and renewed within one clock, and the last two results are passed on around the memory.
//   Where d = b = c = a a run of pixels equal to a starts. The run and the pixel that ends it make one codeword of at most 32 bits.
//
// Memories: the line above (MAXW x 8), the contexts (367 x 34), codewords (512 x 39), all read in one clock.

// ------------------------------------------------------------------------- memory with one write and one read port, read in one clock
module jl_ram #(parameter int W = 8, D = 4096, AW = $clog2(D)) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa, ra,
    input  logic [W-1:0]  d,
    output logic [W-1:0]  q
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= d;
        q <= mem[ra];
    end
endmodule


// ------------------------------------------------------------------------- codewords to bytes, with header and trailer
module jl_pack (
    input  logic        clk,
    input  logic        rst,
    input  logic        start,                          // first pixel of an image
    input  logic [15:0] width, height,                  // valid from the clock after start
    input  logic        cw_valid,
    output logic        cw_ready,
    input  logic        cw_last,
    input  logic [5:0]  cw_len,                         // 1 to 32
    input  logic [31:0] cw_bits,                        // the codeword in the low bits, 0 above
    output logic        finished,                       // the last byte goes to the output register
    output logic        out_valid,
    input  logic        out_ready,
    output logic [7:0]  out_byte,
    output logic        out_last
);
    typedef enum logic [1:0] {IDLE, HEAD, DATA, TAIL} state_t;
    state_t      state;
    logic [4:0]  at;
    logic [7:0]  head;
    logic        al_v, al_last, ended, ff;              // ff: the byte before was ff, the next one takes seven bits
    logic [5:0]  al_len;
    logic [31:0] al_bits;                               // from the left
    logic [63:0] acc, acc_e;                            // bits to send, from the left
    logic [6:0]  n, n_e;
    logic [3:0]  want;
    logic        move, emit, load;
    logic [7:0]  b;
    always_comb begin
        case (at)
            5'd0:    head = 8'hff;                      // SOI
            5'd1:    head = 8'hd8;
            5'd2:    head = 8'hff;                      // SOF55: length 11, 8 bits, height, width, one component
            5'd3:    head = 8'hf7;
            5'd5:    head = 8'd11;
            5'd6:    head = 8'd8;
            5'd7:    head = height[15:8];
            5'd8:    head = height[7:0];
            5'd9:    head = width[15:8];
            5'd10:   head = width[7:0];
            5'd11:   head = 8'd1;
            5'd12:   head = 8'd1;
            5'd13:   head = 8'h11;
            5'd15:   head = 8'hff;                      // SOS: length 8, one component, NEAR 0
            5'd16:   head = 8'hda;
            5'd18:   head = 8'd8;
            5'd19:   head = 8'd1;
            5'd20:   head = 8'd1;
            default: head = 8'd0;
        endcase
    end
    assign move     = !out_valid || out_ready;
    assign want     = ff ? 4'd7 : 4'd8;
    assign emit     = (state == DATA) && move && (n >= 7'(want) || (ended && (n != '0 || ff)));
    assign b        = ff ? {1'b0, acc[63:57]} : acc[63:56];
    assign acc_e    = !emit ? acc : ff ? {acc[56:0], 7'd0} : {acc[55:0], 8'd0};
    assign n_e      = !emit ? n : (n > 7'(want)) ? n - 7'(want) : '0;
    assign load     = (state == DATA) && al_v && !ended && n <= 7'd32;      // before, codewords wait for the header
    assign cw_ready = !al_v || load;
    assign finished = (state == TAIL) && move && at[0];
    always_ff @(posedge clk) begin
        if (cw_ready) begin
            al_v    <= cw_valid;
            al_last <= cw_last;
            al_len  <= cw_len;
            al_bits <= cw_bits << (6'd32 - cw_len);
        end
        acc <= acc_e | (load ? {al_bits, 32'd0} >> n_e : 64'd0);
        n   <= n_e + (load ? 7'(al_len) : 7'd0);
        if (load && al_last) ended <= 1'b1;
        if (emit) ff <= (b == 8'hff);
        if (move) begin
            out_valid <= emit || state == HEAD || state == TAIL;
            out_byte  <= (state == HEAD) ? head : (state == DATA) ? b : at[0] ? 8'hd9 : 8'hff;
            out_last  <= finished;
        end
        case (state)
            IDLE: begin
                at    <= '0;
                n     <= '0;
                acc   <= '0;
                ff    <= 1'b0;
                ended <= 1'b0;
                if (start) state <= HEAD;
            end
            HEAD: if (move) begin
                at <= at + 1'b1;
                if (at == 5'd24) state <= DATA;
            end
            DATA: begin
                at <= '0;
                if (ended && n == '0 && !ff) state <= TAIL;
            end
            TAIL: if (move) begin
                at <= 5'd1;
                if (at[0]) state <= IDLE;
            end
        endcase
        if (rst) begin
            state     <= IDLE;
            al_v      <= 1'b0;
            out_valid <= 1'b0;
        end
    end
endmodule


// ------------------------------------------------------------------------- top
module jpegls_codec #(
    parameter  int MAXW = 4096,                         // 16 to 65535
    localparam int XW = $clog2(MAXW + 1)
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          in_valid,
    output logic          in_ready,
    input  logic [XW-1:0] in_width,
    input  logic [15:0]   in_height,
    input  logic [7:0]    in_pixel,
    output logic          out_valid,
    input  logic          out_ready,
    output logic [7:0]    out_byte,
    output logic          out_last
);
    localparam int AW = $clog2(MAXW), CTX = 367, DEPTH = 512, MARGIN = 16;      // MARGIN: more than the pixels under way
    typedef struct packed {
        logic [12:0] a;                                 // sum of error magnitudes
        logic [5:0]  b;                                 // minus the sum of errors; for run interruptions the number of negative ones
        logic [7:0]  c;                                 // correction of the prediction, signed
        logic [6:0]  n;                                 // occurrences, 1 to 64
    } ctx_t;
    localparam logic [33:0] FRESH = {13'd4, 6'd0, 8'd0, 7'd1};

    function automatic logic signed [3:0] quant(input logic signed [8:0] d);
        logic [8:0] m;
        logic [3:0] q;
        m = d[8] ? 9'(-d) : d;
        q = (m == 0) ? 4'd0 : (m < 3) ? 4'd1 : (m < 7) ? 4'd2 : (m < 21) ? 4'd3 : 4'd4;
        quant = d[8] ? 4'(-q) : q;
    endfunction
    function automatic logic [3:0] order(input logic [4:0] i);          // table J of the standard
        case (i)
            5'd0, 5'd1, 5'd2, 5'd3:     order = 4'd0;
            5'd4, 5'd5, 5'd6, 5'd7:     order = 4'd1;
            5'd8, 5'd9, 5'd10, 5'd11:   order = 4'd2;
            5'd12, 5'd13, 5'd14, 5'd15: order = 4'd3;
            5'd16, 5'd17:               order = 4'd4;
            5'd18, 5'd19:               order = 4'd5;
            5'd20, 5'd21:               order = 4'd6;
            5'd22, 5'd23:               order = 4'd7;
            default:                    order = 4'(i - 5'd16);
        endcase
    endfunction

    // ------------------------------------------------------------ image sequence
    typedef enum logic [1:0] {CLEAR, IDLE, PIXELS, WAIT} state_t;
    state_t        state;
    logic [8:0]    clr;
    logic [XW-1:0] width, x, w_now;
    logic [15:0]   height, y, h_now;
    logic          room, take, x_last, finished, clearing;
    assign clearing = (state == CLEAR);
    assign in_ready = room && (state == IDLE || state == PIXELS);
    assign take     = in_valid && in_ready;
    assign w_now    = (state == IDLE) ? in_width : width;
    assign h_now    = (state == IDLE) ? in_height : height;
    assign x_last   = (x == w_now - 1'b1);
    always_ff @(posedge clk) begin
        case (state)
            CLEAR: begin
                x   <= '0;
                y   <= '0;
                clr <= clr + 1'b1;
                if (clr == 9'(CTX - 1)) state <= IDLE;
            end
            IDLE, PIXELS: if (take) begin
                width  <= w_now;
                height <= h_now;
                x      <= x_last ? '0 : x + 1'b1;
                if (x_last) y <= y + 1'b1;
                state  <= (x_last && y == h_now - 1'b1) ? WAIT : PIXELS;
            end
            WAIT: begin
                clr <= '0;
                if (finished) state <= CLEAR;
            end
        endcase
        if (rst) begin
            state <= CLEAR;
            clr   <= '0;
        end
    end

    // ------------------------------------------------------------ 1, 2: neighbours
    logic       v1, first1, last1, top1, end1, v2, last2, end2;
    logic [7:0] x1, above, left, above_q, c_q, corner, line0;
    logic [7:0] a1, b1, c1, d1, x2, a2, b2, c2, d2;
    jl_ram #(.W(8), .D(MAXW)) u_line (.clk(clk), .we(take), .wa(x[AW-1:0]), .ra(x[AW-1:0] + 1'b1), .d(in_pixel), .q(above));
    always_comb begin
        d1 = top1 ? 8'd0 : above;                       // of the next column
        if (first1) begin                               // left of the line stands its upper neighbour, the first pixel of the line above
            b1 = top1 ? 8'd0 : line0;
            a1 = b1;
            c1 = top1 ? 8'd0 : corner;
        end else begin
            b1 = above_q;
            a1 = left;
            c1 = c_q;
        end
        if (last1) d1 = b1;
    end
    always_ff @(posedge clk) begin
        v1     <= take;
        x1     <= in_pixel;
        first1 <= (x == '0);
        last1  <= x_last;
        top1   <= (y == '0);
        end1   <= x_last && y == h_now - 1'b1;
        if (v1) begin
            left    <= x1;
            above_q <= d1;
            c_q     <= b1;
            if (first1) begin
                line0  <= x1;
                corner <= b1;                           // first pixel of the line above, needed one line later
            end
        end
        v2 <= v1;
        {x2, a2, b2, c2, d2, last2, end2} <= {x1, a1, b1, c1, d1, last1, end1};
        if (rst) {v1, v2} <= '0;
    end

    // ------------------------------------------------------------ 3: gradients, prediction
    logic              v3, same3, flat3, level3, down3, last3, end3;
    logic signed [3:0] q1, q2, q3;
    logic [7:0]        x3, b3, med3;
    logic [7:0]        hi, lo;
    assign hi = (a2 > b2) ? a2 : b2;
    assign lo = (a2 > b2) ? b2 : a2;
    always_ff @(posedge clk) begin
        v3     <= v2;
        q1     <= quant({1'b0, d2} - {1'b0, b2});
        q2     <= quant({1'b0, b2} - {1'b0, c2});
        q3     <= quant({1'b0, c2} - {1'b0, a2});
        med3   <= (c2 >= hi) ? lo : (c2 <= lo) ? hi : 8'(a2 + b2 - c2);
        same3  <= (x2 == a2);
        flat3  <= (d2 == b2 && b2 == c2 && c2 == a2);
        level3 <= (a2 == b2);
        down3  <= (a2 > b2);
        {x3, b3, last3, end3} <= {x2, b2, last2, end2};
        if (rst) v3 <= 1'b0;
    end

    // ------------------------------------------------------------ 4: run or not, context number
    logic              v4, hit4, brk4, level4, neg4, last4, end4, in_run, run_now;
    logic [7:0]        x4, p4;
    logic signed [9:0] number, pair;
    logic [8:0]        ctx3, ctx4;
    assign run_now = in_run || flat3;
    assign pair    = (10'(q1) <<< 3) + 10'(q1) + 10'(q2);
    assign number  = (pair <<< 3) + pair + 10'(q3);      // 81 q1 + 9 q2 + q3
    assign ctx3    = run_now ? (level3 ? 9'd366 : 9'd365) : number[9] ? 9'(-number) : number[8:0];
    always_ff @(posedge clk) begin
        v4     <= v3;
        hit4   <= run_now && same3;
        brk4   <= run_now && !same3;
        level4 <= level3;
        neg4   <= run_now ? down3 : number[9];
        p4     <= run_now ? b3 : med3;
        ctx4   <= ctx3;
        {x4, last4, end4} <= {x3, last3, end3};
        if (v3) in_run <= run_now && same3 && !last3;
        if (clearing) in_run <= 1'b0;
        if (rst) v4 <= 1'b0;
    end

    // ------------------------------------------------------------ 5: statistics of the context and of the run
    ctx_t               got, st, nx, w5, w6;
    logic               we5, we6;
    logic [8:0]         ctx5, ctx6;
    logic signed [9:0]  sum;
    logic [7:0]         pred, mag;
    logic signed [7:0]  err;
    logic [13:0]        a_new;
    logic               full;
    logic signed [8:0]  b_new;
    logic [6:0]         neg_new;
    logic               run_full;
    logic [4:0]         run_index;
    logic [XW-1:0]      run_cnt, run_inc;
    logic [3:0]         j4;
    jl_ram #(.W(34), .D(CTX)) u_ctx (.clk(clk), .we(clearing || we5), .wa(clearing ? clr : ctx5), .ra(ctx3), .d(clearing ? FRESH : w5), .q(got));
    assign st = (we5 && ctx5 == ctx4) ? w5 : (we6 && ctx6 == ctx4) ? w6 : got;
    always_comb begin
        sum  = neg4 ? 10'(p4) - 10'($signed(st.c)) : 10'(p4) + 10'($signed(st.c));
        pred = brk4 ? p4 : sum[9] ? 8'd0 : sum[8] ? 8'd255 : sum[7:0];
        err  = neg4 ? pred - x4 : x4 - pred;            // modulo 256
        mag  = err[7] ? 8'(-err) : err;
        full = (st.n == 7'd64);
        // renewed words
        a_new = 14'(st.a) + 14'(mag) - 14'(brk4 && level4);
        nx.a  = full ? a_new[13:1] : a_new[12:0];
        nx.n  = full ? 7'd33 : st.n + 1'b1;
        nx.c  = st.c;
        b_new   = 9'(err) - 9'({1'b0, st.b});
        neg_new = 7'(st.b) + 7'(err[7]);
        if (full) begin
            b_new   = b_new >>> 1;
            neg_new = neg_new >> 1;
        end
        if (brk4) nx.b = neg_new[5:0];
        else if (b_new <= -9'($signed({1'b0, nx.n}))) begin
            b_new = b_new + 9'($signed({1'b0, nx.n}));
            nx.b  = (b_new <= -9'($signed({1'b0, nx.n}))) ? 6'(nx.n - 1'b1) : 6'(-b_new);
            if (st.c != 8'h80) nx.c = st.c - 1'b1;
        end else if (b_new > 0) begin
            b_new = b_new - 9'($signed({1'b0, nx.n}));
            nx.b  = (b_new > 0) ? 6'd0 : 6'(-b_new);
            if (st.c != 8'h7f) nx.c = st.c + 1'b1;
        end else nx.b = 6'(-b_new);
    end
    assign j4       = order(run_index);
    assign run_inc  = run_cnt + 1'b1;
    assign run_full = (run_inc == XW'(16'd1 << j4));
    logic         v5, one5, brk5, level5, end5;
    logic [3:0]   j5;
    logic [XW-1:0] cnt5;
    logic signed [7:0] err5;
    logic [7:0]   mag5;
    logic [12:0]  a5;
    logic [5:0]   b5;
    logic [6:0]   n5;
    always_ff @(posedge clk) begin
        we5  <= v4 && !hit4;
        we6  <= we5;
        {ctx5, ctx6} <= {ctx4, ctx5};
        {w5, w6}     <= {nx, w5};
        v5     <= v4 && (!hit4 || run_full || last4);   // a pixel in a run gives a codeword only where a segment or the line ends
        one5   <= hit4;
        brk5   <= brk4;
        level5 <= level4;
        end5   <= end4;
        j5     <= j4;
        cnt5   <= run_cnt;
        {err5, mag5, a5, b5, n5} <= {err, mag, st.a, st.b, st.n};
        if (v4 && hit4) begin
            run_cnt <= (run_full || last4) ? '0 : run_inc;
            if (run_full && run_index != 5'd31) run_index <= run_index + 1'b1;
        end
        if (v4 && brk4) begin
            run_cnt <= '0;
            if (run_index != '0) run_index <= run_index - 1'b1;
        end
        if (clearing) begin
            run_cnt   <= '0;
            run_index <= '0;
        end
        if (rst) {we5, we6, v5} <= '0;
    end

    // ------------------------------------------------------------ 6 to 8: parameter k, mapped error
    logic         v6, one6, brk6, level6, end6, half6, v7, one7, brk7, level7, end7, half7, v8, one8, brk8, end8;
    logic [3:0]   j6, j7, j8;
    logic [XW-1:0] cnt6, cnt7, cnt8;
    logic signed [7:0] err6, err7;
    logic [7:0]   mag6, mag7;
    logic [13:0]  a6;
    logic [6:0]   n6;
    logic [2:0]   k6, k7, k8;
    logic [8:0]   m7, m8;
    always_comb begin
        k6 = 3'd7;
        for (int i = 6; i >= 0; i--) if ((14'(n6) << i) >= a6) k6 = 3'(i);
        if (!brk7) m7 = (k7 == 0 && half7) ? (err7[7] ? {mag7, 1'b0} - 9'd2 : {mag7, 1'b1}) : {mag7, 1'b0} - 9'(err7[7]);
        else       m7 = {mag7, 1'b0} - 9'(level7) - 9'(err7[7] ? (half7 || k7 != 0) : (mag7 != 0 && k7 == 0 && !half7));
    end
    always_ff @(posedge clk) begin
        {v6, one6, brk6, level6, end6, j6, cnt6, err6, mag6, n6} <= {v5, one5, brk5, level5, end5, j5, cnt5, err5, mag5, n5};
        a6    <= 14'(a5) + ((brk5 && level5) ? 14'(n5[6:1]) : 14'd0);
        half6 <= ({b5, 1'b0} >= n5);
        {v7, one7, brk7, level7, end7, j7, cnt7, err7, mag7, half7, k7} <= {v6, one6, brk6, level6, end6, j6, cnt6, err6, mag6, half6, k6};
        {v8, one8, brk8, end8, j8, cnt8, k8, m8} <= {v7, one7, brk7, end7, j7, cnt7, k7, m7};
        if (rst) {v6, v7, v8} <= '0;
    end

    // ------------------------------------------------------------ 9, 10: codeword
    logic         v9, one9, brk9, end9, v10, end10;
    logic [3:0]   j9;
    logic [XW-1:0] cnt9;
    logic [8:0]   g9, prefix, rest;
    logic [5:0]   glen9, len10;
    logic [4:0]   limit;
    logic [31:0]  bits10;
    assign limit  = brk8 ? 5'd22 - 5'(j8) : 5'd23;      // longest prefix
    assign prefix = m8 >> k8;
    assign rest   = m8 & ~(9'h1ff << k8);
    always_ff @(posedge clk) begin
        {v9, one9, brk9, end9, j9, cnt9} <= {v8, one8, brk8, end8, j8, cnt8};
        if (prefix < 9'(limit)) begin
            g9    <= (9'd1 << k8) | rest;
            glen9 <= prefix[5:0] + 6'(k8) + 6'd1;
        end else begin
            g9    <= {1'b1, 8'(m8 - 9'd1)};
            glen9 <= 6'(limit) + 6'd9;
        end
        v10    <= v9;
        end10  <= end9;
        bits10 <= one9 ? 32'd1 : brk9 ? (32'(cnt9) << glen9) | 32'(g9) : 32'(g9);
        len10  <= one9 ? 6'd1 : brk9 ? glen9 + 6'(j9) + 6'd1 : glen9;
        if (rst) {v9, v10} <= '0;
    end

    // ------------------------------------------------------------ codeword memory
    logic [8:0]  wp, rp;
    logic [9:0]  stored;                                // words in the memory that have not been read
    logic        rd, m_v, h_v, cw_valid, cw_ready;
    logic [38:0] m_q, h_q, cw;
    jl_ram #(.W(39), .D(DEPTH)) u_words (.clk(clk), .we(v10), .wa(wp), .ra(rp), .d({end10, len10, bits10}), .q(m_q));
    assign cw_valid = h_v || m_v;
    assign cw       = h_v ? h_q : m_q;
    assign rd       = (stored != '0) && (!cw_valid || cw_ready);
    always_ff @(posedge clk) begin
        if (v10) wp <= wp + 1'b1;
        if (rd)  rp <= rp + 1'b1;
        stored <= stored + 10'(v10) - 10'(rd);
        room   <= (stored < 10'(DEPTH - MARGIN));
        m_v    <= rd;
        if (m_v && !cw_ready) begin
            h_q <= m_q;
            h_v <= 1'b1;
        end else if (cw_ready) h_v <= 1'b0;
        if (rst) begin
            {wp, rp, stored} <= '0;
            {m_v, h_v}       <= '0;
        end
    end

    jl_pack u_pack (.clk(clk), .rst(rst), .start(take && state == IDLE), .width(16'(width)), .height(height), .cw_valid(cw_valid), .cw_ready(cw_ready),
                    .cw_last(cw[38]), .cw_len(cw[37:32]), .cw_bits(cw[31:0]), .finished(finished), .out_valid(out_valid), .out_ready(out_ready),
                    .out_byte(out_byte), .out_last(out_last));
endmodule
