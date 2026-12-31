// fm_index: short-read mapper built on FM-index backward search. ENGINES independent engines, each
// with its own copy of the index and 16 hardware threads, map reads of up to 128 bases to a
// reference of up to 64*BUCKETS-2 bases (default 4.7 million, a bacterial genome).
//
// Algorithm (per read, first as given, then its reverse complement)
//   Starting at the last base, the suffix-array interval [lo, hi) of the current seed is extended to
//   the left by one base c per step: lo' = C[c] + Occ(c, lo), hi' = C[c] + Occ(c, hi). When the new
//   interval is empty the seed ends and the next one starts at the base that failed (a base that does
//   not occur in the reference at all is skipped). A seed of at least min_len bases is located: for
//   its first max_occ rows (suffix order) the row is followed with LF(r) = C[b] + Occ(b, r), b =
//   BWT[r], until it reaches a sampled row (multiple of 32) or the row of the terminator; the number
//   of steps plus the sample is the reference position.
//   Every located hit proposes a mapping position = reference position - offset of the seed in the
//   (reverse complemented) read. The longest seed wins, the first one on ties.
//
// Index, loaded over the cfg port while busy = 0 (one 32-bit beat per clock when rst is low)
//   The reference is terminated by a symbol smaller than all bases; rows = bases + 1. Codes
//   A C G T = 0 1 2 3. BWT[r] of the terminator row ("primary") is stored as 0.
//   cfg_sel 0, cfg_addr = register: 0..3 C[A..T] = first row of the suffixes starting with the base,
//           4 rows, 5 primary, 6 min_len (1..128), 7 max_occ (1..255), 8 bit 0: report every hit
//   cfg_sel 1, cfg_addr = {bucket, beat}: bucket word, low part first, stored with its last beat:
//           bits 127:0 BWT of rows 64*bucket + i at bits 2i+1:2i, then for A, C, G, T the number of
//           occurrences in all earlier rows (RW bits each, terminator not counted).
//           Buckets 0 .. rows/64 are needed.
//   cfg_sel 2, cfg_addr = r/32: suffix array value of row r
// Reads (rd_valid & rd_ready): header {8'b0, length[7:0], id[15:0]}, length 0..128, followed by
//   ceil(length/16) beats of 16 bases, first base in bits 1:0. Bases outside ACGT must be replaced by
//   the host.
// Results (res_valid & res_ready), in completion order of the reads; a read's records keep their order
//   res_done=0  a hit (only with register 8 set): res_strand, res_pos = mapping position,
//               res_len = seed length, res_aux = seed offset in the read as searched, res_hits = number
//               of the hit within the read
//   res_done=1  end of the read: res_len = longest seed (0: not mapped), res_pos and res_strand its
//               mapping, res_aux = longest seed found at any other position or strand (equal to
//               res_len: ambiguous), res_hits = number of hits. res_hits saturates at 255.
//   res_pos is signed; it is negative if the read hangs over the start of the reference.
// busy is high from the first read header until the last result has been taken. rst (synchronous, one
//   clock) drops all reads and results. Configuration beats on a reset edge are ignored. Previously
//   accepted beats, including staged bucket fragments and complete writes still in flight, are kept.
//
// Each engine issues one step per clock across 16 threads. Without stalls a read takes one step
//   per attempted extension on each strand (including failed extensions), one per LF advance,
//   one stop visit per located row, and one step for the final record. Walk length depends on the
//   index. If visited rows sample independently with probability 1/32, the mean is 31 advances
//   before a sampled row. The terminator can stop a walk earlier.
// The default 16 engines have 32 independent rank reads per clock. All engines share one broadcast
//   load of 73,728 seven-beat buckets, 147,456 suffix samples and nine registers (663,561 clocks).
//   The index is reused across a batch. For a million 128-base reads, searching both strands alone
//   takes at least 16 million clocks at 16 steps/clock. The input is nine beats per read.
// BUCKETS ranges from 2 through 2^26 (inclusive), with rows < 64*BUCKETS. The bucket address
//   needs at least one bit. The row width, clog2(BUCKETS)+6, must fit the 32-bit configuration
//   word. At that width a bucket occupies all eight beats selected by cfg_addr[2:0].
// ENGINES is a power of two, at least 2. The 16 threads per engine match its pipeline loop.

// Two-port index RAM: the write shares port A. Output registers on both ports.
module fm_ram2 #(
    parameter int W = 220,
    parameter int D = 73728,
    parameter int A = $clog2(D)
) (
    input  logic         clk,
    input  logic         we,
    input  logic [A-1:0] aa, ab,
    input  logic [W-1:0] d,
    output logic [W-1:0] qa, qb            // two clocks after the address
);
    logic [W-1:0] mem [0:D-1];
    logic [W-1:0] ra, rb;
    always_ff @(posedge clk) begin
        if (we) mem[aa] <= d;
        ra <= mem[aa];
        rb <= mem[ab];
        qa <= ra;
        qb <= rb;
    end
endmodule

// First-word-fall-through FIFO on a synchronous-read memory; room = at least 3 free words.
module fm_fifo #(
    parameter int W   = 66,
    parameter int LGD = 4
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         wr,
    input  logic [W-1:0] d,
    output logic         room,
    output logic         valid,
    input  logic         ready,
    output logic [W-1:0] q
);
    logic [W-1:0] mem [0:(1<<LGD)-1];
    logic [LGD:0] wp, rp;
    wire  [LGD:0] used = wp - rp;
    wire          take = (used != 0) && (!valid || ready);
    always_ff @(posedge clk) begin
        if (wr)   mem[wp[LGD-1:0]] <= d;
        if (take) q <= mem[rp[LGD-1:0]];
        if (rst) begin
            wp <= '0; rp <= '0; valid <= 1'b0; room <= 1'b0;
        end else begin
            wp    <= wp + (LGD+1)'(wr);
            rp    <= rp + (LGD+1)'(take);
            valid <= take || (valid && !ready);
            room  <= (used <= (LGD+1)'((1 << LGD) - 3));
        end
    end
endmodule

// Rank: C[sym] + number of sym in rows [0, 64*bucket + off). Seven clocks, one query per clock.
// own = 1 takes sym from the row itself (LF mapping), otherwise from c.
module fm_rank #(
    parameter int RW = 23
) (
    input  logic                clk,
    input  logic [127:0]        bwt,
    input  logic [3:0][RW-1:0]  cnt,       // occurrences before the bucket
    input  logic [3:0][RW-1:0]  first,     // C, static
    input  logic [5:0]          off,
    input  logic                own,
    input  logic [1:0]          c,
    input  logic                term,      // the terminator is in this bucket
    input  logic [5:0]          term_off,  // static
    output logic [RW-1:0]       row
);
    logic [1:0]          sym1, sym2, sym3, sym4, sym5, sym6;
    logic [127:0]        bwt1;
    logic [3:0][RW-1:0]  cnt1;
    logic [63:0]         mask1, hit2;
    logic [RW-1:0]       cnt2, cnt3, cnt4, cnt5, occ6;
    logic [15:0][2:0]    s3;
    logic [3:0][4:0]     s4;
    logic [6:0]          s5;
    wire  [63:0]         lo_h, lo_l;       // the two bits of each BWT symbol
    wire  [63:0]         below;

    for (genvar i = 0; i < 64; i++) begin : g_in
        assign lo_l[i]  = bwt[2*i];
        assign lo_h[i]  = bwt[2*i+1];
        assign below[i] = (6'(i) < off) && !(term && term_off == 6'(i));
    end

    always_ff @(posedge clk) begin
        // 1: symbol, positions to count
        sym1  <= own ? {lo_h[off], lo_l[off]} : c;
        mask1 <= below;
        bwt1  <= {lo_h, lo_l};
        cnt1  <= cnt;
        // 2: compare
        hit2  <= mask1 & (bwt1[127:64] ~^ {64{sym1[1]}}) & (bwt1[63:0] ~^ {64{sym1[0]}});
        cnt2  <= cnt1[sym1];
        // 5 to 7: totals
        s5    <= 7'(s4[0]) + 7'(s4[1]) + 7'(s4[2]) + 7'(s4[3]);
        occ6  <= cnt5 + RW'(s5);
        row   <= occ6 + first[sym6];
        cnt3  <= cnt2; cnt4 <= cnt3; cnt5 <= cnt4;
        sym2  <= sym1; sym3 <= sym2; sym4 <= sym3; sym5 <= sym4; sym6 <= sym5;
    end
    // 3, 4: population count
    for (genvar i = 0; i < 16; i++) begin : g_s3
        always_ff @(posedge clk)
            s3[i] <= 3'(hit2[4*i]) + 3'(hit2[4*i+1]) + 3'(hit2[4*i+2]) + 3'(hit2[4*i+3]);
    end
    for (genvar i = 0; i < 4; i++) begin : g_s4
        always_ff @(posedge clk)
            s4[i] <= 5'(s3[4*i]) + 5'(s3[4*i+1]) + 5'(s3[4*i+2]) + 5'(s3[4*i+3]);
    end
endmodule

// One engine: 16 threads in a 16-stage loop. Thread n is in stage k when slot - k = n (mod 16), so a
// thread never overlaps itself and needs no interlocks. Contexts stay in small RAMs, read once for the
// index addresses (stage 1) and once for the decision (stage 13), written in stage 15.
module fm_engine #(
    parameter int BUCKETS = 73728,
    parameter int BW      = $clog2(BUCKETS),
    parameter int RW      = BW + 6
) (
    input  logic                  clk,
    input  logic                  rst,
    // index write
    input  logic                  bk_we,
    input  logic [BW-1:0]         bk_addr,
    input  logic [128+4*RW-1:0]   bk_data,
    input  logic                  sa_we,
    input  logic [BW:0]           sa_addr,
    input  logic [RW-1:0]         sa_data,
    // registers
    input  logic [3:0][RW-1:0]    c_first,
    input  logic [RW-1:0]         c_rows,
    input  logic [RW-1:0]         c_prim,
    input  logic [7:0]            c_minlen,
    input  logic [7:0]            c_maxocc,
    input  logic                  c_report,
    // reads; the dispatcher only sends one when a thread is free
    input  logic                  in_valid,
    input  logic                  in_first,
    input  logic [31:0]           in_data,
    output logic                  freed,      // a thread has finished
    // results
    output logic                  out_valid,
    input  logic                  out_ready,
    output logic [RW+42:0]        out_data    // {done, id, strand, pos, len, aux, hits}
);
    typedef enum logic [1:0] {SEARCH, LOCATE, FINISH} phase_t;
    typedef struct packed {
        phase_t        phase;
        logic          strand;
        logic [RW-1:0] lo, hi;        // interval; while locating: current row and end
        logic [RW-1:0] row, walk;     // LF walk: row reached and steps taken
        logic [7:0]    pos;           // bases left of the seed, = offset of the seed
        logic [7:0]    len;           // length of the seed
        logic [7:0]    k;             // rows of this seed located so far
        logic [7:0]    best, second;  // longest seed, longest one elsewhere
        logic          bstrand;
        logic [RW:0]   bpos;
        logic [7:0]    hits;
    } ctx_t;

    logic [3:0] slot;
    always_ff @(posedge clk) slot <= rst ? 4'd0 : slot + 4'd1;
    wire  [3:0] t12 = slot - 4'd12, t14 = slot - 4'd14, t15 = slot - 4'd15;

    // ---------------------------------------------------------------- read input
    logic [15:0]  used, start, active;        // thread allocated / read complete / running
    logic [3:0]   ld_free, ld_t;
    logic [2:0]   ld_w;
    logic [3:0]   ld_left;                    // beats still to come
    logic         ld_end;                     // the read of thread ld_t is complete
    logic [31:0]  bases [0:127];              // {thread, word}
    logic [23:0]  head  [0:15];               // {length, id}
    always_comb begin
        ld_free = '0;
        for (int i = 15; i >= 0; i--) if (!used[i]) ld_free = 4'(i);
    end
    wire [3:0] in_beats = 4'((in_data[23:16] + 8'd15) >> 4);

    // ---------------------------------------------------------------- stages 0 to 6: index access
    ctx_t        ctx [0:15];
    ctx_t        x1, x13, x14, x15, nx;
    logic        cx_we;
    logic [23:0] h1, h15;
    logic [6:0]  ba2;
    logic [31:0] bq3;
    logic [3:0]  bs2, bs3;
    logic        cm2, cm3;                    // complement
    logic [1:0]  c4, c5, c6;
    logic [RW-1:0] ra2, rb2, ra3, rb3;
    logic [5:0]  oa4, oa5, oa6, ob4, ob5, ob6;
    logic        ta3, ta4, ta5, ta6, tb3, tb4, tb5, tb6;
    logic        own2, own3, own4, own5, own6;
    wire  [3:0]  t1  = slot - 4'd1;
    wire  [6:0]  bi1 = x1.strand ? 7'(h1[23:16] - x1.pos) : 7'(x1.pos - 8'd1);
    wire  [1:0]  b3  = bq3[2*bs3 +: 2];

    logic [128+4*RW-1:0] wa, wb, wa6, wb6;
    logic                bk_we_r;
    logic [128+4*RW-1:0] bk_data_r;
    fm_ram2 #(.W(128+4*RW), .D(BUCKETS)) u_occ (
        .clk(clk), .we(bk_we_r), .aa(ra3[RW-1:6]), .ab(rb3[RW-1:6]), .d(bk_data_r), .qa(wa), .qb(wb)
    );

    always_ff @(posedge clk) begin
        x1   <= ctx[slot];
        h1   <= head[slot];
        // 2: base index, rows to look up
        ba2  <= {t1, bi1[6:4]};
        bs2  <= bi1[3:0];
        cm2  <= x1.strand;
        own2 <= (x1.phase == LOCATE);
        ra2  <= (x1.phase == LOCATE) ? x1.row : x1.lo;
        rb2  <= x1.hi;
        // 3: index address; writes use the same register
        bq3  <= bases[ba2];
        bs3  <= bs2;
        cm3  <= cm2;
        ra3  <= bk_we ? {bk_addr, 6'd0} : ra2;
        rb3  <= rb2;
        bk_we_r   <= bk_we;
        bk_data_r <= bk_data;
        ta3  <= (ra2[RW-1:6] == c_prim[RW-1:6]);
        tb3  <= (rb2[RW-1:6] == c_prim[RW-1:6]);
        // 4 to 6: RAM, output registers
        c4   <= b3 ^ {2{cm3}};
        c5   <= c4;       c6  <= c5;
        oa4  <= ra3[5:0]; oa5 <= oa4; oa6 <= oa5;
        ob4  <= rb3[5:0]; ob5 <= ob4; ob6 <= ob5;
        ta4  <= ta3; ta5 <= ta4; ta6 <= ta5;
        tb4  <= tb3; tb5 <= tb4; tb6 <= tb5;
        own3 <= own2; own4 <= own3; own5 <= own4; own6 <= own5;
        wa6  <= wa;
        wb6  <= wb;
    end

    // ---------------------------------------------------------------- stages 6 to 13: rank
    logic [RW-1:0] na13, nb13, na14, nb14, na15, nb15;
    logic          some15;
    fm_rank #(.RW(RW)) u_ra (
        .clk(clk), .bwt(wa6[127:0]), .cnt(wa6[128 +: 4*RW]), .first(c_first), .off(oa6), .own(own6),
        .c(c6), .term(ta6), .term_off(c_prim[5:0]), .row(na13)
    );
    fm_rank #(.RW(RW)) u_rb (
        .clk(clk), .bwt(wb6[127:0]), .cnt(wb6[128 +: 4*RW]), .first(c_first), .off(ob6), .own(1'b0),
        .c(c6), .term(tb6), .term_off(c_prim[5:0]), .row(nb13)
    );

    // ---------------------------------------------------------------- stages 3 to 15: locate
    // Suffix array sample of the walked row; the address waits for the late context read.
    logic [8:3][BW:0] sd;                     // stages 3 to 8
    logic [BW:0]      sa9, sa10, sa11;
    logic [RW-1:0]    sram [0:2*BUCKETS-1];
    logic [RW-1:0]    sq12, sq13, rpos14;
    logic             stop14, stop15;
    logic [RW:0]      mpos15;
    logic             sa_wr;
    logic [RW-1:0]    sa_dr;
    wire              prim13 = (x13.row == c_prim);
    always_ff @(posedge clk) begin
        sd   <= {sd[7:3], ra2[RW-1:5]};
        sa9  <= sd[8];
        sa10 <= sa9;
        sa11 <= sa_we ? sa_addr : sa10;
        if (sa_wr) sram[sa11] <= sa_dr;
        sq12 <= sram[sa11];
        sq13 <= sq12;
        // 14: reference position if the walk ends here
        rpos14 <= x13.walk + (prim13 ? RW'(0) : sq13);
        stop14 <= prim13 || (x13.row[4:0] == 5'd0);
        // 15: mapping position
        mpos15 <= {1'b0, rpos14} - (RW+1)'(x14.pos);
        stop15 <= stop14;
    end
    always_ff @(posedge clk) begin
        sa_wr <= sa_we;
        sa_dr <= sa_data;
        x13   <= ctx[t12];
        x14   <= x13;
        x15   <= x14;
        h15   <= head[t14];
        na14  <= na13; nb14 <= nb13;
        na15  <= na14; nb15 <= nb14;
        some15 <= (na14 < nb14);
    end

    // ---------------------------------------------------------------- stage 15: decision
    logic          room;
    logic          rec_v, rec_done;
    logic          seed_end, next_seg;
    logic [7:0]    npos, nlen;
    logic [7:0]    nhits;
    wire  [7:0]    rlen   = h15[23:16];
    wire           run    = active[t15];
    wire           other  = (mpos15 != x15.bpos) || (x15.strand != x15.bstrand);
    wire           longer = (x15.len > x15.best);
    wire           hit    = (x15.phase == LOCATE) && stop15;
    wire           last_k = (x15.lo + 1'b1 == x15.hi) || (x15.k + 8'd1 == c_maxocc);
    wire           begins = start[t15] && !run;
    assign nhits = (x15.hits == 8'hFF) ? 8'hFF : x15.hits + 8'd1;
    always_comb begin
        nx       = x15;
        rec_v    = 1'b0;
        rec_done = 1'b0;
        seed_end = 1'b0;
        next_seg = 1'b0;
        npos     = x15.pos;
        nlen     = x15.len;
        case (x15.phase)
            SEARCH: begin
                if (some15) begin
                    nx.lo = na15;
                    nx.hi = nb15;
                    npos  = x15.pos - 8'd1;
                    nlen  = x15.len + 8'd1;
                    seed_end = (x15.pos == 8'd1);
                end else begin
                    if (x15.len == 8'd0) npos = x15.pos - 8'd1;
                    seed_end = 1'b1;
                end
                nx.pos = npos;
                nx.len = nlen;
                nx.k   = 8'd0;
                nx.walk = '0;
                nx.row = some15 ? na15 : x15.lo;
                if (seed_end) begin
                    if (nlen >= c_minlen) nx.phase = LOCATE;
                    else                  next_seg = 1'b1;
                end
            end
            LOCATE: begin
                if (!stop15) begin
                    nx.row  = na15;
                    nx.walk = x15.walk + 1'b1;
                end else begin
                    rec_v   = c_report;
                    nx.hits = nhits;
                    if (longer) begin
                        nx.best    = x15.len;
                        nx.bpos    = mpos15;
                        nx.bstrand = x15.strand;
                        if (other) nx.second = x15.best;
                    end else if (other && x15.len > x15.second)
                        nx.second = x15.len;
                    nx.k    = x15.k + 8'd1;
                    nx.lo   = x15.lo + 1'b1;
                    nx.row  = x15.lo + 1'b1;
                    nx.walk = '0;
                    next_seg = last_k;
                end
            end
            default: begin
                rec_v    = 1'b1;
                rec_done = 1'b1;
            end
        endcase
        if (next_seg) begin                    // next seed, other strand or end of the read
            nx.phase = SEARCH;
            nx.lo    = '0;
            nx.hi    = c_rows;
            nx.len   = 8'd0;
            if (npos == 8'd0) begin
                if (x15.strand) nx.phase = FINISH;
                nx.strand = 1'b1;
                nx.pos    = rlen;
            end
        end
        if (begins) begin
            nx         = '0;
            nx.phase   = (rlen == 8'd0) ? FINISH : SEARCH;
            nx.hi      = c_rows;
            nx.pos     = rlen;
        end
        // A pass that needs a result record is repeated until there is room for it.
        cx_we = begins || (run && !(rec_v && !room));
    end

    logic           o_wr;
    logic [RW+42:0] o_rec;
    wire            fin = run && rec_done && room;
    always_ff @(posedge clk) begin
        if (cx_we) ctx[t15] <= nx;
        o_rec <= {rec_done, h15[15:0], rec_done ? x15.bstrand : x15.strand,
                  rec_done ? x15.bpos : mpos15, rec_done ? x15.best : x15.len,
                  rec_done ? x15.second : x15.pos, rec_done ? x15.hits : nhits};
        if (in_valid && in_first)  head[ld_free] <= in_data[23:0];
        if (in_valid && !in_first) bases[{ld_t, ld_w}] <= in_data;
        // One clock between the last write and start, so that stage 14 reads the new header.
        ld_end <= in_valid && !rst && (in_first ? (in_beats == 4'd0) : (ld_left == 4'd1));
        if (in_valid) begin
            if (in_first) begin
                ld_t <= ld_free;
                ld_w <= '0;
                ld_left <= in_beats;
            end else begin
                ld_w <= ld_w + 1'b1;
                ld_left <= ld_left - 1'b1;
            end
        end
        if (rst) begin
            used <= '0; start <= '0; active <= '0; o_wr <= 1'b0; freed <= 1'b0;
        end else begin
            if (in_valid && in_first) used[ld_free] <= 1'b1;
            if (ld_end) start[ld_t] <= 1'b1;
            if (begins) begin
                start[t15]  <= 1'b0;
                active[t15] <= 1'b1;
            end
            if (fin) begin
                active[t15] <= 1'b0;
                used[t15]   <= 1'b0;
            end
            freed <= fin;
            o_wr  <= run && rec_v && room;
        end
    end

    fm_fifo #(.W(RW+43), .LGD(4)) u_out (
        .clk(clk), .rst(rst), .wr(o_wr), .d(o_rec), .room(room),
        .valid(out_valid), .ready(out_ready), .q(out_data)
    );
endmodule

// Two-to-one merge with a registered output; alternates when both inputs wait.
module fm_merge #(
    parameter int W = 66
) (
    input  logic              clk,
    input  logic              rst,
    input  logic [1:0]        i_valid,
    output logic [1:0]        i_ready,
    input  logic [1:0][W-1:0] i_data,
    output logic              o_valid,
    input  logic              o_ready,
    output logic [W-1:0]      o_data
);
    logic prio;
    wire  take = !o_valid || o_ready;
    wire  sel  = i_valid[1] && (prio || !i_valid[0]);
    assign i_ready = {take && sel, take && !sel};
    always_ff @(posedge clk) begin
        if (take) o_data <= i_data[sel];
        if (rst) begin
            o_valid <= 1'b0;
            prio    <= 1'b0;
        end else if (take) begin
            o_valid <= |i_valid;
            if (|i_valid) prio <= !sel;
        end
    end
endmodule

module fm_index #(
    parameter int  ENGINES = 16,
    parameter int  BUCKETS = 73728,
    localparam int BW      = $clog2(BUCKETS),
    localparam int RW      = BW + 6           // row number
) (
    input  logic            clk,
    input  logic            rst,

    input  logic            cfg_valid,
    input  logic [1:0]      cfg_sel,
    input  logic [BW+2:0]   cfg_addr,
    input  logic [31:0]     cfg_data,

    input  logic            rd_valid,
    output logic            rd_ready,
    input  logic [31:0]     rd_data,

    output logic            res_valid,
    input  logic            res_ready,
    output logic            res_done,
    output logic [15:0]     res_id,
    output logic            res_strand,
    output logic [RW:0]     res_pos,
    output logic [7:0]      res_len,
    output logic [7:0]      res_aux,
    output logic [7:0]      res_hits,

    output logic            busy
);
    localparam int EW    = $clog2(ENGINES);
    localparam int WW    = 128 + 4*RW;        // bucket word
    localparam int BEATS = (WW + 31) / 32;
    localparam int RECW  = RW + 43;

    // ---------------------------------------------------------------- registers, index write
    logic [3:0][RW-1:0]   r_first;
    logic [RW-1:0]        r_rows, r_prim;
    logic [7:0]           r_minlen, r_maxocc;
    logic                 r_report;
    logic [BEATS*32-1:0]  bk_word;
    logic                 bk_we, sa_we;
    logic [BW-1:0]        bk_addr;
    logic [BW:0]          sa_addr;
    logic [RW-1:0]        sa_data;
    wire                  cfg_write = cfg_valid && !rst;
    always_ff @(posedge clk) begin
        if (cfg_write && cfg_sel == 2'd0) begin
            for (int i = 0; i < 4; i++) if (cfg_addr[3:0] == 4'(i)) r_first[i] <= cfg_data[RW-1:0];
            if (cfg_addr[3:0] == 4'd4) r_rows   <= cfg_data[RW-1:0];
            if (cfg_addr[3:0] == 4'd5) r_prim   <= cfg_data[RW-1:0];
            if (cfg_addr[3:0] == 4'd6) r_minlen <= cfg_data[7:0];
            if (cfg_addr[3:0] == 4'd7) r_maxocc <= cfg_data[7:0];
            if (cfg_addr[3:0] == 4'd8) r_report <= cfg_data[0];
        end
        for (int i = 0; i < BEATS; i++)
            if (cfg_write && cfg_sel == 2'd1 && cfg_addr[2:0] == 3'(i)) bk_word[32*i +: 32] <= cfg_data;
        bk_we   <= cfg_write && cfg_sel == 2'd1 && cfg_addr[2:0] == 3'(BEATS-1);
        bk_addr <= cfg_addr[BW+2:3];
        sa_we   <= cfg_write && cfg_sel == 2'd2;
        sa_addr <= cfg_addr[BW:0];
        sa_data <= cfg_data[RW-1:0];
    end

    // ---------------------------------------------------------------- dispatcher
    // One credit per free thread. The engine for the next read is chosen round robin, ahead of time.
    logic [ENGINES-1:0]      freed;
    logic [ENGINES-1:0][4:0] credit;
    logic [ENGINES-1:0]      avail;
    logic                    pick_v, body;
    logic [EW-1:0]           pick, next_pick, dst;
    logic [3:0]              left;
    logic                    d_valid, d_first;
    logic [EW-1:0]           d_eng;
    logic [31:0]             d_data;
    wire                     head_go = rd_valid && !body && pick_v;
    wire  [3:0]              beats   = 4'((rd_data[23:16] + 8'd15) >> 4);
    assign rd_ready = body || pick_v;
    always_comb begin
        next_pick = '0;
        for (int i = ENGINES-1; i >= 0; i--) if (avail[i]) next_pick = EW'(i);
        for (int i = ENGINES-1; i >= 0; i--) if (avail[i] && EW'(i) > dst) next_pick = EW'(i);
    end
    for (genvar e = 0; e < ENGINES; e++) begin : g_credit
        assign avail[e] = (credit[e] != 5'd0);
        always_ff @(posedge clk)
            if (rst) credit[e] <= 5'd16;
            else     credit[e] <= credit[e] + 5'(freed[e]) - 5'(head_go && pick == EW'(e));
    end
    always_ff @(posedge clk) begin
        pick    <= next_pick;
        d_first <= !body;
        d_eng   <= body ? dst : pick;
        d_data  <= rd_data;
        if (rst) begin
            pick_v <= 1'b0; body <= 1'b0; d_valid <= 1'b0; dst <= EW'(ENGINES-1); left <= '0;
        end else begin
            pick_v  <= !head_go && (avail != '0);
            d_valid <= rd_valid && rd_ready;
            if (head_go) begin
                dst  <= pick;
                left <= beats;
                body <= (beats != 4'd0);
            end else if (body && rd_valid) begin
                left <= left - 1'b1;
                if (left == 4'd1) body <= 1'b0;
            end
        end
    end

    // ---------------------------------------------------------------- engines and merge tree
    // Node 1 is the root; the engines are nodes ENGINES .. 2*ENGINES-1.
    logic [2*ENGINES-1:1]           n_valid, n_ready;
    logic [2*ENGINES-1:1][RECW-1:0] n_data;
    for (genvar e = 0; e < ENGINES; e++) begin : g_eng
        logic          e_bk_we, e_sa_we, e_valid, e_first;
        logic [BW-1:0] e_bk_addr;
        logic [WW-1:0] e_bk_data;
        logic [BW:0]   e_sa_addr;
        logic [RW-1:0] e_sa_data;
        logic [31:0]   e_data;
        always_ff @(posedge clk) begin
            e_bk_we   <= bk_we;
            e_bk_addr <= bk_addr;
            e_bk_data <= bk_word[WW-1:0];
            e_sa_we   <= sa_we;
            e_sa_addr <= sa_addr;
            e_sa_data <= sa_data;
            e_valid   <= d_valid && d_eng == EW'(e) && !rst;
            e_first   <= d_first;
            e_data    <= d_data;
        end
        fm_engine #(.BUCKETS(BUCKETS)) u_eng (
            .clk(clk), .rst(rst),
            .bk_we(e_bk_we), .bk_addr(e_bk_addr), .bk_data(e_bk_data),
            .sa_we(e_sa_we), .sa_addr(e_sa_addr), .sa_data(e_sa_data),
            .c_first(r_first), .c_rows(r_rows), .c_prim(r_prim),
            .c_minlen(r_minlen), .c_maxocc(r_maxocc), .c_report(r_report),
            .in_valid(e_valid), .in_first(e_first), .in_data(e_data), .freed(freed[e]),
            .out_valid(n_valid[ENGINES+e]), .out_ready(n_ready[ENGINES+e]), .out_data(n_data[ENGINES+e])
        );
    end
    for (genvar n = 1; n < ENGINES; n++) begin : g_node
        fm_merge #(.W(RECW)) u_m (
            .clk(clk), .rst(rst),
            .i_valid(n_valid[2*n +: 2]), .i_ready(n_ready[2*n +: 2]), .i_data(n_data[2*n +: 2]),
            .o_valid(n_valid[n]), .o_ready(n_ready[n]), .o_data(n_data[n])
        );
    end
    assign res_valid  = n_valid[1];
    assign n_ready[1] = res_ready;
    assign {res_done, res_id, res_strand, res_pos, res_len, res_aux, res_hits} = n_data[1];

    logic [EW+5:0] open_reads;                // accepted, last record not yet taken
    assign busy = (open_reads != '0);
    always_ff @(posedge clk)
        if (rst) open_reads <= '0;
        else     open_reads <= open_reads + (EW+6)'(head_go)
                                          - (EW+6)'(res_valid && res_ready && res_done);
endmodule
