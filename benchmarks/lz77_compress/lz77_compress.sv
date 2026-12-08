// Multi-engine hash-based LZ77 compressor (Deflate/LZ4-style match finder).
//
// LANES independent engines, each compressing its own byte stream (block). Per engine:
//   * 32 KB history window, stored as NB=16 byte banks so any unaligned 16-byte string can be
//     read in one cycle. WAYS+1 identical copies of the window: one per hash way (candidate
//     strings are read in parallel) plus one for the current string.
//   * Hash table: 4096 buckets x WAYS most-recent positions (16-bit), multiplicative hash of the
//     next 4 bytes (Knuth constant, as in LZ4). Insert = shift the bucket, newest first.
//   * Per position: all WAYS candidates are compared 16 bytes at a time, the longest valid match
//     wins (ties -> most recent). A 16-byte match is extended 16 bytes per cycle up to MAXLEN.
//     Matches >= MINLEN become (length, distance) tokens, otherwise a literal is emitted.
//     Positions inside a match are not inserted (LZ4 "fast" policy).
// Distances are checked against the true position (1 <= dist <= min(cur, DMAX)), and the
// window is never overwritten while still referenceable, so hash aliasing can only cost
// compression ratio, never correctness.
//
// Input : in_valid/in_ready, in_lane selects the engine, in_last marks the final byte of a block.
// Output: round-robin over engines; tokens out_type 0 = literal (out_lit), 1 = match
//         (out_len, out_dist), 2 = end of block. out_lane tells which engine.
module lz77_compress #(
    parameter int LANES  = 8,
    parameter int WAYS   = 8,
    parameter int HBITS  = 12,
    parameter int BUFW   = 15,      // log2 window buffer bytes (32 KB)
    parameter int MAXLEN = 255,
    parameter int MINLEN = 4
) (
    input  logic                     clk,
    input  logic                     rst,
    input  logic                     in_valid,
    input  logic [$clog2(LANES)-1:0] in_lane,
    input  logic [7:0]               in_data,
    input  logic                     in_last,
    output logic                     in_ready,
    output logic                     out_valid,
    input  logic                     out_ready,
    output logic [$clog2(LANES)-1:0] out_lane,
    output logic [1:0]               out_type,
    output logic [7:0]               out_lit,
    output logic [7:0]               out_len,
    output logic [15:0]              out_dist
);
    localparam int LW = $clog2(LANES);

    logic [LANES-1:0]       e_in_ready, e_out_valid, e_out_pop;
    logic [LANES-1:0][1:0]  e_type;
    logic [LANES-1:0][7:0]  e_lit, e_len;
    logic [LANES-1:0][15:0] e_dist;

    for (genvar l = 0; l < LANES; l++) begin : g_eng
        lz77_engine #(.WAYS(WAYS), .HBITS(HBITS), .BUFW(BUFW), .MAXLEN(MAXLEN), .MINLEN(MINLEN)) u_eng (
            .clk(clk), .rst(rst),
            .in_valid(in_valid && in_lane == LW'(l)), .in_data(in_data), .in_last(in_last),
            .in_ready(e_in_ready[l]),
            .out_valid(e_out_valid[l]), .out_pop(e_out_pop[l]),
            .out_type(e_type[l]), .out_lit(e_lit[l]), .out_len(e_len[l]), .out_dist(e_dist[l]));
    end
    assign in_ready = e_in_ready[in_lane];

    // round-robin arbiter into a one-entry output register
    logic [LW-1:0] rr, pick;
    logic          found;
    always_comb begin
        found = 1'b0; pick = rr;
        for (int k = 0; k < LANES; k++) begin
            if (!found && e_out_valid[LW'(rr + LW'(k))]) begin
                found = 1'b1; pick = LW'(rr + LW'(k));
            end
        end
    end
    wire load = found && (!out_valid || out_ready);
    always_comb begin
        e_out_pop = '0;
        if (load) e_out_pop[pick] = 1'b1;
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0; rr <= '0;
        end else begin
            if (load) begin
                out_valid <= 1'b1;
                out_lane  <= pick;
                out_type  <= e_type[pick];
                out_lit   <= e_lit[pick];
                out_len   <= e_len[pick];
                out_dist  <= e_dist[pick];
                rr        <= LW'(pick + 1'b1);
            end else if (out_ready) begin
                out_valid <= 1'b0;
            end
        end
    end
endmodule

module lz77_engine #(
    parameter int WAYS   = 8,
    parameter int HBITS  = 12,
    parameter int BUFW   = 15,
    parameter int MAXLEN = 255,
    parameter int MINLEN = 4
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    input  logic [7:0]  in_data,
    input  logic        in_last,
    output logic        in_ready,
    output logic        out_valid,
    input  logic        out_pop,
    output logic [1:0]  out_type,
    output logic [7:0]  out_lit,
    output logic [7:0]  out_len,
    output logic [15:0] out_dist
);
    localparam int NB     = 16;                 // bytes per parallel compare
    localparam int BDEPTH = (1 << BUFW) / NB;   // entries per bank
    localparam int BAW    = BUFW - 4;           // bank address width
    localparam int AHEAD  = 512;                // max input lookahead
    localparam int DMAX   = (1 << BUFW) - AHEAD;
    localparam int PW     = 24;                 // absolute position width (16 MB blocks)
    localparam int NC     = WAYS + 1;           // window copies (WAYS = current-string copy)
    localparam int SELF   = WAYS;

    typedef enum logic [2:0] {S_WAIT, S_HASH, S_CAND, S_CMP, S_EXT_WAIT, S_EXT_CMP, S_EMIT, S_END} st_t;
    st_t st;

    logic [PW-1:0] wr_pos, cur, total, mlen;
    logic [15:0]   m_dist;
    logic [7:0]    m_lit;
    logic          end_seen;

    // ------------------------------------------------------------ window copies
    logic [NC-1:0][PW-1:0]          rd_pos;     // start position read by each copy
    logic [NC-1:0][NB-1:0][7:0]     bank_q;     // raw bank outputs
    logic [NC-1:0][3:0]             rd_rot;     // registered rd_pos[3:0]

    wire we = in_valid && in_ready;
    for (genvar c = 0; c < NC; c++) begin : g_copy
        for (genvar b = 0; b < NB; b++) begin : g_bank
            logic [7:0] mem [BDEPTH];
`ifdef LZ77_SIM_INIT
            initial for (int i = 0; i < BDEPTH; i++) mem[i] = 8'h00;
`endif
            // byte rd_pos + ((b - rd_pos) mod 16) lives in this bank
            wire [BAW-1:0] ra = BAW'((rd_pos[c] >> 4) + ((b < rd_pos[c][3:0]) ? 1 : 0));
            wire [BAW-1:0] wa = BAW'(wr_pos >> 4);
            always_ff @(posedge clk) begin
                if (we && wr_pos[3:0] == 4'(b)) mem[wa] <= in_data;
                bank_q[c][b] <= mem[ra];
            end
        end
        always_ff @(posedge clk) rd_rot[c] <= rd_pos[c][3:0];
    end

    // rotate a copy's banks into string order: byte k = bank[(rot + k) mod 16]
    function automatic logic [NB-1:0][7:0] rotate(input logic [NB-1:0][7:0] q, input logic [3:0] r);
        for (int k = 0; k < NB; k++) rotate[k] = q[4'(r + 4'(k))];
    endfunction
    // number of leading equal bytes (0..16)
    function automatic logic [4:0] lead_eq(input logic [NB-1:0][7:0] a, input logic [NB-1:0][7:0] b);
        logic stop;
        lead_eq = 5'd0; stop = 1'b0;
        for (int k = 0; k < NB; k++) begin
            if (!stop && a[k] == b[k]) lead_eq = lead_eq + 5'd1;
            else stop = 1'b1;
        end
    endfunction

    logic [NC-1:0][NB-1:0][7:0] str;
    for (genvar c = 0; c < NC; c++) begin : g_rot
        assign str[c] = rotate(bank_q[c], rd_rot[c]);
    end

    // ------------------------------------------------------------ hash table
    logic [WAYS-1:0][15:0] ht [1 << HBITS];
`ifdef LZ77_SIM_INIT
    initial for (int i = 0; i < (1 << HBITS); i++) ht[i] = '0;
`endif
    logic [HBITS-1:0]      h_rd, h_wr;
    logic                  ht_we;
    logic [WAYS-1:0][15:0] ht_q, ht_wd;
    always_ff @(posedge clk) begin
        if (ht_we) ht[h_wr] <= ht_wd;
        ht_q <= ht[h_rd];
    end

    logic [NB-1:0][7:0] cur_str;
    wire  [31:0] key  = {str[SELF][3], str[SELF][2], str[SELF][1], str[SELF][0]};
    wire  [31:0] hmul = key * 32'd2654435761;
    assign h_rd = hmul[31 -: HBITS];

    // ------------------------------------------------------------ candidate evaluation
    wire [PW-1:0] rem = end_seen ? (total - cur) : PW'(MAXLEN + 1);   // bytes left in block
    logic [WAYS-1:0][15:0] cdist;
    logic [WAYS-1:0][4:0]  clen;
    logic [WAYS-1:0]       cvalid;
    always_comb begin
        for (int i = 0; i < WAYS; i++) begin
            cvalid[i] = (cdist[i] != 16'd0) && (cdist[i] <= 16'(DMAX)) &&
                        ((cur >> 16) != 0 || cdist[i] <= cur[15:0]);
            clen[i]   = lead_eq(str[i], cur_str);
            if (PW'(clen[i]) > rem) clen[i] = 5'(rem);
            if (!cvalid[i]) clen[i] = 5'd0;
        end
    end
    // longest wins, ties -> lowest way (most recent); balanced tree
    localparam int TW = WAYS;
    logic [4:0]  best_len;
    logic [15:0] best_dist;
    always_comb begin
        logic [TW-1:0][4:0]  tl;
        logic [TW-1:0][15:0] td;
        tl = clen; td = cdist;
        for (int lv = 0; lv < $clog2(TW); lv++) begin
            for (int i = 0; i < TW / 2; i++) if (i < (TW >> (lv + 1))) begin
                if (tl[2*i+1] > tl[2*i]) begin
                    tl[i] = tl[2*i+1]; td[i] = td[2*i+1];
                end else begin
                    tl[i] = tl[2*i];   td[i] = td[2*i];
                end
            end
        end
        best_len = tl[0]; best_dist = td[0];
    end

    // extension compare: copy 0 holds the candidate side, SELF the current side
    wire [4:0] ext_n = lead_eq(str[0], str[SELF]);
    logic [PW-1:0] ext_add, ext_cap;
    always_comb begin
        ext_cap = PW'(MAXLEN) - mlen;
        if (rem - mlen < ext_cap) ext_cap = rem - mlen;
        ext_add = PW'(ext_n);
        if (ext_add > ext_cap) ext_add = ext_cap;
    end

    // ------------------------------------------------------------ control
    assign in_ready = !rst && !end_seen && (wr_pos < cur + PW'(AHEAD));
    wire have_str  = (wr_pos >= cur + PW'(NB)) || end_seen;
    wire have_ext  = (wr_pos >= cur + mlen + PW'(NB)) || end_seen;

    always_comb begin
        rd_pos = '0;
        for (int i = 0; i < WAYS; i++) rd_pos[i] = {cur[PW-1:16], ht_q[i]};   // low bits only matter
        rd_pos[0]    = (st == S_EXT_WAIT) ? (cur + mlen - PW'(m_dist)) : {cur[PW-1:16], ht_q[0]};
        rd_pos[SELF] = (st == S_EXT_WAIT) ? (cur + mlen) : cur;
    end

    always_ff @(posedge clk) begin
        ht_we <= 1'b0;
        if (rst) begin
            st <= S_WAIT; wr_pos <= '0; cur <= '0; total <= '0; end_seen <= 1'b0;
            out_valid <= 1'b0; mlen <= '0;
        end else begin
            if (we) begin
                wr_pos <= wr_pos + 1'b1;
                if (in_last) begin end_seen <= 1'b1; total <= wr_pos + 1'b1; end
            end
            if (out_pop) out_valid <= 1'b0;
            case (st)
                // SELF copy reads cur continuously while waiting
                S_WAIT: if (end_seen && cur == total) st <= S_END;
                        else if (have_str) st <= S_HASH;
                S_HASH: begin                       // SELF data valid -> hash, read bucket
                    cur_str <= str[SELF];
                    h_wr    <= h_rd;
                    st      <= S_CAND;
                end
                S_CAND: begin                       // bucket valid -> candidate reads issued
                    for (int i = 0; i < WAYS; i++) cdist[i] <= cur[15:0] - ht_q[i];
                    ht_wd  <= {ht_q[WAYS-2:0], cur[15:0]};
                    ht_we  <= 1'b1;
                    st     <= S_CMP;
                end
                S_CMP: begin                        // candidate strings valid
                    m_dist <= best_dist;
                    if (rem >= PW'(MINLEN) && best_len >= 5'(MINLEN)) begin
                        mlen <= PW'(best_len);
                        st   <= st_t'((best_len == 5'(NB) && rem > PW'(NB)) ? S_EXT_WAIT : S_EMIT);
                    end else begin
                        mlen <= PW'(1);
                        st   <= S_EMIT;
                    end
                    m_lit <= cur_str[0];
                end
                S_EXT_WAIT: if (have_ext) st <= S_EXT_CMP;   // reads issued this cycle
                S_EXT_CMP: begin
                    mlen <= mlen + ext_add;
                    st   <= st_t'((ext_n == 5'(NB) && ext_add == PW'(NB) && mlen + ext_add < PW'(MAXLEN) &&
                             mlen + ext_add < rem) ? S_EXT_WAIT : S_EMIT);
                end
                S_EMIT: if (!out_valid || out_pop) begin
                    out_valid <= 1'b1;
                    out_type  <= (mlen == PW'(1)) ? 2'd0 : 2'd1;
                    out_len   <= 8'(mlen);
                    out_lit   <= m_lit;
                    out_dist  <= m_dist;
                    cur       <= cur + mlen;
                    st        <= S_WAIT;
                end
                S_END: if (!out_valid || out_pop) begin
                    out_valid <= 1'b1;
                    out_type  <= 2'd2;
                    wr_pos <= '0; cur <= '0; total <= '0; end_seen <= 1'b0;
                    st <= S_WAIT;
                end
                default: st <= S_WAIT;
            endcase
        end
    end
endmodule
