// dedup_index: inline data deduplication engine with an on-chip fingerprint index.
//
// LANES independent byte streams are cut into content-defined chunks, every chunk is
// fingerprinted with SHA-256 and looked up in one shared index. Chunks seen before leave the
// engine as a reference only, new chunks leave with their data and are entered in the index.
//
// Lane
//   Chunker      Gear rolling hash h = (h << 1) + gear[byte], 64 bits, gear[i] = splitmix64(i).
//                A chunk of n bytes ends at a byte if it is the last of the object, or n = cfg_max,
//                or n >= cfg_min and the upper cfg_bits_s (n < cfg_avg) or cfg_bits_l (n >= cfg_avg)
//                bits of h are 0 (the two-threshold rule of FastCDC). A byte leaves h after 64 more,
//                so with cfg_min >= 64 a boundary depends on the data of its own chunk only.
//   SHA-256      one round per clock, 65 clocks per 64-byte block, padding inserted by the lane.
//   Buffer       2^BUF_AW 32-bit words; holds a chunk until the index has decided.
// Index
//   2^BKT_AW buckets of 4 slots; a slot is a 256-bit fingerprint and a 16-bit reference count
//   (0 = free). A fingerprint may live in bucket fp[BKT_AW-1:0] or fp[32 +: BKT_AW]; a new one
//   goes to the bucket with more free slots (the first on ties), lowest free slot. The chunk id
//   is its place, {bucket, slot}. A duplicate increments the count; 65535 is sticky.
//   When both buckets are full the chunk is passed on as unique but not indexed.
//   Counting Bloom filter: 4 banks of 2^(BKT_AW+2) 4-bit counters (15 is sticky). When it shows
//   that a fingerprint is new, the fingerprint memories are not read. It never changes a result.
//   Requests are served one at a time, so equal chunks in different lanes are resolved in order.
//
// Interfaces (all valid/ready)
//   in_*       per lane one byte per beat, in_last marks the last byte of an object (>= 1 byte).
//   out_*      packets of 32-bit words, out_sop/out_eop on the first/last word:
//                0      {unique, indexed, last chunk of the object, 5'd0, 4'(lane), 3'd0, 17'(bytes)}
//                1      chunk id (0 if not indexed)
//                2..9   SHA-256 fingerprint, most significant word first
//                10..   unique chunks only: the data, first byte in [31:24], zero-padded
//              Packets of a lane keep the order of its chunks. A reference may leave before the
//              packet with the data if that belongs to another lane.
//   rel_*      drop one reference to chunk rel_id. rel_done pulses with rel_ok (0: the id was not
//              in use) and rel_freed (that was the last reference; the id may be reused).
//   stat_sel   0 chunks, 1 duplicates, 2 unique but not indexed, 3 lookups answered by the Bloom
//              filter alone, 4 Bloom false positives, 5 bytes in, 6 bytes of duplicates, 7 zero.
// cfg_* must be stable while data is in flight: 64 <= cfg_min <= cfg_avg <= cfg_max,
//   cfg_max <= 65536 and cfg_max <= 2^(BUF_AW+2), 1 <= cfg_bits_* <= 31.
// Rate: one byte per clock and lane, less one clock per 64-byte block and about 100 clocks per
//   chunk of SHA padding, as long as the chunk buffer has room and fewer than 8 chunks wait: with
//   cfg_max near 2^(BUF_AW+2) a lane waits for its own packets.
// After rst the index is cleared for 2^BKT_AW clocks (ready low).
// Restrictions: LANES a power of 2, 2..16; 3 <= BKT_AW <= 18; 5 <= BUF_AW <= 16.

// ---------------------------------------------------------------------------- SHA-256
// Words arrive padded; w_last marks the last word of a message. digest is valid with done.
module dd_sha256 (
    input  logic         clk,
    input  logic         rst,
    input  logic         w_valid,
    output logic         w_ready,
    input  logic [31:0]  w_data,
    input  logic         w_last,
    output logic         done,
    output logic [255:0] digest
);
    localparam logic [255:0] IV = {32'h6a09e667, 32'hbb67ae85, 32'h3c6ef372, 32'ha54ff53a,
                                   32'h510e527f, 32'h9b05688c, 32'h1f83d9ab, 32'h5be0cd19};
    function automatic logic [31:0] k256(input logic [5:0] t);
        case (t)
            6'd0:  k256 = 32'h428a2f98; 6'd1:  k256 = 32'h71374491; 6'd2:  k256 = 32'hb5c0fbcf; 6'd3:  k256 = 32'he9b5dba5;
            6'd4:  k256 = 32'h3956c25b; 6'd5:  k256 = 32'h59f111f1; 6'd6:  k256 = 32'h923f82a4; 6'd7:  k256 = 32'hab1c5ed5;
            6'd8:  k256 = 32'hd807aa98; 6'd9:  k256 = 32'h12835b01; 6'd10: k256 = 32'h243185be; 6'd11: k256 = 32'h550c7dc3;
            6'd12: k256 = 32'h72be5d74; 6'd13: k256 = 32'h80deb1fe; 6'd14: k256 = 32'h9bdc06a7; 6'd15: k256 = 32'hc19bf174;
            6'd16: k256 = 32'he49b69c1; 6'd17: k256 = 32'hefbe4786; 6'd18: k256 = 32'h0fc19dc6; 6'd19: k256 = 32'h240ca1cc;
            6'd20: k256 = 32'h2de92c6f; 6'd21: k256 = 32'h4a7484aa; 6'd22: k256 = 32'h5cb0a9dc; 6'd23: k256 = 32'h76f988da;
            6'd24: k256 = 32'h983e5152; 6'd25: k256 = 32'ha831c66d; 6'd26: k256 = 32'hb00327c8; 6'd27: k256 = 32'hbf597fc7;
            6'd28: k256 = 32'hc6e00bf3; 6'd29: k256 = 32'hd5a79147; 6'd30: k256 = 32'h06ca6351; 6'd31: k256 = 32'h14292967;
            6'd32: k256 = 32'h27b70a85; 6'd33: k256 = 32'h2e1b2138; 6'd34: k256 = 32'h4d2c6dfc; 6'd35: k256 = 32'h53380d13;
            6'd36: k256 = 32'h650a7354; 6'd37: k256 = 32'h766a0abb; 6'd38: k256 = 32'h81c2c92e; 6'd39: k256 = 32'h92722c85;
            6'd40: k256 = 32'ha2bfe8a1; 6'd41: k256 = 32'ha81a664b; 6'd42: k256 = 32'hc24b8b70; 6'd43: k256 = 32'hc76c51a3;
            6'd44: k256 = 32'hd192e819; 6'd45: k256 = 32'hd6990624; 6'd46: k256 = 32'hf40e3585; 6'd47: k256 = 32'h106aa070;
            6'd48: k256 = 32'h19a4c116; 6'd49: k256 = 32'h1e376c08; 6'd50: k256 = 32'h2748774c; 6'd51: k256 = 32'h34b0bcb5;
            6'd52: k256 = 32'h391c0cb3; 6'd53: k256 = 32'h4ed8aa4a; 6'd54: k256 = 32'h5b9cca4f; 6'd55: k256 = 32'h682e6ff3;
            6'd56: k256 = 32'h748f82ee; 6'd57: k256 = 32'h78a5636f; 6'd58: k256 = 32'h84c87814; 6'd59: k256 = 32'h8cc70208;
            6'd60: k256 = 32'h90befffa; 6'd61: k256 = 32'ha4506ceb; 6'd62: k256 = 32'hbef9a3f7; default: k256 = 32'hc67178f2;
        endcase
    endfunction
    function automatic logic [31:0] ror(input logic [31:0] x, input int n);
        ror = (x >> n) | (x << (32 - n));
    endfunction

    // stage A: message schedule and round constant; stage B: round
    logic [15:0][31:0] w;                     // w[0] is the oldest word
    logic [5:0]        t;
    logic              msg_last, a_go, b_go, b_end, fold;
    logic [31:0]       wt, kw;
    logic [31:0]       a, b, c, d, e, f, g, h;
    logic [7:0][31:0]  hv;                    // hv[7] = H0
    logic [31:0]       t1, t2;
    logic              gap;                   // clock between two blocks, for the final addition

    assign w_ready = (t < 16) && !gap;
    assign a_go    = !gap && ((t >= 16) || w_valid);
    assign wt = (t < 16) ? w_data
              : (ror(w[14], 17) ^ ror(w[14], 19) ^ (w[14] >> 10)) + w[9]
              + (ror(w[1], 7) ^ ror(w[1], 18) ^ (w[1] >> 3)) + w[0];
    assign t1 = h + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + kw;
    assign t2 = (ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));

    logic [7:0][31:0] sum;
    assign sum[7] = hv[7] + a;
    assign sum[6] = hv[6] + b;
    assign sum[5] = hv[5] + c;
    assign sum[4] = hv[4] + d;
    assign sum[3] = hv[3] + e;
    assign sum[2] = hv[2] + f;
    assign sum[1] = hv[1] + g;
    assign sum[0] = hv[0] + h;

    always_ff @(posedge clk) begin
        gap   <= a_go && (t == 63);
        b_go  <= a_go;
        b_end <= a_go && (t == 63);
        fold  <= b_end;
        done  <= 1'b0;
        if (a_go) begin
            t  <= t + 1'b1;
            w  <= {wt, w[15:1]};
            kw <= wt + k256(t);
            if (t == 15) msg_last <= w_last;
        end
        if (b_go) begin
            h <= g; g <= f; f <= e; e <= d + t1;
            d <= c; c <= b; b <= a; a <= t1 + t2;
        end
        if (fold) begin
            digest <= sum;
            done   <= msg_last;
            hv     <= msg_last ? IV : sum;
            {a, b, c, d, e, f, g, h} <= msg_last ? IV : sum;
        end
        if (rst) begin
            t    <= '0;
            gap  <= 1'b0;
            b_go <= 1'b0;
            b_end <= 1'b0;
            fold <= 1'b0;
            done <= 1'b0;
            hv   <= IV;
            {a, b, c, d, e, f, g, h} <= IV;
        end
    end
endmodule


// ---------------------------------------------------------------------------- lane
module dd_lane #(
    parameter int LANE   = 0,
    parameter int BUF_AW = 15,
    parameter int IDW    = 18
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         run,                 // index is initialized
    input  logic [16:0]  cfg_min,
    input  logic [16:0]  cfg_avg,
    input  logic [16:0]  cfg_max,
    input  logic [31:0]  mask_s,
    input  logic [31:0]  mask_l,
    input  logic         in_valid,
    output logic         in_ready,
    input  logic [7:0]   in_data,
    input  logic         in_last,
    // index
    output logic         rq_valid,
    output logic [255:0] rq_fp,
    output logic [16:0]  rq_len,
    input  logic         rs_valid,
    input  logic         rs_unique,
    input  logic         rs_indexed,
    input  logic [IDW-1:0] rs_id,
    // output packets
    output logic         o_req,               // packet ready; words follow while o_gnt
    input  logic         o_gnt,
    output logic         o_valid,
    input  logic         o_ready,
    output logic [31:0]  o_data,
    output logic         o_sop,
    output logic         o_eop,
    output logic         byte_in              // statistics
);
    // ------------------------------------------------------------ rolling hash, cut decision
    logic [63:0] gear [0:255];
    function automatic logic [63:0] splitmix64(input int i);
        logic [63:0] z;
        z = 64'(i + 1) * 64'h9e3779b97f4a7c15;
        z = (z ^ (z >> 30)) * 64'hbf58476d1ce4e5b9;
        z = (z ^ (z >> 27)) * 64'h94d049bb133111eb;
        splitmix64 = z ^ (z >> 31);
    endfunction
    initial for (int i = 0; i < 256; i++) gear[i] = splitmix64(i);

    logic        go;                          // the pipeline moves
    logic        s1_v, s1_last, s2_v, s2_last;
    logic [7:0]  s1_b, s2_b;
    logic [63:0] gq, h;
    logic [16:0] cnt, size;                   // bytes of the chunk before / including s2
    logic        cut, s2_take, sink_ok;
    assign in_ready = go && run;
    assign byte_in  = in_valid && in_ready;
    always_ff @(posedge clk) begin
        if (go) gq <= gear[in_data];
    end
    always_ff @(posedge clk) begin
        if (go) begin
            s1_v    <= byte_in;
            s1_b    <= in_data;
            s1_last <= in_last;
            s2_v    <= s1_v;
            s2_b    <= s1_b;
            s2_last <= s1_last;
            if (s1_v) h <= {h[62:0], 1'b0} + gq;
        end
        if (s2_take) cnt <= cut ? '0 : size;
        if (rst) begin
            s1_v <= 1'b0;
            s2_v <= 1'b0;
            cnt  <= '0;
            h    <= '0;
        end
    end
    assign size    = cnt + 1'b1;
    assign cut     = s2_last || (size == cfg_max)
                   || (size >= cfg_min && (h[63:32] & (size < cfg_avg ? mask_s : mask_l)) == 0);
    assign s2_take = s2_v && sink_ok;
    assign go      = !s2_v || sink_ok;

    // ------------------------------------------------------------ word packer and SHA padding
    typedef enum logic [2:0] { P_DATA, P_ONE, P_ZERO, P_LENH, P_LENL } pstate_t;
    pstate_t     ps;
    logic [7:0]  p0, p1, p2;                  // up to three bytes waiting for a full word
    logic [3:0]  widx;                        // word position in the SHA block
    logic [16:0] mlen;
    logic [31:0] dword, sword;
    logic        word_end, wf_push, wf_ok, wf_last, desc_ok, buf_ok;
    logic [32:0] wf_in;
    logic [1:0]  bpos;
    assign bpos = cnt[1:0];
    always_comb begin
        case (bpos)                           // data word, zero-padded, and the same with the 1 bit
            2'd0:    begin dword = {s2_b, 24'd0};             sword = {s2_b, 24'h800000};       end
            2'd1:    begin dword = {p0, s2_b, 16'd0};         sword = {p0, s2_b, 16'h8000};     end
            2'd2:    begin dword = {p0, p1, s2_b, 8'd0};      sword = {p0, p1, s2_b, 8'h80};  end
            default: begin dword = {p0, p1, p2, s2_b};        sword = {p0, p1, p2, s2_b};      end
        endcase
    end
    assign word_end = (bpos == 2'd3) || cut;
    assign sink_ok  = (ps == P_DATA) && (!word_end || (wf_ok && buf_ok)) && (!cut || desc_ok);
    always_comb begin
        wf_push = 1'b0;
        wf_last = 1'b0;
        wf_in   = {1'b0, 32'd0};
        case (ps)
            P_DATA:  begin wf_push = s2_take && word_end; wf_in = {1'b0, cut ? sword : dword}; end
            P_ONE:   begin wf_push = wf_ok; wf_in = {1'b0, 32'h80000000}; end
            P_ZERO:  begin wf_push = wf_ok && (widx != 14); end
            P_LENH:  begin wf_push = wf_ok; end
            default: begin wf_push = wf_ok; wf_in = {1'b1, 12'd0, mlen, 3'd0}; end
        endcase
    end
    always_ff @(posedge clk) begin
        if (s2_take) case (bpos)
            2'd0:    p0 <= s2_b;
            2'd1:    p1 <= s2_b;
            default: p2 <= s2_b;
        endcase
        if (wf_push) widx <= widx + 1'b1;
        case (ps)
            P_DATA: if (s2_take && cut) begin
                mlen <= size;
                ps   <= (bpos == 2'd3) ? P_ONE : P_ZERO;
            end
            P_ONE:  if (wf_ok) ps <= P_ZERO;
            P_ZERO: if (widx == 14) ps <= P_LENH;
            P_LENH: if (wf_ok) ps <= P_LENL;
            default: if (wf_ok) ps <= P_DATA;
        endcase
        if (rst) begin
            ps   <= P_DATA;
            widx <= '0;
        end
    end

    // SHA word queue: two blocks
    logic [32:0] wfm [0:31];
    logic [32:0] wq;
    logic [5:0]  wf_n;                        // words in the memory
    logic [4:0]  wf_w, wf_r;
    logic        wq_v, wf_pop, sha_ready;
    assign wf_ok  = (wf_n < 32);
    assign wf_pop = (wf_n != 0) && (!wq_v || sha_ready);
    always_ff @(posedge clk) begin
        if (wf_push) wfm[wf_w] <= wf_in;
        if (wf_pop)  wq <= wfm[wf_r];
    end
    always_ff @(posedge clk) begin
        if (wf_push) wf_w <= wf_w + 1'b1;
        if (wf_pop)  wf_r <= wf_r + 1'b1;
        wf_n <= wf_n + 6'(wf_push) - 6'(wf_pop);
        if (wf_pop)         wq_v <= 1'b1;
        else if (sha_ready) wq_v <= 1'b0;
        if (rst) begin
            wf_w <= '0;
            wf_r <= '0;
            wf_n <= '0;
            wq_v <= 1'b0;
        end
    end
    logic         fp_v;
    logic [255:0] fp;
    dd_sha256 u_sha (.clk(clk), .rst(rst), .w_valid(wq_v), .w_ready(sha_ready), .w_data(wq[31:0]),
                     .w_last(wq[32]), .done(fp_v), .digest(fp));

    // ------------------------------------------------------------ chunk buffer and descriptors
    // Length at the cut and fingerprint when it is ready go to two queues with common read pointer.
    logic [31:0]       bmem [0:(1<<BUF_AW)-1];
    logic [31:0]       bq;
    logic [BUF_AW-1:0] bw, br;
    logic [BUF_AW:0]   used;                  // words not yet released
    logic              bre, free;
    logic [14:0]       words;                 // data words of the current chunk
    logic [17:0]       dl_mem [0:7];
    logic [255:0]      df_mem [0:7];
    logic [17:0]       dl_q;
    logic [255:0]      df_q;
    logic [2:0]        dl_w, df_w, d_r;
    logic [3:0]        dl_n, df_n;            // chunks cut / fingerprinted and not finished
    logic              d_pop;
    logic              b_we;
    assign buf_ok  = !used[BUF_AW];
    assign desc_ok = !dl_n[3];
    assign b_we    = s2_take && word_end;
    always_ff @(posedge clk) begin
        if (b_we) bmem[bw] <= dword;
        if (bre)  bq <= bmem[br];
    end
    always_ff @(posedge clk) begin
        if (s2_take && cut) dl_mem[dl_w] <= {s2_last, size};
        dl_q <= dl_mem[d_r];
    end
    always_ff @(posedge clk) begin
        if (fp_v) df_mem[df_w] <= fp;
        df_q <= df_mem[d_r];
    end
    always_ff @(posedge clk) begin
        if (b_we) bw <= bw + 1'b1;
        used <= used + (BUF_AW+1)'(b_we) - (free ? (BUF_AW+1)'(words) : '0);
        if (s2_take && cut) dl_w <= dl_w + 1'b1;
        if (fp_v)  df_w <= df_w + 1'b1;
        if (d_pop) d_r  <= d_r + 1'b1;
        dl_n <= dl_n + 4'(s2_take && cut) - 4'(d_pop);
        df_n <= df_n + 4'(fp_v) - 4'(d_pop);
        if (rst) begin
            bw   <= '0;
            used <= '0;
            dl_w <= '0;
            df_w <= '0;
            d_r  <= '0;
            dl_n <= '0;
            df_n <= '0;
        end
    end

    // ------------------------------------------------------------ lookup and packet output
    typedef enum logic [2:0] { C_IDLE, C_LOAD, C_ASK, C_HEAD, C_DATA } cstate_t;
    cstate_t        cs;
    logic           unique_r, indexed_r;
    logic [IDW-1:0] id_r;
    logic [3:0]     hidx;
    logic [14:0]    left;                     // data words still to be sent
    logic [BUF_AW-1:0] start;                 // buffer address of the current chunk
    logic           take;
    assign words    = 15'((dl_q[16:0] + 17'd3) >> 2);
    assign rq_valid = (cs == C_ASK);
    assign rq_fp    = df_q;
    assign rq_len   = dl_q[16:0];
    assign o_req    = (cs == C_HEAD) || (cs == C_DATA);
    assign o_valid  = o_req && o_gnt;
    assign take     = o_valid && o_ready;
    assign o_sop    = (cs == C_HEAD) && (hidx == 0);
    assign o_eop    = (cs == C_DATA) ? (left == 1) : (hidx == 9 && !unique_r);
    always_comb begin
        if (cs == C_DATA)    o_data = bq;
        else if (hidx == 0)  o_data = {unique_r, indexed_r, dl_q[17], 5'd0, 4'(LANE), 3'd0, dl_q[16:0]};
        else if (hidx == 1)  o_data = 32'(id_r);
        else                 o_data = df_q[32*(4'd9 - hidx) +: 32];
    end
    // the data word after the one being sent is always being read
    assign bre   = take && ((cs == C_HEAD && hidx == 9) || cs == C_DATA);
    assign free  = take && o_eop;
    assign d_pop = free;
    always_ff @(posedge clk) begin
        if (bre) br <= br + 1'b1;
        case (cs)
            C_IDLE: if (df_n != 0) cs <= C_LOAD;
            C_LOAD: cs <= C_ASK;              // queue outputs are valid from the next clock on
            C_ASK: if (rs_valid) begin
                unique_r  <= rs_unique;
                indexed_r <= rs_indexed;
                id_r      <= rs_id;
                hidx      <= '0;
                left      <= words;
                cs        <= C_HEAD;
            end
            C_HEAD: if (take) begin
                hidx <= hidx + 1'b1;
                if (hidx == 9) cs <= unique_r ? C_DATA : C_IDLE;
            end
            default: if (take) begin
                left <= left - 1'b1;
                if (left == 1) cs <= C_IDLE;
            end
        endcase
        if (free) begin
            start <= start + BUF_AW'(words);
            br    <= start + BUF_AW'(words);
        end
        if (rst) begin
            cs    <= C_IDLE;
            start <= '0;
            br    <= '0;
        end
    end
endmodule


// ---------------------------------------------------------------------------- index
module dd_index #(
    parameter int LANES  = 4,
    parameter int BKT_AW = 16,
    localparam int LW  = $clog2(LANES),
    localparam int IDW = BKT_AW + 2
) (
    input  logic                    clk,
    input  logic                    rst,
    output logic                    run,
    input  logic [LANES-1:0]        rq_valid,
    input  logic [LANES-1:0][255:0] rq_fp,
    output logic [LANES-1:0]        rs_valid,
    output logic                    rs_unique,
    output logic                    rs_indexed,
    output logic [IDW-1:0]          rs_id,
    output logic [LW-1:0]           rs_lane,
    output logic                    ev_neg,       // with rs_valid: Bloom filter said new
    output logic                    ev_false,     // ... said known, but the index did not have it
    input  logic                    rel_valid,
    output logic                    rel_ready,
    input  logic [IDW-1:0]          rel_id,
    output logic                    rel_done,
    output logic                    rel_ok,
    output logic                    rel_freed
);
    typedef enum logic [3:0] {
        X_INIT, X_IDLE, X_L1, X_L2, X_L3, X_L4, X_L5, X_HIT, X_NEW, X_R1, X_R2, X_R3, X_R4, X_R5
    } xstate_t;
    xstate_t           xs;
    logic [BKT_AW-1:0] init_a;
    logic [255:0]      fp;
    logic [LW-1:0]     lane, rr, pick;
    logic              any, rel_last;
    logic [IDW-1:0]    rid;
    logic [BKT_AW-1:0] b1, b2;
    assign b1  = fp[BKT_AW-1:0];
    assign b2  = fp[32 +: BKT_AW];
    assign run = (xs != X_INIT);

    // round robin among the lanes, starting after the last one served
    always_comb begin
        any  = 1'b0;
        pick = rr;
        for (int i = LANES; i > 0; i--) begin
            if (rq_valid[LW'(rr + i)]) begin
                any  = 1'b1;
                pick = LW'(rr + i);
            end
        end
    end
    assign rel_ready = (xs == X_IDLE) && !(rel_last && any);

    // ------------------------------------------------------------ memories
    logic [BKT_AW-1:0]  ref_ra, ref_wa, fp_ra;
    logic [3:0]         ref_we, fp_we;        // per slot
    logic [15:0]        ref_wd;
    logic [3:0][15:0]   rq, r1, r2;
    logic [3:0][255:0]  fq;
    logic               fp_re;
    logic [3:0][15:0]   blq, blw, bld;        // four counters per word and bank
    logic               bl_we;
    logic [3:0][BKT_AW+1:0] bh;               // Bloom hash per bank {word, counter}
    logic [3:0][3:0]    blc;                  // the selected counter
    genvar s, k;
    generate
        for (s = 0; s < 4; s = s + 1) begin : g_slot
            logic [15:0]  rmem [0:(1<<BKT_AW)-1];
            logic [255:0] fmem [0:(1<<BKT_AW)-1];
            logic [15:0]  rmq;
            logic [255:0] fmq;
            always_ff @(posedge clk) begin
                if (ref_we[s]) rmem[ref_wa] <= ref_wd;
                rmq <= rmem[ref_ra];
            end
            always_ff @(posedge clk) begin
                if (fp_we[s]) fmem[ref_wa] <= fp;
                if (fp_re)    fmq <= fmem[fp_ra];
            end
            assign rq[s] = rmq;
            assign fq[s] = fmq;
        end
        for (k = 0; k < 4; k = k + 1) begin : g_bloom
            logic [15:0]       bmem [0:(1<<BKT_AW)-1];
            logic [15:0]       bmq;
            logic [BKT_AW-1:0] bwa;
            assign bh[k] = fp[64 + 32*k +: BKT_AW+2];
            assign bwa   = (xs == X_INIT) ? init_a : bh[k][BKT_AW+1:2];
            always_ff @(posedge clk) begin
                if (bl_we) bmem[bwa] <= bld[k];
                bmq <= bmem[bh[k][BKT_AW+1:2]];
            end
            assign blq[k] = bmq;
            assign blc[k] = blw[k][4*bh[k][1:0] +: 4];
            // +1 for a new entry, -1 for a freed one; 15 stays
            logic [15:0] one;
            assign one    = 16'd1 << {bh[k][1:0], 2'b00};
            assign bld[k] = (xs == X_INIT) ? 16'd0 : (blc[k] == 4'd15) ? blw[k]
                          : (xs == X_NEW) ? blw[k] + one : blw[k] - one;
        end
    endgenerate

    // ------------------------------------------------------------ decision logic
    logic        maybe;
    logic [3:0]  m1, m2, e1, e2;              // slot matches, slot free, first / second bucket
    logic [2:0]  n1, n2;
    logic        use2, full;
    logic [1:0]  hslot, nslot;
    logic [15:0] hcount;
    logic [15:0] rcount;
    logic        freed;
    function automatic logic [1:0] first(input logic [3:0] x);
        first = x[0] ? 2'd0 : x[1] ? 2'd1 : x[2] ? 2'd2 : 2'd3;
    endfunction
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            e1[i] = (r1[i] == 0);
            e2[i] = (r2[i] == 0);
        end
        n1     = 3'(e1[0]) + 3'(e1[1]) + 3'(e1[2]) + 3'(e1[3]);
        n2     = 3'(e2[0]) + 3'(e2[1]) + 3'(e2[2]) + 3'(e2[3]);
        use2   = (n2 > n1);
        full   = (e1 == 0) && (e2 == 0);
        nslot  = first(use2 ? e2 : e1);
        hslot  = first((m1 != 0) ? m1 : m2);
        hcount = (m1 != 0) ? r1[hslot] : r2[hslot];
        freed  = (rcount == 16'd1);
    end

    always_comb begin
        ref_ra = b1;
        fp_ra  = b1;
        fp_re  = 1'b0;
        ref_wa = b1;
        ref_we = 4'd0;
        fp_we  = 4'd0;
        ref_wd = 16'd1;
        bl_we  = 1'b0;
        case (xs)
            X_INIT: begin ref_wa = init_a; ref_we = 4'hf; ref_wd = '0; bl_we = 1'b1; end
            X_L2:   ref_ra = b2;
            X_L3:   fp_re = maybe;
            X_L4:   begin fp_ra = b2; fp_re = maybe; end
            X_HIT:  if ((m1 | m2) != 0) begin
                ref_wa = (m1 != 0) ? b1 : b2;
                ref_we = 4'd1 << hslot;
                ref_wd = (hcount == 16'hffff) ? hcount : hcount + 1'b1;
            end
            X_NEW:  if (!full) begin
                ref_wa = use2 ? b2 : b1;
                ref_we = 4'd1 << nslot;
                fp_we  = 4'd1 << nslot;
                bl_we  = 1'b1;
            end
            X_R1:   begin ref_ra = rid[IDW-1:2]; fp_ra = rid[IDW-1:2]; fp_re = 1'b1; end
            X_R3:   begin
                ref_wa = rid[IDW-1:2];
                ref_we = (rcount != 0 && rcount != 16'hffff) ? 4'd1 << rid[1:0] : 4'd0;
                ref_wd = rcount - 1'b1;
            end
            X_R5:   bl_we = freed;
            default: ;
        endcase
    end

    always_ff @(posedge clk) begin
        rs_valid <= '0;
        rel_done <= 1'b0;
        case (xs)
            X_INIT: begin
                init_a <= init_a + 1'b1;
                if (&init_a) xs <= X_IDLE;
            end
            X_IDLE: begin
                if (rel_valid && rel_ready) begin
                    rid      <= rel_id;
                    rel_last <= 1'b1;
                    xs       <= X_R1;
                end else if (any && rs_valid == 0) begin
                    fp       <= rq_fp[pick];
                    lane     <= pick;
                    rr       <= pick;
                    rel_last <= 1'b0;
                    xs       <= X_L1;
                end
            end
            // lookup: Bloom counters and both sets of counts, then the fingerprints if needed
            X_L1: xs <= X_L2;
            X_L2: begin
                blw <= blq;
                r1  <= rq;
                xs  <= X_L3;
            end
            X_L3: begin
                r2 <= rq;
                m1 <= '0;
                m2 <= '0;
                xs <= maybe ? X_L4 : X_NEW;
            end
            X_L4: begin
                for (int i = 0; i < 4; i++) m1[i] <= (fq[i] == fp) && (r1[i] != 0);
                xs <= X_L5;
            end
            X_L5: begin
                for (int i = 0; i < 4; i++) m2[i] <= (fq[i] == fp) && (r2[i] != 0);
                xs <= X_HIT;
            end
            X_HIT: begin
                if ((m1 | m2) != 0) begin
                    rs_valid[lane] <= 1'b1;
                    rs_unique      <= 1'b0;
                    rs_indexed     <= 1'b1;
                    rs_id          <= {(m1 != 0) ? b1 : b2, hslot};
                    xs             <= X_IDLE;
                end else xs <= X_NEW;
            end
            X_NEW: begin
                rs_valid[lane] <= 1'b1;
                rs_unique      <= 1'b1;
                rs_indexed     <= !full;
                rs_id          <= full ? '0 : {use2 ? b2 : b1, nslot};
                xs             <= X_IDLE;
            end
            // release: count and fingerprint, then the Bloom counters
            X_R1: xs <= X_R2;
            X_R2: begin
                rcount <= rq[rid[1:0]];
                fp     <= fq[rid[1:0]];
                xs     <= X_R3;
            end
            X_R3: xs <= X_R4;
            X_R4: begin
                blw <= blq;
                xs  <= X_R5;
            end
            default: begin
                rel_done  <= 1'b1;
                rel_ok    <= (rcount != 0);
                rel_freed <= freed;
                xs        <= X_IDLE;
            end
        endcase
        if (rst) begin
            xs       <= X_INIT;
            init_a   <= '0;
            rr       <= '0;
            rel_last <= 1'b0;
            rs_valid <= '0;
            rel_done <= 1'b0;
        end
    end
    assign maybe    = (blc[0] != 0) && (blc[1] != 0) && (blc[2] != 0) && (blc[3] != 0);
    assign rs_lane  = lane;
    assign ev_neg   = !maybe;
    assign ev_false = maybe && rs_unique;
endmodule


// ---------------------------------------------------------------------------- top
module dedup_index #(
    parameter int LANES  = 4,
    parameter int BKT_AW = 16,
    parameter int BUF_AW = 15,
    localparam int LW  = $clog2(LANES),
    localparam int IDW = BKT_AW + 2
) (
    input  logic                  clk,
    input  logic                  rst,
    input  logic [16:0]           cfg_min,
    input  logic [16:0]           cfg_avg,
    input  logic [16:0]           cfg_max,
    input  logic [4:0]            cfg_bits_s,
    input  logic [4:0]            cfg_bits_l,
    input  logic [LANES-1:0]      in_valid,
    output logic [LANES-1:0]      in_ready,
    input  logic [LANES-1:0][7:0] in_data,
    input  logic [LANES-1:0]      in_last,
    output logic                  out_valid,
    input  logic                  out_ready,
    output logic [31:0]           out_data,
    output logic                  out_sop,
    output logic                  out_eop,
    input  logic                  rel_valid,
    output logic                  rel_ready,
    input  logic [IDW-1:0]        rel_id,
    output logic                  rel_done,
    output logic                  rel_ok,
    output logic                  rel_freed,
    input  logic [2:0]            stat_sel,
    output logic [47:0]           stat
);
    logic [31:0] mask_s, mask_l;
    always_ff @(posedge clk) begin
        mask_s <= ~(32'hffffffff >> cfg_bits_s);
        mask_l <= ~(32'hffffffff >> cfg_bits_l);
    end

    logic                    run;
    logic [LANES-1:0]        rq_valid, rs_valid, o_req, o_gnt, o_valid, o_sop, o_eop, byte_in;
    logic [LANES-1:0][255:0] rq_fp;
    logic [LANES-1:0][16:0]  rq_len;
    logic [LANES-1:0][31:0]  o_data;
    logic                    rs_unique, rs_indexed, ev_neg, ev_false, o_ready;
    logic [IDW-1:0]          rs_id;
    logic [LW-1:0]           rs_lane;

    genvar i;
    generate for (i = 0; i < LANES; i = i + 1) begin : g_lane
        dd_lane #(.LANE(i), .BUF_AW(BUF_AW), .IDW(IDW)) u (
            .clk(clk), .rst(rst), .run(run),
            .cfg_min(cfg_min), .cfg_avg(cfg_avg), .cfg_max(cfg_max), .mask_s(mask_s), .mask_l(mask_l),
            .in_valid(in_valid[i]), .in_ready(in_ready[i]), .in_data(in_data[i]), .in_last(in_last[i]),
            .rq_valid(rq_valid[i]), .rq_fp(rq_fp[i]), .rq_len(rq_len[i]),
            .rs_valid(rs_valid[i]), .rs_unique(rs_unique), .rs_indexed(rs_indexed), .rs_id(rs_id),
            .o_req(o_req[i]), .o_gnt(o_gnt[i]), .o_valid(o_valid[i]), .o_ready(o_ready),
            .o_data(o_data[i]), .o_sop(o_sop[i]), .o_eop(o_eop[i]), .byte_in(byte_in[i]));
    end endgenerate

    dd_index #(.LANES(LANES), .BKT_AW(BKT_AW)) u_index (
        .clk(clk), .rst(rst), .run(run), .rq_valid(rq_valid), .rq_fp(rq_fp),
        .rs_valid(rs_valid), .rs_unique(rs_unique), .rs_indexed(rs_indexed), .rs_id(rs_id),
        .rs_lane(rs_lane), .ev_neg(ev_neg), .ev_false(ev_false),
        .rel_valid(rel_valid), .rel_ready(rel_ready), .rel_id(rel_id),
        .rel_done(rel_done), .rel_ok(rel_ok), .rel_freed(rel_freed));

    // ------------------------------------------------------------ output: round robin by packet
    logic          sel_v;
    logic [LW-1:0] sel, sel_n;
    logic          any;
    logic [31:0]   m_data;
    logic          m_valid, m_sop, m_eop;
    always_comb begin
        any   = 1'b0;
        sel_n = sel;
        for (int j = LANES; j > 0; j--) if (o_req[LW'(sel + j)]) begin
            any   = 1'b1;
            sel_n = LW'(sel + j);
        end
        m_data = '0;
        for (int j = 0; j < LANES; j++) begin
            o_gnt[j] = sel_v && (sel == j);
            if (o_gnt[j]) m_data = m_data | o_data[j];
        end
    end
    assign m_valid = |o_valid;
    assign m_sop   = |(o_valid & o_sop);
    assign m_eop   = |(o_valid & o_eop);
    assign o_ready = !out_valid || out_ready;
    always_ff @(posedge clk) begin
        if (!sel_v) begin
            sel   <= sel_n;
            sel_v <= any;
        end else if (m_valid && o_ready && m_eop) sel_v <= 1'b0;
        if (o_ready) begin
            out_valid <= m_valid;
            out_data  <= m_data;
            out_sop   <= m_sop;
            out_eop   <= m_eop;
        end
        if (rst) begin
            sel_v     <= 1'b0;
            sel       <= '0;
            out_valid <= 1'b0;
        end
    end

    // ------------------------------------------------------------ statistics
    logic [47:0]        n_chunk, n_dup, n_noidx, n_neg, n_false, n_bytes, n_saved;
    logic [LW:0]        nb, nb_sum;
    logic               rs_any;
    assign rs_any = |rs_valid;
    always_ff @(posedge clk) begin
        nb      <= nb_sum;
        n_bytes <= n_bytes + 48'(nb);
        if (rs_any) begin
            n_chunk <= n_chunk + 1'b1;
            if (!rs_unique)  begin
                n_dup   <= n_dup + 1'b1;
                n_saved <= n_saved + 48'(rq_len[rs_lane]);
            end
            if (rs_unique && !rs_indexed) n_noidx <= n_noidx + 1'b1;
            if (ev_neg)   n_neg   <= n_neg + 1'b1;
            if (ev_false) n_false <= n_false + 1'b1;
        end
        if (rst) begin
            nb      <= '0;
            n_chunk <= '0;
            n_dup   <= '0;
            n_noidx <= '0;
            n_neg   <= '0;
            n_false <= '0;
            n_bytes <= '0;
            n_saved <= '0;
        end
    end
    always_comb begin
        nb_sum = '0;
        for (int j = 0; j < LANES; j++) nb_sum = nb_sum + (LW+1)'(byte_in[j]);
        case (stat_sel)
            3'd0:    stat = n_chunk;
            3'd1:    stat = n_dup;
            3'd2:    stat = n_noidx;
            3'd3:    stat = n_neg;
            3'd4:    stat = n_false;
            3'd5:    stat = n_bytes;
            3'd6:    stat = n_saved;
            default: stat = '0;
        endcase
    end
endmodule
