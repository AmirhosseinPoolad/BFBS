// N-port cell switch: virtual output queues, prioritised iSLIP scheduler, crossbar, with a traffic
// generator and a checker on every port and a narrow host port for control, cell injection and capture.
//
//   generator i / host --> VOQ memory i --> crossbar --> checker j / mirror FIFO
//                             |   ^ match
//                             +-- occupancy --> iSLIP
//
// Time is divided into slots of 4 clocks. In a slot every input can store one cell, every input can send
// one cell and every output can receive one; a cell is 4 beats of W bits (128 bytes at the defaults).
// Full-rate line interfaces would need N*W pins in each direction, so the line side is on the chip: the
// generators offer Bernoulli or bursty traffic with uniform, partial or hot-spot destinations, the
// checkers verify order, contents and routing of every cell and measure latency.
//
// Queues: each input has one queue per destination and class (2 classes, 1 = high), 2^CELL_LOG cells
// each, in one memory. A cell that finds its queue full is dropped and counted before it gets a sequence
// number, so sequence numbers at an output are gapless per (source, class).
//
// Scheduler: iSLIP (McKeown 1999) with strict priorities, one iteration per clock, ITER = 1..4 iterations.
//   request: an unmatched input asks every output for which it has a cell, in the highest class it has
//   grant:   an unmatched output takes the highest class requested and in it the first input at or after
//            its pointer for that class
//   accept:  an input takes the highest class granted and in it the first output at or after its pointer
//   pointers move to one beyond the partner only if the grant was accepted, and only in iteration 1
// Requests of a slot count the cells accepted up to the previous slot. Outputs in PAUSE do not take part;
// a pause takes effect with the next slot, cells already matched still arrive.
//
// Cell: beat 0 word 0 = {host, class, src[4:0], dst[4:0], 4'd0, seq[15:0]}, word 1 = {16'h564f, ts[15:0]};
// all other words are pseudo-random: word k of beat b is X(k, b) with X(k, 0) = xs(word 0 ^ k*32'h9e3779b9),
// X(k, b) = xs(X(k, b-1)) and xs the 32-bit xorshift (13, 17, 5). ts is the slot in which the cell was
// generated (modulo 2^16). Host cells carry the words of the inject buffer except for these two header
// words (host = 1, seq = 0); their sequence and contents are not checked.
//
// Host port: one access per clock; read data follows 3 clocks after h_re with h_rvalid. Word addresses:
//   0x000 CTRL     w: 1 = start a run (ignored while running); statistics are cleared at the start,
//                     cells of an earlier run that are checked later count in the new one
//                  r: {ready, idle, running} = [2:0], [3] inject pending. idle: no run, no cell inside
//   0x001 SLOTS    w: run length in slots, 1..2^32-1 (0: start does nothing)
//   0x002 PAUSE    w: one bit per output
//   0x003 ITER     w: iterations - 1 (reset value 3)
//   0x004 MIRROR   w: {host cells only [9], enable [8], output [4:0]}: copy the cells arriving at one output
//                  into a FIFO of 64 cells. To be changed only while idle.
//   0x005 INJECT   w: {class [16], dst [12:8], input [4:0]}: send the inject buffer as one cell. It goes in
//                  the first slot in which the generator is silent and the queue has room. Ignored while
//                  pending; the buffer must not be written while pending. input must be below N.
//   0x006 CAPCNT   r: {cells not stored for lack of room [31:16], complete cells stored [15:0]}
//   0x007 CAPDATA  r: next captured word, word 0 of beat 0 first; a read of an empty FIFO returns 0
//   0x008 INSERT   w: {kind [9:8], input [4:0]}: damage the next generated cell of that input:
//                  0 payload bit, 1 sequence number skipped, 2 wrong dst in the header
//   0x010+t        r: matches made in iteration t+1 since the start of the run
//   0x100+x        w: inject buffer word x (beat = x / (W/32))
//   0x400+16*p+r   port p, w: 0 {burst-1 [31:24], rate [16:0]}: a burst starts in an idle slot with
//                             probability rate / 2^16
//                             1 {hot probability/256 [31:24], hot dst [20:16], mask [12:8], base [4:0]}:
//                             dst = hot, or base + (random & mask) modulo N; drawn per burst
//                             2 {high-class probability/256 [8:0]}  3 random seed, not 0
//                  r: 0 offered cells  1 dropped cells (as input)
//                     2,3 received cells class 0,1  4,5 sum of latencies class 0, low and high word
//                     6,7 the same for class 1  8 largest latency {class 1, class 0} in slots
//                     9 {sequence errors, damaged cells}  10 misrouted cells (as output)
// Latency counts slots from generation to the check, 4 with an empty switch; it is measured modulo 2^16.
// Error counts and the count of cells not stored in the mirror FIFO are 16 bits and saturate; the other
// counts are 32 bits, the latency sums 40 bits, and wrap.
//
// After reset the pointer memories are cleared for 2*N clocks; CTRL.ready is low meanwhile and accesses
// other than reads are ignored. Settings after reset: rate 0, bursts of 1, destinations uniform over all
// outputs, class 0, no pause, 4 iterations, mirror off. N is a power of two, 4..32; W a power of two, 128..1024.
module voq_switch #(
    parameter int N        = 32,
    parameter int W        = 256,
    parameter int CELL_LOG = 4
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        h_we,
    input  logic        h_re,
    input  logic [11:0] h_addr,
    input  logic [31:0] h_wdata,
    output logic        h_rvalid,
    output logic [31:0] h_rdata
);
    localparam int A  = $clog2(N);
    localparam int L  = W / 32;                       // words per beat
    localparam int LA = $clog2(L);
    localparam int Q  = 2 * N;                        // queues per input, index {class, dst}

    function automatic logic [31:0] xs(input logic [31:0] v);
        logic [31:0] a, b;
        a  = v ^ (v << 13);
        b  = a ^ (a >> 17);
        xs = b ^ (b << 5);
    endfunction

    // ------------------------------------------------------------ slot timing and clearing
    logic [1:0]  ph;
    logic [15:0] now;                                 // slot number
    logic [A:0]  clr_a;
    logic        ready;
    always_ff @(posedge clk) begin
        if (rst) begin
            ph <= '0; now <= '0; clr_a <= '0; ready <= 1'b0;
        end else begin
            ph <= ph + 1'b1;
            if (ph == 2'd3) now <= now + 1'b1;
            if (!ready) clr_a <= clr_a + 1'b1;
            if (clr_a == '1) ready <= 1'b1;
        end
    end

    // ------------------------------------------------------------ host registers
    logic          wr;
    logic [11:0]   wa;
    logic [31:0]   wd;
    logic          start_req, running, clear_stats;
    logic [31:0]   r_slots, slots_left;
    logic [N-1:0]  r_pause, pause;
    logic [1:0]    r_iter, iter;
    logic [4:0]    r_mport;
    logic          r_men, r_mhost;
    logic          inj_pend, inj_go, inj_rel;      // go: not yet accepted; pend: buffer still in use
    logic [4:0]    inj_port, inj_dst;
    logic          inj_cls;
    logic          idle;
    logic [N-1:0]  inj_acc;                           // input took the host cell

    always_ff @(posedge clk) begin
        wr <= h_we && ready && !rst;
        wa <= h_addr;
        wd <= h_wdata;
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            start_req <= 1'b0; running <= 1'b0; clear_stats <= 1'b0;
            r_slots <= '0; slots_left <= '0; r_pause <= '0; pause <= '0; r_iter <= 2'd3; iter <= 2'd3;
            r_mport <= '0; r_men <= 1'b0; r_mhost <= 1'b0;
            inj_pend <= 1'b0; inj_go <= 1'b0; inj_rel <= 1'b0; inj_port <= '0; inj_dst <= '0; inj_cls <= 1'b0;
        end else begin
            clear_stats <= 1'b0;
            // a run starts and ends between two slots; so do changes of PAUSE and ITER
            if (ph == 2'd3) begin
                pause <= r_pause; iter <= r_iter;
                start_req <= 1'b0;
                if (running) begin
                    slots_left <= slots_left - 1'b1;
                    if (slots_left == 32'd1) running <= 1'b0;
                end else if (start_req && r_slots != '0) begin
                    running <= 1'b1; slots_left <= r_slots; clear_stats <= 1'b1;
                end
            end
            if (|inj_acc) inj_go <= 1'b0;
            if (ph == 2'd3 && inj_pend && !inj_go) begin
                inj_rel <= !inj_rel;                  // the beats are read in the slot after the acceptance
                if (inj_rel) inj_pend <= 1'b0;
            end
            if (wr) case (wa)
                12'h000: if (wd[0] && !running) start_req <= 1'b1;
                12'h001: r_slots <= wd;
                12'h002: r_pause <= wd[N-1:0];
                12'h003: r_iter  <= wd[1:0];
                12'h004: {r_mhost, r_men, r_mport} <= {wd[9:8], wd[4:0]};
                12'h005: if (!inj_pend) begin
                    inj_pend <= 1'b1; inj_go <= 1'b1; inj_cls <= wd[16]; inj_dst <= wd[12:8]; inj_port <= wd[4:0];
                end
                default: ;
            endcase
        end
    end

    // inject buffer, read cyclically (beat b is in inj_q in phase b); every input can take it
    logic [W-1:0] inj_q;
    for (genvar k = 0; k < L; k++) begin : ib
        logic [31:0] mem [0:3];
        always_ff @(posedge clk) begin
            if (wr && wa[11:8] == 4'h1 && wa[7:0] < 8'(4*L) && wa[LA-1:0] == LA'(k)) mem[wa[LA +: 2]] <= wd;
            inj_q[32*k +: 32] <= mem[ph + 2'd1];
        end
    end

    // ------------------------------------------------------------ inputs
    // Signals of one port live in its generate block and are read from the others by hierarchical name:
    //   inp[i].rq    cells waiting in input i, [{class, output}], without those of the current match
    //   inp[i].xin   crossbar input
    //   ac[i].m      match of input i, [{class, output}], built during a slot and complete in phase 0
    logic [N-1:0]        any_cell;

    for (genvar i = 0; i < N; i++) begin : inp
        wire cfg = wr && wa[11:10] == 2'b01 && wa[9:4] == 6'(i);
        // ---- generator: decision in phase 0
        logic [16:0]  c_rate;
        logic [7:0]   c_burst, c_hotp, left;
        logic [4:0]   c_hot, c_mask, c_base;
        logic [8:0]   c_high;
        logic [31:0]  rnd, rnd_d;
        logic         d_gen, d_host, d_cls;
        logic [A-1:0] d_dst;
        logic         b_cls;                          // class and destination of the current burst
        logic [A-1:0] b_dst;
        wire          cont  = left != '0;
        wire          begins = {1'b0, rnd_d[15:0]} < c_rate;
        wire [A-1:0]  n_dst = rnd_d[23:16] < c_hotp ? c_hot[A-1:0] : c_base[A-1:0] + (rnd[16 +: A] & c_mask[A-1:0]);
        wire          n_cls = {1'b0, rnd_d[31:24]} < c_high;
        wire          gen   = running && (cont || begins);
        wire          host  = inj_go && inj_port == 5'(i);
        always_ff @(posedge clk) begin
            if (rst) begin
                c_rate <= '0; c_burst <= '0; c_hotp <= '0; c_hot <= '0; c_mask <= '1; c_base <= '0; c_high <= '0;
                rnd <= 32'(i + 1) * 32'h9e3779b9; left <= '0; d_gen <= 1'b0; d_host <= 1'b0;
            end else begin
                rnd <= xs(rnd);
                if (cfg) case (wa[3:0])
                    4'd0: begin c_rate <= wd[16:0]; c_burst <= wd[31:24]; end
                    4'd1: begin c_hotp <= wd[31:24]; c_hot <= wd[20:16]; c_mask <= wd[12:8]; c_base <= wd[4:0]; end
                    4'd2: c_high <= wd[8:0];
                    4'd3: rnd <= wd;
                    default: ;
                endcase
                if (ph == 2'd0) begin
                    d_gen  <= gen;
                    d_host <= host && !gen;
                    if (!running) left <= '0;
                    else if (cont) left <= left - 1'b1;
                    else if (begins) left <= c_burst;
                end
            end
            rnd_d <= rnd;
            if (ph == 2'd0) begin
                d_cls <= !gen ? inj_cls : cont ? b_cls : n_cls;
                d_dst <= !gen ? inj_dst[A-1:0] : cont ? b_dst : n_dst;
                if (gen && !cont) begin b_cls <= n_cls; b_dst <= n_dst; end
            end
        end

        logic [Q-1:0] rq;
        logic [W-1:0] xin;
        logic [31:0]  st_off, st_drop;

        // ---- acceptance: queue state in phase 1, header in phase 2, storing in the next slot
        logic [Q-1:0][CELL_LOG:0] occ;
        logic [Q-1:0]        full, ne;
        logic                acc_full;
        wire  [A:0]          dq = {d_cls, d_dst};
        logic [CELL_LOG-1:0] tail;
        logic [15:0]         seq;
        logic                ins_pay, ins_seq, ins_dst; // pending error insertions
        logic                c_v, c_host, c_flip;     // cell to be stored
        logic [A:0]          c_q;
        logic [CELL_LOG-1:0] c_ptr;
        logic [31:0]         c_hdr;
        wire                 acc = (d_gen || d_host) && !acc_full;
        logic [CELL_LOG-1:0] tail_m [0:Q-1];
        logic [15:0]         seq_m [0:Q-1];
        wire                 ins = wr && wa == 12'h008 && wd[4:0] == 5'(i);
        assign inj_acc[i] = ph == 2'd2 && d_host && acc;
        always_ff @(posedge clk) begin
            acc_full <= full[dq];
            tail <= tail_m[dq];
            seq  <= seq_m[dq];
            if (!ready) begin
                tail_m[clr_a] <= '0;
                seq_m[clr_a]  <= '0;
            end else if (ph == 2'd2 && acc) begin
                tail_m[dq] <= tail + 1'b1;
                if (d_gen) seq_m[dq] <= seq + 16'd1 + 16'(ins_seq);
            end
            if (rst) begin
                c_v <= 1'b0; ins_pay <= 1'b0; ins_seq <= 1'b0; ins_dst <= 1'b0;
            end else begin
                if (ph == 2'd2) c_v <= acc;
                if (ph == 2'd2 && acc && d_gen) begin
                    ins_pay <= 1'b0; ins_seq <= 1'b0; ins_dst <= 1'b0;
                end
                if (ins) case (wd[9:8])
                    2'd0: ins_pay <= 1'b1;
                    2'd1: ins_seq <= 1'b1;
                    2'd2: ins_dst <= 1'b1;
                    default: ;
                endcase
            end
            if (ph == 2'd2) begin
                c_q    <= dq;
                c_ptr  <= tail;
                c_host <= d_host;
                c_flip <= ins_pay && d_gen;
                c_hdr  <= {d_host, d_cls, 5'(i), 5'(d_dst) ^ 5'(ins_dst && d_gen), 4'd0,
                           d_host ? 16'd0 : seq + 16'(ins_seq)};
            end
        end
        always_ff @(posedge clk) begin
            if (rst || clear_stats) begin
                st_off <= '0; st_drop <= '0;
            end else if (ph == 2'd2 && d_gen) begin
                st_off <= st_off + 1'b1;
                if (acc_full) st_drop <= st_drop + 1'b1;
            end
        end

        // ---- occupancy: down in phase 0 (cells matched in the previous slot), up in phase 3
        always_ff @(posedge clk) begin
            if (rst) occ <= '0;
            else if (ph == 2'd3) begin
                for (int q = 0; q < Q; q++) if (c_v && c_q == (A+1)'(q)) occ[q] <= occ[q] + 1'b1;
            end else if (ph == 2'd0) begin
                for (int q = 0; q < Q; q++) if (ac[i].m[q]) occ[q] <= occ[q] - 1'b1;
            end
        end
        always_comb
            for (int q = 0; q < Q; q++) begin
                logic [CELL_LOG:0] n;
                n = occ[q];
                full[q] = n == (CELL_LOG+1)'(1 << CELL_LOG);
                ne[q]   = |n;
                rq[q]   = (n >> 1) != '0 || (n == (CELL_LOG+1)'(1) && !ac[i].m[q]);
            end
        always_ff @(posedge clk) any_cell[i] <= |ne || c_v || d_gen || d_host;

        // ---- storing: beats of the accepted cell, from phase 0
        logic [L-1:0][31:0]    x;                     // payload generator
        logic [W-1:0]          wbeat;
        logic [CELL_LOG+A+2:0] waddr;
        logic                  wen;
        logic [15:0]           c_ts;
        logic                  s_v, s_host, s_flip;   // copy of c_*, which change before beat 3 is formed
        logic [A:0]            s_q;
        logic [CELL_LOG-1:0]   s_ptr;
        for (genvar k = 0; k < L; k++) begin : pw
            localparam logic [31:0] K = 32'(k) * 32'h9e3779b9;
            logic [31:0] w;
            always_ff @(posedge clk) x[k] <= xs(ph == 2'd3 ? c_hdr ^ K : x[k]);
            if (k == 0)      assign w = ph == 2'd0 ? c_hdr : s_host ? inj_q[31:0] : x[0];
            else if (k == 1) assign w = ph == 2'd0 ? {16'h564f, c_ts} : s_host ? inj_q[63:32] : x[1];
            else if (k == L - 1) assign w = s_host ? inj_q[32*k +: 32] : x[k] ^ {s_flip && ph == 2'd3, 31'd0};
            else             assign w = s_host ? inj_q[32*k +: 32] : x[k];
            always_ff @(posedge clk) wbeat[32*k +: 32] <= w;
        end
        always_ff @(posedge clk) begin
            if (rst) s_v <= 1'b0;
            else if (ph == 2'd3) s_v <= c_v;
            if (ph == 2'd3) begin s_q <= c_q; s_ptr <= c_ptr; s_host <= c_host; s_flip <= c_flip; end
            if (ph == 2'd2) c_ts <= now;
            wen   <= !rst && s_v;
            waddr <= {s_q, s_ptr, ph};
        end

        // ---- sending: matched queue in phase 0, head pointer in phase 1, beats from phase 3
        logic                  r_v;
        logic [A:0]            r_q;
        logic [CELL_LOG-1:0]   head, r_head;
        logic [CELL_LOG-1:0]   head_m [0:Q-1];
        logic [1:0]            r_beat;
        logic [A:0]            rd_q;
        logic [W-1:0]          vmem [0:(Q << (CELL_LOG + 2))-1];
        logic [W-1:0]          vq;
        always_ff @(posedge clk) begin
            if (rst) r_v <= 1'b0;
            else if (ph == 2'd0) r_v <= |ac[i].m;
            if (ph == 2'd0) begin                     // one-hot to binary
                logic [A:0] enc;
                enc = '0;
                for (int q = 0; q < Q; q++) enc = enc | (ac[i].m[q] ? (A+1)'(q) : '0);
                r_q <= enc;
            end
            head <= head_m[r_q];
            if (!ready) head_m[clr_a] <= '0;
            else if (ph == 2'd2 && r_v) head_m[r_q] <= head + 1'b1;
            if (ph == 2'd2) begin rd_q <= r_q; r_head <= head; end
            r_beat <= ph + 2'd2;                      // 0 in phase 3
            if (wen) vmem[waddr] <= wbeat;
            vq <= vmem[{rd_q, r_head, r_beat}];
            xin <= vq;
        end
    end

    // ------------------------------------------------------------ scheduler
    logic [N-1:0]        gnt_hi;                      // class granted by each output
    logic [N-1:0]        in_hit;                      // input matched in this iteration
    wire                 first = ph == 2'd0;
    wire                 enable = ph <= iter;

    for (genvar i = 0; i < N; i++) begin : rqs        // requests of input i in this iteration
        logic [N-1:0] hi, lo, hi_q, lo_q;             // _q: kept for iterations 2..
        wire  [N-1:0] h0 = inp[i].rq[N +: N] & ~pause;
        wire  [N-1:0] l0 = inp[i].rq[0 +: N] & ~pause;  // void where hi is set: the output then grants high
        assign hi = first ? h0 : ac[i].free ? hi_q : '0;
        assign lo = first ? l0 : ac[i].free ? lo_q : '0;
        always_ff @(posedge clk) if (first) begin hi_q <= h0; lo_q <= l0; end
    end
    for (genvar j = 0; j < N; j++) begin : go         // grant of output j, one bit per input
        logic [N-1:0] rh, rl, pick, taken, gnt;
        logic         free;
        for (genvar i = 0; i < N; i++) begin : t
            assign rh[i] = rqs[i].hi[j];
            assign rl[i] = rqs[i].lo[j];
            assign taken[i] = ac[i].acc[j];
        end
        assign gnt_hi[j] = |rh;
        rr_pick #(.N(N)) u_rr (
            .clk, .rst, .req(gnt_hi[j] ? rh : rl), .sel(gnt_hi[j]),
            .move(first && |taken), .pick(pick));
        assign gnt = (first || free) && enable ? pick : '0;
        always_ff @(posedge clk) free <= (first || free) && !(|taken);
    end
    for (genvar i = 0; i < N; i++) begin : ac         // accept of input i, one bit per output
        logic [N-1:0] g, gh, acc;
        logic         free, hi;
        logic [Q-1:0] m;
        for (genvar j = 0; j < N; j++) begin : t
            assign g[j] = go[j].gnt[i];
        end
        assign gh = g & gnt_hi;
        assign hi = |gh;
        rr_pick #(.N(N)) u_rr (
            .clk, .rst, .req(hi ? gh : g), .sel(hi),
            .move(first && |g), .pick(acc));
        assign in_hit[i] = |g;
        always_ff @(posedge clk) begin
            free <= (first || free) && !in_hit[i];
            if (rst) m <= '0;
            else m <= (first ? '0 : m) | {hi ? acc : N'(0), hi ? N'(0) : acc};
        end
    end

    // matches per iteration
    logic [N-1:0]      hit_d;
    logic [1:0]        ph_d;
    logic [A:0]        hits, hits_d;
    logic [1:0]        ph_dd;
    logic [3:0][31:0]  st_match;
    logic              clear_d;                       // one clock later, behind the last count of the old slot
    always_comb begin
        hits = '0;
        for (int i = 0; i < N; i++) hits = hits + (A+1)'(hit_d[i]);
    end
    always_ff @(posedge clk) begin
        hit_d <= rst ? '0 : in_hit; ph_d <= ph;
        hits_d <= rst ? '0 : hits;  ph_dd <= ph_d;
        clear_d <= clear_stats;
        for (int t = 0; t < 4; t++)
            if (rst || clear_d) st_match[t] <= '0;
            else if (ph_dd == 2'(t)) st_match[t] <= st_match[t] + 32'(hits_d);
    end

    // ------------------------------------------------------------ crossbar and outputs
    // Beat 0 is in xin in phase 1, behind the first multiplexer rank in 2 and in y in 3.
    localparam int G = (N + 7) / 8;                   // groups of up to 8 inputs
    localparam int S = N < 8 ? N : 8;
    logic [G-1:0][S-1:0][W-1:0] xg;
    for (genvar g = 0; g < G; g++) begin : xgr
        for (genvar i = 0; i < S; i++) begin : t
            assign xg[g][i] = inp[g*8 + i].xin;
        end
    end
    for (genvar j = 0; j < N; j++) begin : outp
        logic [A-1:0] src0, src1, src2;
        logic         v0, v1, v2;
        logic [N-1:0] mv;                             // match of this output, one bit per input
        logic [W-1:0] y;
        logic         y_v;                            // y holds a cell (from phase 3, 4 clocks)
        logic [1:0][31:0] st_cells;
        logic [1:0][39:0] st_lsum;
        logic [1:0][15:0] st_lmax;
        logic [15:0]      st_seq, st_pay, st_mis;
        for (genvar i = 0; i < N; i++) begin : s
            assign mv[i] = ac[i].m[j] || ac[i].m[N+j];
        end
        always_ff @(posedge clk) begin
            if (ph == 2'd0) begin
                logic [A-1:0] enc;
                enc = '0;
                for (int i = 0; i < N; i++) enc = enc | (mv[i] ? A'(i) : '0);
                src0 <= enc;
                src1 <= src0;
            end
            if (ph == 2'd1) src2 <= src1;             // second rank, one clock behind the first
            if (rst) begin
                v0 <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; y_v <= 1'b0;
            end else begin
                if (ph == 2'd0) begin v0 <= |mv; v1 <= v0; end
                if (ph == 2'd1) v2 <= v1;
                if (ph == 2'd2) y_v <= v2;
            end
        end
        logic [G-1:0][W-1:0] r1;
        for (genvar g = 0; g < G; g++) begin : gr
            always_ff @(posedge clk) r1[g] <= xg[g][src1[$clog2(S)-1:0]];
        end
        if (G == 1) begin : one
            always_ff @(posedge clk) y <= r1[0];
        end else begin : four
            always_ff @(posedge clk) y <= r1[src2[A-1:3]];
        end

        // ---- checker
        logic [W-1:0]       d;
        logic               d_v;
        logic [L-1:0][31:0] x;
        logic [L-1:0]       ne_w;
        logic               bad;
        logic [31:0]        hdr;
        logic [15:0]        lat;
        logic [15:0]        exp_m [0:Q-1];
        logic [15:0]        exp_seq;
        wire  [A:0]         flow = {hdr[30], hdr[25 +: A]};
        wire                b0 = ph == 2'd0;
        for (genvar k = 0; k < L; k++) begin : pw
            localparam logic [31:0] K = 32'(k) * 32'h9e3779b9;
            always_ff @(posedge clk) begin
                logic [31:0] ex;
                ex = xs(b0 ? d[31:0] ^ K : x[k]);
                x[k] <= ex;
                if (k == 0)      ne_w[k] <= !b0 && d[31:0] != ex;
                else if (k == 1) ne_w[k] <= b0 ? d[63:48] != 16'h564f : d[63:32] != ex;
                else             ne_w[k] <= d[32*k +: 32] != ex;
            end
        end
        always_ff @(posedge clk) begin
            d <= y;
            if (rst) d_v <= 1'b0;
            else if (ph == 2'd3) d_v <= y_v;
            if (b0) begin hdr <= d[31:0]; lat <= now - d[47:32]; end
            // words of beat b are judged in ne_w one phase later
            bad <= (ph == 2'd1 ? 1'b0 : bad) || |ne_w;
            exp_seq <= exp_m[flow];
            if (!ready) exp_m[clr_a] <= '0;
            else if (ph == 2'd3 && d_v && !hdr[31]) exp_m[flow] <= hdr[15:0] + 1'b1;
        end
        // the verdict is complete two clocks after beat 3
        logic        e_v, e_host, e_cls, e_seq, e_mis;
        logic [15:0] e_lat;
        always_ff @(posedge clk) begin
            if (rst) e_v <= 1'b0;
            else if (ph == 2'd3) e_v <= d_v;
            if (ph == 2'd3) begin
                e_host <= hdr[31]; e_cls <= hdr[30]; e_lat <= lat;
                e_seq  <= exp_seq != hdr[15:0];
                e_mis  <= hdr[24:20] != 5'(j);
            end
            if (rst || clear_stats) begin
                st_cells <= '0; st_lsum <= '0; st_lmax <= '0;
                st_seq <= '0; st_pay <= '0; st_mis <= '0;
            end else if (ph == 2'd1 && e_v) begin
                for (int c = 0; c < 2; c++) if (e_cls == 1'(c)) begin
                    st_cells[c] <= st_cells[c] + 1'b1;
                    st_lsum[c]  <= st_lsum[c] + 40'(e_lat);
                    if (e_lat > st_lmax[c]) st_lmax[c] <= e_lat;
                end
                if (!e_host && e_seq && st_seq != '1) st_seq <= st_seq + 1'b1;
                if (!e_host && bad   && st_pay != '1) st_pay <= st_pay + 1'b1;
                if (!e_host && e_mis && st_mis != '1) st_mis <= st_mis + 1'b1;
            end
        end
    end


    // ------------------------------------------------------------ mirror FIFO: 64 cells
    localparam int MC = 6;
    logic [4:0]        mport, mport_d;
    logic [G-1:0][W-1:0] mr1;
    logic [G-1:0]      mv1;
    logic [W-1:0]      mr2;
    logic              mv2, m_take, m_wen;
    logic [W-1:0]      m_wd;
    logic [MC:0]       wcell, rcell;                  // cells written, cells completely read
    logic [LA+1:0]     rword;                         // {beat, word} of the next word to read
    wire  [MC:0]       level = wcell - rcell;
    logic [MC+1:0]     m_wa;
    logic              m_last;
    logic [15:0]       cap_drop;
    logic [W-1:0]      capmem [0:(1 << (MC + 2))-1];
    logic [W-1:0]      cap_q;
    // beat 0 is in outp[].d in phase 0, in mr1 in 1, in mr2 in 2
    wire               m_want = mv2 && r_men && (!r_mhost || mr2[31]);
    for (genvar g = 0; g < G; g++) begin : mg
        logic [S-1:0][W-1:0] in8;
        logic [S-1:0]        v8;
        for (genvar i = 0; i < S; i++) begin : t
            assign in8[i] = outp[g*8 + i].d;
            assign v8[i]  = outp[g*8 + i].d_v;
        end
        always_ff @(posedge clk) begin
            mr1[g] <= in8[mport[$clog2(S)-1:0]];
            mv1[g] <= v8[mport[$clog2(S)-1:0]];
        end
    end
    if (G == 1) begin : mone
        always_ff @(posedge clk) begin mr2 <= mr1[0]; mv2 <= mv1[0]; end
    end else begin : mfour
        always_ff @(posedge clk) begin mr2 <= mr1[mport_d[A-1:3]]; mv2 <= mv1[mport_d[A-1:3]]; end
    end
    always_ff @(posedge clk) begin
        mport   <= r_mport;
        mport_d <= mport;
        m_wd    <= mr2;
        m_wa    <= {wcell[MC-1:0], ph + 2'd2};
        if (m_wen) capmem[m_wa] <= m_wd;
        if (rst) begin
            m_take <= 1'b0; m_wen <= 1'b0; m_last <= 1'b0; wcell <= '0; cap_drop <= '0;
        end else begin
            if (ph == 2'd2) m_take <= m_want && !level[MC];
            m_wen  <= ph == 2'd2 ? m_want && !level[MC] : m_take;
            // counted while beat 3 is still being written, so that the next cell sees it; the reader needs
            // at least 12 clocks to get to beat 3
            m_last <= ph == 2'd0 && m_take;
            if (m_last) wcell <= wcell + 1'b1;
            if (clear_stats) cap_drop <= '0;
            else if (ph == 2'd2 && m_want && level[MC] && cap_drop != '1) cap_drop <= cap_drop + 1'b1;
        end
    end

    // ------------------------------------------------------------ host reads
    logic              re1, re2;
    logic [11:0]       ra1, ra2;
    logic              cap_v;
    logic [LA-1:0]     cap_w;
    logic [N-1:0][31:0] st_q;
    wire               pop = re1 && ra1 == 12'h007 && level != '0;
    for (genvar p = 0; p < N; p++) begin : rdm
        always_ff @(posedge clk) case (ra1[3:0])
            4'd0:    st_q[p] <= inp[p].st_off;
            4'd1:    st_q[p] <= inp[p].st_drop;
            4'd2:    st_q[p] <= outp[p].st_cells[0];
            4'd3:    st_q[p] <= outp[p].st_cells[1];
            4'd4:    st_q[p] <= outp[p].st_lsum[0][31:0];
            4'd5:    st_q[p] <= 32'(outp[p].st_lsum[0][39:32]);
            4'd6:    st_q[p] <= outp[p].st_lsum[1][31:0];
            4'd7:    st_q[p] <= 32'(outp[p].st_lsum[1][39:32]);
            4'd8:    st_q[p] <= outp[p].st_lmax;
            4'd9:    st_q[p] <= {outp[p].st_seq, outp[p].st_pay};
            4'd10:   st_q[p] <= 32'(outp[p].st_mis);
            default: st_q[p] <= '0;
        endcase
    end
    always_ff @(posedge clk) begin
        ra1   <= h_addr;
        ra2   <= ra1;
        cap_q <= capmem[{rcell[MC-1:0], rword[LA +: 2]}];
        cap_w <= rword[LA-1:0];
        cap_v <= level != '0;
        if (rst) begin
            re1 <= 1'b0; re2 <= 1'b0; h_rvalid <= 1'b0; rcell <= '0; rword <= '0;
        end else begin
            re1 <= h_re; re2 <= re1; h_rvalid <= re2;
            if (pop) begin
                rword <= rword + 1'b1;
                if (rword == '1) rcell <= rcell + 1'b1;
            end
        end
        h_rdata <= '0;
        if (ra2[11:10] == 2'b01) begin
            if (ra2[9:4] < 6'(N)) h_rdata <= st_q[ra2[4 +: A]];
        end else if (ra2[11:2] == 10'h004) h_rdata <= st_match[ra2[1:0]];
        else case (ra2)
            12'h000: h_rdata <= {28'd0, inj_pend, ready, idle, running || start_req};
            12'h006: h_rdata <= {cap_drop, 16'(level)};
            12'h007: if (cap_v) h_rdata <= cap_q[32*cap_w +: 32];
            default: ;
        endcase
    end

    // idle: queues empty for longer than a cell needs from its queue to the statistics and the FIFO
    logic [4:0] quiet;
    logic       any_d;
    assign idle = quiet == '1 && !running && !start_req && !inj_pend;
    always_ff @(posedge clk) begin
        any_d <= rst || running || inj_pend || |any_cell;
        if (rst || any_d) quiet <= '0;
        else if (quiet != '1) quiet <= quiet + 1'b1;
    end
endmodule

// Round-robin choice with one pointer per class. pick is the first request at or after the pointer of class
// sel (one-hot, 0 without a request); with move, that pointer goes to the place after the pick. The
// pointer is kept as a mask of the places at or after it.
module rr_pick #(
    parameter int N = 32
) (
    input  logic         clk,
    input  logic         rst,
    input  logic [N-1:0] req,
    input  logic         sel,
    input  logic         move,
    output logic [N-1:0] pick
);
    logic [1:0][N-1:0] mask;
    wire [N-1:0] above = req & mask[sel];
    wire [N-1:0] r     = |above ? above : req;
    assign pick = r & (~r + 1'b1);
    // places after the pick; none after the last place, and an empty mask selects like a full one
    wire [N-1:0] after = ~(pick | (pick - 1'b1));
    always_ff @(posedge clk)
        if (rst) mask <= '1;
        else if (move) mask[sel] <= after;
endmodule
