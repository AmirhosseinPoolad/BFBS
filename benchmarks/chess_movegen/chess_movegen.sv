// chess_movegen: parallel legal chess move generator and perft engine.
//
// Counts all legal move sequences of a given length from a chess position ("perft"), split by the
// first move, together with the number of captures, en passant captures, castlings and promotions
// among the last moves. With depth 1 the result is the list of legal moves of the position.
// All rules of movement are implemented: pins, single and double check, castling (rights, empty and
// unattacked squares), en passant including the check uncovered by removing both pawns, and
// promotion to four pieces. Draw rules (repetition, fifty moves) do not apply to perft.
//
// Structure
//   splitter   walks the first ply (depth 2) or first two plies (depth >= 3) and emits subtrees
//   job queue  holds emitted positions, tagged with the number of the root move
//   workers    NW walkers, each counting whole subtrees depth first
//   collector  adds finished subtree counts to the root move's counter and to the totals
//
// A walker (chess_walker) handles a node in this way. Bitboards are always seen from the side to
// move: after each move the colours are exchanged and the ranks mirrored, so pawns always go up.
//   2 cycles   squares attacked by the enemy (looking through the king), the eight rays from the
//              king, check mask (squares that answer a check), one pin mask per ray
//   then one piece per cycle: target bitboard = pseudo-legal targets & check mask & pin mask;
//              the king avoids attacked squares. No move is ever made and taken back for legality.
//   last ply   the targets are only counted; otherwise each move is made, the rest of the node is
//              pushed on a stack RAM and the walk continues in the child.
//
// Interface (synchronous, active-high reset). Everything is ignored while busy except reads.
//   sq_we, sq_addr, sq_piece   write a square of the root position; square = 8*rank + file (a1 = 0);
//                              piece = {black, type}, type 0 empty 1 P 2 N 3 B 4 R 5 Q 6 K
//   start with black_to_move, castling {black O-O-O, black O-O, white O-O-O, white O-O},
//                              ep_valid/ep_file (file of a pawn that just moved two squares), depth 1..15
//   busy, done (one-cycle pulse), n_moves (legal root moves), in_check (side to move is in check)
//   rd_addr -> rd_data after 2 clocks: rd_addr[8] = 0: root move rd_addr[7:0]:
//                {promotion type (0 none), from[5:0], to[5:0], count[47:0]}
//              rd_addr[8] = 1: totals; [2:0] = 0 nodes 1 captures 2 en passant 3 castlings 4 promotions
//              Move counts are valid only while not busy: the counter RAM is in use during a run. The
//              moves themselves and the running totals can be read at any time.
// The position must be legal: one king per side, the side not to move not in check, castling rights
// only with king and rook on their original squares, ep only behind a pawn that can have just moved.
// Depth 0 is treated as depth 1. Counters are 48 bits and wrap.

package chess_pkg;
    localparam logic [2:0] PAWN = 3'd1, KNIGHT = 3'd2, BISHOP = 3'd3, ROOK = 3'd4, QUEEN = 3'd5, KING = 3'd6;
    localparam logic [63:0] FILE_A = 64'h0101010101010101, FILE_H = 64'h8080808080808080;
    localparam logic [63:0] RANK_1 = 64'h00000000000000FF, RANK_2 = 64'h000000000000FF00,
                            RANK_5 = 64'h000000FF00000000, RANK_8 = 64'hFF00000000000000;

    // position seen from the side to move
    typedef struct packed {
        logic [63:0] us;                // occupied by the side to move
        logic [63:0] t2, t1, t0;        // piece type, one plane per bit (0 = empty square)
        logic [1:0]  cu;                // own castling rights {long, short}
        logic [1:0]  ct;                // enemy castling rights
        logic        epv;               // the enemy pawn on rank 5, file epf, just moved two squares
        logic [2:0]  epf;
    } pos_t;
    localparam int PW = $bits(pos_t);

    // exchange ranks 1..8 with 8..1
    function automatic logic [63:0] mirror(input logic [63:0] x);
        mirror = {x[7:0], x[15:8], x[23:16], x[31:24], x[39:32], x[47:40], x[55:48], x[63:56]};
    endfunction
endpackage

// ---------------------------------------------------------------------------------------------
// Depth-first walker. SPLIT = 0: counts the subtree of a job and returns one result.
// SPLIT = 1: emits every position reached with job_cut plies to go as a job for the workers, reports
// the root moves, and at depth 1 returns one result per move.
// ---------------------------------------------------------------------------------------------
module chess_walker import chess_pkg::*; #(parameter bit SPLIT = 1'b0) (
    input  logic          clk, rst,
    input  logic          job_v,
    output logic          job_r,
    input  logic [PW-1:0] job_pos,
    input  logic [3:0]    job_depth,            // plies to go, >= 1
    input  logic [3:0]    job_cut,              // SPLIT: emit at this many plies to go (< job_depth)
    input  logic [7:0]    job_tag,
    // emitted positions (SPLIT)
    output logic          out_v,
    input  logic          out_r,
    output logic [PW-1:0] out_pos,
    output logic [7:0]    out_tag,
    // root moves (SPLIT)
    output logic          mv_v,
    output logic [7:0]    mv_idx,
    output logic [5:0]    mv_from, mv_to,
    output logic [2:0]    mv_promo,
    output logic          root_check,           // root position is in check
    // subtree result
    output logic          res_v,
    input  logic          res_r,
    output logic [7:0]    res_tag,
    output logic [47:0]   res_nodes, res_caps, res_eps, res_cast, res_prom,
    output logic          idle
);
    // ---- bitboard functions (one copy per walker: some simulators re-run combinational blocks when a
    // function shared through the package is called elsewhere) ----
    // directions: 0 N, 1 S, 2 E, 3 W (rook), 4 NE, 5 NW, 6 SE, 7 SW (bishop)
    function automatic logic [63:0] step(input int d, input logic [63:0] x);
        case (d)
        0: step = x << 8;
        1: step = x >> 8;
        2: step = (x << 1) & ~FILE_A;
        3: step = (x >> 1) & ~FILE_H;
        4: step = (x << 9) & ~FILE_A;
        5: step = (x << 7) & ~FILE_H;
        6: step = (x >> 7) & ~FILE_A;
        default: step = (x >> 9) & ~FILE_H;
        endcase
    endfunction

    // squares seen from g in direction d: empty ones and the first occupied one (parallel prefix)
    function automatic logic [63:0] ray(input int d, input logic [63:0] g0, input logic [63:0] empty);
        logic [63:0] g, p;
        g = g0; p = empty;
        case (d)
        0: begin g |= p & (g << 8); p &= p << 8; g |= p & (g << 16); p &= p << 16; g |= p & (g << 32); end
        1: begin g |= p & (g >> 8); p &= p >> 8; g |= p & (g >> 16); p &= p >> 16; g |= p & (g >> 32); end
        2: begin p &= ~FILE_A; g |= p & (g << 1); p &= p << 1; g |= p & (g << 2); p &= p << 2; g |= p & (g << 4); end
        3: begin p &= ~FILE_H; g |= p & (g >> 1); p &= p >> 1; g |= p & (g >> 2); p &= p >> 2; g |= p & (g >> 4); end
        4: begin p &= ~FILE_A; g |= p & (g << 9); p &= p << 9; g |= p & (g << 18); p &= p << 18; g |= p & (g << 36); end
        5: begin p &= ~FILE_H; g |= p & (g << 7); p &= p << 7; g |= p & (g << 14); p &= p << 14; g |= p & (g << 28); end
        6: begin p &= ~FILE_A; g |= p & (g >> 7); p &= p >> 7; g |= p & (g >> 14); p &= p >> 14; g |= p & (g >> 28); end
        default: begin p &= ~FILE_H; g |= p & (g >> 9); p &= p >> 9; g |= p & (g >> 18); p &= p >> 18; g |= p & (g >> 36); end
        endcase
        ray = step(d, g);
    endfunction

    function automatic logic [63:0] knight_att(input logic [63:0] x);
        logic [63:0] h1, h2;            // one and two files sideways
        h1 = ((x << 1) & ~FILE_A) | ((x >> 1) & ~FILE_H);
        h2 = ((x << 2) & ~(FILE_A | (FILE_A << 1))) | ((x >> 2) & ~(FILE_H | (FILE_H >> 1)));
        knight_att = (h1 << 16) | (h1 >> 16) | (h2 << 8) | (h2 >> 8);
    endfunction

    function automatic logic [63:0] king_att(input logic [63:0] x);
        logic [63:0] h;
        h = x | ((x << 1) & ~FILE_A) | ((x >> 1) & ~FILE_H);
        king_att = (h | (h << 8) | (h >> 8)) & ~x;
    endfunction

    // number of ones
    function automatic logic [3:0] pop8(input logic [7:0] x);
        logic [1:0] a, b, c, d;
        logic [2:0] e, f;
        a = {1'b0, x[0]} + {1'b0, x[1]}; b = {1'b0, x[2]} + {1'b0, x[3]};
        c = {1'b0, x[4]} + {1'b0, x[5]}; d = {1'b0, x[6]} + {1'b0, x[7]};
        e = {1'b0, a} + {1'b0, b}; f = {1'b0, c} + {1'b0, d};
        pop8 = {1'b0, e} + {1'b0, f};
    endfunction

    // 64 bits: carry-save layers (63 to 21 + 21, 21 to 7 + 7, 27 to 9 + 9), then short adders
    function automatic logic [6:0] pop64(input logic [63:0] x);
        logic [20:0] s0, c0;                    // sums have weight 1, carries weight 2
        logic [6:0]  s1, c1;
        logic [27:0] w;                         // all of weight 2
        logic [8:0]  s2, c2;                    // weights 2 and 4
        logic [4:0]  n2, n4;
        s0 = x[20:0] ^ x[41:21] ^ x[62:42];
        c0 = (x[20:0] & x[41:21]) | (x[62:42] & (x[20:0] | x[41:21]));
        s1 = s0[6:0] ^ s0[13:7] ^ s0[20:14];
        c1 = (s0[6:0] & s0[13:7]) | (s0[20:14] & (s0[6:0] | s0[13:7]));
        w  = {c1, c0};
        s2 = w[8:0] ^ w[17:9] ^ w[26:18];
        c2 = (w[8:0] & w[17:9]) | (w[26:18] & (w[8:0] | w[17:9]));
        n2 = {1'b0, pop8(s2[7:0])} + {3'd0, {1'b0, s2[8]} + {1'b0, w[27]}};
        n4 = {1'b0, pop8(c2[7:0])} + {4'd0, c2[8]};
        pop64 = {3'd0, pop8({x[63], s1})} + {1'b0, n2, 1'b0} + {n4, 2'b00};
    endfunction

    // index of the set bit of a one-hot vector
    function automatic logic [5:0] enc64(input logic [63:0] x);
        enc64 = 6'd0;
        for (int i = 0; i < 64; i++) if (x[i]) enc64 |= 6'(i);
    endfunction

    // ---- state ----
    typedef enum logic [3:0] {IDLE, AN1, AN2, SEL, TARG, ITER, LEAF, POP1, POP2, DONE} state_t;
    state_t      st;
    pos_t        b;                             // current node
    logic [3:0]  dep, sp, cut;
    logic [7:0]  tag;
    logic [63:0] rem;                           // own pieces not yet handled
    logic [1:0]  epc;                           // pawns that may take en passant: {from file+1, from file-1}
    logic        cst;                           // castling not yet handled
    logic        fresh;                         // node entered from above: set up rem, epc, cst
    logic        stale;                         // node resumed: analysis registers belong to a child

    // piece sets of the current node
    logic [63:0] occ, them, k, th_p, th_n, th_k, th_rq, th_bq;
    always_comb begin
        occ   = b.t2 | b.t1 | b.t0;
        them  = occ & ~b.us;
        k     = b.t2 & b.t1 & ~b.t0 & b.us;
        th_p  = ~b.t2 & ~b.t1 &  b.t0 & them;
        th_n  = ~b.t2 &  b.t1 & ~b.t0 & them;
        th_k  =  b.t2 &  b.t1 & ~b.t0 & them;
        th_rq =  b.t2 & ~b.t1 & them;                       // rook or queen: 10x
        th_bq = ((~b.t2 & b.t1 & b.t0) | (b.t2 & ~b.t1 & b.t0)) & them;
    end

    // en passant: target square and captured pawn
    wire [63:0] ep_to  = b.epv ? (64'd1 << {3'd5, b.epf}) : 64'd0;
    wire [63:0] ep_cap = ep_to >> 8;

    // ---- analysis, first cycle: attacked squares, rays from the king ----
    logic [63:0]      danger;
    logic [7:0][63:0] kray;
    logic             nchk, pchk, pchk_x;       // checked by a knight, by a pawn, by a pawn other than ep_cap
    logic [63:0]      chk_np;                   // knight and pawn checkers
    always_ff @(posedge clk) if (st == AN1) begin : an1
        logic [63:0]      dg, nc, pc;
        logic [7:0][63:0] kr;
        dg = step(6, th_p) | step(7, th_p) | knight_att(th_n) | king_att(th_k);
        for (int d = 0; d < 8; d++) begin
            dg |= ray(d, (d < 4) ? th_rq : th_bq, ~(occ & ~k));
            kr[d] = ray(d, k, ~occ);
        end
        nc = knight_att(k) & th_n;
        pc = (step(4, k) | step(5, k)) & th_p;
        danger <= dg; kray <= kr;
        nchk <= |nc; pchk <= |pc; pchk_x <= |(pc & ~ep_cap); chk_np <= nc | pc;
    end

    // ---- analysis, second cycle: check mask and pins ----
    logic [7:0][63:0] pin;                      // ray through a pinned piece up to the pinning slider, or 0
    logic [63:0]      cmask;
    logic             dbl;                      // double check: only the king may move
    always_ff @(posedge clk) if (st == AN2) begin : an2
        logic [63:0]      sl, kr, r2, cm;
        logic [7:0]       schk;                 // checked by a slider along this ray
        logic [7:0][63:0] pn;
        logic [3:0]       nck;
        cm = chk_np;
        for (int d = 0; d < 8; d++) begin
            sl = (d < 4) ? th_rq : th_bq;
            kr = kray[d];
            r2 = ray(d, kr & b.us, ~occ);       // beyond the first blocker if that is an own piece, else empty
            schk[d] = |(kr & sl);
            if (schk[d]) cm |= kr;
            pn[d] = (|(r2 & sl)) ? (kr | r2) : 64'd0;
        end
        nck = pop8(schk) + {3'd0, nchk} + {3'd0, pchk};
        pin <= pn; dbl <= (nck > 4'd1);
        cmask <= (nck == 4'd0) ? '1 : cm;
        if (sp == 4'd0) root_check <= (nck != 4'd0);
    end
    wire castle_s = b.cu[0] & ~(|(occ & 64'h60)) & ~(|(danger & 64'h70));
    wire castle_l = b.cu[1] & ~(|(occ & 64'h0E)) & ~(|(danger & 64'h1C));
    wire [63:0] castle_to = {57'd0, castle_s, 3'd0, castle_l, 2'd0};

    // ---- piece stage 1: selected piece ----
    wire [63:0]  low = rem & (~rem + 64'd1);    // lowest piece left
    logic        s1_v, s1_ep;                   // s1_ep: test an en passant capture by pawn s1_f
    logic [63:0] s1_f;
    logic [2:0]  s1_t;
    wire         ep_sel = (rem == 64'd0) & (epc != 2'd0);
    wire  [63:0] ep_f   = epc[0] ? step(3, ep_cap) : step(2, ep_cap);
    wire         issue  = ((st == SEL) | (st == LEAF)) & ((rem != 64'd0) | (epc != 2'd0));
    always_ff @(posedge clk) begin
        s1_v <= ~rst & issue;
        if (issue) begin
            s1_ep <= ep_sel;
            s1_f  <= ep_sel ? ep_f : low;
            s1_t  <= ep_sel ? PAWN : {|(low & b.t2), |(low & b.t1), |(low & b.t0)};
        end
    end

    // ---- piece stage 2: legal targets ----
    // sliding attacks from the piece; for an en passant test, from the king on the board after the
    // capture (this covers pins of either pawn and checks the capture does not answer)
    logic [63:0] legal;
    logic        ep_bad;
    always_comb begin : targets
        logic [63:0] f_src, empty, att_r, att_b, push1, push2, pseudo, pmask;
        legal = 64'd0; ep_bad = 1'b0;
        if (s1_v) begin
            f_src = s1_ep ? k : s1_f;
            empty = s1_ep ? ~((occ & ~s1_f & ~ep_cap) | ep_to) : ~occ;
            att_r = ray(0, f_src, empty) | ray(1, f_src, empty) | ray(2, f_src, empty) | ray(3, f_src, empty);
            att_b = ray(4, f_src, empty) | ray(5, f_src, empty) | ray(6, f_src, empty) | ray(7, f_src, empty);
            ep_bad = (|(att_r & th_rq)) | (|(att_b & th_bq)) | nchk | pchk_x;
            push1 = (s1_f << 8) & ~occ;
            push2 = ((push1 & (RANK_2 << 8)) << 8) & ~occ;
            case (s1_t)
            PAWN:    pseudo = push1 | push2 | ((step(4, s1_f) | step(5, s1_f)) & them);
            KNIGHT:  pseudo = knight_att(s1_f);
            BISHOP:  pseudo = att_b;
            ROOK:    pseudo = att_r;
            QUEEN:   pseudo = att_r | att_b;
            default: pseudo = king_att(s1_f) & ~danger;
            endcase
            pmask = '1;
            for (int d = 0; d < 8; d++) if (|(pin[d] & s1_f)) pmask &= pin[d];
            if (s1_ep)              legal = ep_bad ? 64'd0 : ep_to;
            else if (s1_t == KING)  legal = pseudo & ~b.us;
            else                    legal = dbl ? 64'd0 : (pseudo & ~b.us & cmask & pmask);
        end
    end

    // ---- moves of the selected piece ----
    typedef struct packed {
        logic [63:0] tgt;                       // targets left
        logic [63:0] f;                         // from square
        logic [2:0]  t;                         // piece type
        logic        ep, cas;
        logic [1:0]  pi;                        // next promotion piece
    } mv_t;
    localparam int MW = $bits(mv_t);
    mv_t         m;
    wire  [63:0] to     = m.tgt & (~m.tgt + 64'd1);
    wire         promo  = (m.t == PAWN) & (|(to & RANK_8));
    wire  [2:0]  ptype  = 3'd2 + {1'b0, m.pi};  // N, B, R, Q
    wire  [2:0]  nt     = promo ? ptype : m.t;
    wire  [63:0] tgt_n  = (promo & (m.pi != 2'd3)) ? m.tgt : (m.tgt & ~to);
    wire         is_cap = m.ep | (|(to & them));

    // position after the move, seen from the other side
    pos_t        c;
    logic [63:0] keep, rk_f, rk_t, nus, noc, n2, n1, n0;
    logic [1:0]  cu_n, ct_n;
    logic        c_epv;
    logic [2:0]  c_epf;
    always_comb begin
        rk_f = 64'd0; rk_t = 64'd0;             // rook move of a castling
        if (m.cas) begin
            if (to[6]) begin rk_f[7] = 1'b1; rk_t[5] = 1'b1; end
            else       begin rk_f[0] = 1'b1; rk_t[3] = 1'b1; end
        end
        keep = ~(m.f | to | rk_f | (m.ep ? ep_cap : 64'd0));
        n2  = (b.t2 & keep) | (nt[2] ? to : 64'd0) | rk_t;                  // rook = 100
        n1  = (b.t1 & keep) | (nt[1] ? to : 64'd0);
        n0  = (b.t0 & keep) | (nt[0] ? to : 64'd0);
        nus = (b.us & keep) | to | rk_t;
        noc = n2 | n1 | n0;
        cu_n[0] = b.cu[0] & ~m.f[4] & ~m.f[7];
        cu_n[1] = b.cu[1] & ~m.f[4] & ~m.f[0];
        ct_n[0] = b.ct[0] & ~to[63];
        ct_n[1] = b.ct[1] & ~to[56];
        c_epv = (m.t == PAWN) & (|(m.f & RANK_2)) & (|(to & (RANK_2 << 16)));
        c_epf = {|(to & 64'hF0F0F0F0F0F0F0F0), |(to & 64'hCCCCCCCCCCCCCCCC), |(to & 64'hAAAAAAAAAAAAAAAA)};
    end

    assign c = {mirror(noc & ~nus), mirror(n2), mirror(n1), mirror(n0), ct_n, cu_n, c_epv, c_epf};  // pos_t order

    // ---- stack of interrupted nodes ----
    typedef struct packed {
        pos_t        b;
        logic [63:0] rem;
        logic [1:0]  epc;
        logic        cst;
        mv_t         m;
    } ctx_t;
    localparam int CW = $bits(ctx_t);
    logic [CW-1:0] stack [0:15];
    logic [CW-1:0] stack_q;
    ctx_t          cx_w, cx_r;
    logic          push;
    wire  [3:0]    sp_m1 = sp - 4'd1;
    always_comb begin
        cx_w.b = b; cx_w.rem = rem; cx_w.epc = epc; cx_w.cst = cst;
        cx_w.m = m; cx_w.m.tgt = tgt_n; cx_w.m.pi = m.pi + {1'b0, promo};
    end
    always_ff @(posedge clk) begin
        if (push) stack[sp] <= cx_w;
        stack_q <= stack[sp_m1];
    end
    assign cx_r = stack_q;

    // ---- control ----
    wire        emit  = SPLIT & (dep - 4'd1 == cut);        // child goes to the workers, or is a leaf (cut = 0)
    wire        leaf1 = SPLIT & (cut == 4'd0);              // splitter at depth 1: every move is a result
    wire        stall = emit & (leaf1 ? (res_v & ~res_r) : (out_v & ~out_r));
    wire        step_mv = (st == ITER) & (m.tgt != 64'd0) & ~stall;
    assign      push  = step_mv & ~emit;
    logic [7:0] ridx;                                       // next root move number
    wire [63:0] own_p = ~b.t2 & ~b.t1 & b.t0 & b.us;
    wire [1:0]  epc_i = {|(step(2, ep_cap) & own_p), |(step(3, ep_cap) & own_p)};
    wire        rest = (rem != 64'd0) | (epc != 2'd0) | cst;    // something left in this node
    logic       v2, l_ep;                                   // counting pipeline
    logic [1:0] l_cas;
    logic [6:0] l_all, l_cap;
    logic [3:0] l_pr, l_prc;
    assign job_r = (st == IDLE) & ~res_v;
    assign idle  = (st == IDLE) & ~res_v & ~out_v;

    always_ff @(posedge clk) begin
        if (rst) begin
            st <= IDLE; res_v <= 1'b0; out_v <= 1'b0; mv_v <= 1'b0; sp <= '0; ridx <= '0;
        end else begin
            mv_v <= 1'b0;
            if (res_r) res_v <= 1'b0;
            if (out_r) out_v <= 1'b0;
            case (st)
            IDLE: if (job_v & job_r) begin
                b <= job_pos; dep <= job_depth; cut <= job_cut; tag <= job_tag; sp <= '0; ridx <= '0;
                fresh <= 1'b1; stale <= 1'b0; st <= AN1;
            end
            AN1: st <= AN2;
            AN2: begin
                if (fresh) begin rem <= b.us; epc <= epc_i; cst <= 1'b1; end
                fresh <= 1'b0; stale <= 1'b0;
                st <= (!SPLIT && dep == 4'd1) ? LEAF : SEL;
            end
            // interior node: one piece at a time, then castling
            SEL: begin
                m.ep <= ep_sel; m.cas <= 1'b0; m.pi <= 2'd0;
                if (issue) begin
                    if (ep_sel) epc <= epc[0] ? {epc[1], 1'b0} : 2'b00;
                    rem <= rem & ~low;
                    st <= TARG;
                end else if (cst) begin
                    cst <= 1'b0; m.cas <= 1'b1; m.f <= k; m.t <= KING; m.tgt <= castle_to; st <= ITER;
                end else st <= (sp == 4'd0) ? DONE : POP1;
            end
            TARG: begin m.tgt <= legal; m.f <= s1_f; m.t <= s1_t; st <= ITER; end
            ITER:
                if (m.tgt == 64'd0) st <= (stale & rest) ? AN1 : SEL;
                else if (~stall) begin
                    m.tgt <= tgt_n; m.pi <= m.pi + {1'b0, promo};
                    if (push) begin b <= c; dep <= dep - 4'd1; sp <= sp + 4'd1; fresh <= 1'b1; st <= AN1; end
                end
            // last ply: one piece per cycle into the counters
            LEAF: begin
                rem <= rem & ~low;
                if (ep_sel) epc <= epc[0] ? {epc[1], 1'b0} : 2'b00;
                if (~issue) st <= (sp == 4'd0) ? DONE : POP1;
            end
            POP1: st <= POP2;                   // stack read
            POP2: begin
                b <= cx_r.b; rem <= cx_r.rem; epc <= cx_r.epc; cst <= cx_r.cst; m <= cx_r.m;
                sp <= sp_m1; dep <= dep + 4'd1; stale <= 1'b1; st <= ITER;
            end
            DONE:
                if (SPLIT) st <= IDLE;
                else if (~s1_v & ~v2) begin res_v <= 1'b1; st <= IDLE; end
            default: st <= IDLE;
            endcase
            if (SPLIT && step_mv) begin
                if (sp == 4'd0) begin mv_v <= 1'b1; ridx <= ridx + 8'd1; tag <= ridx; end
                if (emit && leaf1) res_v <= 1'b1;
                if (emit && !leaf1) out_v <= 1'b1;
            end
        end
        if (SPLIT && step_mv) begin
            if (sp == 4'd0) begin mv_idx <= ridx; mv_from <= enc64(m.f); mv_to <= enc64(to); mv_promo <= promo ? ptype : 3'd0; end
            if (emit) begin out_pos <= c; out_tag <= (sp == 4'd0) ? ridx : tag; end     // else one may still be waiting
        end
    end

    // ---- counters: the subtree result, or one move for the splitter at depth 1 ----
    wire [63:0] lc = legal & them;
    always_ff @(posedge clk) begin
        v2    <= ~rst & ~SPLIT & (st == LEAF);
        l_all <= 7'd0; l_cap <= 7'd0; l_pr <= 4'd0; l_prc <= 4'd0;
        if (s1_v & ~SPLIT) begin
            l_all <= pop64(legal);
            l_cap <= pop64(lc);
            if (~s1_ep & (s1_t == PAWN)) begin l_pr <= pop8(legal[63:56]); l_prc <= pop8(lc[63:56]); end
        end
        l_ep  <= s1_v & s1_ep & ~ep_bad;
        l_cas <= issue ? 2'd0 : {1'b0, castle_s} + {1'b0, castle_l};    // with the last step of the node
        if (SPLIT) begin
            if (step_mv) begin
                res_tag <= ridx; res_nodes <= 48'd1; res_caps <= {47'd0, is_cap}; res_eps <= {47'd0, m.ep};
                res_cast <= {47'd0, m.cas}; res_prom <= {47'd0, promo};
            end
        end else if (st == IDLE && job_r && job_v) begin
            res_tag <= job_tag; res_nodes <= '0; res_caps <= '0; res_eps <= '0; res_cast <= '0; res_prom <= '0;
        end else if (v2) begin
            // each target on the last rank stands for four promotions
            res_nodes <= res_nodes + {41'd0, l_all} + {42'd0, {1'b0, l_pr, 1'b0} + {2'd0, l_pr}} + {46'd0, l_cas};
            res_caps  <= res_caps + {41'd0, l_cap} + {42'd0, {1'b0, l_prc, 1'b0} + {2'd0, l_prc}} + {47'd0, l_ep};
            res_eps   <= res_eps + {47'd0, l_ep};
            res_cast  <= res_cast + {46'd0, l_cas};
            res_prom  <= res_prom + {42'd0, l_pr, 2'b00};
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Top: root position, splitter, job queue, workers, collector
// ---------------------------------------------------------------------------------------------
module chess_movegen import chess_pkg::*; #(
    parameter int NW = 12                       // workers
) (
    input  logic        clk, rst,
    input  logic        sq_we,
    input  logic [5:0]  sq_addr,
    input  logic [3:0]  sq_piece,
    input  logic        start,
    input  logic        black_to_move,
    input  logic [3:0]  castling,
    input  logic        ep_valid,
    input  logic [2:0]  ep_file,
    input  logic [3:0]  depth,
    output logic        busy,
    output logic        done,
    output logic [7:0]  n_moves,
    output logic        in_check,
    input  logic [8:0]  rd_addr,
    output logic [62:0] rd_data
);
    // ---- root position ----
    logic [63:0] r_blk, r_t2, r_t1, r_t0;
    pos_t        root;
    logic        blk;                           // black moves first: results are mirrored back
    logic [3:0]  dq;
    logic        clr, go;                       // clearing the move counters, then starting the splitter
    logic [7:0]  ca;
    always_ff @(posedge clk) if (sq_we & ~busy) begin
        r_blk[sq_addr] <= sq_piece[3];
        r_t2[sq_addr] <= sq_piece[2]; r_t1[sq_addr] <= sq_piece[1]; r_t0[sq_addr] <= sq_piece[0];
    end
    wire [63:0] r_occ = r_t2 | r_t1 | r_t0;
    always_ff @(posedge clk) if (start & ~busy) begin
        blk <= black_to_move;
        dq  <= (depth == 4'd0) ? 4'd1 : depth;
        root.us  <= black_to_move ? mirror(r_blk & r_occ) : (~r_blk & r_occ);
        root.t2  <= black_to_move ? mirror(r_t2) : r_t2;
        root.t1  <= black_to_move ? mirror(r_t1) : r_t1;
        root.t0  <= black_to_move ? mirror(r_t0) : r_t0;
        root.cu  <= black_to_move ? castling[3:2] : castling[1:0];
        root.ct  <= black_to_move ? castling[1:0] : castling[3:2];
        root.epv <= ep_valid; root.epf <= ep_file;
    end

    // ---- splitter ----
    logic          s_jr, s_ov, s_or, s_mv, s_rv, s_rr, s_idle;
    logic [PW-1:0] s_pos;
    logic [7:0]    s_tag, s_midx, s_rtag;
    logic [5:0]    s_from, s_to;
    logic [2:0]    s_pr;
    logic [47:0]   s_n, s_c, s_e, s_k, s_p;
    logic [3:0]    s_cut;
    assign s_cut = (dq >= 4'd3) ? dq - 4'd2 : (dq == 4'd2) ? 4'd1 : 4'd0;
    chess_walker #(.SPLIT(1'b1)) u_split (
        .clk(clk), .rst(rst), .job_v(go), .job_r(s_jr), .job_pos(root), .job_depth(dq), .job_cut(s_cut), .job_tag(8'd0),
        .out_v(s_ov), .out_r(s_or), .out_pos(s_pos), .out_tag(s_tag),
        .mv_v(s_mv), .mv_idx(s_midx), .mv_from(s_from), .mv_to(s_to), .mv_promo(s_pr), .root_check(in_check),
        .res_v(s_rv), .res_r(s_rr), .res_tag(s_rtag), .res_nodes(s_n), .res_caps(s_c), .res_eps(s_e), .res_cast(s_k), .res_prom(s_p),
        .idle(s_idle));

    // ---- job queue: 16 entries and an output register ----
    localparam int JW = PW + 8;
    logic [JW-1:0] jq [0:15];
    logic [JW-1:0] jout;
    logic [3:0]    jwp, jrp;
    logic [4:0]    jcnt;
    logic          jov, jtake;
    wire           jpush = s_ov & s_or;
    wire           jpop  = (jcnt != 5'd0) & (~jov | jtake);
    assign s_or = ~jcnt[4];
    always_ff @(posedge clk) begin
        if (jpush) jq[jwp] <= {s_pos, s_tag};
        if (jpop) jout <= jq[jrp];
        if (rst) begin jwp <= '0; jrp <= '0; jcnt <= '0; jov <= 1'b0; end
        else begin
            if (jpush) jwp <= jwp + 4'd1;
            if (jpop)  jrp <= jrp + 4'd1;
            jcnt <= jcnt + {4'd0, jpush} - {4'd0, jpop};
            if (jpop) jov <= 1'b1; else if (jtake) jov <= 1'b0;
        end
    end

    // ---- workers; source NW of the collector is the splitter ----
    logic [NW-1:0]         w_jv, w_jr, w_idle;
    logic [NW:0]           rv, rr;
    logic [NW:0][247:0]    rbus;                // {tag, nodes, captures, en passant, castlings, promotions}
    logic [PW-1:0]         j_pos;
    logic [7:0]            j_tag;
    assign {j_pos, j_tag} = jout;
    assign w_jv  = w_jr & (~w_jr + NW'(1)) & {NW{jov}};     // the job goes to the first free worker
    assign jtake = jov & (|w_jr);
    for (genvar i = 0; i < NW; i++) begin : g_w
        logic [7:0]  t;
        logic [47:0] n, c, e, k, p;
        chess_walker #(.SPLIT(1'b0)) u_w (
            .clk(clk), .rst(rst), .job_v(w_jv[i]), .job_r(w_jr[i]), .job_pos(j_pos), .job_depth(s_cut), .job_cut(4'd0), .job_tag(j_tag),
            .out_v(), .out_r(1'b1), .out_pos(), .out_tag(), .mv_v(), .mv_idx(), .mv_from(), .mv_to(), .mv_promo(), .root_check(),
            .res_v(rv[i]), .res_r(rr[i]), .res_tag(t), .res_nodes(n), .res_caps(c), .res_eps(e), .res_cast(k), .res_prom(p),
            .idle(w_idle[i]));
        assign rbus[i] = {t, n, c, e, k, p};
    end
    assign rv[NW] = s_rv;
    assign s_rr = rr[NW];
    assign rbus[NW] = {s_rtag, s_n, s_c, s_e, s_k, s_p};

    // ---- collector: one result per cycle, round robin ----
    logic [NW:0]  last;                         // sources at or below the last one served
    wire  [NW:0]  hi = rv & ~last;
    wire  [NW:0]  pick = (hi != '0) ? hi : rv;
    assign rr = pick & (~pick + (NW+1)'(1));
    logic         c1v, c2v;
    logic [7:0]   c1t, c2t;
    logic [47:0]  c1n, c1c, c1e, c1k, c1p, c2n;
    logic [247:0] rsel;
    always_comb begin
        rsel = '0;
        for (int i = 0; i <= NW; i++) rsel |= rbus[i] & {248{rr[i]}};
    end
    // per-move counters: read with the selected tag, add and write in the next cycle
    logic [47:0] cnt [0:255];
    logic [47:0] cnt_q;
    logic [47:0] tot_n, tot_c, tot_e, tot_k, tot_p;
    wire  [47:0] cnt_new = ((c2v && c2t == c1t) ? c2n : cnt_q) + c1n;   // previous sum is still being written
    always_ff @(posedge clk) begin
        cnt_q <= cnt[busy ? rsel[247:240] : rd_addr[7:0]];
        if (clr | c1v) cnt[clr ? ca : c1t] <= clr ? 48'd0 : cnt_new;
        {c1t, c1n, c1c, c1e, c1k, c1p} <= rsel;
        c2t <= c1t; c2n <= cnt_new;
        if (rst) begin c1v <= 1'b0; c2v <= 1'b0; last <= '0; end
        else begin
            c1v <= (rv != '0); c2v <= c1v;
            if (rv != '0) last <= rr | (rr - (NW+1)'(1));
        end
        if (clr) begin tot_n <= '0; tot_c <= '0; tot_e <= '0; tot_k <= '0; tot_p <= '0; end
        else if (c1v) begin
            tot_n <= tot_n + c1n; tot_c <= tot_c + c1c; tot_e <= tot_e + c1e; tot_k <= tot_k + c1k; tot_p <= tot_p + c1p;
        end
    end

    // ---- root move list, in board coordinates ----
    logic [14:0] ml [0:255];
    logic [14:0] ml_q;
    logic [3:0]  ra;
    logic [47:0] rt;
    wire  [5:0]  fl = {{3{blk}}, 3'b000};
    always_ff @(posedge clk) begin
        if (s_mv) ml[s_midx] <= {s_pr, s_from ^ fl, s_to ^ fl};
        ml_q <= ml[rd_addr[7:0]];
        ra <= {rd_addr[8], rd_addr[2:0]};
        rd_data <= ra[3] ? {15'd0, rt} : {ml_q, cnt_q};
    end
    always_comb
        case (ra[2:0])
        3'd0: rt = tot_n;
        3'd1: rt = tot_c;
        3'd2: rt = tot_e;
        3'd3: rt = tot_k;
        3'd4: rt = tot_p;
        default: rt = 48'd0;
        endcase

    // ---- sequencing ----
    logic run;
    wire  quiet = s_idle & (jcnt == 5'd0) & ~jov & (&w_idle) & (rv == '0) & ~c1v;
    assign busy = clr | go | run;
    always_ff @(posedge clk) begin
        if (rst) begin clr <= 1'b0; go <= 1'b0; run <= 1'b0; done <= 1'b0; ca <= '0; n_moves <= '0; end
        else begin
            done <= 1'b0;
            if (start & ~busy) begin clr <= 1'b1; ca <= '0; n_moves <= '0; end
            if (clr) begin ca <= ca + 8'd1; if (ca == 8'hff) begin clr <= 1'b0; go <= 1'b1; end end
            if (go & s_jr) begin go <= 1'b0; run <= 1'b1; end
            if (s_mv) n_moves <= n_moves + 8'd1;
            if (run & quiet) begin run <= 1'b0; done <= 1'b1; end
        end
    end
endmodule
