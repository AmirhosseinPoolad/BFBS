// sat_bcp: complete DPLL SAT solver with fully parallel Boolean constraint propagation.
//
// Decides satisfiability of a CNF formula with up to NV variables and NC clauses of at most K
// literals (longer clauses have to be split by the host with auxiliary variables), and can
// enumerate all solutions. No clause learning and no restarts: this is DPLL, not CDCL.
//
// Architecture
//   Clause array   one sat_clause cell per clause. Each literal slot holds {variable, polarity}
//                  and its own 2-bit truth state, updated by snooping a broadcast bus that
//                  carries one assignment or one un-assignment per clock. All clauses evaluate
//                  every clock: falsified (conflict), unit, or open with 2, 3 or >=4 free literals.
//   Unit merge     radix-4 elastic tree collecting the literals of all unit clauses, delivering
//                  one per clock. Already true literals are dropped, already false ones are a
//                  conflict, the others are assigned and pushed on the trail.
//   Decision       when propagation is quiescent, a pipelined radix-4 minimum tree names the
//                  shortest open clause (lowest index on ties). Its free variables are probed one
//                  per clock on the broadcast bus; every open clause containing the variable
//                  contributes 4/2/1 for 2/3/>=4 free literals (Jeroslow-Wang weights) to one of
//                  two adder trees, by polarity. The variable with the largest total wins (first
//                  slot on ties); the heavier polarity is tried first (true on ties).
//                  No open clause left means the formula is satisfied.
//   Backtracking   chronological: the trail (block RAM) is popped one entry per clock back to the
//                  latest untried decision, which is flipped and pushed as an implied literal of
//                  the level below. Popping the whole trail without finding one means UNSAT.
//
// Formula load (DIMACS style, one beat per clock when cl_valid & cl_ready)
//   cl_end=0: literal beat, cl_var with polarity cl_neg. cl_end=1: end of clause, like the "0" in
//   DIMACS (cl_neg/cl_var ignored); a clause without literals is the empty (false) clause.
//   Clauses can be added at any time while not busy, also after a result; an accepted beat then
//   returns the solver to idle. A clause with more than K literals or more than NC clauses
//   sets err; only CLEAR or rst removes it and SOLVE is refused until then (the clauses held at
//   that point are not a meaningful formula). Literals of an unfinished clause have no effect on a
//   search; they wait for the rest of their clause.
// Commands (cmd_valid for one clock)
//   0 CLEAR  remove all clauses            (ignored while busy)
//   1 SOLVE  search from the empty assignment (ignored while busy or err)
//   2 NEXT   after sat: continue with the next solution; unsat then means "no more solutions"
//            (ignored unless sat is high)
//   3 ABORT  stop a running search, back to idle; the formula is kept (ignored unless busy)
// Result
//   busy falls and exactly one of sat / unsat is high until the next clause beat or the next command
//   that is not ignored.
//   Model: rd_var -> rd_assigned, rd_value one clock later, valid while sat is high. Variables
//   with rd_assigned=0 are don't-care, so a solution is a cube; cubes returned by successive
//   NEXT commands are disjoint and together cover exactly the set of satisfying assignments.
//   stat_sel -> stat (combinational): 0 decisions, 1 conflicts, 2 implied assignments (flipped
//   decisions not included), 3 busy clocks. SOLVE and rst zero them, NEXT continues them; they
//   count modulo 2^32.
// Speed: up to one implication per clock, L+3 clocks (L = log4 NC) from an assignment to its first
//   consequence; a decision follows the last assignment after 2L+K+9 clocks.
//   An implied literal that contradicts the assignment is a conflict in the clock it arrives.
// Repeated or complementary literals within a clause are allowed; free literals are counted per
//   slot, so (x or x) is treated as an open two-literal clause and not as a unit.
// Restrictions: NC a power of 4, at least 64; NV a power of 2; K >= 2.

module sat_clause #(
    parameter int K  = 4,
    parameter int VW = 8
) (
    input  logic            clk,
    input  logic            drop,         // remove the clause
    input  logic            load,         // store a clause, all literals unassigned
    input  logic [K-1:0]    ld_lv,        // slot used
    input  logic [K-1:0]    ld_neg,
    input  logic [K*VW-1:0] ld_var,
    input  logic            ev_clr,       // un-assign everything
    input  logic            ev_set,       // ev_var := ev_val
    input  logic            ev_unset,     // ev_var := unassigned
    input  logic            ev_val,
    input  logic [VW-1:0]   ev_var,
    input  logic            flush,        // forget which unit literal was delivered
    output logic            conflict,
    output logic            unit_req,
    output logic [VW:0]     unit_lit,     // {negated, variable}
    input  logic            unit_ack,
    output logic [1:0]      key,          // open clause: 0/1/2 = 2/3/>=4 free literals; 3 = not open
    output logic [2:0]      w_pos,        // weight of this clause for literal ev_var
    output logic [2:0]      w_neg         // ... and for its negation
);
    logic            used, unit, sent;
    logic [K-1:0]    lv, neg, asg, tru;   // slot used, polarity, assigned, literal true
    logic [K*VW-1:0] vars;
    logic [K-1:0]    hit, free;
    logic            open, one, two, three, four;
    logic [1:0]      key_n;
    logic [2:0]      w;
    logic [VW:0]     flit;

    genvar g;
    generate for (g = 0; g < K; g = g + 1) begin : g_hit
        assign hit[g] = lv[g] && (vars[g*VW +: VW] == ev_var);
    end endgenerate

    assign free = lv & ~asg;
    assign open = used && !(|(asg & tru));

    // saturating count of free literals (one/two/three: at least that many) and the first of them
    always_comb begin
        one = 1'b0; two = 1'b0; three = 1'b0;
        flit = '0;
        key_n = 2'd3;
        four = 1'b0;
        for (int i = 0; i < K; i++) begin
            if (free[i]) begin
                four  = three;
                three = two;
                two   = one;
                one   = 1'b1;
                flit  = flit | {neg[i], vars[i*VW +: VW]};   // meaningful only when unit
            end
        end
        if (open && two) key_n = four ? 2'd2 : three ? 2'd1 : 2'd0;
    end
    always_ff @(posedge clk) begin
        if (load) begin
            lv   <= ld_lv;
            neg  <= ld_neg;
            vars <= ld_var;
        end
        if (drop)      used <= 1'b0;
        else if (load) used <= 1'b1;

        if (load || ev_clr) asg <= '0;
        else if (ev_set)    asg <= asg | hit;
        else if (ev_unset)  asg <= asg & ~hit;
        if (ev_set) tru <= (tru & ~hit) | (hit & ({K{ev_val}} ^ neg));

        conflict <= open && !one;
        unit     <= open && one && !two;
        unit_lit <= flit;
        key      <= key_n;
        sent     <= !flush && (sent || unit_ack);

        w_pos <= (|(hit & ~neg)) ? w : 3'd0;
        w_neg <= (|(hit &  neg)) ? w : 3'd0;
    end
    assign unit_req = unit && !sent;
    assign w = {key == 2'd0, key == 2'd1, key == 2'd2};
endmodule


module sat_bcp #(
    parameter int NV = 256,
    parameter int NC = 1024,
    parameter int K  = 4,
    localparam int VW = $clog2(NV),
    localparam int CW = $clog2(NC)
) (
    input  logic          clk,
    input  logic          rst,
    // clause stream
    input  logic          cl_valid,
    output logic          cl_ready,
    input  logic          cl_end,
    input  logic          cl_neg,
    input  logic [VW-1:0] cl_var,
    // command and status
    input  logic          cmd_valid,
    input  logic [1:0]    cmd_op,
    output logic          busy,
    output logic          sat,
    output logic          unsat,
    output logic          err,
    output logic [CW:0]   num_clauses,
    // model and statistics
    input  logic [VW-1:0] rd_var,
    output logic          rd_assigned,
    output logic          rd_value,
    input  logic [1:0]    stat_sel,
    output logic [31:0]   stat
);
    localparam int L     = CW / 2;          // tree levels
    localparam int NI    = (NC - 1) / 3;    // internal nodes of a 4-ary heap with NC leaves
    localparam int SW    = CW + 3;          // weight sums, up to 4*NC
    localparam int QUIET = L + 4;           // clocks without activity before the array is stable
    localparam int PL    = L + 2;           // probe to weight-sum latency
    localparam int NG    = NC / 32;

    localparam logic [1:0] CMD_CLEAR = 2'd0, CMD_SOLVE = 2'd1, CMD_NEXT = 2'd2, CMD_ABORT = 2'd3;

    typedef enum logic [3:0] {
        S_IDLE, S_INIT, S_SETTLE, S_PROP, S_FETCH, S_PROBE, S_SCORE, S_DECIDE,
        S_BACK, S_FLIP, S_SAT, S_UNSAT
    } state_t;
    state_t state;

    // ------------------------------------------------------------------ clause loading
    logic [K-1:0]           st_lv, st_neg, ld_lv, ld_neg;
    logic [K-1:0][VW-1:0]   st_var, ld_var;
    logic [$clog2(K+1)-1:0] st_n;
    logic                   ld_en, drop, beat, idle;
    logic [CW-1:0]          ld_idx;

    assign idle     = (state == S_IDLE) || (state == S_SAT) || (state == S_UNSAT);
    assign busy     = !idle;
    assign sat      = (state == S_SAT);
    assign unsat    = (state == S_UNSAT);
    assign cl_ready = idle && !cmd_valid && !rst;
    assign beat     = cl_valid && cl_ready;

    logic do_clear;
    assign do_clear = rst || (cmd_valid && cmd_op == CMD_CLEAR && idle);

    always_ff @(posedge clk) begin
        ld_en <= 1'b0;
        drop  <= do_clear;
        if (do_clear) begin
            st_n        <= '0;
            st_lv       <= '0;
            err         <= 1'b0;
            num_clauses <= '0;
        end else if (beat && !cl_end) begin
            if (st_n == K) err <= 1'b1;
            else begin
                st_n <= st_n + 1'b1;
                for (int i = 0; i < K; i++) if (st_n == i) begin
                    st_lv[i]  <= 1'b1;
                    st_neg[i] <= cl_neg;
                    st_var[i] <= cl_var;
                end
            end
        end else if (beat) begin
            st_n  <= '0;
            st_lv <= '0;
            if (num_clauses[CW]) err <= 1'b1;
            else begin
                ld_en       <= 1'b1;
                num_clauses <= num_clauses + 1'b1;
            end
        end
        if (beat && cl_end) begin
            ld_idx <= num_clauses[CW-1:0];
            ld_lv  <= st_lv;
            ld_neg <= st_neg;
            ld_var <= st_var;
        end
    end

    // literal store for the decision unit
    logic [K*(VW+2)-1:0] cmem [0:NC-1];
    logic [K*(VW+2)-1:0] cq;
    logic [CW-1:0]       dec_idx;
    always_ff @(posedge clk) begin
        if (ld_en) cmem[ld_idx] <= {ld_lv, ld_neg, ld_var};
        cq <= cmem[dec_idx];
    end
    logic [K-1:0]         cq_lv, cq_neg;
    logic [K-1:0][VW-1:0] cq_var;
    assign {cq_lv, cq_neg, cq_var} = cq;

    // ------------------------------------------------------------------ clause array
    logic          ev_clr, ev_set, ev_unset, ev_val, flush;
    logic [VW-1:0] ev_var;
    logic [NC-1:0] cf;                      // falsified clauses

    // 4-ary heaps: node j has children 4j+1 .. 4j+4, the clauses are nodes NI .. NI+NC-1
    wire          u_v   [0:NI+NC-1];        // unit literal merge
    wire          u_ack [0:NI+NC-1];
    wire [VW:0]   u_lit [0:NI+NC-1];
    wire [1:0]    m_key [0:NI+NC-1];        // shortest open clause
    wire [CW-1:0] m_idx [0:NI+NC-1];
    wire [SW-1:0] s_pos [0:NI+NC-1];        // weight sums
    wire [SW-1:0] s_neg [0:NI+NC-1];

    genvar c, l, n;
    generate
        for (c = 0; c < NC; c = c + 1) begin : g_cl
            logic [2:0] wp, wn;
            sat_clause #(.K(K), .VW(VW)) u_cl (
                .clk(clk), .drop(drop), .load(ld_en && ld_idx == c),
                .ld_lv(ld_lv), .ld_neg(ld_neg), .ld_var(ld_var),
                .ev_clr(ev_clr), .ev_set(ev_set), .ev_unset(ev_unset),
                .ev_val(ev_val), .ev_var(ev_var), .flush(flush),
                .conflict(cf[c]),
                .unit_req(u_v[NI+c]), .unit_lit(u_lit[NI+c]), .unit_ack(u_ack[NI+c]),
                .key(m_key[NI+c]), .w_pos(wp), .w_neg(wn));
            assign m_idx[NI+c] = '0;
            assign s_pos[NI+c] = SW'(wp);
            assign s_neg[NI+c] = SW'(wn);
        end

        for (l = 0; l < L; l = l + 1) begin : g_lvl
            localparam int BASE = ((1 << (2*l)) - 1) / 3;   // first node of level l (root = 0)
            localparam int IW   = 2 * (L - l);              // index bits decided below this node
            localparam int WW   = IW + 3;                   // 4^(L-l) clauses, weight <= 4 each
            for (n = 0; n < (1 << (2*l)); n = n + 1) begin : g_n
                localparam int J  = BASE + n;
                localparam int CH = 4*J + 1;

                // unit literals: one-entry register per node, lowest child first
                logic        v, take;
                logic [VW:0] lit;
                logic [3:0]  gnt;
                assign take   = !v || u_ack[J];
                assign gnt[0] = u_v[CH];
                assign gnt[1] = u_v[CH+1] && !u_v[CH];
                assign gnt[2] = u_v[CH+2] && !u_v[CH+1] && !u_v[CH];
                assign gnt[3] = u_v[CH+3] && !u_v[CH+2] && !u_v[CH+1] && !u_v[CH];
                assign u_ack[CH]   = take && gnt[0];
                assign u_ack[CH+1] = take && gnt[1];
                assign u_ack[CH+2] = take && gnt[2];
                assign u_ack[CH+3] = take && gnt[3];
                always_ff @(posedge clk) begin
                    if (flush)     v <= 1'b0;
                    else if (take) v <= |gnt;
                    if (take)
                        lit <= ({(VW+1){gnt[0]}} & u_lit[CH])   | ({(VW+1){gnt[1]}} & u_lit[CH+1])
                             | ({(VW+1){gnt[2]}} & u_lit[CH+2]) | ({(VW+1){gnt[3]}} & u_lit[CH+3]);
                end
                assign u_v[J]   = v;
                assign u_lit[J] = lit;

                // shortest open clause
                logic [1:0]    k01, k23, key;
                logic          r01, r23, r;
                logic [IW-1:0] idx;
                assign r01 = m_key[CH+1] < m_key[CH];
                assign r23 = m_key[CH+3] < m_key[CH+2];
                assign k01 = r01 ? m_key[CH+1] : m_key[CH];
                assign k23 = r23 ? m_key[CH+3] : m_key[CH+2];
                assign r   = k23 < k01;
                if (IW == 2) begin : g_i0
                    always_ff @(posedge clk) idx <= {r, r ? r23 : r01};
                end else begin : g_i
                    logic [IW-3:0] sub;
                    assign sub = r ? (r23 ? m_idx[CH+3][IW-3:0] : m_idx[CH+2][IW-3:0])
                                   : (r01 ? m_idx[CH+1][IW-3:0] : m_idx[CH][IW-3:0]);
                    always_ff @(posedge clk) idx <= {r, r ? r23 : r01, sub};
                end
                always_ff @(posedge clk) key <= r ? k23 : k01;
                assign m_key[J] = key;
                assign m_idx[J] = CW'(idx);

                // weight sums
                logic [WW-1:0] sp, sn;
                always_ff @(posedge clk) begin
                    sp <= (s_pos[CH][WW-1:0]   + s_pos[CH+1][WW-1:0])
                        + (s_pos[CH+2][WW-1:0] + s_pos[CH+3][WW-1:0]);
                    sn <= (s_neg[CH][WW-1:0]   + s_neg[CH+1][WW-1:0])
                        + (s_neg[CH+2][WW-1:0] + s_neg[CH+3][WW-1:0]);
                end
                assign s_pos[J] = SW'(sp);
                assign s_neg[J] = SW'(sn);
            end
        end
    endgenerate

    logic [NG-1:0] cf_grp;
    logic          cf_any;
    always_ff @(posedge clk) begin
        for (int i = 0; i < NG; i++) cf_grp[i] <= |cf[i*32 +: 32];
        cf_any <= |cf_grp;
    end

    // ------------------------------------------------------------------ assignment and trail
    logic [NV-1:0] asgd, aval;
    logic [VW+1:0] trail [0:NV-1];          // {untried decision, value, variable}
    logic [VW+1:0] tq;
    logic [VW:0]   tp;                      // entries on the trail
    logic [VW-1:0] rp;                      // next entry to read while backtracking
    logic          tq_v;

    logic          push, push_dec, push_val, pop;
    logic [VW-1:0] push_var;

    always_ff @(posedge clk) begin
        if (push) trail[tp[VW-1:0]] <= {push_dec, push_val, push_var};
        tq <= trail[rp];
    end
    logic          tq_dec, tq_val;
    logic [VW-1:0] tq_var;
    assign {tq_dec, tq_val, tq_var} = tq;

    // implied literal at the root of the merge tree against the current assignment
    logic          im_v, im_val, im_known, im_new, im_bad;
    logic [VW-1:0] im_var;
    assign im_v     = u_v[0] && (state == S_PROP);
    assign im_var   = u_lit[0][VW-1:0];
    assign im_val   = !u_lit[0][VW];
    assign im_known = asgd[im_var];
    assign im_new   = im_v && !im_known;
    assign im_bad   = im_v && im_known && (aval[im_var] != im_val);
    assign u_ack[0] = 1'b1;                 // the root is consumed every clock

    // ------------------------------------------------------------------ decision scoring
    logic [$clog2(K)-1:0]  slot;
    logic                  slot_last, probe;
    logic [PL-1:0]         pv, pl;          // probe valid / last slot, travelling with the sums
    logic [PL-1:0][VW-1:0] pvar;
    logic [SW:0]           total, best;
    logic [VW-1:0]         best_var;
    logic                  best_val;
    assign slot_last = (slot == K-1);
    assign probe     = (state == S_PROBE) && cq_lv[slot] && !asgd[cq_var[slot]];
    assign total     = {1'b0, s_pos[0]} + {1'b0, s_neg[0]};
    always_ff @(posedge clk) begin
        pv   <= {pv[PL-2:0], probe};
        pl   <= {pl[PL-2:0], (state == S_PROBE) && slot_last};
        pvar <= {pvar[PL-2:0], cq_var[slot]};
        if (state == S_FETCH) best <= '0;
        else if (pv[PL-1] && total > best) begin
            best     <= total;
            best_var <= pvar[PL-1];
            best_val <= (s_pos[0] >= s_neg[0]);
        end
        if (rst) begin
            pv <= '0;
            pl <= '0;
        end
    end

    // ------------------------------------------------------------------ control
    logic [$clog2(QUIET+1)-1:0] cnt;
    logic          conflict, fv_val, abort;
    logic [VW-1:0] fv_var;
    assign conflict = (state == S_PROP) && (cf_any || im_bad);
    assign abort    = cmd_valid && cmd_op == CMD_ABORT;
    assign flush    = !(state == S_PROP || state == S_FETCH || state == S_PROBE
                        || state == S_SCORE || state == S_DECIDE);
    assign pop      = (state == S_BACK) && tq_v;
    assign dec_idx  = m_idx[0];

    always_comb begin
        push     = 1'b0;
        push_dec = 1'b0;
        push_val = im_val;
        push_var = im_var;
        case (state)
            S_PROP:   push = im_new && !conflict;
            S_DECIDE: begin push = 1'b1; push_dec = 1'b1; push_val = best_val; push_var = best_var; end
            S_FLIP:   begin push = 1'b1; push_val = fv_val; push_var = fv_var; end
            default:  ;
        endcase
    end

    always_ff @(posedge clk) begin
        // broadcast bus: assignments and un-assignments, or the variable being probed
        ev_clr   <= (state == S_INIT);
        ev_set   <= push;
        ev_unset <= pop;
        ev_val   <= push_val;
        ev_var   <= push ? push_var : pop ? tq_var : cq_var[slot];

        if (push) begin
            asgd[push_var] <= 1'b1;
            aval[push_var] <= push_val;
        end else if (pop) asgd[tq_var] <= 1'b0;

        if (push)     tp <= tp + 1'b1;
        else if (pop) tp <= tp - 1'b1;

        tq_v <= 1'b0;
        cnt  <= cnt + 1'b1;
        case (state)
            S_INIT: begin                       // empty assignment
                asgd  <= '0;
                tp    <= '0;
                cnt   <= '0;
                state <= S_SETTLE;
            end
            S_SETTLE: if (cnt == 3) begin       // stale flags of the abandoned branch drain
                cnt   <= '0;
                state <= S_PROP;
            end
            S_PROP: begin
                if (u_v[0]) cnt <= '0;
                if (conflict) begin
                    rp    <= tp[VW-1:0] - 1'b1;
                    state <= (tp == 0) ? S_UNSAT : S_BACK;
                end else if (!u_v[0] && cnt == QUIET)
                    state <= (m_key[0] == 2'd3) ? S_SAT : S_FETCH;
            end
            S_FETCH: begin                      // clause literals leave cmem
                slot  <= '0;
                state <= S_PROBE;
            end
            S_PROBE: begin
                slot <= slot + 1'b1;
                if (slot_last) state <= S_SCORE;
            end
            S_SCORE: if (pl[PL-1]) state <= S_DECIDE;
            S_DECIDE: begin
                cnt   <= '0;
                state <= S_PROP;
            end
            S_BACK: begin                       // one entry per clock, read one ahead
                rp   <= rp - 1'b1;
                tq_v <= 1'b1;
                if (pop) begin
                    fv_var <= tq_var;
                    fv_val <= !tq_val;
                    if (tq_dec) begin
                        tq_v  <= 1'b0;
                        state <= S_FLIP;
                    end else if (tp == 1) begin
                        tq_v  <= 1'b0;
                        state <= S_UNSAT;
                    end
                end
            end
            S_FLIP: begin
                cnt   <= '0;
                state <= S_SETTLE;
            end
            S_SAT: begin
                rp <= tp[VW-1:0] - 1'b1;
                if (cmd_valid && cmd_op == CMD_NEXT) state <= (tp == 0) ? S_UNSAT : S_BACK;
            end
            default: ;
        endcase

        if (idle) begin
            if (beat || do_clear) state <= S_IDLE;
            if (cmd_valid && cmd_op == CMD_SOLVE && !err) state <= S_INIT;
        end else if (abort) state <= S_IDLE;
        if (rst) state <= S_IDLE;
    end

    always_ff @(posedge clk) begin
        rd_assigned <= asgd[rd_var];
        rd_value    <= aval[rd_var] && asgd[rd_var];
    end

    logic [31:0] n_dec, n_conf, n_impl, n_clk;
    always_ff @(posedge clk) begin
        if (rst || state == S_INIT) begin
            n_dec  <= '0;
            n_conf <= '0;
            n_impl <= '0;
            n_clk  <= '0;
        end else begin
            if (state == S_DECIDE)        n_dec  <= n_dec + 1'b1;
            if (conflict)                 n_conf <= n_conf + 1'b1;
            if (push && state == S_PROP)  n_impl <= n_impl + 1'b1;
            if (busy)                     n_clk  <= n_clk + 1'b1;
        end
    end
    always_comb case (stat_sel)
        2'd0:    stat = n_dec;
        2'd1:    stat = n_conf;
        2'd2:    stat = n_impl;
        default: stat = n_clk;
    endcase
endmodule
