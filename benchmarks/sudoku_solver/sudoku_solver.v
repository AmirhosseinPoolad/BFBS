// sudoku_solver: hardware Sudoku solver for N x N grids (N = BS^2, default 25 x 25 with
// 5 x 5 boxes) by constraint propagation with depth-first backtracking.
//
// State: one N-bit candidate mask per cell. Every clock the whole board takes one
// propagation step, all in one combinational stage:
//   naked singles  : a cell loses every digit fixed in a peer cell (row, column, box)
//   hidden singles : a digit that has exactly one candidate cell in some unit is placed there
//   contradictions : empty cell, a digit fixed twice in a unit, or a digit missing from a unit
// When propagation makes no progress, the unfixed cell with the fewest candidates (a
// minimum-remaining-values tree over all cells) is guessed with its lowest digit; the board
// with that digit removed from the cell is pushed onto a stack in BRAM (DEPTH boards). A
// contradiction pops the stack. Ends with solved, or unsat (empty stack / stack overflow).
// Host: ld_we/ld_cell/ld_val (0 = empty, 1..N) load the givens; start; done/solved/unsat;
// rd_cell -> rd_val (1..N, 0 if unfixed) one clock later; guesses = number of guesses.

module sudoku_solver #(
    parameter BS    = 5,
    parameter CW    = 10,             // cell index width
    parameter VW    = 5,              // value width
    parameter DEPTH = 64,
    parameter SW    = 6               // stack pointer width
) (
    input              clk,
    input              rst,
    input              ld_we,
    input      [CW-1:0] ld_cell,
    input      [VW-1:0] ld_val,
    input              start,
    output reg         done,
    output reg         solved,
    output reg         unsat,
    output reg [15:0]  guesses,
    input      [CW-1:0] rd_cell,
    output reg [VW-1:0] rd_val
);
    localparam N  = BS * BS;
    localparam NC = N * N;
    localparam BW = N * NC;

    reg  [BW-1:0] B;                  // candidate masks, cell c at [N*c +: N]
    wire [NC-1:0] fixed;
    genvar c, u, d, i;

    // per cell: fixed (exactly one candidate)
    generate for (c = 0; c < NC; c = c + 1) begin : g_fix
        wire [N-1:0] m = B[N*c +: N];
        assign fixed[c] = (m != 0) && ((m & (m - 1'b1)) == 0);
    end endgenerate

    // per unit (rows 0..N-1, columns N..2N-1, boxes 2N..3N-1) and digit:
    //   fx_any / fx_two : digit fixed in >= 1 / >= 2 cells;  cd_any / cd_one : candidate in >= 1 / exactly 1 cell
    wire [3*N*N-1:0] fx_any, fx_two, cd_any, cd_one;
    generate for (u = 0; u < 3*N; u = u + 1) begin : g_unit
        for (d = 0; d < N; d = d + 1) begin : g_dig
            wire [N-1:0] f, k;        // over the N cells of the unit
            for (i = 0; i < N; i = i + 1) begin : g_cell
                // i-th cell of unit u
                localparam integer R = (u < N) ? u : (u < 2*N) ? i : ((u - 2*N) / BS) * BS + i / BS;
                localparam integer C = (u < N) ? i : (u < 2*N) ? (u - N) : ((u - 2*N) % BS) * BS + i % BS;
                localparam integer CI = R * N + C;
                assign f[i] = fixed[CI] && B[N*CI + d];
                assign k[i] = B[N*CI + d];
            end
            assign fx_any[u*N + d] = |f;
            assign fx_two[u*N + d] = (f & (f - 1'b1)) != 0;
            assign cd_any[u*N + d] = |k;
            assign cd_one[u*N + d] = (k != 0) && ((k & (k - 1'b1)) == 0);
        end
    end endgenerate

    // next board
    wire [BW-1:0] NB;
    wire [NC-1:0] empty_c;
    generate for (c = 0; c < NC; c = c + 1) begin : g_next
        localparam integer R = c / N, C = c % N, X = (R / BS) * BS + C / BS;
        wire [N-1:0] m    = B[N*c +: N];
        wire [N-1:0] elim = fx_any[R*N +: N] | fx_any[(N + C)*N +: N] | fx_any[(2*N + X)*N +: N];
        wire [N-1:0] hid  = m & (cd_one[R*N +: N] | cd_one[(N + C)*N +: N] | cd_one[(2*N + X)*N +: N]);
        wire [N-1:0] hlow = hid & ~(hid - 1'b1);        // lowest hidden-single digit
        assign NB[N*c +: N] = fixed[c] ? m : (hid != 0) ? hlow : (m & ~elim);
        assign empty_c[c] = (m == 0);
    end endgenerate
    wire contra = (|empty_c) || (|fx_two) || !(&cd_any);
    wire all_fixed = &fixed;
    wire progress = (NB != B);

    // minimum-remaining-values choice: tree over cells of {count, index}, unfixed cells only
    localparam KW = VW + 1;
    localparam NL = 1 << CW;
    wire [(KW+CW)*2*NL-1:0] tr;
    generate
        for (c = 0; c < NL; c = c + 1) begin : g_leaf
            if (c < NC) begin : g_v
                wire [N-1:0] m = B[N*c +: N];
                reg  [KW-1:0] pc;
                integer j;
                always @* begin
                    pc = 0;
                    for (j = 0; j < N; j = j + 1) pc = pc + m[j];
                end
                localparam [CW-1:0] CI = c;
                assign tr[(KW+CW)*(NL+c) +: KW+CW] = {fixed[c] ? {KW{1'b1}} : pc, CI};
            end else begin : g_e
                assign tr[(KW+CW)*(NL+c) +: KW+CW] = {(KW+CW){1'b1}};
            end
        end
        for (c = 1; c < NL; c = c + 1) begin : g_node
            wire [KW+CW-1:0] l = tr[(KW+CW)*2*c +: KW+CW], r = tr[(KW+CW)*(2*c+1) +: KW+CW];
            assign tr[(KW+CW)*c +: KW+CW] = (r[KW+CW-1:CW] < l[KW+CW-1:CW]) ? r : l;
        end
    endgenerate
    assign tr[KW+CW-1:0] = {(KW+CW){1'b0}};
    wire [CW-1:0] gc = tr[(KW+CW) +: CW];               // guess cell
    reg  [N-1:0]  gm;
    integer k;
    always @* begin
        gm = {N{1'b0}};
        for (k = 0; k < NC; k = k + 1) if (gc == k) gm = B[N*k +: N];
    end
    wire [N-1:0] glow = gm & ~(gm - 1'b1);

    // board stack: push writes the board with the guessed digit removed from the guess cell
    reg  [SW:0]   sp;
    wire guess = !contra && !all_fixed && !progress && sp != DEPTH;
    wire [BW-1:0] alt;
    generate for (c = 0; c < NC; c = c + 1) begin : g_alt
        assign alt[N*c +: N] = (gc == c) ? (gm & ~glow) : B[N*c +: N];
    end endgenerate
    reg  [BW-1:0] stk [0:DEPTH-1];
    reg  [BW-1:0] sq;
    localparam S_IDLE = 2'd0, S_RUN = 2'd1, S_POP = 2'd2, S_POP2 = 2'd3;
    reg  [1:0]    st;
    wire          push = (st == S_RUN) && guess;
    wire [SW-1:0] raddr = sp[SW-1:0] - 1'b1;
    always @(posedge clk) begin
        if (push) stk[sp[SW-1:0]] <= alt;
        sq <= stk[raddr];
    end

    integer q;
    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; done <= 1'b0; solved <= 1'b0; unsat <= 1'b0; B <= {BW{1'b1}}; sp <= 0;
        end else case (st)
            S_IDLE: begin
                if (ld_we)
                    for (q = 0; q < NC; q = q + 1)
                        if (ld_cell == q) B[N*q +: N] <= (ld_val == 0) ? {N{1'b1}} : ({{(N-1){1'b0}}, 1'b1} << (ld_val - 1'b1));
                if (start) begin
                    st <= S_RUN; done <= 1'b0; solved <= 1'b0; unsat <= 1'b0; sp <= 0; guesses <= 16'd0;
                end
            end
            S_RUN: begin
                if (contra) begin
                    if (sp == 0) begin unsat <= 1'b1; done <= 1'b1; st <= S_IDLE; end
                    else st <= S_POP;                   // read stk[sp-1]
                end else if (all_fixed) begin
                    solved <= 1'b1; done <= 1'b1; st <= S_IDLE;
                end else if (progress) begin
                    B <= NB;
                end else if (sp == DEPTH) begin
                    unsat <= 1'b1; done <= 1'b1; st <= S_IDLE;        // stack overflow
                end else begin
                    for (q = 0; q < NC; q = q + 1) if (gc == q) B[N*q +: N] <= glow;
                    sp <= sp + 1'b1;
                    guesses <= guesses + 1'b1;
                end
            end
            S_POP:  begin sp <= sp - 1'b1; st <= S_POP2; end      // sq = stk[sp-1] next clock
            default: begin B <= sq; st <= S_RUN; end
        endcase
    end

    // readout: select the cell's mask (one mux per digit, unused addresses read 0), then encode.
    // The mask of a fixed cell is one-hot, so the encoder is a plain OR per output bit.
    wire [NL-1:0] rd_fp = {{(NL-NC){1'b0}}, fixed};
    wire          rd_fx = rd_fp[rd_cell];
    wire [N-1:0]  rd_m;
    generate for (d = 0; d < N; d = d + 1) begin : g_rd
        wire [NL-1:0] plane;          // candidate bit d of every cell
        for (c = 0; c < NL; c = c + 1) begin : g_c
            if (c < NC) begin : g_v
                assign plane[c] = B[N*c + d];
            end else begin : g_e
                assign plane[c] = 1'b0;
            end
        end
        assign rd_m[d] = plane[rd_cell];
    end endgenerate
    reg [VW-1:0] rd_enc;
    integer v;
    always @* begin
        rd_enc = {VW{1'b0}};
        for (v = 0; v < N; v = v + 1) rd_enc = rd_enc | ({VW{rd_m[v]}} & (v + 1));
    end
    always @(posedge clk) rd_val <= rd_fx ? rd_enc : {VW{1'b0}};
endmodule
