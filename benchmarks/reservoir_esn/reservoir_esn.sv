// reservoir_esn: echo-state network for time-series prediction, P*K recurrent synapses per clock.
//
//   s_* -> input buffer ----------+
//   state banks -> rotation -> weighted sums -> activation -> leak -> state banks (other half)
//                                 ^                             |
//                   feedback <- outputs (m_*) <- readout <------+
//
// One step, for the input vector u(n):
//   x'(i) = x(i) + a*(act(sum_j W(i,j)*x(j) + sum_j Win(i,j)*v(j) + b(i)) - x(i))        y(o) = sum_i Wout(o,i)*x'(i)
// v holds the external inputs u(n) and the outputs of the step before, y(n-1).
//
// Neurons: P columns by rows = ROWS+1 <= R. Each row takes C = CLKS+1 clocks. In each of them every neuron of the row adds K recurrent
// and one input synapse, so a neuron has K*C recurrent and C input synapses. Synapse addresses: a = row*C + clock, rows*C <= D.
// Connections: slot k of column p reads its source from column (p + k + K*s) mod P, any row. s = 0..P/K-1 is common to all columns
// in a clock, and all slots with all s together reach every column. The matrix is thus sparse with free weights and rows, and in
// each clock and slot the columns are a rotation. Unused synapses have weight 0.
//
// Numbers (two's complement): x, v 16 bits, 15 fraction bits. W, Win, b 18 bits, 14 fraction bits. Wout 18 bits, 12 fraction bits.
//   The weighted sum is exact, then rounded to 14 fraction bits and saturated to 18 bits (-8 .. 8).
//   act: table of 1024 words {difference, value}, 16 bits each, over -8 .. 8; f = value + R(difference*fraction / 256), saturated.
//   a: 17 bits, 16 fraction bits, 0 .. 1.0; larger values are stored as 1.0.     x' = x + R(a*(f - x))
//   y: exact sum rounded to 15 fraction bits and saturated to 32 bits; fed back saturated to 16 bits.     R rounds half up.
// The readout has no constant term; a neuron with a bias and no synapses can serve as one, it settles with a after a CLEAR.
//
// Host port: a transfer when cfg_valid && cfg_ready; cfg_ready is high only while no step is running or waiting. Reads (cfg_we = 0) answer
// with cfg_rvalid 4 clocks later. Address {region [23:20], field}, the fields without gaps from bit 0 in the order given, last one lowest:
//   0  registers, see below (read, write)
//   1  W        {column, slot, a}   [17:0]             2  source row {source column, slot, a}   [log2(R)-1:0]
//   3  rotation {a}  s of slot k at bit k*log2(P/K)    4  Win {column, a}   [17:0] weight, [23:18] j, [24] 1: y(j), 0: u(j)
//   5  b        {column, row}       [17:0]             6  act {index}: {difference [31:16], value [15:0]}, index 512 is argument 0
//   7  Wout     {column, lane, a}   [17:0]; output o = L*clock + lane, clock = a mod C, a counted as for the synapses
//   8  x        {column, row}       read only, sign-extended; rows up to ROWS
//   Reads of other regions return 0, writes to them have no effect. Unused address bits must be 0.
// Registers: 0 ROWS   1 CLKS   2 NIN  inputs minus 1 (0..63)   3 NOUT  outputs minus 1, below L*C   4 LEAK a
//   5 CLEAR  write only: x and y(n-1) are 0 in the next step      6 FREE  write: number of steps to run now without input, u = 0 (16 bits);
//   reads as 0       7 STEPS  steps since reset or CLEAR, 32 bits, read only.
// A register field that is wider than its range must be written within it; upper bits are ignored.
//
// Streams: a step starts when NIN+1 words have been taken from s_*, one more vector is buffered during a step. NIN is taken over with the
// first word of a vector. NOUT+1 words come out on m_*, m_last with the final one; the next step starts after it has been taken.
// Timing: a step lasts (rows+1)*C + NOUT + log2(K) + log2(P) + 25 clocks if m_ready stays high, steps follow each other without a gap.
// busy: a step is running or a complete input vector or a free step is waiting.
//
// Reset clears registers 0..4 and 7 (a = 0), the buffers and the state (as CLEAR). The memories keep their contents, with every write that
// was accepted before the reset; transfers in a clock with rst high have no effect.
// Limits: every synapse, used or not, must name an existing source: rows up to ROWS, u(j) up to NIN, y(j) up to NOUT. A CLEAR is needed
// after ROWS or NOUT has been raised. P, K, R, D, CM, L are powers of two, 2 <= K <= P, R >= 2, D >= 4, CM*L <= 64, K*log2(P/K) <= 32.
module reservoir_esn #(
    parameter int P  = 64,          // columns, neurons updated together
    parameter int K  = 8,           // recurrent synapses per neuron and clock
    parameter int R  = 128,         // rows
    parameter int D  = 1024,        // synapse addresses
    parameter int CM = 16,          // largest number of clocks per row
    parameter int L  = 4            // outputs calculated per clock
) (
    input  logic        clk,
    input  logic        rst,        // synchronous

    input  logic        cfg_valid,
    output logic        cfg_ready,
    input  logic        cfg_we,
    input  logic [23:0] cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic        cfg_rvalid,
    output logic [31:0] cfg_rdata,
    output logic        busy,

    input  logic        s_valid,
    output logic        s_ready,
    input  logic [15:0] s_data,

    output logic        m_valid,
    input  logic        m_ready,
    output logic [31:0] m_data,
    output logic        m_last
);
    localparam int PW = $clog2(P);
    localparam int KW = $clog2(K);
    localparam int S  = P/K;
    localparam int SB = $clog2(S);                  // bits of s in the rotation word
    localparam int SW = (SB > 0) ? SB : 1;
    localparam int RW = $clog2(R);
    localparam int DW = $clog2(D);
    localparam int CW = (CM > 1) ? $clog2(CM) : 1;
    localparam int LB = $clog2(L);
    localparam int LW = (LB > 0) ? LB : 1;
    localparam int YW = 34 + PW + RW;               // readout sums
    localparam int ZW = (YW - 11 > 33) ? YW - 11 : 33;      // the same after rounding

    // clocks after the issue of a synapse address at which a value is valid
    localparam int TS = 6 + KW;                     // sum of the synapses of one clock
    localparam int TX = TS + 10;                    // new state

    // ------------------------------------------------------------------------------------------------ host port, registers
    logic [RW-1:0]  rows;
    logic [CW-1:0]  clks;
    logic [5:0]     nin, nout;
    logic [16:0]    leak;
    logic [15:0]    free;                           // free steps still to start
    logic [31:0]    steps;
    logic           fresh;                          // no step since reset or CLEAR
    logic           cw_v, wr, wreg;
    logic [3:0]     cw_reg;
    logic [19:0]    cw_a;
    logic [31:0]    cw_d;
    logic           pending, start, finish;

    typedef enum logic [1:0] {IDLE, RUN, DRAIN, OUT} state_t;
    state_t         state;
    logic [1:0]     full;                           // input buffer holds a complete vector
    logic           rh, wh;                         // buffer read, buffer written
    logic           is_free;                        // the running step has no external input

    assign pending   = free != '0 || full[rh];
    assign cfg_ready = state == IDLE && !pending;
    assign start     = state == IDLE && pending;
    assign busy      = state != IDLE || pending;
    assign wr        = cfg_valid && cfg_ready && cfg_we;
    assign wreg      = wr && cfg_addr[23:20] == 4'd0 && cfg_addr[19:3] == '0;

    always_ff @(posedge clk) begin
        cw_reg <= cfg_addr[23:20];
        cw_a   <= cfg_addr[19:0];
        cw_d   <= cfg_wdata;
        if (rst) begin
            cw_v  <= 1'b0;
            rows  <= '0;
            clks  <= '0;
            nin   <= '0;
            nout  <= '0;
            leak  <= '0;
            free  <= '0;
            steps <= '0;
            fresh <= 1'b1;
        end else begin
            cw_v <= wr;
            if (wreg) case (cfg_addr[2:0])
                3'd0: rows <= cfg_wdata[RW-1:0];
                3'd1: clks <= cfg_wdata[CW-1:0] & CW'(CM - 1);
                3'd2: nin  <= cfg_wdata[5:0];
                3'd3: nout <= cfg_wdata[5:0];
                3'd4: leak <= cfg_wdata[16] ? 17'h10000 : cfg_wdata[16:0];
                3'd5: begin fresh <= 1'b1; steps <= '0; end
                3'd6: free <= cfg_wdata[15:0];
                default: ;
            endcase
            if (start && free != '0) free <= free - 16'd1;
            if (finish) begin
                fresh <= 1'b0;
                steps <= steps + 32'd1;
            end
        end
    end

    logic           hr1, hr2, hr3, hs1, hs2, hs3;       // host read, of a state
    logic [PW-1:0]  hc1, hc2, hc3;
    logic [RW-1:0]  hrow1;
    logic [31:0]    hq1, hq2, hq3;
    logic [P-1:0][15:0] xo;                             // states of the row in the leak stage, or of the host's row

    always_ff @(posedge clk) begin
        hr1   <= !rst && cfg_valid && cfg_ready && !cfg_we;
        hr2   <= !rst && hr1;
        hr3   <= !rst && hr2;
        hs1   <= cfg_addr[23:20] == 4'd8;
        {hs3, hs2} <= {hs2, hs1};
        {hc1, hrow1} <= cfg_addr[PW+RW-1:0];
        {hc3, hc2} <= {hc2, hc1};
        hq1   <= '0;
        if (cfg_addr[23:20] == 4'd0 && cfg_addr[19:3] == '0) case (cfg_addr[2:0])
            3'd0: hq1 <= 32'(rows);
            3'd1: hq1 <= 32'(clks);
            3'd2: hq1 <= 32'(nin);
            3'd3: hq1 <= 32'(nout);
            3'd4: hq1 <= 32'(leak);
            3'd7: hq1 <= steps;
            default: ;
        endcase
        {hq3, hq2} <= {hq2, hq1};
        cfg_rvalid <= !rst && hr3;
        cfg_rdata  <= hs3 ? 32'($signed(xo[hc3])) : hq3;
    end

    // ------------------------------------------------------------------------------------------------ input buffer control
    logic [5:0]     icnt, ilen, ilast;
    logic           iacc, iend;
    logic           iw_v;                           // write into the buffers of all columns
    logic [6:0]     iw_a;
    logic [15:0]    iw_d;

    assign s_ready = !full[wh];
    assign iacc    = s_valid && s_ready;
    assign ilast   = (icnt == '0) ? nin : ilen;
    assign iend    = iacc && icnt == ilast;

    always_ff @(posedge clk) begin
        iw_a <= {wh, icnt};
        iw_d <= s_data;
        if (iacc) ilen <= ilast;
        if (rst) begin
            icnt <= '0;
            wh   <= 1'b0;
            full <= '0;
            iw_v <= 1'b0;
        end else begin
            iw_v <= iacc;
            if (iacc) icnt <= iend ? '0 : icnt + 6'd1;
            if (iend) wh <= !wh;
            for (int b = 0; b < 2; b++)
                full[b] <= (full[b] && !(finish && !is_free && rh == 1'(b))) || (iend && wh == 1'(b));
        end
    end

    // ------------------------------------------------------------------------------------------------ sequencer
    logic [RW-1:0]  row;
    logic [CW-1:0]  clkc;
    logic [DW-1:0]  sa;                             // synapse address
    logic           half;                           // half of the state memories that holds x
    logic           row_end, y_end;

    // tag of a synapse clock, delayed along the pipeline
    logic [TX:1]            tv, tfirst, tlast;      // valid, first and last clock of a row
    logic [TX:1][RW-1:0]    trow;
    logic [2:1][DW-1:0]     tsa;

    assign row_end = clkc == clks;

    always_ff @(posedge clk) begin
        if (rst) begin
            state   <= IDLE;
            half    <= 1'b0;
            rh      <= 1'b0;
            is_free <= 1'b0;
            tv      <= '0;
        end else begin
            tv <= {tv[TX-1:1], state == RUN};
            case (state)
                IDLE:  if (start) begin
                    state   <= RUN;
                    is_free <= free != '0;
                end
                RUN:   if (row_end && row == rows) state <= DRAIN;
                DRAIN: if (y_end) state <= OUT;
                OUT:   if (finish) begin
                    state <= IDLE;
                    half  <= !half;
                    if (!is_free) rh <= !rh;
                end
            endcase
        end
        if (state == IDLE) begin
            row  <= '0;
            clkc <= '0;
            sa   <= '0;
        end else begin
            sa   <= sa + DW'(1);
            clkc <= row_end ? '0 : clkc + CW'(1);
            if (row_end) row <= row + RW'(1);
        end
        tfirst <= {tfirst[TX-1:1], clkc == '0};
        tlast  <= {tlast[TX-1:1], row_end};
        trow   <= {trow[TX-1:1], row};
        tsa    <= {tsa[1], sa};
    end

    // ------------------------------------------------------------------------------------------------ rotation words
    logic [K-1:0][SW-1:0] s1, s2, s3;
    generate if (SB > 0) begin : g_rot
        logic [K*SB-1:0] mem [0:D-1];
        always_ff @(posedge clk) begin
            if (cw_v && cw_reg == 4'd3) mem[cw_a[DW-1:0]] <= cw_d[K*SB-1:0];
            s1 <= mem[sa];
        end
    end else begin : g_no_rot
        assign s1 = '0;
    end endgenerate
    always_ff @(posedge clk) begin
        s2 <= s1;
        s3 <= s2;
    end

    // ------------------------------------------------------------------------------------------------ columns
    wire  [15:0]                x3 [0:P*K-1];       // nets, {column, slot}: states before the rotation
    logic [L-1:0][P-1:0][33:0]  yp;                 // products of the readout
    logic                       xwe;
    logic [DW-1:0]              ya;                 // readout weight address
    logic                       fb_v;
    logic [5:0]                 fb_a;
    logic [15:0]                fb_d;

    assign xwe = tv[TX] && tlast[TX];

    genvar p, k, q;
    generate for (p = 0; p < P; p = p + 1) begin : g_col
        logic [K-1:0][15:0] xb, x4;                 // states read from this column, states for this column
        logic [15:0]        xoc, xn;                // old and new state of its neuron
        assign xo[p] = xoc;
        esn_bank #(.K(K), .R(R), .D(D)) bank (
            .clk,
            .src_we(cw_v && cw_reg == 4'd2 && cw_a[DW+KW +: PW] == PW'(p)), .src_k(cw_a[DW +: KW]), .src_a(cw_a[DW-1:0]), .src_d(cw_d[RW-1:0]),
            .sa, .half, .fresh, .x(xb),
            .own_row(hr1 ? hrow1 : trow[TS+5]), .own(xoc),
            .we(xwe), .wrow(trow[TX]), .wd(xn));

        for (k = 0; k < K; k = k + 1) begin : g_slot
            logic [S-1:0][15:0] cand;
            assign x3[p*K + k] = xb[k];
            for (q = 0; q < S; q = q + 1) begin : g_cand
                assign cand[q] = x3[((p + k + K*q) % P)*K + k];
            end
            always_ff @(posedge clk) x4[k] <= cand[s3[k]];
        end

        logic [L-1:0][33:0] ypc;
        esn_neuron #(.PW(PW), .P_ID(p), .K(K), .R(R), .D(D), .CM(CM), .L(L)) nrn (
            .clk, .cw_v, .cw_reg, .cw_a, .cw_d, .iw_v, .iw_a, .iw_d, .fb_v, .fb_a, .fb_d,
            .fresh, .is_free, .rh, .leak,
            .sa0(sa), .sa2(tsa[2]), .x4, .brow(trow[TS-2]), .first(tfirst[TS]), .xo7(xoc),
            .xn, .xn_v(xwe), .ya, .yp(ypc));
        for (q = 0; q < L; q = q + 1) begin : g_lane
            assign yp[q][p] = ypc[q];
        end
    end endgenerate

    // ------------------------------------------------------------------------------------------------ readout sums
    // The new states of a row are held for its C clocks while each of them meets the weights of L outputs.
    localparam int TY = 3 + PW;                     // from the readout address to the sums over the columns
    logic                   yv, yrow0, yfin;        // address valid, first row, last address of the step
    logic [CW-1:0]          yc;
    logic                   rowl;                   // the row held is the last one
    logic [TY:1]            dv, d0, dfin;
    logic [TY:1][CW-1:0]    dc;
    logic signed [L-1:0][33+PW:0] ysum;
    logic [CM-1:0][L-1:0][YW-1:0] yacc;

    assign yfin  = yv && rowl && yc == clks;
    assign y_end = dfin[TY];

    always_ff @(posedge clk) begin
        if (rst) begin
            yv   <= 1'b0;
            dv   <= '0;
            dfin <= '0;
        end else begin
            yv   <= xwe || (yv && yc != clks);
            dv   <= {dv[TY-1:1], yv};
            dfin <= {dfin[TY-1:1], yfin};
        end
        yc <= xwe ? '0 : yc + CW'(1);
        if (xwe) begin
            yrow0 <= trow[TX] == '0;
            rowl  <= trow[TX] == rows;
        end
        if (state == IDLE) ya <= '0;
        else if (yv)       ya <= ya + DW'(1);
        d0 <= {d0[TY-1:1], yrow0};
        dc <= {dc[TY-1:1], yc};
    end

    generate for (k = 0; k < CM; k = k + 1) begin : g_yclk
        for (q = 0; q < L; q = q + 1) begin : g_yacc
            logic [YW-1:0] acc;
            always_ff @(posedge clk)
                if (dv[TY] && dc[TY] == CW'(k)) acc <= (d0[TY] ? '0 : acc) + YW'($signed(ysum[q]));
            assign yacc[k][q] = acc;
        end
    end endgenerate

    generate for (q = 0; q < L; q = q + 1) begin : g_ysum
        esn_tree #(.N(P), .W(34)) t (.clk, .d(yp[q]), .q(ysum[q]));
    end endgenerate

    // ------------------------------------------------------------------------------------------------ output
    logic [6:0]             oi;                     // output read, NOUT+1 when all have been read
    logic                   oen, o1v, o2v, o3v, o1l, o2l, o3l;
    logic [5:0]             o1i, o2i, o3i;
    logic [L-1:0][YW-1:0]   o1;
    logic signed [YW-1:0]   o2;
    logic signed [ZW-1:0]  o3;
    logic [CW-1:0]          oc;
    logic [LW-1:0]          o1lane;

    assign oen    = !m_valid || m_ready;
    assign oc     = CW'(oi[5:0] >> LB);
    assign o1lane = LW'(o1i & 6'(L - 1));
    assign finish = m_valid && m_ready && m_last;

    function automatic logic [31:0] sat32(input logic signed [ZW-1:0] a);
        sat32 = (a > ZW'(64'sh7fffffff)) ? 32'h7fffffff : (a < ZW'(-64'sh80000000)) ? 32'h80000000 : a[31:0];
    endfunction
    function automatic logic [15:0] sat16(input logic signed [ZW-1:0] a);
        sat16 = (a > ZW'(32767)) ? 16'h7fff : (a < -ZW'(32768)) ? 16'h8000 : a[15:0];
    endfunction

    always_ff @(posedge clk) begin
        if (state != OUT) oi <= '0;
        else if (oen && oi <= {1'b0, nout}) oi <= oi + 7'd1;
        if (oen) begin
            o1  <= yacc[oc];
            o1i <= oi[5:0];
            o1l <= oi[5:0] == nout;
            o2  <= o1[o1lane];
            o2i <= o1i;
            o2l <= o1l;
            o3  <= ZW'(((YW+1)'(o2) + (YW+1)'(2048)) >>> 12);
            o3i <= o2i;
            o3l <= o2l;
            m_data <= sat32(o3);
            m_last <= o3l;
            fb_a   <= o3i;
            fb_d   <= sat16(o3);
        end
        if (rst) begin
            {o1v, o2v, o3v, m_valid, fb_v} <= '0;
        end else begin
            fb_v <= oen && o3v;
            if (oen) begin
                o1v     <= state == OUT && oi <= {1'b0, nout};
                o2v     <= o1v;
                o3v     <= o2v;
                m_valid <= o3v;
            end
        end
    end
endmodule

// States of the neurons of one column: one copy per slot, each with the rows it reads, and one copy for the leak stage and the host.
module esn_bank #(
    parameter int K = 8,
    parameter int R = 128,
    parameter int D = 1024
) (
    input  logic                     clk,
    input  logic                     src_we,
    input  logic [$clog2(K)-1:0]     src_k,
    input  logic [$clog2(D)-1:0]     src_a,
    input  logic [$clog2(R)-1:0]     src_d,
    input  logic [$clog2(D)-1:0]     sa,
    input  logic                     half, fresh,
    output logic [K-1:0][15:0]       x,             // 3 clocks after sa
    input  logic [$clog2(R)-1:0]     own_row,
    output logic [15:0]              own,           // 2 clocks after own_row
    input  logic                     we,
    input  logic [$clog2(R)-1:0]     wrow,
    input  logic [15:0]              wd
);
    genvar k;
    generate for (k = 0; k < K; k = k + 1) begin : g_slot
        logic [$clog2(R)-1:0] src [0:D-1];
        logic [15:0]          mem [0:2*R-1];
        logic [$clog2(R)-1:0] r1;
        logic [15:0]          q2;
        always_ff @(posedge clk) begin
            if (src_we && src_k == $clog2(K)'(k)) src[src_a] <= src_d;
            r1 <= src[sa];
            if (we) mem[{!half, wrow}] <= wd;
            q2 <= mem[{half, r1}];
            x[k] <= fresh ? 16'd0 : q2;
        end
    end endgenerate

    logic [15:0] omem [0:2*R-1];
    logic [15:0] oq;
    logic        fq;
    always_ff @(posedge clk) begin
        if (we) omem[{!half, wrow}] <= wd;
        oq  <= omem[{half, own_row}];
        fq  <= fresh;                               // a CLEAR that follows a host read does not touch its answer
        own <= fq ? 16'd0 : oq;
    end
endmodule

// Datapath of one column: synapses, activation, leak and readout products. The number in a name is the clock after the issue of the
// synapse address up to the products, then the clock after the sum of one synapse clock.
module esn_neuron #(
    parameter int PW   = 6,
    parameter int P_ID = 0,
    parameter int K    = 8,
    parameter int R    = 128,
    parameter int D    = 1024,
    parameter int CM   = 16,
    parameter int L    = 4
) (
    input  logic                     clk,
    input  logic                     cw_v,
    input  logic [3:0]               cw_reg,
    input  logic [19:0]              cw_a,
    input  logic [31:0]              cw_d,
    input  logic                     iw_v,
    input  logic [6:0]               iw_a,
    input  logic [15:0]              iw_d,
    input  logic                     fb_v,
    input  logic [5:0]               fb_a,
    input  logic [15:0]              fb_d,
    input  logic                     fresh, is_free, rh,
    input  logic [16:0]              leak,
    input  logic [$clog2(D)-1:0]     sa0, sa2,
    input  logic [K-1:0][15:0]       x4,
    input  logic [$clog2(R)-1:0]     brow,
    input  logic                     first,
    input  logic [15:0]              xo7,
    output logic [15:0]              xn,
    input  logic                     xn_v,
    input  logic [$clog2(D)-1:0]     ya,
    output logic [L-1:0][33:0]       yp
);
    localparam int KW = $clog2(K);
    localparam int RW = $clog2(R);
    localparam int DW = $clog2(D);
    localparam int LB = $clog2(L);
    localparam int AW = 34 + $clog2((K + 1)*CM + 1);        // sum of all synapses and the bias

    // ---------------------------------------------------------------- synapses
    logic [K-1:0][33:0] p5;
    logic [33+KW:0]     t;
    genvar k, l;
    generate for (k = 0; k < K; k = k + 1) begin : g_syn
        logic [17:0] mem [0:D-1];
        logic [17:0] w3, w4;
        always_ff @(posedge clk) begin
            if (cw_v && cw_reg == 4'd1 && cw_a[DW+KW +: PW] == PW'(P_ID) && cw_a[DW +: KW] == KW'(k)) mem[cw_a[DW-1:0]] <= cw_d[17:0];
            w3    <= mem[sa2];
            w4    <= w3;
            p5[k] <= $signed(w4) * $signed(x4[k]);
        end
    end endgenerate
    esn_tree #(.N(K), .W(34)) tree (.clk, .d(p5), .q(t));

    logic [24:0] wmem [0:D-1];
    logic [15:0] imem [0:127];
    logic [15:0] fmem [0:63];
    logic [24:0] iq1;
    logic [15:0] i2, f2;
    logic        fb2;
    logic signed [17:0] iw2, iw3, iw4;
    logic signed [15:0] v3, v4;
    logic [KW:0][33:0]  ip;                                 // product of the input synapse, waiting for the tree
    always_ff @(posedge clk) begin
        if (cw_v && cw_reg == 4'd4 && cw_a[DW +: PW] == PW'(P_ID)) wmem[cw_a[DW-1:0]] <= cw_d[24:0];
        if (iw_v) imem[iw_a] <= iw_d;
        if (fb_v) fmem[fb_a] <= fb_d;
        iq1 <= wmem[sa0];
        i2  <= imem[{rh, iq1[23:18]}];
        f2  <= fmem[iq1[23:18]];
        fb2 <= iq1[24];
        v3  <= fb2 ? (fresh ? 16'd0 : f2) : (is_free ? 16'd0 : i2);
        v4  <= v3;
        iw2 <= iq1[17:0];
        iw3 <= iw2;
        iw4 <= iw3;
        ip  <= {ip[KW-1:0], 34'(iw4 * v4)};
    end

    logic [17:0]          bmem [0:R-1];
    logic [17:0]          bq, b0;
    logic signed [AW-1:0] sum0, acc1;
    logic signed [AW-15:0] r2;
    logic signed [17:0]   z3;
    always_ff @(posedge clk) begin
        if (cw_v && cw_reg == 4'd5 && cw_a[RW +: PW] == PW'(P_ID)) bmem[cw_a[RW-1:0]] <= cw_d[17:0];
        bq   <= bmem[brow];
        b0   <= bq;
        sum0 <= AW'($signed(t)) + AW'($signed(ip[KW]));
        acc1 <= (first ? AW'($signed({b0, 15'd0})) : acc1) + sum0;
        r2   <= (AW-14)'((acc1 + AW'(16384)) >>> 15);
        z3   <= (r2[AW-15:17] == '0 || r2[AW-15:17] == '1) ? r2[17:0] : {r2[AW-15], {17{!r2[AW-15]}}};
    end

    // ---------------------------------------------------------------- activation and leak
    logic [31:0]        amem [0:1023];
    logic [31:0]        a4, a5;
    logic [7:0]         fr4, fr5;
    logic signed [24:0] m6;
    logic signed [15:0] val6, f7, xo8, xo9;
    logic signed [17:0] fsum;
    logic signed [16:0] d8;
    logic signed [34:0] m9;
    assign fsum = 18'(val6) + 18'((m6 + 25'sd128) >>> 8);
    always_ff @(posedge clk) begin
        if (cw_v && cw_reg == 4'd6) amem[cw_a[9:0]] <= cw_d;
        a4   <= amem[{!z3[17], z3[16:8]}];
        a5   <= a4;
        fr4  <= z3[7:0];
        fr5  <= fr4;
        m6   <= $signed(a5[31:16]) * $signed({1'b0, fr5});
        val6 <= a5[15:0];
        f7   <= (fsum > 18'sd32767) ? 16'sh7fff : (fsum < -18'sd32768) ? 16'sh8000 : fsum[15:0];
        d8   <= 17'(f7) - 17'($signed(xo7));
        xo8  <= xo7;
        m9   <= d8 * $signed({1'b0, leak});
        xo9  <= xo8;
        xn   <= 16'(35'(xo9) + ((m9 + 35'sd32768) >>> 16));
    end

    // ---------------------------------------------------------------- readout
    logic signed [15:0] xh, xh1, xh2;
    always_ff @(posedge clk) begin
        if (xn_v) xh <= xn;
        xh1 <= xh;
        xh2 <= xh1;
    end
    generate for (l = 0; l < L; l = l + 1) begin : g_out
        logic [17:0] mem [0:D-1];
        logic [17:0] w1, w2;
        always_ff @(posedge clk) begin
            if (cw_v && cw_reg == 4'd7 && cw_a[DW+LB +: PW] == PW'(P_ID) && (cw_a[DW +: 7] & 7'(L - 1)) == 7'(l)) mem[cw_a[DW-1:0]] <= cw_d[17:0];
            w1    <= mem[ya];
            w2    <= w1;
            yp[l] <= $signed(w2) * xh2;
        end
    end endgenerate
endmodule

// Sum of N = 2^n signed numbers, n clocks
module esn_tree #(
    parameter int N = 8,
    parameter int W = 34
) (
    input  logic                       clk,
    input  logic [N-1:0][W-1:0]        d,
    output logic [W+$clog2(N)-1:0]     q
);
    generate if (N == 1) begin : g_one
        assign q = d;
    end else begin : g_add
        logic [N/2-1:0][W:0] s;
        always_ff @(posedge clk)
            for (int i = 0; i < N/2; i++) s[i] <= (W+1)'($signed(d[2*i])) + (W+1)'($signed(d[2*i+1]));
        esn_tree #(.N(N/2), .W(W+1)) next (.clk, .d(s), .q);
    end endgenerate
endmodule
