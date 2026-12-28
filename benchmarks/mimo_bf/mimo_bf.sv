// mimo_bf: uplink digital beamformer with beam sweep for a massive-MIMO 5G radio unit.
//
// Every subcarrier of an OFDM symbol delivers one vector x of NA = PA*NPAN antenna samples (64
// with the defaults). The design forms NB*NPAN beams (128) from each vector, y = sum over a of w[a]*x[a]:
//   - NB traffic beams with weights that change along the frequency axis, sent to the output;
//   - NB*(NPAN-1) sweep beams, a group of candidate beams with one weight set for the whole symbol.
//     Their power (and that of the traffic beams) is summed up over a measurement window and reported,
//     which is what beam tracking needs to find a better beam for a moving user.
//
// Sample input (in_valid/in_ready): PA antennas per beat, NPAN beats per vector, antenna
//   beat*PA + k in in_data[21k +: 21] = {exponent[2:0], I[8:0], Q[8:0]}, block floating point as on an
//   O-RAN fronthaul link with 9-bit mantissas: value = mantissa * 2^exponent (16 bits). in_last
//   marks the last beat of a symbol; it is looked at on the last beat of a vector only.
//   The following inputs are sampled with the first beat of a symbol and hold for the symbol:
//     in_bank    weight bank
//     in_bundle  subcarriers per traffic weight set, 0 means 64. Vector n uses set
//                n/in_bundle, but never a set above TS-1
//     in_shift   output scaling, see below
//     in_meas    measure beam powers during this symbol
//     in_group   sweep group g; pass p = 1..NPAN-1 uses weight set TS + g*(NPAN-1) + p-1
//     in_wlast   last symbol of the measurement window
// Weight input (wr_en, always accepted): w[antenna][beam] of set {bank, set}, {re, im}, 16 bits each,
//   two's complement. A bank has NSET sets, TS = NSET - NGRP*(NPAN-1) of them for traffic beams (288)
//   and the rest for sweep groups. The conjugate, if wanted, is taken by whoever computes the weights.
//   A weight written no later than the first beat of a symbol is used by it. Sets used by symbols
//   whose out_last has not been seen yet must not be written: update the other bank instead.
//   Reset does not clear the weights.
// Beam output (out_valid/out_ready): NB/NPAN beams per beat, NPAN beats per vector, beam
//   beat*NB/NPAN + k in out_data[32k +: 32] = {re, im}. Each part is the exact sum divided by
//   2^in_shift, rounded to nearest (halves upwards) and saturated to 16 bits; out_ovf[k] tells that
//   beam k was saturated. out_last marks the last beat of a symbol.
// Report output (rpt_valid/rpt_ready), once per window: for every group measured in the window, in
//   ascending order, NPAN*NB words with rpt_beam = {group, pass, beam} and rpt_power = sum of re^2 + im^2
//   of the scaled and saturated beam samples. Pass 0 is the traffic beams during that group's symbols.
//   A final word with rpt_last repeats the strongest sweep beam (the first one if several are equal;
//   beam 0 and power 0 if every sweep power is zero or nothing was measured).
//   The 48-bit sums hold 2^17 - 1 vectors per group and window at any signal level.
//
// Architecture: beat b of a vector goes to panel b, which holds its PA samples for NPAN clocks while
//   its PA x NB complex multipliers step through the NPAN weight sets (passes). The partial sums move from
//   panel to panel in step with the beats, so that all 4*NA*NB multipliers work in every clock and
//   no net spans more than two panels. Each complex multiplier reads its own weight memory.
//   A vector enters the array only when it is complete in the input FIFO and has space reserved in the
//   output FIFO, so the array never stalls. Two power buffers: one accumulates, one is read out.
// Timing: one vector per NPAN clocks. The first output beat of a vector follows its last input beat
//   by 2*NPAN + log2(PA) + 14 clocks if nothing is waiting. The first vector of a window waits until one of the
//   two power buffers is free; a report takes about NPAN*(NB+2) clocks per group.
// rst (synchronous) drops everything in flight and restarts at the first beat of a symbol and window.
// Restrictions: PA, NPAN, NB, NGRP powers of 2; NPAN >= 4; NB >= NPAN; NGRP >= 2; NSET > NGRP*(NPAN-1);
//   FIFO depths powers of 2, at least 2*NPAN (ODEPTH at least 8*NPAN for the full rate).

// One antenna, one beam: weight memory and complex multiplier (4 real ones)
module bf_cmul #(
    parameter int AW = 10
) (
    input  logic               clk,
    input  logic               we,
    input  logic [AW-1:0]      waddr,
    input  logic [31:0]        wdata,
    input  logic [AW-1:0]      raddr,
    input  logic signed [15:0] xr,         // two clocks after raddr
    input  logic signed [15:0] xi,
    output logic signed [32:0] pr,
    output logic signed [32:0] pi
);
    logic [31:0]        mem [0:(1<<AW)-1];
    logic [31:0]        wq;
    logic signed [15:0] wr, wi;
    logic signed [31:0] rr, ii, ri, ir;
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        wq <= mem[raddr];
    end
    always_ff @(posedge clk) begin
        {wr, wi} <= wq;
        rr <= xr * wr;
        ii <= xi * wi;
        ri <= xr * wi;
        ir <= xi * wr;
        pr <= 33'(rr) - 33'(ii);
        pi <= 33'(ri) + 33'(ir);
    end
endmodule


// Registered adder tree over N = 2^k terms, k clocks
module bf_tree #(
    parameter int N  = 8,
    parameter int IW = 33,
    parameter int OW = IW + $clog2(N)
) (
    input  logic                 clk,
    input  logic [N*IW-1:0]      d,
    output logic signed [OW-1:0] q
);
    generate if (N == 1) begin : g_leaf
        assign q = d;
    end else begin : g_node
        logic signed [OW-2:0] a, b;
        bf_tree #(.N(N/2), .IW(IW)) lo (.clk(clk), .d(d[0        +: (N/2)*IW]), .q(a));
        bf_tree #(.N(N/2), .IW(IW)) hi (.clk(clk), .d(d[(N/2)*IW +: (N/2)*IW]), .q(b));
        always_ff @(posedge clk) q <= OW'(a) + OW'(b);
    end endgenerate
endmodule


// One panel, one beam: PA complex products added to the partial sum of the panels before
module bf_dot #(
    parameter int PA    = 8,
    parameter int AW    = 10,
    parameter int SW    = 39,
    parameter bit FIRST = 1'b0
) (
    input  logic                 clk,
    input  logic [PA-1:0]        we,
    input  logic [AW-1:0]        waddr,
    input  logic [31:0]          wdata,
    input  logic [AW-1:0]        raddr,
    input  logic [PA*32-1:0]     x,
    input  logic signed [SW-1:0] sr_i,
    input  logic signed [SW-1:0] si_i,
    output logic signed [SW-1:0] sr_o,
    output logic signed [SW-1:0] si_o
);
    localparam int TW = 33 + $clog2(PA);
    logic [PA*33-1:0]     pr, pi;
    logic signed [TW-1:0] tr, ti;
    genvar k;
    generate for (k = 0; k < PA; k = k + 1) begin : g_a
        bf_cmul #(.AW(AW)) u (
            .clk(clk), .we(we[k]), .waddr(waddr), .wdata(wdata), .raddr(raddr),
            .xr(x[32*k+16 +: 16]), .xi(x[32*k +: 16]), .pr(pr[33*k +: 33]), .pi(pi[33*k +: 33]));
    end endgenerate
    bf_tree #(.N(PA), .IW(33)) u_tr (.clk(clk), .d(pr), .q(tr));
    bf_tree #(.N(PA), .IW(33)) u_ti (.clk(clk), .d(pi), .q(ti));

    logic signed [SW-1:0] ar, ai;
    always_ff @(posedge clk) begin
        ar   <= FIRST ? SW'(tr) : sr_i + SW'(tr);
        ai   <= FIRST ? SW'(ti) : si_i + SW'(ti);
        sr_o <= ar;
        si_o <= ai;
    end
endmodule


// Division by 2^shift, rounding to nearest, saturation to 16 bits; 4 clocks
module bf_scale #(
    parameter int SW = 39
) (
    input  logic                 clk,
    input  logic signed [SW-1:0] d,
    input  logic [1:0]           sh_hi,    // with d
    input  logic [2:0]           sh_lo,    // one clock later
    output logic signed [15:0]   q,
    output logic                 ovf
);
    logic signed [SW:0]   a, b;            // one fraction bit
    logic signed [SW:0]   r;
    logic signed [SW-1:0] c;
    logic                 fits;
    assign r    = b + 1'b1;                // cannot overflow: b is even when it is not shifted
    assign fits = (c[SW-1:15] == '0) || (c[SW-1:15] == '1);
    always_ff @(posedge clk) begin
        a   <= $signed({d, 1'b0}) >>> {sh_hi, 3'b000};
        b   <= a >>> sh_lo;
        c   <= r[SW:1];
        q   <= fits ? c[15:0] : {c[SW-1], {15{~c[SW-1]}}};
        ovf <= !fits;
    end
endmodule


// Power measurement of one beam position: accumulates re^2+im^2 per {group, pass}, two buffers
module bf_power #(
    parameter int DW = 8                   // address: {group, pass}
) (
    input  logic               clk,
    input  logic signed [15:0] re,
    input  logic signed [15:0] im,
    input  logic [DW-1:0]      raddr0,     // two clocks after re, im
    input  logic [DW-1:0]      raddr1,
    input  logic               buf3,       // three clocks after re, im
    input  logic               ovw3,       //   start a new sum
    input  logic [1:0]         we4,        // four clocks after re, im: write to buffer 0 / 1
    input  logic [DW-1:0]      waddr4,
    output logic [47:0]        q0,
    output logic [47:0]        q1
);
    logic [47:0]        mem0 [0:(1<<DW)-1];
    logic [47:0]        mem1 [0:(1<<DW)-1];
    logic signed [31:0] rr, ii;
    logic [31:0]        p, p3;
    logic [47:0]        old, sum;
    assign old = ovw3 ? 48'd0 : buf3 ? q1 : q0;
    always_ff @(posedge clk) begin
        rr  <= re * re;
        ii  <= im * im;
        p   <= rr + ii;
        p3  <= p;
        sum <= old + 48'(p3);
    end
    always_ff @(posedge clk) begin
        if (we4[0]) mem0[waddr4] <= sum;
        q0 <= mem0[raddr0];
    end
    always_ff @(posedge clk) begin
        if (we4[1]) mem1[waddr4] <= sum;
        q1 <= mem1[raddr1];
    end
endmodule


module mimo_bf #(
    parameter int PA     = 8,              // antennas per beat and panel
    parameter int NPAN   = 8,              // panels = beats per vector = passes
    parameter int NB     = 16,             // beams formed in parallel
    parameter int NSET   = 512,            // weight sets per bank
    parameter int NGRP   = 32,             // sweep groups
    parameter int IDEPTH = 512,            // input FIFO, beats
    parameter int ODEPTH = 512,            // output FIFO, beats
    localparam int OB = NB / NPAN,
    localparam int KW = $clog2(PA*NPAN),
    localparam int BW = $clog2(NB),
    localparam int PW = $clog2(NPAN),
    localparam int GW = $clog2(NGRP),
    localparam int AW = 1 + $clog2(NSET)
) (
    input  logic                clk,
    input  logic                rst,

    input  logic                wr_en,
    input  logic [AW-1:0]       wr_set,    // {bank, set}
    input  logic [BW-1:0]       wr_beam,
    input  logic [KW-1:0]       wr_ant,
    input  logic [31:0]         wr_data,

    input  logic                in_valid,
    output logic                in_ready,
    input  logic [PA*21-1:0]    in_data,
    input  logic                in_last,
    input  logic                in_bank,
    input  logic [5:0]          in_bundle,
    input  logic [4:0]          in_shift,
    input  logic                in_meas,
    input  logic [GW-1:0]       in_group,
    input  logic                in_wlast,

    output logic                out_valid,
    input  logic                out_ready,
    output logic [OB*32-1:0]    out_data,
    output logic [OB-1:0]       out_ovf,
    output logic                out_last,

    output logic                rpt_valid,
    input  logic                rpt_ready,
    output logic [GW+PW+BW-1:0] rpt_beam,
    output logic [47:0]         rpt_power,
    output logic                rpt_last
);
    localparam int SETW = AW - 1;
    localparam int TS   = NSET - NGRP*(NPAN-1);     // traffic weight sets per bank
    localparam int SW   = 33 + KW;                  // exact beam sums
    localparam int LAT  = 2*NPAN + 4 + $clog2(PA);  // array: panel 0 input register to beam sums
    localparam int IAW  = $clog2(IDEPTH);
    localparam int OAW  = $clog2(ODEPTH);
    localparam int FW   = 15 + GW + PA*21;
    localparam logic [PW-1:0] PLAST = PW'(NPAN - 1);
    genvar b, p, k;

    // ------------------------------------------------------------------ input FIFO
    logic [FW-1:0]  imem [0:IDEPTH-1];
    logic [FW-1:0]  fq;
    logic [IAW:0]   iwp, irp;
    logic [IAW-PW:0] vcnt;                          // complete vectors in the FIFO
    logic           ipush, rd;
    assign in_ready = !rst && (iwp - irp != (IAW+1)'(IDEPTH));
    assign ipush    = in_valid && in_ready;
    always_ff @(posedge clk) begin
        if (ipush) imem[iwp[IAW-1:0]] <= {in_last, in_bank, in_bundle, in_shift, in_meas, in_wlast, in_group, in_data};
        fq <= imem[irp[IAW-1:0]];
    end

    // ------------------------------------------------------------------ vector launch
    // A vector is read in NPAN consecutive clocks; stage 1 is the FIFO output.
    logic [PW-1:0]  ph, ph1;
    logic           go, v1, vend1;
    logic [OAW:0]   ores;                           // output FIFO words in use or reserved
    logic           opop;
    logic           wnew, wneed, wbuf;              // next vector opens a window; buffer in use
    logic [1:0]     busy;                           // power buffer in use, from window start to end of report
    logic           rdone, rbuf;

    logic           f_last, f_bank, f_meas, f_wlast;
    logic [5:0]     f_bundle;
    logic [4:0]     f_shift;
    logic [GW-1:0]  f_group;
    logic [PA*21-1:0] f_data;
    assign {f_last, f_bank, f_bundle, f_shift, f_meas, f_wlast, f_group, f_data} = fq;

    logic           s_bank, s_meas, s_wlast, s_ovw; // fields of the current symbol / vector
    logic [5:0]     s_bundle;
    logic [4:0]     s_shift;
    logic [GW-1:0]  s_group;
    logic           sfirst;                         // next vector is the first of a symbol
    logic           head;                           // first beat of a symbol in stage 1
    assign head  = v1 && ph1 == '0 && sfirst;
    assign vend1 = v1 && ph1 == PLAST;
    assign wneed = wnew || (vend1 && f_last && s_wlast);
    assign go    = ph == '0 && vcnt != '0 && ores <= (OAW+1)'(ODEPTH - NPAN) && !(wneed && busy[~wbuf]);
    assign rd    = go || ph != '0;

    always_ff @(posedge clk) begin
        if (rst) begin
            iwp  <= '0;
            irp  <= '0;
            vcnt <= '0;
            ph   <= '0;
            v1   <= 1'b0;
            ores <= '0;
            wnew <= 1'b1;
            wbuf <= 1'b1;
            busy <= '0;
        end else begin
            if (ipush) iwp <= iwp + 1'b1;
            if (rd)    irp <= irp + 1'b1;
            vcnt <= vcnt + (IAW-PW+1)'(ipush && iwp[PW-1:0] == PLAST) - (IAW-PW+1)'(go);
            if (rd) ph <= ph + 1'b1;
            v1   <= rd;
            ores <= ores + (go ? (OAW+1)'(NPAN) : '0) - (OAW+1)'(opop);
            wnew <= wneed && !go;
            if (rdone) busy[rbuf] <= 1'b0;
            if (go && wneed) begin
                wbuf        <= ~wbuf;
                busy[~wbuf] <= 1'b1;
            end
        end
        ph1 <= ph;
    end

    // stage 1 -> 2: symbol fields, weight set for each pass
    logic [SETW-1:0] tset, sbase;
    logic [5:0]      bcnt, bnext;
    logic [NGRP-1:0] seen0, seen1;                  // groups measured in the window, per power buffer
    logic            c_ovw;
    assign bnext = bcnt + 1'b1;
    assign c_ovw = f_meas && !(wbuf ? seen1[f_group] : seen0[f_group]);
    always_ff @(posedge clk) begin
        if (head) begin
            {s_bank, s_bundle, s_shift, s_meas, s_wlast, s_group} <= {f_bank, f_bundle, f_shift, f_meas, f_wlast, f_group};
            sbase <= SETW'(TS - 1) + (SETW'(f_group) << PW) - SETW'(f_group);
        end
        if (v1 && ph1 == '0) s_ovw <= sfirst && c_ovw;
        if (vend1) begin
            sfirst <= f_last;
            if (f_last) begin
                tset <= '0;
                bcnt <= '0;
            end else if (bnext == s_bundle) begin
                bcnt <= '0;
                if (tset != SETW'(TS - 1)) tset <= tset + 1'b1;
            end else
                bcnt <= bnext;
        end
        if (rst) begin
            sfirst <= 1'b1;
            tset   <= '0;
            bcnt   <= '0;
        end
    end
    always_ff @(posedge clk) begin
        if (head && f_meas && !wbuf) seen0[f_group] <= 1'b1;
        if (head && f_meas &&  wbuf) seen1[f_group] <= 1'b1;
        if (rst || (rdone && !rbuf)) seen0 <= '0;
        if (rst || (rdone &&  rbuf)) seen1 <= '0;
    end

    // Stage 2: input registers of panel 0, and the tag that follows each pass
    localparam int TAGW = 11 + PW + GW;
    logic [PA*21-1:0] bus0;
    logic             load0;
    logic [AW-1:0]    set0;
    logic             tv0;
    logic [TAGW-2:0]  tag0;
    always_ff @(posedge clk) begin
        bus0  <= f_data;
        load0 <= v1 && ph1 == '0;
        set0  <= (ph1 == '0) ? {head ? f_bank : s_bank, tset} : {s_bank, sbase + SETW'(ph1)};
        tv0   <= v1 && !rst;
        tag0  <= {vend1 && f_last, vend1 && f_last && s_wlast, wbuf, ph1,
                  head ? {f_shift, f_meas, c_ovw, f_group}
                       : {s_shift, s_meas, (ph1 != '0) && s_ovw, s_group}};
    end

    // ------------------------------------------------------------------ array
    // Sample bus and weight bus: one register per panel; pass control and partial sums: two.
    wire [PA*21-1:0]     bus  [0:NPAN-1];
    wire                 load [0:NPAN-1];
    wire [AW-1:0]        set  [0:NPAN-1];
    wire                 wen  [0:NPAN-1];
    wire [AW-1:0]        wset [0:NPAN-1];
    wire [BW-1:0]        wbm  [0:NPAN-1];
    wire [KW-1:0]        want [0:NPAN-1];
    wire [31:0]          wdat [0:NPAN-1];
    wire signed [SW-1:0] sr   [0:(NPAN+1)*NB-1];
    wire signed [SW-1:0] si   [0:(NPAN+1)*NB-1];
    generate
        for (b = 0; b < NB; b = b + 1) begin : g_zero
            assign sr[b] = '0;
            assign si[b] = '0;
        end
        for (p = 0; p < NPAN; p = p + 1) begin : g_pan
            if (p == 0) begin : g_in
                logic          e;
                logic [AW-1:0] s;
                logic [BW-1:0] m;
                logic [KW-1:0] a;
                logic [31:0]   d;
                always_ff @(posedge clk) begin
                    e <= wr_en;
                    s <= wr_set;
                    m <= wr_beam;
                    a <= wr_ant;
                    d <= wr_data;
                end
                assign {wen[p], wset[p], wbm[p], want[p], wdat[p]} = {e, s, m, a, d};
                assign {bus[p], load[p], set[p]} = {bus0, load0, set0};
            end else begin : g_hop
                logic             e, l1, l2;
                logic [AW-1:0]    s, s1, s2;
                logic [BW-1:0]    m;
                logic [KW-1:0]    a;
                logic [31:0]      d;
                logic [PA*21-1:0] x;
                always_ff @(posedge clk) begin
                    e  <= wen[p-1];
                    s  <= wset[p-1];
                    m  <= wbm[p-1];
                    a  <= want[p-1];
                    d  <= wdat[p-1];
                    x  <= bus[p-1];
                    l1 <= load[p-1];
                    l2 <= l1;
                    s1 <= set[p-1];
                    s2 <= s1;
                end
                assign {wen[p], wset[p], wbm[p], want[p], wdat[p]} = {e, s, m, a, d};
                assign {bus[p], load[p], set[p]} = {x, l2, s2};
            end

            // block floating point to 16-bit samples, held for all passes
            wire [PA*32-1:0] x;
            for (k = 0; k < PA; k = k + 1) begin : g_x
                logic signed [15:0] hr, hi, xr, xi;
                wire [2:0]          e  = bus[p][21*k+18 +: 3];
                wire signed [15:0]  mr = 16'($signed(bus[p][21*k+9 +: 9]));
                wire signed [15:0]  mi = 16'($signed(bus[p][21*k   +: 9]));
                always_ff @(posedge clk) begin
                    if (load[p]) begin
                        hr <= mr <<< e;
                        hi <= mi <<< e;
                    end
                    xr <= hr;
                    xi <= hi;
                end
                assign x[32*k +: 32] = {xr, xi};
            end

            // weight write, decoded for this panel
            logic [NB-1:0]            wsel_b;
            logic [PA-1:0]            wsel_a;
            logic [AW-1:0]            waddr;
            logic [31:0]              wdata;
            wire  [KW-1:0]            wa = want[p];
            always_ff @(posedge clk) begin
                wsel_b <= (wen[p] && (wa / PA) == p) ? NB'(1) << wbm[p] : '0;
                wsel_a <= PA'(1) << (wa % PA);
                waddr  <= wset[p];
                wdata  <= wdat[p];
            end

            for (b = 0; b < NB; b = b + 1) begin : g_b
                bf_dot #(.PA(PA), .AW(AW), .SW(SW), .FIRST(p == 0)) u (
                    .clk(clk), .we(wsel_a & {PA{wsel_b[b]}}), .waddr(waddr), .wdata(wdata),
                    .raddr(set[p]), .x(x),
                    .sr_i(sr[p*NB+b]), .si_i(si[p*NB+b]), .sr_o(sr[(p+1)*NB+b]), .si_o(si[(p+1)*NB+b]));
            end
        end
    endgenerate

    // ------------------------------------------------------------------ tags, in step with the array
    // tagq[i] belongs to the data i clocks after the input register of panel 0
    localparam int TEND = LAT + 9;
    wire  [TEND:0]   tv;
    wire  [TAGW-2:0] tagq [0:TEND];
    assign tagq[0] = tag0;
    assign tv[0]   = tv0;
    generate for (k = 1; k <= TEND; k = k + 1) begin : g_tag
        logic            v;
        logic [TAGW-2:0] t;
        always_ff @(posedge clk) begin
            v <= tv[k-1] && !rst;
            t <= tagq[k-1];
        end
        assign tv[k]   = v;
        assign tagq[k] = t;
    end endgenerate
    // field positions in a tag
    localparam int F_GRP = 0, F_OVW = GW, F_MEAS = GW+1, F_SH = GW+2, F_PASS = GW+7,
                   F_BUF = GW+PW+7, F_WL = GW+PW+8, F_LAST = GW+PW+9;

    // ------------------------------------------------------------------ scaling, power, output shift register
    localparam int LQ = LAT + 4;                    // scaled samples
    wire signed [15:0] qr [0:NB-1];
    wire signed [15:0] qi [0:NB-1];
    wire               qo [0:NB-1];
    wire [47:0]        pq0 [0:NB-1];
    wire [47:0]        pq1 [0:NB-1];
    wire [32:0]        osh [0:NB+OB-1];
    wire [47:0]        rsh [0:NB];
    logic [GW+PW-1:0]  pa2, ra, pwa;                // {group, pass}: accumulate, report, write
    logic [GW+PW-1:0]  pra0, pra1;
    logic [1:0]        pwe;
    logic              ractive, rload, rshift;
    wire [TAGW-2:0]    t2 = tagq[LQ+2], t3 = tagq[LQ+3], t4 = tagq[LQ+4];
    wire [TAGW-2:0]    ta = tagq[LAT],  tb = tagq[LAT+1];
    wire [PW-1:0]      qpass = tagq[LQ][F_PASS +: PW];
    assign pa2  = {t2[F_GRP +: GW], t2[F_PASS +: PW]};
    assign pra0 = (ractive && !rbuf) ? ra : pa2;
    assign pra1 = (ractive &&  rbuf) ? ra : pa2;
    assign pwa  = {t4[F_GRP +: GW], t4[F_PASS +: PW]};
    assign pwe  = {t4[F_BUF], !t4[F_BUF]} & {2{tv[LQ+4] && t4[F_MEAS]}};
    generate
        for (b = 0; b < NB; b = b + 1) begin : g_beam
            wire or_, oi_;
            bf_scale #(.SW(SW)) u_r (.clk(clk), .d(sr[NPAN*NB+b]), .sh_hi(ta[F_SH+3 +: 2]), .sh_lo(tb[F_SH +: 3]),
                                     .q(qr[b]), .ovf(or_));
            bf_scale #(.SW(SW)) u_i (.clk(clk), .d(si[NPAN*NB+b]), .sh_hi(ta[F_SH+3 +: 2]), .sh_lo(tb[F_SH +: 3]),
                                     .q(qi[b]), .ovf(oi_));
            assign qo[b] = or_ || oi_;
            bf_power #(.DW(GW+PW)) u_p (
                .clk(clk), .re(qr[b]), .im(qi[b]), .raddr0(pra0), .raddr1(pra1),
                .buf3(t3[F_BUF]), .ovw3(t3[F_OVW]), .we4(pwe), .waddr4(pwa), .q0(pq0[b]), .q1(pq1[b]));

            // traffic beams of pass 0 leave in NPAN beats
            logic [32:0] o;
            always_ff @(posedge clk) o <= (qpass == '0) ? {qo[b], qr[b], qi[b]} : osh[b+OB];
            assign osh[b] = o;
            // report words
            logic [47:0] r;
            always_ff @(posedge clk)
                if (rload)       r <= rbuf ? pq1[b] : pq0[b];
                else if (rshift) r <= rsh[b+1];
            assign rsh[b] = r;
        end
        for (b = 0; b < OB; b = b + 1) begin : g_oend
            assign osh[NB+b] = '0;
        end
    endgenerate
    assign rsh[NB] = '0;

    // ------------------------------------------------------------------ output FIFO
    // Space was reserved at the launch, so it cannot overflow. The memory's read register is the output.
    logic [OB*33:0] omem [0:ODEPTH-1];
    logic [OB*33:0] oq, od;
    logic [OAW:0]   owp, orp;
    logic           ordy;
    assign od[OB*33] = tagq[LQ+1][F_LAST];
    generate for (b = 0; b < OB; b = b + 1) begin : g_od
        assign od[33*b +: 33]      = osh[b];
        assign out_data[32*b +: 32] = oq[33*b +: 32];
        assign out_ovf[b]          = oq[33*b + 32];
    end endgenerate
    assign out_last = oq[OB*33];
    assign opop     = out_valid && out_ready;
    assign ordy     = !out_valid || out_ready;
    always_ff @(posedge clk) begin
        if (tv[LQ+1]) omem[owp[OAW-1:0]] <= od;
        if (ordy) oq <= omem[orp[OAW-1:0]];
        if (rst) begin
            owp       <= '0;
            orp       <= '0;
            out_valid <= 1'b0;
        end else begin
            if (tv[LQ+1]) owp <= owp + 1'b1;
            if (ordy) begin
                out_valid <= (owp != orp);
                if (owp != orp) orp <= orp + 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------ report
    typedef enum logic [2:0] {R_IDLE, R_GROUP, R_READ, R_LOAD, R_SEND, R_BEST} rstate_t;
    rstate_t          rst_q;
    logic [1:0]       closed;                       // window complete, not reported yet
    logic [GW-1:0]    rgrp;
    logic [PW-1:0]    rpass;
    logic [BW-1:0]    rbeam;
    logic [GW+PW+BW-1:0] best_id;
    logic [47:0]      best;
    wire [TAGW-2:0]   te = tagq[LQ+5];
    assign ra        = {rgrp, rpass};
    assign ractive   = rst_q != R_IDLE;
    assign rload     = rst_q == R_LOAD;
    assign rshift    = rst_q == R_SEND && rpt_ready;
    assign rdone     = rst_q == R_BEST && rpt_ready;
    assign rpt_valid = rst_q == R_SEND || rst_q == R_BEST;
    assign rpt_last  = rst_q == R_BEST;
    assign rpt_beam  = rpt_last ? best_id : {rgrp, rpass, rbeam};
    assign rpt_power = rpt_last ? best : rsh[0];
    always_ff @(posedge clk) begin
        if (tv[LQ+5] && te[F_WL]) closed[te[F_BUF]] <= 1'b1;
        case (rst_q)
            R_IDLE: begin
                rgrp    <= '0;
                rpass   <= '0;
                rbeam   <= '0;
                best    <= '0;
                best_id <= '0;
                if (closed[rbuf]) rst_q <= R_GROUP;
            end
            R_GROUP:
                if (rbuf ? seen1[rgrp] : seen0[rgrp]) rst_q <= R_READ;
                else begin
                    rgrp <= rgrp + 1'b1;
                    if (rgrp == '1) rst_q <= R_BEST;
                end
            R_READ: rst_q <= R_LOAD;
            R_LOAD: rst_q <= R_SEND;
            R_SEND: if (rpt_ready) begin
                rbeam <= rbeam + 1'b1;
                if (rpass != '0 && rsh[0] > best) begin
                    best    <= rsh[0];
                    best_id <= {rgrp, rpass, rbeam};
                end
                if (rbeam == '1) begin
                    rpass <= rpass + 1'b1;
                    rst_q <= R_READ;
                    if (rpass == PLAST) begin
                        rgrp  <= rgrp + 1'b1;
                        rst_q <= (rgrp == '1) ? R_BEST : R_GROUP;
                    end
                end
            end
            default: if (rpt_ready) begin           // R_BEST
                rst_q        <= R_IDLE;
                closed[rbuf] <= 1'b0;
                rbuf         <= ~rbuf;
            end
        endcase
        if (rst) begin
            rst_q  <= R_IDLE;
            closed <= '0;
            rbuf   <= 1'b0;
        end
    end
endmodule
