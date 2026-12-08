// snn_aer: multi-core spiking neural network accelerator (neuromorphic, TrueNorth-style
// neurosynaptic cores) on a shared address-event-representation (AER) spike bus.
//
//  * NCORES cores, each with N axons x N leaky integrate-and-fire (LIF) neurons.
//  * Per core: binary synaptic crossbar (N rows of N bits) + 2-bit axon type per row, in an
//    inferred RAM; per-neuron registers: 4 signed synaptic weights (one per axon type),
//    signed leak, threshold, negative floor, reset potential, membrane potential.
//  * Discrete-time ticks. On `tick` every core swaps its next-tick axon buffer into the
//    current one and then:
//      INTEGRATE: active axons are taken lowest-first, one per clock; the crossbar row is
//                 read and all N neurons add w[type] in parallel where the synapse is set.
//      LEAK/FIRE: V += leak; fire if V >= threshold (V <- reset), else clamp to the floor.
//      SEND:      fired neurons are scanned, each looks up its route RAM entry
//                 {valid, to_host, dest_core, dest_axon} and requests the AER bus.
//  * The AER bus is a round-robin arbiter over the cores (host injection has priority).
//    Each bus event is broadcast to all cores; the destination core sets the axon bit in its
//    next-tick buffer (one tick synaptic delay). Events routed to the host appear on out_*.
//
// Configuration (cfg_we with cfg_kind):
//   0: neuron param of core cfg_core, neuron cfg_idx, field cfg_sel:
//      0..3 weight for axon type 0..3, 4 leak, 5 threshold, 6 floor, 7 reset, 8 set V
//   1: commit the staging row to crossbar row cfg_idx of core cfg_core
//      (staging bits [N-1:0] = synapse to neuron j, [N+1:N] = axon type)
//   2: route entry of neuron cfg_idx of core cfg_core:
//      cfg_data = {valid, to_host, dest_core[CW-1:0], dest_axon[AW-1:0]}
//   3: staging row chunk cfg_sel: staging[cfg_sel*VW +: VW] <= cfg_data
// Host spike injection: in_valid/in_core/in_axon (one per clock, always accepted) sets an
// axon for the next tick. `tick` is ignored while busy.

module snn_ffs #(parameter N = 256, AW = 8) (
    input  [N-1:0]  vec,
    output          any,
    output [AW-1:0] idx                    // index of the lowest set bit
);
    // heap-ordered binary tree: node k has children 2k, 2k+1; leaves N..2N-1
    wire [2*N-1:0]    tv;
    wire [2*N*AW-1:0] ti;
    genvar k;
    generate
        for (k = 0; k < N; k = k + 1) begin : g_leaf
            assign tv[N+k] = vec[k];
            assign ti[(N+k)*AW +: AW] = k;
        end
        for (k = 1; k < N; k = k + 1) begin : g_node
            assign tv[k] = tv[2*k] | tv[2*k+1];
            assign ti[k*AW +: AW] = tv[2*k] ? ti[2*k*AW +: AW] : ti[(2*k+1)*AW +: AW];
        end
    endgenerate
    assign tv[0] = 1'b0;
    assign ti[AW-1:0] = {AW{1'b0}};
    assign any = tv[1];
    assign idx = ti[AW +: AW];
endmodule

module snn_neuron #(parameter VW = 20, WW = 9) (
    input           clk,
    input           rst,
    input           integ,                 // crossbar row valid this cycle
    input           syn,                   // synapse bit of the current axon
    input  [1:0]    typ,                   // current axon type
    input           lf,                    // leak/fire step
    input           cfg_we,
    input  [3:0]    cfg_sel,
    input  [VW-1:0] cfg_data,
    output          fire
);
    reg signed [WW-1:0] w0, w1, w2, w3, leak;
    reg signed [VW-1:0] thr, vfloor, vreset, v;
    wire signed [WW-1:0] wsel = typ[1] ? (typ[0] ? w3 : w2) : (typ[0] ? w1 : w0);
    wire signed [VW-1:0] vi = v + {{(VW-WW){wsel[WW-1]}}, wsel};
    wire signed [VW-1:0] vl = v + {{(VW-WW){leak[WW-1]}}, leak};
    assign fire = vl >= thr;
    always @(posedge clk) begin
        if (cfg_we) case (cfg_sel)
            4'd0: w0 <= cfg_data[WW-1:0];
            4'd1: w1 <= cfg_data[WW-1:0];
            4'd2: w2 <= cfg_data[WW-1:0];
            4'd3: w3 <= cfg_data[WW-1:0];
            4'd4: leak <= cfg_data[WW-1:0];
            4'd5: thr <= cfg_data;
            4'd6: vfloor <= cfg_data;
            4'd7: vreset <= cfg_data;
            default: ;
        endcase
        if (rst)                         v <= {VW{1'b0}};
        else if (cfg_we && cfg_sel == 8) v <= cfg_data;
        else if (integ && syn)           v <= vi;
        else if (lf)                     v <= fire ? vreset : (vl < vfloor ? vfloor : vl);
    end
endmodule

module snn_core #(parameter N = 256, AW = 8, CW = 7, VW = 20, WW = 9) (
    input               clk,
    input               rst,
    input      [CW-1:0] core_id,
    input               tick,
    // configuration (registered copy of the host bus)
    input               cfg_we,
    input      [1:0]    cfg_kind,
    input      [CW-1:0] cfg_core,
    input      [AW-1:0] cfg_idx,
    input      [3:0]    cfg_sel,
    input      [VW-1:0] cfg_data,
    input      [N+1:0]  xrow,               // staging crossbar row
    // AER bus broadcast
    input               bus_v,              // event to a core (not to the host)
    input      [CW-1:0] bus_core,
    input      [N-1:0]  bus_onehot,
    // AER request
    output reg          req,
    output reg [AW+CW+AW:0] req_data,       // {to_host, dest_core, dest_axon, src_neuron}
    input               gnt,
    output              busy
);
    localparam RW = 2 + CW + AW;
    localparam S_IDLE = 2'd0, S_INT = 2'd1, S_LF = 2'd2, S_SEND = 2'd3;

    // local configuration register stage
    reg          c_we;
    reg [1:0]    c_kind;
    reg [AW-1:0] c_idx;
    reg [3:0]    c_sel;
    reg [VW-1:0] c_data;
    always @(posedge clk) begin
        c_we   <= cfg_we && cfg_core == core_id;
        c_kind <= cfg_kind;
        c_idx  <= cfg_idx;
        c_sel  <= cfg_sel;
        c_data <= cfg_data;
    end

    reg [1:0]   st;
    reg [N-1:0] acur, anext, spk;
    reg         rd_v, sp_v;
    reg [AW-1:0] sp_j;
    wire        a_any, s_any;
    wire [AW-1:0] a_idx, s_idx;
    snn_ffs #(.N(N), .AW(AW)) u_affs(.vec(acur), .any(a_any), .idx(a_idx));
    snn_ffs #(.N(N), .AW(AW)) u_sffs(.vec(spk),  .any(s_any), .idx(s_idx));

    // crossbar RAM and route RAM (one write port, one synchronous read port each)
    reg [N+1:0]  xbar  [0:N-1];
    reg [RW-1:0] route [0:N-1];
    reg [N+1:0]  row_q;
    reg [RW-1:0] route_q;
    always @(posedge clk) begin
        if (c_we && c_kind == 2'd1) xbar[c_idx] <= xrow;
        row_q <= xbar[a_idx];
    end
    always @(posedge clk) begin
        if (c_we && c_kind == 2'd2) route[c_idx] <= c_data[RW-1:0];
        route_q <= route[s_idx];
    end

    // neurons
    wire [N-1:0] fire;
    wire         lf = (st == S_LF);
    genvar j;
    generate for (j = 0; j < N; j = j + 1) begin : g_n
        snn_neuron #(.VW(VW), .WW(WW)) u_n(.clk(clk), .rst(rst), .integ(rd_v), .syn(row_q[j]),
            .typ(row_q[N+1:N]), .lf(lf), .cfg_we(c_we && c_kind == 2'd0 && c_idx == j),
            .cfg_sel(c_sel), .cfg_data(c_data), .fire(fire[j]));
    end endgenerate

    wire hit = bus_v && bus_core == core_id;
    wire start = tick && st == S_IDLE;
    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; acur <= 0; anext <= 0; spk <= 0; rd_v <= 1'b0; sp_v <= 1'b0; req <= 1'b0;
        end else begin
            anext <= (start ? {N{1'b0}} : anext) | (hit ? bus_onehot : {N{1'b0}});
            rd_v  <= 1'b0;
            case (st)
                S_IDLE: if (tick) begin acur <= anext; st <= S_INT; end
                S_INT: begin
                    if (a_any) begin
                        acur <= acur & (acur - 1'b1);           // clear the lowest set bit
                        rd_v <= 1'b1;
                    end else if (!rd_v) st <= S_LF;
                end
                S_LF: begin spk <= fire; st <= S_SEND; end
                S_SEND: begin
                    if (req) begin
                        if (gnt) req <= 1'b0;
                    end else if (sp_v) begin
                        sp_v <= 1'b0;
                        if (route_q[RW-1]) begin
                            req <= 1'b1;
                            req_data <= {route_q[RW-2:0], sp_j};
                        end
                    end else if (s_any) begin
                        spk  <= spk & (spk - 1'b1);
                        sp_v <= 1'b1;
                        sp_j <= s_idx;
                    end else st <= S_IDLE;
                end
            endcase
        end
    end
    assign busy = (st != S_IDLE);
endmodule

module snn_aer #(
    parameter NCORES = 92, 
    parameter N      = 256,       // axons = neurons per core
    parameter AW     = 8,         // log2(N)
    parameter CW     = 7,         // core id width
    parameter VW     = 20,        // membrane potential / parameter width
    parameter WW     = 9          // synaptic weight / leak width
) (
    input               clk,
    input               rst,
    input               cfg_we,
    input      [1:0]    cfg_kind,
    input      [CW-1:0] cfg_core,
    input      [AW-1:0] cfg_idx,
    input      [3:0]    cfg_sel,
    input      [VW-1:0] cfg_data,
    input               in_valid,
    input      [CW-1:0] in_core,
    input      [AW-1:0] in_axon,
    input               tick,
    output              busy,
    output              out_valid,
    output     [CW-1:0] out_core,
    output     [AW-1:0] out_neuron
);
    localparam XW  = N + 2;
    localparam NCH = (XW + VW - 1) / VW;
    localparam DW  = 1 + CW + AW + AW;
    localparam NP  = 1 << CW;

    // registered host configuration bus + crossbar staging row
    reg          r_we;
    reg [1:0]    r_kind;
    reg [CW-1:0] r_core;
    reg [AW-1:0] r_idx;
    reg [3:0]    r_sel;
    reg [VW-1:0] r_data;
    reg [NCH*VW-1:0] stage;
    always @(posedge clk) begin
        r_we <= cfg_we && !rst; r_kind <= cfg_kind; r_core <= cfg_core;
        r_idx <= cfg_idx; r_sel <= cfg_sel; r_data <= cfg_data;
    end
    genvar c;
    generate for (c = 0; c < NCH; c = c + 1) begin : g_stage
        always @(posedge clk) if (r_we && r_kind == 2'd3 && r_sel == c) stage[c*VW +: VW] <= r_data;
    end endgenerate

    // AER bus registers
    reg          bus_v, bus_host;
    reg [CW-1:0] bus_core, src_core;
    reg [AW-1:0] src_n;
    reg [N-1:0]  bus_onehot;

    wire [NCORES-1:0]    req, cbusy;
    wire [NCORES*DW-1:0] rdata;
    wire [NCORES-1:0]    gnt;
    wire                 tick_g = tick && !busy;

    generate for (c = 0; c < NCORES; c = c + 1) begin : g_core
        snn_core #(.N(N), .AW(AW), .CW(CW), .VW(VW), .WW(WW)) u_core(
            .clk(clk), .rst(rst), .core_id(c[CW-1:0]), .tick(tick_g),
            .cfg_we(r_we && r_kind != 2'd3), .cfg_kind(r_kind), .cfg_core(r_core), .cfg_idx(r_idx),
            .cfg_sel(r_sel), .cfg_data(r_data), .xrow(stage[XW-1:0]),
            .bus_v(bus_v && !bus_host), .bus_core(bus_core), .bus_onehot(bus_onehot),
            .req(req[c]), .req_data(rdata[c*DW +: DW]), .gnt(gnt[c]), .busy(cbusy[c]));
    end endgenerate

    // round-robin arbiter: lowest requester at or above the pointer, else lowest overall
    reg  [CW-1:0] ptr;
    wire [NP-1:0] req_p;
    wire [NP-1:0] mreq;
    generate for (c = 0; c < NP; c = c + 1) begin : g_mask
        if (c < NCORES) begin : g_r
            assign req_p[c] = req[c];
        end else begin : g_z
            assign req_p[c] = 1'b0;
        end
        assign mreq[c] = req_p[c] && (c >= ptr);
    end endgenerate
    wire          m_any, r_any;
    wire [CW-1:0] m_idx, r_idx_w;
    snn_ffs #(.N(NP), .AW(CW)) u_mffs(.vec(mreq),  .any(m_any), .idx(m_idx));
    snn_ffs #(.N(NP), .AW(CW)) u_rffs(.vec(req_p), .any(r_any), .idx(r_idx_w));
    wire [CW-1:0] g = m_any ? m_idx : r_idx_w;
    wire          grant = r_any && !in_valid;
    generate for (c = 0; c < NCORES; c = c + 1) begin : g_gnt
        assign gnt[c] = grant && g == c;
    end endgenerate
    reg [DW-1:0] gdata;
    integer i;
    always @* begin
        gdata = {DW{1'b0}};
        for (i = 0; i < NCORES; i = i + 1)
            if (gnt[i]) gdata = gdata | rdata[i*DW +: DW];
    end
    // gdata = {to_host, dest_core, dest_axon, src_neuron}
    always @(posedge clk) begin
        if (rst) begin
            bus_v <= 1'b0; ptr <= {CW{1'b0}};
        end else if (in_valid) begin
            bus_v <= 1'b1; bus_host <= 1'b0; bus_core <= in_core;
            bus_onehot <= {{(N-1){1'b0}}, 1'b1} << in_axon;
        end else if (grant) begin
            bus_v <= 1'b1; bus_host <= gdata[DW-1];
            bus_core <= gdata[2*AW +: CW];
            bus_onehot <= {{(N-1){1'b0}}, 1'b1} << gdata[AW +: AW];
            src_core <= g; src_n <= gdata[AW-1:0];
            ptr <= g + 1'b1;
        end else bus_v <= 1'b0;
    end

    assign busy       = (|cbusy) || bus_v || in_valid;
    assign out_valid  = bus_v && bus_host;
    assign out_core   = src_core;
    assign out_neuron = src_n;
endmodule
