// lstm_engine: stacked LSTM inference engine for streaming speech recognition.
//
// Runs one acoustic model (up to LAYERS stacked LSTM layers, all weights on chip) for up to STREAMS independent audio
// streams. One feature frame goes in, the hidden vector of the top layer comes out; the cell and hidden state of every
// layer is kept on chip per stream, so frames of different streams can be interleaved freely.
//
// For every layer, with x = features (layer 0) or the new h of the layer below, and the state c, h of the last frame:
//   i = sigmoid(Wi [x h] + bi)     f = sigmoid(Wf [x h] + bf)     o = sigmoid(Wo [x h] + bo)     g = tanh(Wg [x h] + bg)
//   c' = f*c + i*g                 h' = o * tanh(c')
// This is the standard cell without peepholes, projection or an output (softmax) layer.
//
// Number formats (signed 16 bit; every rounding is add-half-and-floor)
//   x, h      Q0.15
//   weights   16 bit, scale chosen per layer: z = sat16(sat18(round(sum(W * [x h]) / 2^shift)) + b).
//             z and the biases are Q3.12, so weights with F fraction bits use shift = F + 3.
//   c         Q4.11, saturating; out_ovf reports a saturation
//   sigmoid, tanh   one table of tanh with 512 segments and linear interpolation; sigmoid(z) = (1 + tanh(z/2)) / 2.
//             Largest error 0.91 LSB (sigmoid), 1.33 LSB (tanh) of Q0.15.
//
// Structure
//   4 gates x ROWS rows x COLS multipliers compute ROWS cells ("a group") at a time. The rows are split into slabs of EL.
//   Input vector and weight address move from slab to slab, one per clock, so the slabs finish one after the other
//   and share EL element-wise lanes (three products and five table look-ups each). Every pair of a row and a gate has
//   its own weight memory of WDEPTH x COLS weights.
//   The h memory holds two frames per stream: one is read as the recurrent input while the other is written.
//
// Model size: layer l has groups[l] * ROWS cells; layer 0 has in_beats * COLS inputs (pad with zeros).
//   beats[l] = inputs of the layer / COLS + groups[l] * ROWS / COLS
//   Needed: sum of groups[l] <= GROUPS, sum of groups[l] * beats[l] <= WDEPTH, 1 <= in_beats <= INBEATS,
//           1 <= layers <= LAYERS, groups[l] >= 1. The default holds 8 layers of 512 cells with 160 inputs.
// Busy clocks per frame with an available output buffer: sum of groups[l] * beats[l], plus
// 29 + log2(COLS) + ROWS / EL clocks per layer to drain the pipeline before the next layer reads its result, plus 1.
// The default with a full weight memory needs 4096 + 8 * 40 + 1.
//
// Configuration port (cw_valid / cw_ready). A pending write keeps the next frame from starting, and is taken as soon as
// no frame is being computed. Configuration transfers occur on rising edges with cw_valid and cw_ready high.
// cw_ready is low during reset. Accepted weight and bias writes finish even if a subsequent reset aborts a frame.
// Reset clears the layer count, which holds in_ready low until the frame dimensions are configured again.
// Do not change in_beats or the layer count while a frame is partly transferred on the input port. After a change of
// the layer sizes the stored states have no meaning: start every stream with in_first.
//   cw_sel 0: weights. cw_addr = {beat address, gate, row, half}, half (log2(COLS/4) bits) selects 4 weights, lowest
//             column in cw_data[15:0]. The beat address counts all beats of group 0 of layer 0, then group 1, ..., then
//             layer 1; within a group the inputs come first, then h. Gates: 0 i, 1 f, 2 o, 3 g.
//   cw_sel 1: biases. cw_addr = {group, row}, groups counted over all layers. cw_data = {bg, bo, bf, bi}.
//   cw_sel 2: layer cw_addr: cw_data[15:0] = groups, cw_data[20:16] = shift.
//   cw_sel 3: cw_data[15:0] = in_beats, cw_data[23:16] = number of layers.
//
// Data ports (valid / ready), four Q0.15 values per word, lowest index in bits 15:0.
//   in_*:  in_beats * COLS / 4 words per frame. in_stream and in_first are sampled with the first word of a frame.
//          in_first starts a new utterance: the state of that stream is taken as zero. The first frame of a stream after
//          reset does so by itself. Two frame buffers: one loads while the other is computed.
//   out_*: groups[top] * ROWS / 4 words per frame, in input order, with the stream number, out_last on the last word, and
//          out_ovf = a cell state of this frame saturated. Two frame buffers; when both are full, the top layer waits.
//
// Parameters must be powers of two (LAYERS >= 2, STREAMS >= 2, INBEATS >= 2, GROUPS >= 2), COLS >= 4, EL >= COLS,
// ROWS >= EL.

module lstm_engine #(
  parameter int ROWS    = 128,
  parameter int COLS    = 8,
  parameter int EL      = 16,
  parameter int WDEPTH  = 4096,
  parameter int GROUPS  = 32,
  parameter int LAYERS  = 8,
  parameter int STREAMS = 64,
  parameter int INBEATS = 64
) (
  input  logic                       clk,
  input  logic                       rst,
  input  logic                       cw_valid,
  output logic                       cw_ready,
  input  logic [1:0]                 cw_sel,
  input  logic [$clog2(WDEPTH)+$clog2(ROWS)+$clog2(COLS)-1:0] cw_addr,
  input  logic [63:0]                cw_data,
  input  logic                       in_valid,
  output logic                       in_ready,
  input  logic [63:0]                in_data,
  input  logic [$clog2(STREAMS)-1:0] in_stream,
  input  logic                       in_first,
  output logic                       out_valid,
  input  logic                       out_ready,
  output logic [63:0]                out_data,
  output logic [$clog2(STREAMS)-1:0] out_stream,
  output logic                       out_last,
  output logic                       out_ovf,
  output logic                       busy
);
  localparam int SUBS  = ROWS / EL;               // slabs, and element-wise steps per group
  localparam int HBG   = ROWS / COLS;             // h beats per group
  localparam int WAW   = $clog2(WDEPTH);
  localparam int GW    = $clog2(GROUPS);
  localparam int LW    = $clog2(LAYERS);
  localparam int STW   = $clog2(STREAMS);
  localparam int IBW   = $clog2(INBEATS);
  localparam int GSW   = $clog2(GROUPS * SUBS);   // {group, sub}
  localparam int HBW   = $clog2(GROUPS * HBG);    // h beat within the state of one stream
  localparam int HLN   = EL / COLS;               // beats per h memory word
  localparam int CAW   = WAW + $clog2(ROWS) + $clog2(COLS);
  localparam int LV    = $clog2(COLS);            // adder tree levels
  localparam int NH    = COLS / 4;                // 64-bit parts of a weight word
  localparam int RHW   = $clog2(ROWS) + LV;       // {gate, row, half}
  localparam int ACW   = 31 + $clog2((INBEATS + GROUPS * HBG) * COLS + 1);   // longest possible sum of 2^30 terms
  localparam int BW    = (HBW > IBW ? HBW : IBW) + 1;

  // ------------------------------------------------------------------------------------------------ configuration
  logic [LAYERS-1:0][GW:0] cfg_groups;
  logic [LAYERS-1:0][4:0]  cfg_shift;
  logic [LW:0]             cfg_layers;
  logic [IBW:0]            cfg_inb;
  logic                    cw_go, wl_v, bias_we;
  logic [CAW-1:0]          wl_addr;
  logic [63:0]             wl_data;

  typedef enum logic [1:0] {S_IDLE, S_WAIT, S_RUN, S_FIN} state_t;
  state_t st;

  assign cw_ready = !rst && st == S_IDLE;
  assign cw_go    = cw_valid & cw_ready;

  always_ff @(posedge clk) begin
    wl_v    <= cw_go && cw_sel == 2'd0;
    bias_we <= cw_go && cw_sel == 2'd1;
    if (cw_go) begin
      wl_addr <= cw_addr;
      wl_data <= cw_data;
      if (cw_sel == 2'd2) begin
        cfg_groups[cw_addr[LW-1:0]] <= cw_data[GW:0];
        cfg_shift[cw_addr[LW-1:0]]  <= cw_data[20:16];
      end
      if (cw_sel == 2'd3) begin
        cfg_inb    <= cw_data[IBW:0];
        cfg_layers <= cw_data[16 +: LW+1];
      end
    end
    if (rst) cfg_layers <= '0;
  end

  // ------------------------------------------------------------------------------------------------ input buffers
  localparam int IPW = $clog2(INBEATS * COLS / 4);          // word within a frame
  logic                 iwb, irb;                           // bank being written, bank being computed
  logic [1:0]           ifull;
  logic [IPW-1:0]       iwp;
  logic [1:0][STW-1:0]  ib_stream;
  logic [1:0]           ib_first;
  logic                 in_go, in_end, frame_done;

  assign in_ready = cfg_layers != 0 && !ifull[iwb];
  assign in_go    = in_valid & in_ready;
  assign in_end   = (IPW+2)'(iwp) + 1'b1 == (IPW+2)'(cfg_inb) * (COLS / 4);

  always_ff @(posedge clk) begin
    if (in_go) begin
      iwp <= iwp + 1'b1;
      if (iwp == 0) begin
        ib_stream[iwb] <= in_stream;
        ib_first[iwb]  <= in_first;
      end
      if (in_end) begin
        iwp        <= '0;
        iwb        <= ~iwb;
        ifull[iwb] <= 1'b1;
      end
    end
    if (frame_done) begin
      irb        <= ~irb;
      ifull[irb] <= 1'b0;
    end
    if (rst) begin
      iwp   <= '0;
      iwb   <= 1'b0;
      irb   <= 1'b0;
      ifull <= '0;
    end
  end

  // ------------------------------------------------------------------------------------------------ sequencer
  logic [STREAMS-1:0] parity;       // h copy that holds the last frame of each stream
  logic [STREAMS-1:0] live;         // stream has had a frame since reset
  logic [STW-1:0]     f_stream;
  logic               f_zero, f_par, f_ovf;
  logic [LW-1:0]      layer;
  logic               top;          // this is the last layer
  logic [GW:0]        lgroups, grp; // groups of this layer, current group
  logic [GW:0]        gbase;        // groups in the layers below
  logic [HBW:0]       xbase, hbase; // first h beat of the layer below / of this layer
  logic [BW-1:0]      xbeats, hbeats, k;
  logic               ph;           // 0: inputs, 1: recurrent h
  logic [WAW-1:0]     waddr;
  logic [GW:0]        pend;         // groups issued and not yet written back
  logic [1:0]         ofull;
  logic               owb;
  logic               issue, k_end, g_end, grp_wb, c_ovf;

  assign issue  = st == S_RUN;
  assign k_end  = k == (ph ? hbeats : xbeats) - 1'b1;
  assign g_end  = issue && ph && k_end;
  assign busy   = st != S_IDLE;
  assign frame_done = st == S_FIN && pend == 0;

  always_ff @(posedge clk) begin
    case (st)
      S_IDLE: begin
        f_stream <= ib_stream[irb];
        f_zero   <= ib_first[irb] | ~live[ib_stream[irb]];
        f_par    <= parity[ib_stream[irb]];
        f_ovf    <= 1'b0;
        layer    <= '0;
        gbase    <= '0;
        xbase    <= '0;
        hbase    <= '0;
        waddr    <= '0;
        xbeats   <= BW'(cfg_inb);
        if (ifull[irb] && !cw_valid) st <= S_WAIT;
      end
      S_WAIT: begin                 // the layer below must be complete, the top layer needs an output buffer
        lgroups <= cfg_groups[layer];
        hbeats  <= BW'(cfg_groups[layer]) * HBG;
        top     <= (LW+1)'(layer) + 1'b1 == cfg_layers;
        grp     <= '0;
        k       <= '0;
        ph      <= 1'b0;
        if (pend == 0 && (!ofull[owb] || (LW+1)'(layer) + 1'b1 != cfg_layers)) st <= S_RUN;
      end
      S_RUN: begin
        waddr <= waddr + 1'b1;
        k     <= k + 1'b1;
        if (k_end) begin
          k  <= '0;
          ph <= ~ph;
          if (ph) begin
            grp <= grp + 1'b1;
            if (grp + 1'b1 == lgroups) begin
              layer  <= layer + 1'b1;
              gbase  <= gbase + lgroups;
              xbase  <= hbase;
              hbase  <= hbase + (HBW+1)'(hbeats);
              xbeats <= hbeats;
              st     <= top ? S_FIN : S_WAIT;
            end
          end
        end
      end
      S_FIN: if (pend == 0) begin
        parity[f_stream] <= ~f_par;
        live[f_stream]   <= 1'b1;
        st               <= S_IDLE;
      end
    endcase
    if (c_ovf) f_ovf <= 1'b1;
    pend <= pend + (GW+1)'(g_end) - (GW+1)'(grp_wb);
    if (rst) begin
      st     <= S_IDLE;
      parity <= '0;
      live   <= '0;
      pend   <= '0;
    end
  end

  // ------------------------------------------------------------------------------------------------ operand fetch
  // a1: addresses, a2: memory outputs, a3: input vector and flags at slab 0
  localparam int HAW = STW + 1 + GSW;
  logic                    a1_v, a1_first, a1_in, a1_zero;
  logic                    a2_v, a2_first, a2_in, a2_zero;
  logic                    a3_v, a3_first;
  logic [WAW-1:0]          a1_wa;
  logic [IBW:0]            a1_ia;
  logic [STW:0]            a1_hs;                 // {stream, copy}
  logic [HBW-1:0]          a1_hb, a2_hb;          // h beat
  logic [COLS*16-1:0]      a3_x, ib_q;
  logic [EL*16-1:0]        hm_q, h_wd;
  logic                    h_we;
  logic [HAW-1:0]          h_wa;
  logic [HAW-1:0]          h_ra;
  logic [COLS*16-1:0]      hm_beat;

  assign h_ra    = {a1_hs, GSW'(a1_hb >> $clog2(HLN))};
  assign hm_beat = (COLS*16)'(hm_q >> ((a2_hb & HBW'(HLN - 1)) * (COLS*16)));

  always_ff @(posedge clk) begin
    a1_v     <= issue & ~rst;
    a1_first <= !ph && k == 0;
    a1_in    <= !ph && layer == 0;
    a1_zero  <= ph && f_zero;
    a1_wa    <= waddr;
    a1_ia    <= {irb, k[IBW-1:0]};
    a1_hs    <= {f_stream, ph ? f_par : ~f_par};
    a1_hb    <= HBW'(ph ? hbase : xbase) + HBW'(k);
    a2_v     <= a1_v & ~rst;
    a2_first <= a1_first;
    a2_in    <= a1_in;
    a2_zero  <= a1_zero;
    a2_hb    <= a1_hb;
    a3_v     <= a2_v & ~rst;
    a3_first <= a2_first;
    a3_x     <= a2_in ? ib_q : a2_zero ? '0 : hm_beat;
  end

  for (genvar i = 0; i < COLS / 4; i++) begin : g_ibuf
    logic [63:0] mem [2*INBEATS];
    logic        we;
    assign we = in_go && ((iwp & IPW'(COLS / 4 - 1)) == IPW'(i));
    always_ff @(posedge clk) begin
      if (we) mem[{iwb, IBW'(iwp >> $clog2(COLS / 4))}] <= in_data;
      ib_q[i*64 +: 64] <= mem[a1_ia];
    end
  end

  logic [EL*16-1:0] hmem [2**HAW];
  always_ff @(posedge clk) begin
    if (h_we) hmem[h_wa] <= h_wd;
    hm_q <= hmem[h_ra];
  end

  // ------------------------------------------------------------------------------------------------ matrix-vector unit
  for (genvar s = 0; s < SUBS; s++) begin : g_slab
    logic               v, first, wv;              // beat and weight write at this slab
    logic [COLS*16-1:0] x;
    logic [WAW-1:0]     wa;
    logic [CAW-1:0]     wla;
    logic [63:0]        wld;
    if (s == 0) begin : g_head
      assign v  = a3_v;   assign first = a3_first;  assign x   = a3_x;     assign wa = a1_wa;
      assign wv = wl_v;   assign wla   = wl_addr;   assign wld = wl_data;
    end else begin : g_chain
      always_ff @(posedge clk) begin
        v     <= g_slab[s-1].v & ~rst;
        first <= g_slab[s-1].first;
        x     <= g_slab[s-1].x;
        wa    <= g_slab[s-1].wa;
        wv    <= g_slab[s-1].wv;
        wla   <= g_slab[s-1].wla;
        wld   <= g_slab[s-1].wld;
      end
    end

    // Write side: decode once, one registered enable per 64-bit part of a weight memory
    logic [WAW-1:0]     wr_a;
    logic [63:0]        wr_d;
    logic [4*EL*NH-1:0] wr_en;                    // {row of the slab, gate, half}
    always_ff @(posedge clk) begin
      wr_a <= wla[RHW +: WAW];
      wr_d <= wld;
      for (int g = 0; g < 4; g++)
        for (int r = 0; r < EL; r++)
          for (int h = 0; h < NH; h++)
            wr_en[(r*4+g)*NH+h] <= wv && wla[RHW-1:0] == RHW'((g*ROWS + s*EL + r) * NH + h);
    end

    logic [LV:0] f_v, f_first;                    // flags along the adder tree
    always_ff @(posedge clk) begin
      f_v     <= rst ? '0 : {f_v[LV-1:0], v};
      f_first <= {f_first[LV-1:0], first};
    end

    for (genvar u = 0; u < 4 * EL; u++) begin : g_dot
      logic [ACW-1:0] acc;
      lstm_dot #(.COLS(COLS), .WDEPTH(WDEPTH), .ACW(ACW)) u_dot (
        .clk, .x, .wa, .en(f_v[LV]), .clr(f_first[LV]), .wr_en(wr_en[u*NH +: NH]), .wr_a, .wr_d, .acc);
    end
  end

  // ------------------------------------------------------------------------------------------------ element-wise control
  // The accumulators of slab 0 hold a finished group DV + 1 clocks after its last beat is issued: 3 clocks to a3,
  // LV + 2 through the slab. Slab n follows n clocks later, which is when sub = n selects it.
  // q_*[n] is the control word of the group step whose data are in pipeline register n (see the stages below).
  localparam int DV  = 4 + LV;
  localparam int SBW = SUBS > 1 ? $clog2(SUBS) : 1;
  localparam int P_BIAS = 5, P_GATE = 13, P_C = 16, P_TC = 22, P_H = 24;
  logic [DV-1:0]            d_v;
  logic [DV-1:0][GW-1:0]    d_g;
  logic                     run;
  logic [SBW-1:0]           sub;
  logic [GW-1:0]            sgrp;
  logic [P_H:0]             q_v;
  logic [P_H:0][GSW-1:0]    q_i;                 // {group, sub}
  logic [P_H:1]             qr_v;
  logic [P_H:1][GSW-1:0]    qr_i;
  logic [GW-1:0]            topbase;             // first group of the top layer
  logic                     e_top, e_zero;
  logic [STW-1:0]           e_stream;
  logic                     e_par;
  logic [4:0]               e_shift;
  logic [31:0]              e_round;

  // All groups in flight belong to one layer, so the layer's settings are held instead of travelling with the data.
  always_ff @(posedge clk) begin
    if (st == S_RUN) begin
      e_top    <= top;
      e_zero   <= f_zero;
      e_stream <= f_stream;
      e_par    <= f_par;
      e_shift  <= cfg_shift[layer];
      topbase  <= GW'(gbase);
    end
    e_round <= (32'd1 << e_shift) >> 1;

    d_v <= {d_v[DV-2:0], g_end};
    d_g <= {d_g[DV-2:0], GW'(gbase + grp)};
    if (d_v[DV-1]) begin
      run  <= 1'b1;
      sub  <= '0;
      sgrp <= d_g[DV-1];
    end else if (run) begin
      sub <= sub + 1'b1;
      run <= sub != SBW'(SUBS - 1);
    end
    if (rst) begin
      d_v <= '0;
      run <= 1'b0;
    end
  end

  assign q_v = {qr_v, run};
  assign q_i = {qr_i, GSW'(GSW'(sgrp) * SUBS + GSW'(sub))};
  always_ff @(posedge clk) begin
    qr_v <= rst ? '0 : q_v[P_H-1:0];
    qr_i <= q_i[P_H-1:0];
  end

  // ------------------------------------------------------------------------------------------------ bias and cell memories
  logic [4*EL*16-1:0] bias_q;
  logic [EL*16-1:0]   c_q, c_old, c_new;
  logic [EL-1:0]      c_sat;
  logic               c_zero;
  localparam int BAW = GW + $clog2(ROWS);

  for (genvar e = 0; e < EL; e++) begin : g_bias
    logic [63:0] mem [GROUPS*SUBS];
    logic        we;
    assign we = bias_we && ((wl_addr[BAW-1:0] & BAW'(EL - 1)) == BAW'(e));
    always_ff @(posedge clk) begin
      if (we) mem[GSW'(wl_addr[BAW-1:0] >> $clog2(EL))] <= wl_data;
      bias_q[e*64 +: 64] <= mem[q_i[P_BIAS-1]];
    end
  end

  logic [EL*16-1:0] cmem [STREAMS*GROUPS*SUBS];
  always_ff @(posedge clk) begin
    if (q_v[P_C]) cmem[{e_stream, q_i[P_C]}] <= c_new;
    c_q    <= cmem[{e_stream, q_i[P_GATE-2]}];
    c_zero <= e_zero;
    c_old  <= c_zero ? '0 : c_q;
  end
  assign c_ovf = q_v[P_C] && |c_sat;

  // ------------------------------------------------------------------------------------------------ element-wise lanes
  for (genvar e = 0; e < EL; e++) begin : g_lane
    logic [3:0][15:0]   act;                     // i, f, o, g at P_GATE
    for (genvar g = 0; g < 4; g++) begin : g_gate
      logic signed [ACW-1:0] p1;
      logic signed [ACW:0]   p2, p3, p4;
      logic signed [17:0]    p5;
      logic signed [18:0]    p6;
      logic signed [15:0]    p7;
      logic [SUBS-1:0][ACW-1:0] sl;
      for (genvar s = 0; s < SUBS; s++) begin : g_s
        assign sl[s] = g_slab[s].g_dot[e*4+g].acc;
      end
      always_ff @(posedge clk) begin
        p1 <= sl[sub];                                                     // finished sum of slab "sub"
        p2 <= (ACW+1)'(p1) + $signed((ACW+1)'(e_round));
        p3 <= p2 >>> {e_shift[4:3], 3'b000};
        p4 <= p3 >>> e_shift[2:0];
        p5 <= (&p4[ACW:17] || ~|p4[ACW:17]) ? p4[17:0] : {p4[ACW], {17{~p4[ACW]}}};
        p6 <= 19'(p5) + 19'($signed(bias_q[e*64 + g*16 +: 16]));
        p7 <= (&p6[18:15] || ~|p6[18:15]) ? p6[15:0] : {p6[18], {15{~p6[18]}}};
      end
      lstm_act #(.SIGMOID(g != 3), .UPSHIFT(g != 3 ? 0 : 1)) u_act (.clk, .z(p7), .y(act[g]));
    end

    logic signed [31:0] fc, ig, oh;
    logic signed [36:0] cs, cr;
    logic signed [15:0] cn, th, hn, od;
    logic               sat;
    logic [P_TC-P_GATE-1:0][15:0] o_dl;           // o waits for tanh(c')
    always_ff @(posedge clk) begin
      fc  <= $signed(act[1]) * $signed(c_old[e*16 +: 16]);                 // Q4.26
      ig  <= $signed(act[0]) * $signed(act[3]);                            // Q0.30
      cs  <= (37'(fc) <<< 4) + 37'(ig);                                    // Q4.30
      cn  <= (&cr[36:34] || ~|cr[36:34]) ? cr[34:19] : {cr[36], {15{~cr[36]}}};
      sat <= !(&cr[36:34] || ~|cr[36:34]);
      o_dl <= {o_dl[P_TC-P_GATE-2:0], act[2]};
      oh  <= od * th;                                                      // Q0.30
      hn  <= 16'((oh + 32'sd16384) >>> 15);
    end
    assign cr = cs + 37'sd262144;
    assign od = o_dl[P_TC-P_GATE-1];
    assign c_new[e*16 +: 16] = cn;
    assign c_sat[e]          = sat;
    lstm_act #(.SIGMOID(0), .UPSHIFT(2)) u_tanh_c (.clk, .z(cn), .y(th));
    assign h_wd[e*16 +: 16]  = hn;
  end

  assign h_we   = q_v[P_H];
  assign h_wa   = {e_stream, ~e_par, q_i[P_H]};
  assign grp_wb = h_we && (q_i[P_H] & GSW'(SUBS - 1)) == GSW'(SUBS - 1);

  // ------------------------------------------------------------------------------------------------ output buffers
  localparam int OPW = $clog2(GROUPS * ROWS / 4);
  localparam int OLN = EL / 4;                             // words per memory word
  logic [EL*16-1:0]    omem [2*GROUPS*SUBS];
  logic [EL*16-1:0]    om_q;
  logic                orb, o_en, o_go, o1_v, o1_last;
  logic [OPW-1:0]      orp, o1_p;
  logic [1:0][OPW:0]   ob_words;                           // words - 1
  logic [1:0][STW-1:0] ob_stream;
  logic [1:0]          ob_ovf;
  logic [STW-1:0]      o1_stream;
  logic                o1_ovf, orp_last;
  logic [GSW-1:0]      om_wi;

  assign om_wi    = q_i[P_H] - GSW'(topbase) * SUBS;
  assign o_en     = !out_valid || out_ready;
  assign o_go     = o_en && ofull[orb];
  assign orp_last = (OPW+1)'(orp) == ob_words[orb];

  always_ff @(posedge clk) begin
    if (h_we && e_top) omem[{owb, om_wi}] <= h_wd;
    if (o_en) om_q <= omem[{orb, GSW'(orp >> $clog2(OLN))}];
  end

  always_ff @(posedge clk) begin
    if (frame_done) begin
      ofull[owb]     <= 1'b1;
      ob_words[owb]  <= (OPW+1)'(lgroups) * (ROWS / 4) - 1'b1;
      ob_stream[owb] <= f_stream;
      ob_ovf[owb]    <= f_ovf;
      owb            <= ~owb;
    end
    if (o_en) begin
      o1_v       <= ofull[orb];
      o1_last    <= orp_last;
      o1_p       <= orp;
      o1_stream  <= ob_stream[orb];
      o1_ovf     <= ob_ovf[orb];
      out_valid  <= o1_v;
      out_last   <= o1_last;
      out_stream <= o1_stream;
      out_ovf    <= o1_ovf;
      out_data   <= 64'(om_q >> ((o1_p & OPW'(OLN - 1)) * 64));
    end
    if (o_go) begin
      orp <= orp + 1'b1;
      if (orp_last) begin
        orp        <= '0;
        orb        <= ~orb;
        ofull[orb] <= 1'b0;
      end
    end
    if (rst) begin
      ofull     <= '0;
      owb       <= 1'b0;
      orb       <= 1'b0;
      orp       <= '0;
      o1_v      <= 1'b0;
      out_valid <= 1'b0;
    end
  end
endmodule

// One dot product: weight memory, COLS multipliers, registered adder tree and accumulator.
// x belongs to the weight address that was on wa two clocks earlier. en marks a sum at the end of the tree, log2(COLS) + 1
// clocks after x; clr with it starts a new total.
module lstm_dot #(parameter int COLS = 8, WDEPTH = 4096, ACW = 44) (
  input  logic                      clk,
  input  logic [COLS*16-1:0]        x,
  input  logic [$clog2(WDEPTH)-1:0] wa,
  input  logic                      en,
  input  logic                      clr,
  input  logic [COLS/4-1:0]         wr_en,
  input  logic [$clog2(WDEPTH)-1:0] wr_a,
  input  logic [63:0]               wr_d,
  output logic [ACW-1:0]            acc
);
  localparam int LV = $clog2(COLS);
  logic [COLS*16-1:0] q, w;

  for (genvar h = 0; h < COLS / 4; h++) begin : g_mem
    logic [63:0] mem [WDEPTH];
    always_ff @(posedge clk) begin
      if (wr_en[h]) mem[wr_a] <= wr_d;
      q[h*64 +: 64] <= mem[wa];
    end
  end
  always_ff @(posedge clk) w <= q;

  // Products, then the adder tree; level l has COLS >> l sums of 32 + l bits
  for (genvar l = 0; l <= LV; l++) begin : g_lv
    logic signed [(COLS>>l)-1:0][31+l:0] s;
  end
  for (genvar i = 0; i < COLS; i++) begin : g_mul
    always_ff @(posedge clk) g_lv[0].s[i] <= $signed(w[i*16 +: 16]) * $signed(x[i*16 +: 16]);
  end
  for (genvar l = 1; l <= LV; l++) begin : g_add
    for (genvar i = 0; i < (COLS >> l); i++) begin : g_n
      always_ff @(posedge clk)
        g_lv[l].s[i] <= (32+l)'($signed(g_lv[l-1].s[2*i])) + (32+l)'($signed(g_lv[l-1].s[2*i+1]));
    end
  end

  always_ff @(posedge clk)
    if (en) acc <= (clr ? '0 : acc) + ACW'($signed(g_lv[LV].s[0]));
endmodule

// tanh or sigmoid of a 16-bit number, 6 clocks. u = |z| << UPSHIFT is Q3.13; tanh(u) comes from 512 segments of 1/64
// with linear interpolation. UPSHIFT = 1 for tanh of Q3.12, 2 for tanh of Q4.11 and 0 for sigmoid of Q3.12, which
// needs tanh(z/2).
module lstm_act #(parameter bit SIGMOID = 0, parameter int UPSHIFT = 1) (
  input  logic               clk,
  input  logic signed [15:0] z,
  output logic        [15:0] y
);
  logic [30:0] rom [512];
  initial begin
    `include "tanh_rom.vh"
  end

  logic signed [16:0] zx;
  logic [16:0] az;
  logic [18:0] mag;
  logic [15:0] u;
  logic [30:0] q;
  logic [6:0]  fr;
  logic [19:0] pr;
  logic [17:0] b3;
  logic [18:0] t4;
  logic signed [19:0] t5;
  logic signed [16:0] t6;
  logic [3:0]  neg;

  assign zx  = z;
  assign az  = z[15] ? -zx : zx;
  assign mag = 19'(az) << UPSHIFT;
  if (SIGMOID) assign t6 = 17'((t5 + 20'sd8) >>> 4);
  else         assign t6 = 17'((t5 + 20'sd4) >>> 3);

  always_ff @(posedge clk) begin
    neg <= {neg[2:0], z[15]};
    u   <= |mag[18:16] ? 16'hffff : mag[15:0];
    q   <= rom[u[15:7]];
    fr  <= u[6:0];
    b3  <= q[30:13];
    pr  <= q[12:0] * fr;
    t4  <= 19'(b3) + 19'((pr + 20'd64) >> 7);
    t5  <= (SIGMOID ? 20'sd262144 : 20'sd0) + (neg[3] ? -$signed(20'(t4)) : $signed(20'(t4)));
    y   <= t6 > 17'sd32767 ? 16'h7fff : t6[15:0];
  end
endmodule
