// Real-time neural spike sorter for a CH-electrode array. Interleaved 16-bit samples (channel 0..CH-1
// per frame) pass a nonlinear energy operator psi = x[n]^2 - x[n-1]x[n+1] with per-channel
// thresholds. A detection waits until the post-trigger samples have arrived, then the WL-sample
// waveform is read from the history RAM and compared (squared Euclidean distance) with T templates
// of that channel in parallel; the best match is reported if it is below a rejection limit.
module spike_sorter #(
    parameter CH = 64, parameter T = 64, parameter WL = 32, parameter PRE = 8, parameter HIST = 128
) (
    input  logic                  clk,
    input  logic                  rst,
    input  logic                  in_valid,
    input  logic signed [15:0]    in_sample,
    input  logic                  thr_we,          // threshold of channel cfg_ch
    input  logic                  tpl_we,          // template sample
    input  logic [$clog2(CH)-1:0] cfg_ch,
    input  logic [$clog2(T)-1:0]  cfg_tpl,
    input  logic [$clog2(WL)-1:0] cfg_idx,
    input  logic [31:0]           cfg_data,
    input  logic [39:0]           reject,          // report unit T-1 | unsorted flag above this distance
    output logic                  out_valid,
    output logic [$clog2(CH)-1:0] out_ch,
    output logic [$clog2(T)-1:0]  out_unit,
    output logic                  out_unsorted,
    output logic [39:0]           out_dist,
    output logic [31:0]           out_time,        // frame number of the energy peak trigger
    output logic                  overflow         // event lost (sticky)
);
    localparam int CB = $clog2(CH), TB = $clog2(T), WB = $clog2(WL), HB = $clog2(HIST);
    localparam int POST = WL - PRE;                // samples from the trigger to the window end

    // ---- frame / channel counters
    logic [CB-1:0] ch;
    logic [31:0]   frame;
    always_ff @(posedge clk)
        if (rst) begin ch <= '0; frame <= '0; end
        else if (in_valid) begin ch <= ch + 1'b1; if (&ch) frame <= frame + 1'b1; end

    // ---- history RAM and per-channel detector state
    logic signed [15:0] hist [0:CH*HIST-1];
    logic signed [15:0] hq;
    logic [HB+CB-1:0]   hra;
    always_ff @(posedge clk) begin
        if (in_valid) hist[{ch, frame[HB-1:0]}] <= in_sample;
        hq <= hist[hra];
    end
    logic [31:0] thr [0:CH-1];
    logic [31:0] past [0:CH-1];                    // {x[n-1], x[n-2]}
    logic [5:0]  wait_c [0:CH-1];                  // 0 idle, else frames until the window is complete
    logic [31:0] thr_q, past_q; logic [5:0] w_q;
    logic v1, v2, v3; logic [CB-1:0] c1, c2, c3; logic signed [15:0] s1; logic [31:0] f1, f2, f3;
    logic [31:0] thr2, thr3; logic [5:0] w2, w3;
    logic signed [31:0] m0, m1; logic signed [32:0] psi;
    logic [CB:0] init;                             // clears per-channel state after reset
    wire warm = (f1 >= 32'd2);
    logic warm2, warm3;
    always_ff @(posedge clk) begin
        if (thr_we) thr[cfg_ch] <= cfg_data;
        thr_q <= thr[ch]; past_q <= past[ch]; w_q <= wait_c[ch];
        v1 <= in_valid & ~rst; c1 <= ch; s1 <= in_sample; f1 <= frame;
        if (v1) past[c1] <= {s1, past_q[31:16]};
        // energy of the middle sample x[n-1]
        m0 <= $signed(past_q[31:16]) * $signed(past_q[31:16]);
        m1 <= $signed(past_q[15:0]) * s1;
        v2 <= v1 & ~rst; c2 <= c1; f2 <= f1; thr2 <= thr_q; w2 <= w_q; warm2 <= warm;
        psi <= m0 - m1;
        v3 <= v2 & ~rst; c3 <= c2; f3 <= f2; thr3 <= thr2; w3 <= w2; warm3 <= warm2;
    end
    wire hit = v3 & warm3 & (w3 == 0) & (psi > $signed({1'b0, thr3}));
    wire fire = v3 & (w3 == 6'd1);                 // window complete with the current sample
    always_ff @(posedge clk) begin
        if (rst) init <= '0; else if (!init[CB]) init <= init + 1'b1;
        if (!init[CB]) wait_c[init[CB-1:0]] <= '0;
        else if (v3) wait_c[c3] <= hit ? 6'(POST - 1) : (w3 != 0) ? w3 - 1'b1 : 6'd0;
    end

    // ---- event queue: at most one outstanding event per channel, so CH entries suffice
    logic [CB+32-1:0] evq [0:CH-1];
    logic [CB+32-1:0] ev;
    logic [CB:0] ewp, erp;
    logic        ev_v, ev_take;
    wire         full = (ewp - erp) == CH;
    always_ff @(posedge clk) begin
        if (fire) evq[ewp[CB-1:0]] <= {c3, f3};
        if (rst) begin ewp <= '0; erp <= '0; ev_v <= 1'b0; overflow <= 1'b0; end
        else begin
            if (fire) begin if (full) overflow <= 1'b1; else ewp <= ewp + 1'b1; end
            if (ev_take) ev_v <= 1'b0;
            if ((!ev_v || ev_take) && ewp != erp) begin ev_v <= 1'b1; erp <= erp + 1'b1; end
        end
        if (!ev_v || ev_take) ev <= evq[erp[CB-1:0]];
    end

    // ---- matcher: stream WL history samples past all distance units
    logic [WB:0]   k;                              // sample counter, WL = idle
    logic [CB-1:0] mch; logic [31:0] mf;
    wire  [HB-1:0] h0 = mf[HB-1:0] - HB'(WL - 1);
    assign hra = {mch, HB'(h0 + HB'(k[WB-1:0]))};
    assign ev_take = ev_v & k[WB];
    logic d1, d2, d3, l1, l2, l3, l4, z1, z2, z3;
    always_ff @(posedge clk) begin
        if (rst) k <= {1'b1, {WB{1'b0}}};
        else if (ev_take) begin k <= '0; {mch, mf} <= ev; end
        else if (!k[WB]) k <= k + 1'b1;
        d1 <= ~k[WB] & ~rst; z1 <= (k == 0); l1 <= (k == WL - 1);
        d2 <= d1 & ~rst; z2 <= z1; l2 <= l1;
        d3 <= d2 & ~rst; z3 <= z2; l3 <= l2;
        l4 <= d3 & l3 & ~rst;
    end
    logic [T*40-1:0] dist_bus;
    for (genvar t = 0; t < T; t++) begin : du
        logic signed [15:0] tm [0:CH*WL-1];
        logic signed [15:0] tq;
        logic signed [16:0] df;
        logic [33:0] sq;
        logic [39:0] acc;
        always_ff @(posedge clk) begin
            if (tpl_we && cfg_tpl == t) tm[{cfg_ch, cfg_idx}] <= cfg_data[15:0];
            tq <= tm[{mch, k[WB-1:0]}];
            df <= hq - tq;
            sq <= df * df;
            if (d3) acc <= (z3 ? 40'd0 : acc) + {6'd0, sq};
        end
        assign dist_bus[40*t +: 40] = acc;
    end

    // ---- pipelined minimum tree (lowest index wins ties)
    logic [T*40-1:0] lv [0:TB];
    logic [T*TB-1:0] ix [0:TB];
    logic [TB:0] mv;

    assign lv[0] = dist_bus;
    assign mv[0] = l4;
    for (genvar t = 0; t < T; t++) begin : ixi assign ix[0][TB*t +: TB] = t; end
    for (genvar l = 0; l < TB; l++) begin : mt
        localparam int N = T >> (l + 1);
        logic [T*40-1:0] nd; logic [T*TB-1:0] ni; logic nv;
        always_ff @(posedge clk) nv <= mv[l] & ~rst;
        for (genvar i = 0; i < N; i++) begin : cmp
            wire [39:0] x = lv[l][80*i +: 40], y = lv[l][80*i+40 +: 40];
            wire yl = y < x;
            always_ff @(posedge clk) begin
                nd[40*i +: 40] <= yl ? y : x;
                ni[TB*i +: TB] <= yl ? ix[l][TB*(2*i+1) +: TB] : ix[l][TB*2*i +: TB];
            end
        end
        assign nd[T*40-1:N*40] = '0; assign ni[T*TB-1:N*TB] = '0;
        assign lv[l+1] = nd; assign ix[l+1] = ni; assign mv[l+1] = nv;
    end
    // event tags follow the result through the pipeline (shorter than one match)
    logic [CB-1:0] mch_a, mch_b, mch_c, mch_d; logic [31:0] mf_a, mf_b, mf_c, mf_d;
    logic [CB+31:0] tag;
    always_ff @(posedge clk) begin
        if (l4) tag <= {mch_d, mf_d};
        out_valid <= mv[TB] & ~rst;
        out_dist <= lv[TB][39:0]; out_unit <= ix[TB][TB-1:0];
        out_unsorted <= lv[TB][39:0] > reject;
        {out_ch, out_time} <= {tag[CB+31:32], tag[31:0] - 32'(POST)};
    end
    always_ff @(posedge clk) begin
        mch_a <= mch; mch_b <= mch_a; mch_c <= mch_b; mch_d <= mch_c;
        mf_a <= mf; mf_b <= mf_a; mf_c <= mf_b; mf_d <= mf_c;
    end
endmodule
