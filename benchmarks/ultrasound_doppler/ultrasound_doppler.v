// Color-flow pulsed-wave Doppler ultrasound Kasai lag-1 complex autocorrelation
// velocity and clutter-filter engine.
//
// Processes N_GATES parallel range gates, each maintaining an N_ENS-pulse
// complex (I, Q) shift-register ensemble buffer. Programmable broadcast
// N_ENS-tap wall-filter coefficients wf_c[0..N_ENS-1] suppress stationary
// tissue clutter (32 signed 8x8 multipliers per gate), while a first-order MTI
// high-pass clutter canceller feeds a 4-pair Kasai lag-1 complex
// autocorrelator (16 signed 8x8 multipliers per gate) for flow velocity phase
// (R1_re, R1_im) and flow direction estimation.
//
// Default configuration: 128 gates x 48 signed 8x8 multipliers = 6,144 mults.
// Pipeline latency from pulse_tick (or iq_we & iq_shift) to outputs: 8 + GATE_W.

module ultrasound_doppler #(
    parameter N_GATES = 128,
    parameter GATE_W  = 7,
    parameter N_ENS   = 16,
    parameter LOG_ENS = 4,
    parameter W       = 8
) (
    input  wire                clk,
    input  wire                rst,

    // Narrow acquisition ingress: load staging sample for one range gate, or
    // shift directly into that gate's ensemble when iq_shift is also asserted.
    input  wire                iq_we,
    input  wire                iq_shift,
    input  wire [GATE_W-1:0]   iq_gate,
    input  wire signed [W-1:0] iq_i,
    input  wire signed [W-1:0] iq_q,

    // Simultaneous pulse repetition interval (PRI) shift across all N_GATES.
    input  wire                pulse_tick,

    // Broadcast programmable wall-filter coefficients and clutter power threshold.
    input  wire                cfg_we,
    input  wire [LOG_ENS-1:0]  cfg_idx,
    input  wire signed [W-1:0] cfg_coeff,
    input  wire                thresh_we,
    input  wire [19:0]         thresh_val,

    // Pipelined narrow readout interface (latency = GATE_W cycles from rd_gate/rd_word).
    // rd_word: 2'd0 = wf_i, 2'd1 = wf_q, 2'd2 = r1_re, 2'd3 = r1_im.
    input  wire [GATE_W-1:0]   rd_gate,
    input  wire [1:0]          rd_word,
    output wire                out_valid,
    output wire signed [19:0]  rd_data,
    output wire                rd_flow_detect,
    output wire                rd_flow_dir,

    // Global flow summary across all range gates.
    output wire                any_flow,
    output wire [GATE_W:0]     flow_gate_cnt
);

    localparam N_LAG      = 4;
    localparam N_MTI      = N_LAG + 1;
    localparam PROD_W     = 2 * W;
    localparam PIPE_STG   = 8;
    localparam TOTAL_LAT  = PIPE_STG + GATE_W;
    localparam TREE_NODES = (2 * N_GATES) - 1;
    localparam CNT_W      = GATE_W + 1;

    // -------------------------------------------------------------------------
    // Broadcast configuration registers: wf_c[0..N_ENS-1] and pwr_thresh
    // -------------------------------------------------------------------------
    wire [N_ENS*W-1:0] wf_c_flat;
    reg  [19:0]        pwr_thresh;

    always @(posedge clk) begin
        if (rst) begin
            pwr_thresh <= 20'd0;
        end else if (thresh_we) begin
            pwr_thresh <= thresh_val;
        end
    end

    genvar k;
    generate
        for (k = 0; k < N_ENS; k = k + 1) begin : gen_cfg
            localparam [LOG_ENS-1:0] K_ID = k;
            reg signed [W-1:0] wf_c_r;

            always @(posedge clk) begin
                if (rst) begin
                    wf_c_r <= {W{1'b0}};
                end else if (cfg_we && (cfg_idx == K_ID)) begin
                    wf_c_r <= cfg_coeff;
                end
            end

            assign wf_c_flat[k*W +: W] = wf_c_r;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipeline valid shift register (tracks pulse_tick or single-gate iq_shift)
    // -------------------------------------------------------------------------
    reg [TOTAL_LAT:0] valid_pipe;
    wire              sample_event = pulse_tick | (iq_we & iq_shift);

    always @(posedge clk) begin
        if (rst) begin
            valid_pipe <= {(TOTAL_LAT + 1){1'b0}};
        end else begin
            valid_pipe <= {valid_pipe[TOTAL_LAT-1:0], sample_event};
        end
    end

    assign out_valid = valid_pipe[TOTAL_LAT];

    // -------------------------------------------------------------------------
    // Flat binary-tree buses feeding readout and global reduction trees
    // -------------------------------------------------------------------------
    wire [TREE_NODES*22-1:0]    rd_node_flat;
    wire [TREE_NODES*CNT_W-1:0] cnt_node_flat;
    wire [TREE_NODES-1:0]       any_node;

    // -------------------------------------------------------------------------
    // N_GATES parallel range-gate Doppler processing pipelines
    // -------------------------------------------------------------------------
    genvar g, t, m, j, p;
    generate
        for (g = 0; g < N_GATES; g = g + 1) begin : gen_gate
            localparam [GATE_W-1:0] G_ID = g;

            wire gate_sel   = iq_we & (iq_gate == G_ID);
            wire gate_shift = pulse_tick | (gate_sel & iq_shift);

            // Stage 0a: Ingress staging registers
            reg signed [W-1:0] stg_i;
            reg signed [W-1:0] stg_q;

            always @(posedge clk) begin
                if (rst) begin
                    stg_i <= {W{1'b0}};
                    stg_q <= {W{1'b0}};
                end else if (gate_sel && !iq_shift) begin
                    stg_i <= iq_i;
                    stg_q <= iq_q;
                end
            end

            // Stage 0b: N_ENS-pulse shift-register complex ensemble buffer
            // Tap 0 holds the newest pulse, tap N_ENS-1 holds the oldest pulse.
            wire [N_ENS*W-1:0] ens_i_flat;
            wire [N_ENS*W-1:0] ens_q_flat;

            for (t = 0; t < N_ENS; t = t + 1) begin : gen_ens
                reg signed [W-1:0] ei_r;
                reg signed [W-1:0] eq_r;

                if (t == 0) begin : gen_tap0
                    always @(posedge clk) begin
                        if (rst) begin
                            ei_r <= {W{1'b0}};
                            eq_r <= {W{1'b0}};
                        end else if (pulse_tick) begin
                            ei_r <= stg_i;
                            eq_r <= stg_q;
                        end else if (gate_sel && iq_shift) begin
                            ei_r <= iq_i;
                            eq_r <= iq_q;
                        end
                    end
                end else begin : gen_tapn
                    wire signed [W-1:0] prev_i = $signed(ens_i_flat[(t-1)*W +: W]);
                    wire signed [W-1:0] prev_q = $signed(ens_q_flat[(t-1)*W +: W]);

                    always @(posedge clk) begin
                        if (rst) begin
                            ei_r <= {W{1'b0}};
                            eq_r <= {W{1'b0}};
                        end else if (gate_shift) begin
                            ei_r <= prev_i;
                            eq_r <= prev_q;
                        end
                    end
                end

                assign ens_i_flat[t*W +: W] = ei_r;
                assign ens_q_flat[t*W +: W] = eq_r;
            end

            // -----------------------------------------------------------------
            // Stage 1:
            //   - 32 signed 8x8 wall-filter multipliers (16 I + 16 Q)
            //   - 5 first-order MTI clutter-canceller differences:
            //       dI[m] = (ens_i[m] - ens_i[m+1]) >>> 1
            //       dQ[m] = (ens_q[m] - ens_q[m+1]) >>> 1
            // -----------------------------------------------------------------
            wire [N_ENS*PROD_W-1:0] wf_pi_flat;
            wire [N_ENS*PROD_W-1:0] wf_pq_flat;

            for (t = 0; t < N_ENS; t = t + 1) begin : gen_wf_mul
                wire signed [W-1:0]      tap_i  = $signed(ens_i_flat[t*W +: W]);
                wire signed [W-1:0]      tap_q  = $signed(ens_q_flat[t*W +: W]);
                wire signed [W-1:0]      coeff  = $signed(wf_c_flat[t*W +: W]);
                reg  signed [PROD_W-1:0] prod_i;
                reg  signed [PROD_W-1:0] prod_q;

                always @(posedge clk) begin
                    prod_i <= tap_i * coeff;
                    prod_q <= tap_q * coeff;
                end

                assign wf_pi_flat[t*PROD_W +: PROD_W] = prod_i;
                assign wf_pq_flat[t*PROD_W +: PROD_W] = prod_q;
            end

            wire [N_MTI*W-1:0] mti_i_flat;
            wire [N_MTI*W-1:0] mti_q_flat;

            for (m = 0; m < N_MTI; m = m + 1) begin : gen_mti
                wire signed [W-1:0] cur_i  = $signed(ens_i_flat[m*W +: W]);
                wire signed [W-1:0] old_i  = $signed(ens_i_flat[(m+1)*W +: W]);
                wire signed [W-1:0] cur_q  = $signed(ens_q_flat[m*W +: W]);
                wire signed [W-1:0] old_q  = $signed(ens_q_flat[(m+1)*W +: W]);
                wire signed [W:0]   cur_ix = cur_i;
                wire signed [W:0]   old_ix = old_i;
                wire signed [W:0]   cur_qx = cur_q;
                wire signed [W:0]   old_qx = old_q;
                wire signed [W:0]   diff_i = cur_ix - old_ix;
                wire signed [W:0]   diff_q = cur_qx - old_qx;
                reg  signed [W-1:0] di_r;
                reg  signed [W-1:0] dq_r;

                always @(posedge clk) begin
                    di_r <= $signed(diff_i[W:1]);
                    dq_r <= $signed(diff_q[W:1]);
                end

                assign mti_i_flat[m*W +: W] = di_r;
                assign mti_q_flat[m*W +: W] = dq_r;
            end

            // -----------------------------------------------------------------
            // Stage 2:
            //   - Wall-filter adder tree level 1 (16 -> 8, 17-bit signed)
            //   - 16 signed 8x8 Kasai lag-1 autocorrelation multipliers:
            //       pair p correlates newer mti[p] with conj(mti[p+1])
            // -----------------------------------------------------------------
            wire [8*17-1:0] wf_s1_i_flat;
            wire [8*17-1:0] wf_s1_q_flat;

            for (j = 0; j < 8; j = j + 1) begin : gen_wf_s1
                wire signed [15:0] ai  = $signed(wf_pi_flat[(2*j)*16 +: 16]);
                wire signed [15:0] bi  = $signed(wf_pi_flat[(2*j+1)*16 +: 16]);
                wire signed [15:0] aq  = $signed(wf_pq_flat[(2*j)*16 +: 16]);
                wire signed [15:0] bq  = $signed(wf_pq_flat[(2*j+1)*16 +: 16]);
                wire signed [16:0] aix = ai;
                wire signed [16:0] bix = bi;
                wire signed [16:0] aqx = aq;
                wire signed [16:0] bqx = bq;
                reg  signed [16:0] si_r;
                reg  signed [16:0] sq_r;

                always @(posedge clk) begin
                    si_r <= aix + bix;
                    sq_r <= aqx + bqx;
                end

                assign wf_s1_i_flat[j*17 +: 17] = si_r;
                assign wf_s1_q_flat[j*17 +: 17] = sq_r;
            end

            wire [N_LAG*PROD_W-1:0] k_ii_flat;
            wire [N_LAG*PROD_W-1:0] k_qq_flat;
            wire [N_LAG*PROD_W-1:0] k_qi_flat;
            wire [N_LAG*PROD_W-1:0] k_iq_flat;

            for (p = 0; p < N_LAG; p = p + 1) begin : gen_kasai_mul
                wire signed [W-1:0]      i_new = $signed(mti_i_flat[p*W +: W]);
                wire signed [W-1:0]      q_new = $signed(mti_q_flat[p*W +: W]);
                wire signed [W-1:0]      i_old = $signed(mti_i_flat[(p+1)*W +: W]);
                wire signed [W-1:0]      q_old = $signed(mti_q_flat[(p+1)*W +: W]);
                reg  signed [PROD_W-1:0] ii_r;
                reg  signed [PROD_W-1:0] qq_r;
                reg  signed [PROD_W-1:0] qi_r;
                reg  signed [PROD_W-1:0] iq_r;

                always @(posedge clk) begin
                    ii_r <= i_new * i_old;
                    qq_r <= q_new * q_old;
                    qi_r <= q_new * i_old;
                    iq_r <= i_new * q_old;
                end

                assign k_ii_flat[p*PROD_W +: PROD_W] = ii_r;
                assign k_qq_flat[p*PROD_W +: PROD_W] = qq_r;
                assign k_qi_flat[p*PROD_W +: PROD_W] = qi_r;
                assign k_iq_flat[p*PROD_W +: PROD_W] = iq_r;
            end

            // -----------------------------------------------------------------
            // Stage 3:
            //   - Wall-filter adder tree level 2 (8 -> 4, 18-bit signed)
            //   - Kasai complex pair combine (Re = ii + qq, Im = qi - iq, 17-bit)
            // -----------------------------------------------------------------
            wire [4*18-1:0] wf_s2_i_flat;
            wire [4*18-1:0] wf_s2_q_flat;

            for (j = 0; j < 4; j = j + 1) begin : gen_wf_s2
                wire signed [16:0] ai  = $signed(wf_s1_i_flat[(2*j)*17 +: 17]);
                wire signed [16:0] bi  = $signed(wf_s1_i_flat[(2*j+1)*17 +: 17]);
                wire signed [16:0] aq  = $signed(wf_s1_q_flat[(2*j)*17 +: 17]);
                wire signed [16:0] bq  = $signed(wf_s1_q_flat[(2*j+1)*17 +: 17]);
                wire signed [17:0] aix = ai;
                wire signed [17:0] bix = bi;
                wire signed [17:0] aqx = aq;
                wire signed [17:0] bqx = bq;
                reg  signed [17:0] si_r;
                reg  signed [17:0] sq_r;

                always @(posedge clk) begin
                    si_r <= aix + bix;
                    sq_r <= aqx + bqx;
                end

                assign wf_s2_i_flat[j*18 +: 18] = si_r;
                assign wf_s2_q_flat[j*18 +: 18] = sq_r;
            end

            wire [N_LAG*17-1:0] k_re0_flat;
            wire [N_LAG*17-1:0] k_im0_flat;

            for (p = 0; p < N_LAG; p = p + 1) begin : gen_kasai_pair
                wire signed [15:0] ii  = $signed(k_ii_flat[p*16 +: 16]);
                wire signed [15:0] qq  = $signed(k_qq_flat[p*16 +: 16]);
                wire signed [15:0] qi  = $signed(k_qi_flat[p*16 +: 16]);
                wire signed [15:0] iq  = $signed(k_iq_flat[p*16 +: 16]);
                wire signed [16:0] iix = ii;
                wire signed [16:0] qqx = qq;
                wire signed [16:0] qix = qi;
                wire signed [16:0] iqx = iq;
                reg  signed [16:0] re_r;
                reg  signed [16:0] im_r;

                always @(posedge clk) begin
                    re_r <= iix + qqx;
                    im_r <= qix - iqx;
                end

                assign k_re0_flat[p*17 +: 17] = re_r;
                assign k_im0_flat[p*17 +: 17] = im_r;
            end

            // -----------------------------------------------------------------
            // Stage 4:
            //   - Wall-filter adder tree level 3 (4 -> 2, 19-bit signed)
            //   - Kasai adder tree level 1 (4 -> 2, 18-bit signed)
            // -----------------------------------------------------------------
            wire [2*19-1:0] wf_s3_i_flat;
            wire [2*19-1:0] wf_s3_q_flat;
            wire [2*18-1:0] k_re1_flat;
            wire [2*18-1:0] k_im1_flat;

            for (j = 0; j < 2; j = j + 1) begin : gen_s4
                wire signed [17:0] ai  = $signed(wf_s2_i_flat[(2*j)*18 +: 18]);
                wire signed [17:0] bi  = $signed(wf_s2_i_flat[(2*j+1)*18 +: 18]);
                wire signed [17:0] aq  = $signed(wf_s2_q_flat[(2*j)*18 +: 18]);
                wire signed [17:0] bq  = $signed(wf_s2_q_flat[(2*j+1)*18 +: 18]);
                wire signed [18:0] aix = ai;
                wire signed [18:0] bix = bi;
                wire signed [18:0] aqx = aq;
                wire signed [18:0] bqx = bq;
                reg  signed [18:0] si_r;
                reg  signed [18:0] sq_r;

                wire signed [16:0] ar  = $signed(k_re0_flat[(2*j)*17 +: 17]);
                wire signed [16:0] br  = $signed(k_re0_flat[(2*j+1)*17 +: 17]);
                wire signed [16:0] am  = $signed(k_im0_flat[(2*j)*17 +: 17]);
                wire signed [16:0] bm  = $signed(k_im0_flat[(2*j+1)*17 +: 17]);
                wire signed [17:0] arx = ar;
                wire signed [17:0] brx = br;
                wire signed [17:0] amx = am;
                wire signed [17:0] bmx = bm;
                reg  signed [17:0] sr_r;
                reg  signed [17:0] sm_r;

                always @(posedge clk) begin
                    si_r <= aix + bix;
                    sq_r <= aqx + bqx;
                    sr_r <= arx + brx;
                    sm_r <= amx + bmx;
                end

                assign wf_s3_i_flat[j*19 +: 19] = si_r;
                assign wf_s3_q_flat[j*19 +: 19] = sq_r;
                assign k_re1_flat[j*18 +: 18]   = sr_r;
                assign k_im1_flat[j*18 +: 18]   = sm_r;
            end

            // -----------------------------------------------------------------
            // Stage 5: Final wall-filter and Kasai lag-1 sums
            // -----------------------------------------------------------------
            wire signed [18:0] wf_i_a  = $signed(wf_s3_i_flat[0*19 +: 19]);
            wire signed [18:0] wf_i_b  = $signed(wf_s3_i_flat[1*19 +: 19]);
            wire signed [18:0] wf_q_a  = $signed(wf_s3_q_flat[0*19 +: 19]);
            wire signed [18:0] wf_q_b  = $signed(wf_s3_q_flat[1*19 +: 19]);
            wire signed [19:0] wf_i_ax = wf_i_a;
            wire signed [19:0] wf_i_bx = wf_i_b;
            wire signed [19:0] wf_q_ax = wf_q_a;
            wire signed [19:0] wf_q_bx = wf_q_b;

            wire signed [17:0] kr_a    = $signed(k_re1_flat[0*18 +: 18]);
            wire signed [17:0] kr_b    = $signed(k_re1_flat[1*18 +: 18]);
            wire signed [17:0] km_a    = $signed(k_im1_flat[0*18 +: 18]);
            wire signed [17:0] km_b    = $signed(k_im1_flat[1*18 +: 18]);
            wire signed [18:0] kr_ax   = kr_a;
            wire signed [18:0] kr_bx   = kr_b;
            wire signed [18:0] km_ax   = km_a;
            wire signed [18:0] km_bx   = km_b;

            reg signed [19:0] wf_i_s5;
            reg signed [19:0] wf_q_s5;
            reg signed [18:0] r1_re_s5;
            reg signed [18:0] r1_im_s5;

            always @(posedge clk) begin
                wf_i_s5  <= wf_i_ax + wf_i_bx;
                wf_q_s5  <= wf_q_ax + wf_q_bx;
                r1_re_s5 <= kr_ax + kr_bx;
                r1_im_s5 <= km_ax + km_bx;
            end

            // -----------------------------------------------------------------
            // Stage 6: Wall-filter component magnitudes |wf_i|, |wf_q|
            // -----------------------------------------------------------------
            wire [19:0] abs_i_next = wf_i_s5[19] ? (~wf_i_s5 + 20'd1) : wf_i_s5;
            wire [19:0] abs_q_next = wf_q_s5[19] ? (~wf_q_s5 + 20'd1) : wf_q_s5;

            reg [19:0]        abs_i_s6;
            reg [19:0]        abs_q_s6;
            reg signed [19:0] wf_i_s6;
            reg signed [19:0] wf_q_s6;
            reg signed [18:0] r1_re_s6;
            reg signed [18:0] r1_im_s6;

            always @(posedge clk) begin
                abs_i_s6 <= abs_i_next;
                abs_q_s6 <= abs_q_next;
                wf_i_s6  <= wf_i_s5;
                wf_q_s6  <= wf_q_s5;
                r1_re_s6 <= r1_re_s5;
                r1_im_s6 <= r1_im_s5;
            end

            // -----------------------------------------------------------------
            // Stage 7: L1 clutter-filtered power |wf_i| + |wf_q| & flow sign
            // -----------------------------------------------------------------
            reg [20:0]        wf_pwr_s7;
            reg               r1_im_pos_s7;
            reg signed [19:0] wf_i_s7;
            reg signed [19:0] wf_q_s7;
            reg signed [18:0] r1_re_s7;
            reg signed [18:0] r1_im_s7;

            always @(posedge clk) begin
                wf_pwr_s7    <= {1'b0, abs_i_s6} + {1'b0, abs_q_s6};
                r1_im_pos_s7 <= (~r1_im_s6[18]) & (|r1_im_s6);
                wf_i_s7      <= wf_i_s6;
                wf_q_s7      <= wf_q_s6;
                r1_re_s7     <= r1_re_s6;
                r1_im_s7     <= r1_im_s6;
            end

            // -----------------------------------------------------------------
            // Stage 8: Threshold detection and aligned per-gate output bundle
            // -----------------------------------------------------------------
            reg               flow_det_s8;
            reg               flow_dir_s8;
            reg signed [19:0] wf_i_s8;
            reg signed [19:0] wf_q_s8;
            reg signed [18:0] r1_re_s8;
            reg signed [18:0] r1_im_s8;

            always @(posedge clk) begin
                flow_det_s8 <= (wf_pwr_s7 >= {1'b0, pwr_thresh});
                flow_dir_s8 <= r1_im_pos_s7;
                wf_i_s8     <= wf_i_s7;
                wf_q_s8     <= wf_q_s7;
                r1_re_s8    <= r1_re_s7;
                r1_im_s8    <= r1_im_s7;
            end

            // Leaf word selection (4:1 mux on broadcast rd_word[1:0])
            wire [19:0] r1_re_ext = {r1_re_s8[18], r1_re_s8};
            wire [19:0] r1_im_ext = {r1_im_s8[18], r1_im_s8};
            reg  [19:0] sel_word;

            always @(*) begin
                case (rd_word)
                    2'd0:    sel_word = wf_i_s8;
                    2'd1:    sel_word = wf_q_s8;
                    2'd2:    sel_word = r1_re_ext;
                    default: sel_word = r1_im_ext;
                endcase
            end

            assign rd_node_flat[g*22 +: 22]       = {flow_det_s8, flow_dir_s8, sel_word};
            assign cnt_node_flat[g*CNT_W +: CNT_W] = {{GATE_W{1'b0}}, flow_det_s8};
            assign any_node[g]                    = flow_det_s8;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipelined binary readout mux tree, flow_gate_cnt tree, and any_flow tree
    // (GATE_W stages; latency = GATE_W cycles)
    // -------------------------------------------------------------------------
    wire [(GATE_W+1)*GATE_W-1:0] rd_gate_pipe_flat;
    assign rd_gate_pipe_flat[0 +: GATE_W] = rd_gate;

    genvar lv, n;
    generate
        for (lv = 1; lv <= GATE_W; lv = lv + 1) begin : gen_tree_lv
            localparam OFF_PREV = (2 * N_GATES) - ((2 * N_GATES) >> (lv - 1));
            localparam OFF_CURR = (2 * N_GATES) - ((2 * N_GATES) >> lv);
            localparam N_CURR   = N_GATES >> lv;

            wire [GATE_W-1:0] rg_prev = rd_gate_pipe_flat[(lv-1)*GATE_W +: GATE_W];
            wire              sel_bit = rg_prev[0];

            // Advance remaining rd_gate select bits to next pipeline stage
            if (lv < GATE_W) begin : gen_rg_pipe
                reg [GATE_W-1:0] rg_r;
                always @(posedge clk) begin
                    rg_r <= {1'b0, rg_prev[GATE_W-1:1]};
                end
                assign rd_gate_pipe_flat[lv*GATE_W +: GATE_W] = rg_r;
            end else begin : gen_rg_end
                assign rd_gate_pipe_flat[lv*GATE_W +: GATE_W] = {GATE_W{1'b0}};
            end

            for (n = 0; n < N_CURR; n = n + 1) begin : gen_tree_node
                reg [21:0] rd_r;
                reg [lv:0] cnt_r;
                reg        any_r;

                wire [21:0]    rd_lo  = rd_node_flat[(OFF_PREV + 2*n)*22 +: 22];
                wire [21:0]    rd_hi  = rd_node_flat[(OFF_PREV + 2*n + 1)*22 +: 22];
                wire [CNT_W-1:0] cnt_lo_full = cnt_node_flat[(OFF_PREV + 2*n)*CNT_W +: CNT_W];
                wire [CNT_W-1:0] cnt_hi_full = cnt_node_flat[(OFF_PREV + 2*n + 1)*CNT_W +: CNT_W];
                wire [lv-1:0]  c_lo   = cnt_lo_full[lv-1:0];
                wire [lv-1:0]  c_hi   = cnt_hi_full[lv-1:0];

                always @(posedge clk) begin
                    rd_r  <= sel_bit ? rd_hi : rd_lo;
                    cnt_r <= {1'b0, c_lo} + {1'b0, c_hi};
                    any_r <= any_node[OFF_PREV + 2*n] | any_node[OFF_PREV + 2*n + 1];
                end

                assign rd_node_flat[(OFF_CURR + n)*22 +: 22] = rd_r;
                assign any_node[OFF_CURR + n]                = any_r;

                if (lv == GATE_W) begin : gen_cnt_root
                    assign cnt_node_flat[(OFF_CURR + n)*CNT_W +: CNT_W] = cnt_r;
                end else begin : gen_cnt_mid
                    assign cnt_node_flat[(OFF_CURR + n)*CNT_W +: CNT_W] = {{(GATE_W - lv){1'b0}}, cnt_r};
                end
            end
        end
    endgenerate

    wire [21:0] rd_root = rd_node_flat[(TREE_NODES - 1)*22 +: 22];

    assign rd_data        = $signed(rd_root[19:0]);
    assign rd_flow_dir    = rd_root[20];
    assign rd_flow_detect = rd_root[21];
    assign flow_gate_cnt  = cnt_node_flat[(TREE_NODES - 1)*CNT_W +: CNT_W];
    assign any_flow       = any_node[TREE_NODES - 1];

endmodule
