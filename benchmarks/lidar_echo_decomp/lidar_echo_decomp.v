// Full-waveform airborne LiDAR Gaussian echo decomposition and dual-return
// canopy/ground classifier.
//
// Each laser-beam pipeline maintains two private synchronous 1W1R BRAMs:
//   1) wf_mem  (WF_DEPTH x N_BINS*WF_W bits): digitized full-waveform LiDAR
//      return windows (N_BINS signed WF_W-bit amplitude bins per laser pulse).
//   2) out_mem (WF_DEPTH x 16 bits): dual-return echo classification word
//      {echo1_id[3:0], echo2_id[3:0], echo1_score[SCORE_W-1:SCORE_W-8]}.
//
// During a scan, all N_BEAMS pipelines stream through n_pulses waveforms in
// lockstep against N_TPL broadcast N_BINS-bin Gaussian echo templates:
//   - Stage 1: waveform BRAM synchronous read (N_BINS signed WF_W-bit bins)
//   - Stage 2: N_TPL * N_BINS parallel signed WF_W x W matched-filter
//     multipliers with registered products
//   - Stage 3: N_TPL parallel balanced N_BINS-input signed adder trees with
//     registered matched-filter correlation scores (SCORE_W bits signed)
//   - Stage 4: single combinational N_TPL-way primary + secondary winner-take-
//     all tournament (primary tree -> mask out echo1_id -> secondary tree,
//     lowest template ID wins ties on both), registered into echo1/echo2 regs
//   - Stage 5: dual-echo output BRAM writeback and per-beam strongest-return
//     peak tracker (lowest pulse ID wins ties; handles all-negative scores)
//
// On readout, a 3-cycle aligned pipelined beam mux returns the requested
// beam's output BRAM word and strongest-return peak summary.

module lidar_adder_tree #(
    parameter IN_W  = 14,
    parameter N_IN  = 8,
    parameter LOG_N = 3,
    parameter OUT_W = IN_W + LOG_N
) (
    input  wire [N_IN*IN_W-1:0]    in_vec,
    output wire signed [OUT_W-1:0] out_sum
);
    localparam HALF_N = N_IN / 2;
    localparam NEXT_W = IN_W + 1;

    wire [HALF_N*NEXT_W-1:0] sum_vec;

    genvar i;
    generate
        for (i = 0; i < HALF_N; i = i + 1) begin : g_add
            wire signed [IN_W-1:0]   a      = in_vec[(2*i)*IN_W +: IN_W];
            wire signed [IN_W-1:0]   b      = in_vec[(2*i+1)*IN_W +: IN_W];
            wire signed [NEXT_W-1:0] sum_ab = $signed({a[IN_W-1], a}) + $signed({b[IN_W-1], b});
            assign sum_vec[i*NEXT_W +: NEXT_W] = sum_ab;
        end

        if (LOG_N == 1) begin : g_base
            assign out_sum = $signed(sum_vec);
        end else begin : g_rec
            lidar_adder_tree #(
                .IN_W  (NEXT_W),
                .N_IN  (HALF_N),
                .LOG_N (LOG_N - 1),
                .OUT_W (OUT_W)
            ) u_next (
                .in_vec  (sum_vec),
                .out_sum (out_sum)
            );
        end
    endgenerate
endmodule


module lidar_wta_tree #(
    parameter N_IN    = 16,
    parameter LOG_N   = 4,
    parameter SCORE_W = 17,
    parameter ID_W    = 4
) (
    input  wire [N_IN-1:0]           valid_vec,
    input  wire [N_IN*SCORE_W-1:0]   score_vec,
    input  wire [N_IN*ID_W-1:0]      id_vec,
    output wire                      best_valid,
    output wire signed [SCORE_W-1:0] best_score,
    output wire [ID_W-1:0]           best_id
);
    localparam HALF_N = N_IN / 2;

    wire [HALF_N-1:0]           next_valid;
    wire [HALF_N*SCORE_W-1:0]   next_score;
    wire [HALF_N*ID_W-1:0]      next_id;

    genvar i;
    generate
        for (i = 0; i < HALF_N; i = i + 1) begin : g_cmp
            wire                      l_v  = valid_vec[2*i];
            wire                      r_v  = valid_vec[2*i+1];
            wire signed [SCORE_W-1:0] l_s  = score_vec[(2*i)*SCORE_W +: SCORE_W];
            wire signed [SCORE_W-1:0] r_s  = score_vec[(2*i+1)*SCORE_W +: SCORE_W];
            wire [ID_W-1:0]           l_id = id_vec[(2*i)*ID_W +: ID_W];
            wire [ID_W-1:0]           r_id = id_vec[(2*i+1)*ID_W +: ID_W];

            // Leaf IDs are strictly increasing left-to-right, so strict ">"
            // guarantees lowest-ID tie-breaking across the entire tree.
            wire r_gt_l = ($signed(r_s) > $signed(l_s));
            wire take_r = r_v && (!l_v || r_gt_l);

            assign next_valid[i]                    = l_v || r_v;
            assign next_score[i*SCORE_W +: SCORE_W] = take_r ? r_s  : l_s;
            assign next_id[i*ID_W +: ID_W]          = take_r ? r_id : l_id;
        end

        if (LOG_N == 1) begin : g_base
            assign best_valid = next_valid[0];
            assign best_score = $signed(next_score);
            assign best_id    = next_id;
        end else begin : g_rec
            lidar_wta_tree #(
                .N_IN    (HALF_N),
                .LOG_N   (LOG_N - 1),
                .SCORE_W (SCORE_W),
                .ID_W    (ID_W)
            ) u_next (
                .valid_vec  (next_valid),
                .score_vec  (next_score),
                .id_vec     (next_id),
                .best_valid (best_valid),
                .best_score (best_score),
                .best_id    (best_id)
            );
        end
    endgenerate
endmodule


module lidar_beam_pipe #(
    parameter N_TPL    = 16,
    parameter TPL_W    = 4,
    parameter N_BINS   = 8,
    parameter BIN_W    = 3,
    parameter WF_W     = 8,
    parameter W        = 6,
    parameter WF_DEPTH = 16384,
    parameter ADDR_W   = 14,
    parameter SCORE_W  = WF_W + W + BIN_W
) (
    input  wire                         clk,

    // Waveform BRAM write & scan read
    input  wire                         wf_wr_en,
    input  wire [ADDR_W-1:0]            wf_wr_addr,
    input  wire [N_BINS*WF_W-1:0]       wf_wr_data,
    input  wire [ADDR_W-1:0]            wf_rd_addr,

    // Broadcast Gaussian echo template bank
    input  wire [N_TPL*N_BINS*W-1:0]    tpl_flat,

    // Pipeline control for Stage 5 commit & peak tracking
    input  wire                         clear_best,
    input  wire                         valid_in,
    input  wire                         first_in,
    input  wire [ADDR_W-1:0]            pulse_id_in,

    // Dual-echo output BRAM readout & strongest-return peak registers
    input  wire [ADDR_W-1:0]            out_rd_addr,
    output reg  [15:0]                  out_rd_data,
    output reg  signed [SCORE_W-1:0]    best_score,
    output reg  [ADDR_W-1:0]            best_pulse,
    output reg  [TPL_W-1:0]             best_echo1,
    output reg  [TPL_W-1:0]             best_echo2
);
    localparam WF_WORD_W = N_BINS * WF_W;
    localparam PROD_W    = WF_W + W;

    // -------------------------------------------------------------------------
    // Stage 1: Input waveform BRAM (WF_DEPTH x N_BINS*WF_W bits, 1W1R sync)
    // -------------------------------------------------------------------------
    reg [WF_WORD_W-1:0] wf_mem [0:WF_DEPTH-1];
    reg [WF_WORD_W-1:0] wf_rd_data;

    always @(posedge clk) begin
        if (wf_wr_en)
            wf_mem[wf_wr_addr] <= wf_wr_data;
        wf_rd_data <= wf_mem[wf_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 2: N_TPL * N_BINS parallel signed WF_W x W matched-filter mults
    // -------------------------------------------------------------------------
    reg [N_TPL*N_BINS*PROD_W-1:0] prod_r;

    genvar t, b;
    generate
        for (t = 0; t < N_TPL; t = t + 1) begin : g_tpl_mul
            for (b = 0; b < N_BINS; b = b + 1) begin : g_bin_mul
                wire signed [WF_W-1:0]   wf_bin  = wf_rd_data[b*WF_W +: WF_W];
                wire signed [W-1:0]      tpl_bin = tpl_flat[(t*N_BINS + b)*W +: W];
                wire signed [PROD_W-1:0] prod_w  = wf_bin * tpl_bin;

                always @(posedge clk) begin
                    prod_r[(t*N_BINS + b)*PROD_W +: PROD_W] <= prod_w;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 3: N_TPL parallel balanced N_BINS-input adder trees -> score_r
    // -------------------------------------------------------------------------
    reg [N_TPL*SCORE_W-1:0] score_r;

    generate
        for (t = 0; t < N_TPL; t = t + 1) begin : g_score
            wire signed [SCORE_W-1:0] tree_sum;

            lidar_adder_tree #(
                .IN_W  (PROD_W),
                .N_IN  (N_BINS),
                .LOG_N (BIN_W),
                .OUT_W (SCORE_W)
            ) u_tree (
                .in_vec  (prod_r[t*N_BINS*PROD_W +: N_BINS*PROD_W]),
                .out_sum (tree_sum)
            );

            always @(posedge clk) begin
                score_r[t*SCORE_W +: SCORE_W] <= tree_sum;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 4: Combinational primary + secondary echo winner-take-all
    // -------------------------------------------------------------------------
    wire [N_TPL*TPL_W-1:0] init_id_vec;

    generate
        for (t = 0; t < N_TPL; t = t + 1) begin : g_id_init
            localparam [TPL_W-1:0] TPL_IDX = t;
            assign init_id_vec[t*TPL_W +: TPL_W] = TPL_IDX;
        end
    endgenerate

    wire                      echo1_valid_w;
    wire signed [SCORE_W-1:0] echo1_score_w;
    wire [TPL_W-1:0]          echo1_id_w;

    lidar_wta_tree #(
        .N_IN    (N_TPL),
        .LOG_N   (TPL_W),
        .SCORE_W (SCORE_W),
        .ID_W    (TPL_W)
    ) u_wta_primary (
        .valid_vec  ({N_TPL{1'b1}}),
        .score_vec  (score_r),
        .id_vec     (init_id_vec),
        .best_valid (echo1_valid_w),
        .best_score (echo1_score_w),
        .best_id    (echo1_id_w)
    );

    wire [N_TPL-1:0] sec_valid_vec;

    generate
        for (t = 0; t < N_TPL; t = t + 1) begin : g_sec_mask
            localparam [TPL_W-1:0] TPL_IDX = t;
            assign sec_valid_vec[t] = (echo1_id_w != TPL_IDX);
        end
    endgenerate

    wire                      echo2_valid_w;
    wire signed [SCORE_W-1:0] echo2_score_w;
    wire [TPL_W-1:0]          echo2_id_w;

    lidar_wta_tree #(
        .N_IN    (N_TPL),
        .LOG_N   (TPL_W),
        .SCORE_W (SCORE_W),
        .ID_W    (TPL_W)
    ) u_wta_secondary (
        .valid_vec  (sec_valid_vec),
        .score_vec  (score_r),
        .id_vec     (init_id_vec),
        .best_valid (echo2_valid_w),
        .best_score (echo2_score_w),
        .best_id    (echo2_id_w)
    );

    reg [TPL_W-1:0]          echo1_id_r;
    reg [TPL_W-1:0]          echo2_id_r;
    reg signed [SCORE_W-1:0] echo1_score_r;

    always @(posedge clk) begin
        echo1_id_r    <= echo1_id_w;
        echo2_id_r    <= echo2_id_w;
        echo1_score_r <= echo1_score_w;
    end

    // -------------------------------------------------------------------------
    // Stage 5: Output dual-echo BRAM (WF_DEPTH x 16 bits) & peak tracker
    // -------------------------------------------------------------------------
    wire [3:0] echo1_id_4;
    wire [3:0] echo2_id_4;

    generate
        if (TPL_W >= 4) begin : g_id4_trunc
            assign echo1_id_4 = echo1_id_r[3:0];
            assign echo2_id_4 = echo2_id_r[3:0];
        end else begin : g_id4_ext
            assign echo1_id_4 = {{(4-TPL_W){1'b0}}, echo1_id_r};
            assign echo2_id_4 = {{(4-TPL_W){1'b0}}, echo2_id_r};
        end
    endgenerate

    wire [7:0]  echo1_amp_q = echo1_score_r[SCORE_W-1 : SCORE_W-8];
    wire [15:0] out_word_w  = {echo1_id_4, echo2_id_4, echo1_amp_q};

    reg [15:0] out_mem [0:WF_DEPTH-1];

    always @(posedge clk) begin
        if (valid_in)
            out_mem[pulse_id_in] <= out_word_w;
        out_rd_data <= out_mem[out_rd_addr];
    end

    wire score_gt    = ($signed(echo1_score_r) > $signed(best_score));
    wire update_best = valid_in && (first_in || score_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_score <= {SCORE_W{1'b0}};
            best_pulse <= {ADDR_W{1'b0}};
            best_echo1 <= {TPL_W{1'b0}};
            best_echo2 <= {TPL_W{1'b0}};
        end else if (update_best) begin
            best_score <= echo1_score_r;
            best_pulse <= pulse_id_in;
            best_echo1 <= echo1_id_r;
            best_echo2 <= echo2_id_r;
        end
    end
endmodule


module lidar_echo_decomp #(
    parameter N_BEAMS  = 64,
    parameter BEAM_W   = 6,
    parameter N_TPL    = 16,
    parameter TPL_W    = 4,
    parameter N_BINS   = 8,
    parameter BIN_W    = 3,
    parameter WF_W     = 8,
    parameter W        = 6,
    parameter WF_DEPTH = 16384,
    parameter ADDR_W   = 14
) (
    input  wire                             clk,
    input  wire                             rst,

    // Waveform shift-in/commit loader
    input  wire                             wf_shift_en,
    input  wire [WF_W-1:0]                  wf_bin_data,
    input  wire                             wf_commit,
    input  wire [BEAM_W-1:0]                wf_beam,
    input  wire [ADDR_W-1:0]                wf_addr,

    // Broadcast Gaussian echo template loader
    input  wire                             tpl_we,
    input  wire [TPL_W-1:0]                 tpl_idx,
    input  wire [BIN_W-1:0]                 tpl_bin,
    input  wire [W-1:0]                     tpl_val,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_pulses,
    output reg                              busy,
    output reg                              done,

    // 3-cycle aligned pipelined readout
    input  wire [BEAM_W-1:0]                rd_beam,
    input  wire [ADDR_W-1:0]                rd_addr,
    output reg  [15:0]                      rd_out_word,
    output reg  signed [WF_W+W+BIN_W-1:0]   rd_best_score,
    output reg  [ADDR_W-1:0]                rd_best_pulse,
    output reg  [TPL_W-1:0]                 rd_best_echo1,
    output reg  [TPL_W-1:0]                 rd_best_echo2
);
    localparam WF_WORD_W = N_BINS * WF_W;
    localparam SCORE_W   = WF_W + W + BIN_W;
    // Latency from wf_rd_addr issue to Stage 4 outputs valid for Stage 5 commit:
    // 1 (wf_mem sync read) + 1 (multiply reg) + 1 (adder tree reg) + 1 (WTA reg)
    localparam PIPE_LAT  = 4;
    localparam [ADDR_W:0] MAX_PULSES = WF_DEPTH;

    // -------------------------------------------------------------------------
    // Shared waveform staging shift register (shifts bin 0 .. N_BINS-1 in order)
    // -------------------------------------------------------------------------
    reg [WF_WORD_W-1:0] wf_staging;

    always @(posedge clk) begin
        if (rst)
            wf_staging <= {WF_WORD_W{1'b0}};
        else if (wf_shift_en)
            wf_staging <= {wf_bin_data, wf_staging[WF_WORD_W-1:WF_W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast Gaussian template bank (shared across all N_BEAMS pipelines)
    // -------------------------------------------------------------------------
    reg [N_TPL*N_BINS*W-1:0] tpl_flat;

    genvar gt, gb;
    generate
        for (gt = 0; gt < N_TPL; gt = gt + 1) begin : g_tpl_reg
            localparam [TPL_W-1:0] T_IDX = gt;
            for (gb = 0; gb < N_BINS; gb = gb + 1) begin : g_bin_reg
                localparam [BIN_W-1:0] B_IDX = gb;
                always @(posedge clk) begin
                    if (rst)
                        tpl_flat[(gt*N_BINS + gb)*W +: W] <= {W{1'b0}};
                    else if (tpl_we && (tpl_idx == T_IDX) && (tpl_bin == B_IDX))
                        tpl_flat[(gt*N_BINS + gb)*W +: W] <= tpl_val;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Shared scan controller and pipeline control delay line
    // -------------------------------------------------------------------------
    reg                         scan_active;
    reg                         scan_first;
    reg [ADDR_W-1:0]            scan_addr;
    reg [ADDR_W:0]              scan_rem;
    reg                         clear_best_r;
    reg                         empty_done_r;

    reg [PIPE_LAT-1:0]          valid_pipe;
    reg [PIPE_LAT-1:0]          first_pipe;
    reg [PIPE_LAT-1:0]          last_pipe;
    reg [PIPE_LAT*ADDR_W-1:0]   id_pipe;

    wire [ADDR_W:0] n_pulses_eff = (n_pulses > MAX_PULSES) ? MAX_PULSES : n_pulses;

    wire issue_valid = scan_active;
    wire issue_first = scan_active && scan_first;
    wire issue_last  = scan_active && (scan_rem == {{ADDR_W{1'b0}}, 1'b1});

    wire              pipe_valid = valid_pipe[PIPE_LAT-1];
    wire              pipe_first = first_pipe[PIPE_LAT-1];
    wire              pipe_last  = last_pipe[PIPE_LAT-1];
    wire [ADDR_W-1:0] pipe_id    = id_pipe[(PIPE_LAT-1)*ADDR_W +: ADDR_W];

    wire beam_clear = rst || clear_best_r;

    always @(posedge clk) begin
        if (rst) begin
            busy         <= 1'b0;
            done         <= 1'b0;
            scan_active  <= 1'b0;
            scan_first   <= 1'b0;
            scan_addr    <= {ADDR_W{1'b0}};
            scan_rem     <= {(ADDR_W+1){1'b0}};
            clear_best_r <= 1'b0;
            empty_done_r <= 1'b0;
            valid_pipe   <= {PIPE_LAT{1'b0}};
            first_pipe   <= {PIPE_LAT{1'b0}};
            last_pipe    <= {PIPE_LAT{1'b0}};
            id_pipe      <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            clear_best_r <= 1'b0;
            empty_done_r <= 1'b0;

            valid_pipe <= {valid_pipe[PIPE_LAT-2:0], issue_valid};
            first_pipe <= {first_pipe[PIPE_LAT-2:0], issue_first};
            last_pipe  <= {last_pipe[PIPE_LAT-2:0],  issue_last};
            id_pipe    <= {id_pipe[(PIPE_LAT-1)*ADDR_W-1:0], scan_addr};

            if (start && !busy) begin
                busy         <= 1'b1;
                done         <= 1'b0;
                clear_best_r <= 1'b1;
                scan_addr    <= {ADDR_W{1'b0}};
                if (n_pulses_eff == {(ADDR_W+1){1'b0}}) begin
                    scan_active  <= 1'b0;
                    scan_first   <= 1'b0;
                    scan_rem     <= {(ADDR_W+1){1'b0}};
                    empty_done_r <= 1'b1;
                end else begin
                    scan_active  <= 1'b1;
                    scan_first   <= 1'b1;
                    scan_rem     <= n_pulses_eff;
                end
            end else if (scan_active) begin
                scan_first <= 1'b0;
                if (scan_rem == {{ADDR_W{1'b0}}, 1'b1}) begin
                    scan_active <= 1'b0;
                    scan_rem    <= {(ADDR_W+1){1'b0}};
                end else begin
                    scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                    scan_rem  <= scan_rem  - {{ADDR_W{1'b0}}, 1'b1};
                end
            end

            if (pipe_last || empty_done_r) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Parallel laser-beam echo decomposition pipelines
    // -------------------------------------------------------------------------
    localparam GRP_BITS  = (BEAM_W > 3) ? 3 : BEAM_W;
    localparam GRP_SIZE  = (1 << GRP_BITS);
    localparam N_GRP     = (N_BEAMS + GRP_SIZE - 1) / GRP_SIZE;
    localparam PAD_BEAMS = N_GRP * GRP_SIZE;

    wire [PAD_BEAMS*16-1:0]      all_out_rd;
    wire [PAD_BEAMS*SCORE_W-1:0] all_best_score;
    wire [PAD_BEAMS*ADDR_W-1:0]  all_best_pulse;
    wire [PAD_BEAMS*TPL_W-1:0]   all_best_echo1;
    wire [PAD_BEAMS*TPL_W-1:0]   all_best_echo2;

    genvar bm;
    generate
        for (bm = 0; bm < N_BEAMS; bm = bm + 1) begin : g_beam
            localparam [BEAM_W-1:0] BEAM_IDX = bm;
            wire beam_wr_en = wf_commit && (wf_beam == BEAM_IDX);

            wire [15:0]               b_out_rd;
            wire signed [SCORE_W-1:0] b_best_score;
            wire [ADDR_W-1:0]         b_best_pulse;
            wire [TPL_W-1:0]          b_best_echo1;
            wire [TPL_W-1:0]          b_best_echo2;

            lidar_beam_pipe #(
                .N_TPL    (N_TPL),
                .TPL_W    (TPL_W),
                .N_BINS   (N_BINS),
                .BIN_W    (BIN_W),
                .WF_W     (WF_W),
                .W        (W),
                .WF_DEPTH (WF_DEPTH),
                .ADDR_W   (ADDR_W),
                .SCORE_W  (SCORE_W)
            ) u_beam (
                .clk         (clk),
                .wf_wr_en    (beam_wr_en),
                .wf_wr_addr  (wf_addr),
                .wf_wr_data  (wf_staging),
                .wf_rd_addr  (scan_addr),
                .tpl_flat    (tpl_flat),
                .clear_best  (beam_clear),
                .valid_in    (pipe_valid),
                .first_in    (pipe_first),
                .pulse_id_in (pipe_id),
                .out_rd_addr (rd_addr),
                .out_rd_data (b_out_rd),
                .best_score  (b_best_score),
                .best_pulse  (b_best_pulse),
                .best_echo1  (b_best_echo1),
                .best_echo2  (b_best_echo2)
            );

            assign all_out_rd[bm*16 +: 16]              = b_out_rd;
            assign all_best_score[bm*SCORE_W +: SCORE_W]= b_best_score;
            assign all_best_pulse[bm*ADDR_W +: ADDR_W]  = b_best_pulse;
            assign all_best_echo1[bm*TPL_W +: TPL_W]    = b_best_echo1;
            assign all_best_echo2[bm*TPL_W +: TPL_W]    = b_best_echo2;
        end

        if (PAD_BEAMS > N_BEAMS) begin : g_beam_pad
            localparam REM_B = PAD_BEAMS - N_BEAMS;
            assign all_out_rd[N_BEAMS*16 +: REM_B*16]               = {(REM_B*16){1'b0}};
            assign all_best_score[N_BEAMS*SCORE_W +: REM_B*SCORE_W] = {(REM_B*SCORE_W){1'b0}};
            assign all_best_pulse[N_BEAMS*ADDR_W +: REM_B*ADDR_W]   = {(REM_B*ADDR_W){1'b0}};
            assign all_best_echo1[N_BEAMS*TPL_W +: REM_B*TPL_W]     = {(REM_B*TPL_W){1'b0}};
            assign all_best_echo2[N_BEAMS*TPL_W +: REM_B*TPL_W]     = {(REM_B*TPL_W){1'b0}};
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3-cycle aligned pipelined readout mux
    //   Cycle 0->1: per-beam out_mem sync read; register rd_beam -> rd_beam_d1
    //   Cycle 1->2: GRP_SIZE:1 group muxes across N_GRP groups (8x 8:1 for 64)
    //   Cycle 2->3: final group mux -> registered outputs
    // -------------------------------------------------------------------------
    reg [BEAM_W-1:0] rd_beam_d1;

    always @(posedge clk) begin
        if (rst)
            rd_beam_d1 <= {BEAM_W{1'b0}};
        else
            rd_beam_d1 <= rd_beam;
    end

    wire [GRP_BITS-1:0] rd_lo_d1 = rd_beam_d1[GRP_BITS-1:0];

    reg [N_GRP*16-1:0]      grp_out_r;
    reg [N_GRP*SCORE_W-1:0] grp_score_r;
    reg [N_GRP*ADDR_W-1:0]  grp_pulse_r;
    reg [N_GRP*TPL_W-1:0]   grp_echo1_r;
    reg [N_GRP*TPL_W-1:0]   grp_echo2_r;

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd1
            wire [GRP_SIZE*16-1:0]      g_out_sl   = all_out_rd[(g*GRP_SIZE)*16 +: GRP_SIZE*16];
            wire [GRP_SIZE*SCORE_W-1:0] g_score_sl = all_best_score[(g*GRP_SIZE)*SCORE_W +: GRP_SIZE*SCORE_W];
            wire [GRP_SIZE*ADDR_W-1:0]  g_pulse_sl = all_best_pulse[(g*GRP_SIZE)*ADDR_W +: GRP_SIZE*ADDR_W];
            wire [GRP_SIZE*TPL_W-1:0]   g_echo1_sl = all_best_echo1[(g*GRP_SIZE)*TPL_W +: GRP_SIZE*TPL_W];
            wire [GRP_SIZE*TPL_W-1:0]   g_echo2_sl = all_best_echo2[(g*GRP_SIZE)*TPL_W +: GRP_SIZE*TPL_W];

            always @(posedge clk) begin
                grp_out_r[g*16 +: 16]              <= g_out_sl[rd_lo_d1*16 +: 16];
                grp_score_r[g*SCORE_W +: SCORE_W]  <= g_score_sl[rd_lo_d1*SCORE_W +: SCORE_W];
                grp_pulse_r[g*ADDR_W +: ADDR_W]    <= g_pulse_sl[rd_lo_d1*ADDR_W +: ADDR_W];
                grp_echo1_r[g*TPL_W +: TPL_W]      <= g_echo1_sl[rd_lo_d1*TPL_W +: TPL_W];
                grp_echo2_r[g*TPL_W +: TPL_W]      <= g_echo2_sl[rd_lo_d1*TPL_W +: TPL_W];
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                rd_out_word   <= grp_out_r[0 +: 16];
                rd_best_score <= $signed(grp_score_r[0 +: SCORE_W]);
                rd_best_pulse <= grp_pulse_r[0 +: ADDR_W];
                rd_best_echo1 <= grp_echo1_r[0 +: TPL_W];
                rd_best_echo2 <= grp_echo2_r[0 +: TPL_W];
            end
        end else begin : g_rd2_multi
            localparam HI_W  = BEAM_W - GRP_BITS;
            localparam HI_SZ = (1 << HI_W);

            wire [HI_SZ*16-1:0]      grp_out_pad;
            wire [HI_SZ*SCORE_W-1:0] grp_score_pad;
            wire [HI_SZ*ADDR_W-1:0]  grp_pulse_pad;
            wire [HI_SZ*TPL_W-1:0]   grp_echo1_pad;
            wire [HI_SZ*TPL_W-1:0]   grp_echo2_pad;

            assign grp_out_pad[0 +: N_GRP*16]           = grp_out_r;
            assign grp_score_pad[0 +: N_GRP*SCORE_W]    = grp_score_r;
            assign grp_pulse_pad[0 +: N_GRP*ADDR_W]     = grp_pulse_r;
            assign grp_echo1_pad[0 +: N_GRP*TPL_W]      = grp_echo1_r;
            assign grp_echo2_pad[0 +: N_GRP*TPL_W]      = grp_echo2_r;

            if (HI_SZ > N_GRP) begin : g_hi_pad
                localparam REM_G = HI_SZ - N_GRP;
                assign grp_out_pad[N_GRP*16 +: REM_G*16]               = {(REM_G*16){1'b0}};
                assign grp_score_pad[N_GRP*SCORE_W +: REM_G*SCORE_W]   = {(REM_G*SCORE_W){1'b0}};
                assign grp_pulse_pad[N_GRP*ADDR_W +: REM_G*ADDR_W]     = {(REM_G*ADDR_W){1'b0}};
                assign grp_echo1_pad[N_GRP*TPL_W +: REM_G*TPL_W]       = {(REM_G*TPL_W){1'b0}};
                assign grp_echo2_pad[N_GRP*TPL_W +: REM_G*TPL_W]       = {(REM_G*TPL_W){1'b0}};
            end

            reg [HI_W-1:0] rd_hi_d2;
            always @(posedge clk) begin
                rd_hi_d2      <= rd_beam_d1[BEAM_W-1:GRP_BITS];
                rd_out_word   <= grp_out_pad[rd_hi_d2*16 +: 16];
                rd_best_score <= $signed(grp_score_pad[rd_hi_d2*SCORE_W +: SCORE_W]);
                rd_best_pulse <= grp_pulse_pad[rd_hi_d2*ADDR_W +: ADDR_W];
                rd_best_echo1 <= grp_echo1_pad[rd_hi_d2*TPL_W +: TPL_W];
                rd_best_echo2 <= grp_echo2_pad[rd_hi_d2*TPL_W +: TPL_W];
            end
        end
    endgenerate
endmodule
