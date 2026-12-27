// Dual-Boresight Lost-in-Space Autonomous Spacecraft Star-Tracker Catalog Matcher.
//
// Simultaneously matches two redundant optical star-camera boresights' N_FEAT-feature
// observed angular-distance descriptors against on-chip Hipparcos/Tycho star-catalog
// BRAM sectors across N_SEC parallel celestial-sphere sector engines.
//
// Each sector engine stores CAT_DEPTH catalog entries (N_FEAT signed W-bit features
// per entry) in a private simple dual-port BRAM and evaluates both Camera A and
// Camera B dot-product correlations in parallel using N_FEAT signed WxW multipliers
// per camera. Groups of 4 products are pre-summed combinationally into 14-bit signed
// Stage-1 registers, reduced through a (LOG_FEAT-2)-stage pipelined exact-width signed
// binary adder tree, and fed into independent top-1 signed peak trackers (lowest
// catalog ID wins ties) for Camera A and Camera B.

module star_adder_tree #(
    parameter IN_W  = 14,
    parameter N_IN  = 16,
    parameter LOG_N = 4,
    parameter OUT_W = IN_W + LOG_N
) (
    input  wire                     clk,
    input  wire [N_IN*IN_W-1:0]     in_vec,
    output wire signed [OUT_W-1:0]  out_sum
);
    localparam HALF_N = N_IN / 2;
    localparam NEXT_W = IN_W + 1;

    reg [HALF_N*NEXT_W-1:0] stage_r;

    genvar i;
    generate
        for (i = 0; i < HALF_N; i = i + 1) begin : g_add
            wire signed [IN_W-1:0]   a      = in_vec[(2*i)*IN_W +: IN_W];
            wire signed [IN_W-1:0]   b      = in_vec[(2*i+1)*IN_W +: IN_W];
            wire signed [NEXT_W-1:0] sum_ab = $signed({a[IN_W-1], a}) + $signed({b[IN_W-1], b});

            always @(posedge clk) begin
                stage_r[i*NEXT_W +: NEXT_W] <= sum_ab;
            end
        end

        if (LOG_N == 1) begin : g_base
            assign out_sum = stage_r;
        end else begin : g_rec
            star_adder_tree #(
                .IN_W  (NEXT_W),
                .N_IN  (HALF_N),
                .LOG_N (LOG_N - 1),
                .OUT_W (OUT_W)
            ) u_next (
                .clk     (clk),
                .in_vec  (stage_r),
                .out_sum (out_sum)
            );
        end
    endgenerate
endmodule


module star_sec_engine #(
    parameter N_FEAT    = 64,
    parameter LOG_FEAT  = 6,
    parameter W         = 6,
    parameter CAT_DEPTH = 4096,
    parameter ADDR_W    = 12,
    parameter SCORE_W   = 2*W + LOG_FEAT
) (
    input  wire                        clk,
    input  wire                        wr_en,
    input  wire [ADDR_W-1:0]           wr_addr,
    input  wire [N_FEAT*W-1:0]         wr_data,
    input  wire [ADDR_W-1:0]           rd_addr,
    input  wire [N_FEAT*W-1:0]         camA_vec,
    input  wire [N_FEAT*W-1:0]         camB_vec,
    input  wire                        clear_best,
    input  wire                        valid_in,
    input  wire                        first_in,
    input  wire [ADDR_W-1:0]           id_in,
    output reg  signed [SCORE_W-1:0]   bestA_score,
    output reg  [ADDR_W-1:0]           bestA_id,
    output reg  signed [SCORE_W-1:0]   bestB_score,
    output reg  [ADDR_W-1:0]           bestB_id
);
    localparam CAT_W  = N_FEAT * W;
    localparam PROD_W = 2 * W;
    localparam PAIR_W = PROD_W + 1;
    localparam QUAD_W = PROD_W + 2;
    localparam N_QUAD = N_FEAT / 4;
    localparam signed [SCORE_W-1:0] MIN_SCORE = {1'b1, {(SCORE_W-1){1'b0}}};

    // Private simple dual-port BRAM (1 write port, 1 sync read port, no reset)
    reg [CAT_W-1:0] cat_mem [0:CAT_DEPTH-1];
    reg [CAT_W-1:0] cat_rd_data;

    always @(posedge clk) begin
        if (wr_en)
            cat_mem[wr_addr] <= wr_data;
        cat_rd_data <= cat_mem[rd_addr];
    end

    // Stage 1: Dual-boresight signed WxW multipliers with 4-way combinational
    // pre-summation prior to Stage-1 registration (N_QUAD registers per camera).
    reg [N_QUAD*QUAD_W-1:0] quadA_r;
    reg [N_QUAD*QUAD_W-1:0] quadB_r;

    genvar q;
    generate
        for (q = 0; q < N_QUAD; q = q + 1) begin : g_mul_quad
            wire signed [W-1:0]      c0 = cat_rd_data[(4*q+0)*W +: W];
            wire signed [W-1:0]      c1 = cat_rd_data[(4*q+1)*W +: W];
            wire signed [W-1:0]      c2 = cat_rd_data[(4*q+2)*W +: W];
            wire signed [W-1:0]      c3 = cat_rd_data[(4*q+3)*W +: W];

            // Camera A 4-way multiply and pre-sum
            wire signed [W-1:0]      a0     = camA_vec[(4*q+0)*W +: W];
            wire signed [W-1:0]      a1     = camA_vec[(4*q+1)*W +: W];
            wire signed [W-1:0]      a2     = camA_vec[(4*q+2)*W +: W];
            wire signed [W-1:0]      a3     = camA_vec[(4*q+3)*W +: W];

            wire signed [PROD_W-1:0] pA0    = c0 * a0;
            wire signed [PROD_W-1:0] pA1    = c1 * a1;
            wire signed [PROD_W-1:0] pA2    = c2 * a2;
            wire signed [PROD_W-1:0] pA3    = c3 * a3;

            wire signed [PAIR_W-1:0] sA01   = $signed({pA0[PROD_W-1], pA0}) + $signed({pA1[PROD_W-1], pA1});
            wire signed [PAIR_W-1:0] sA23   = $signed({pA2[PROD_W-1], pA2}) + $signed({pA3[PROD_W-1], pA3});
            wire signed [QUAD_W-1:0] quadA  = $signed({sA01[PAIR_W-1], sA01}) + $signed({sA23[PAIR_W-1], sA23});

            // Camera B 4-way multiply and pre-sum
            wire signed [W-1:0]      b0     = camB_vec[(4*q+0)*W +: W];
            wire signed [W-1:0]      b1     = camB_vec[(4*q+1)*W +: W];
            wire signed [W-1:0]      b2     = camB_vec[(4*q+2)*W +: W];
            wire signed [W-1:0]      b3     = camB_vec[(4*q+3)*W +: W];

            wire signed [PROD_W-1:0] pB0    = c0 * b0;
            wire signed [PROD_W-1:0] pB1    = c1 * b1;
            wire signed [PROD_W-1:0] pB2    = c2 * b2;
            wire signed [PROD_W-1:0] pB3    = c3 * b3;

            wire signed [PAIR_W-1:0] sB01   = $signed({pB0[PROD_W-1], pB0}) + $signed({pB1[PROD_W-1], pB1});
            wire signed [PAIR_W-1:0] sB23   = $signed({pB2[PROD_W-1], pB2}) + $signed({pB3[PROD_W-1], pB3});
            wire signed [QUAD_W-1:0] quadB  = $signed({sB01[PAIR_W-1], sB01}) + $signed({sB23[PAIR_W-1], sB23});

            always @(posedge clk) begin
                quadA_r[q*QUAD_W +: QUAD_W] <= quadA;
                quadB_r[q*QUAD_W +: QUAD_W] <= quadB;
            end
        end
    endgenerate

    // Stages 2 .. (LOG_FEAT-1): (LOG_FEAT-2)-stage pipelined exact-width signed adder trees
    wire signed [SCORE_W-1:0] scoreA_sum;
    wire signed [SCORE_W-1:0] scoreB_sum;

    generate
        if (LOG_FEAT == 2) begin : g_no_tree
            assign scoreA_sum = quadA_r;
            assign scoreB_sum = quadB_r;
        end else begin : g_tree
            star_adder_tree #(
                .IN_W  (QUAD_W),
                .N_IN  (N_QUAD),
                .LOG_N (LOG_FEAT - 2),
                .OUT_W (SCORE_W)
            ) u_treeA (
                .clk     (clk),
                .in_vec  (quadA_r),
                .out_sum (scoreA_sum)
            );

            star_adder_tree #(
                .IN_W  (QUAD_W),
                .N_IN  (N_QUAD),
                .LOG_N (LOG_FEAT - 2),
                .OUT_W (SCORE_W)
            ) u_treeB (
                .clk     (clk),
                .in_vec  (quadB_r),
                .out_sum (scoreB_sum)
            );
        end
    endgenerate

    // Independent top-1 signed score trackers (lowest catalog ID wins ties)
    wire scoreA_gt = ($signed(scoreA_sum) > $signed(bestA_score));
    wire updateA   = valid_in && (first_in || scoreA_gt);

    wire scoreB_gt = ($signed(scoreB_sum) > $signed(bestB_score));
    wire updateB   = valid_in && (first_in || scoreB_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            bestA_score <= MIN_SCORE;
            bestA_id    <= {ADDR_W{1'b0}};
        end else if (updateA) begin
            bestA_score <= scoreA_sum;
            bestA_id    <= id_in;
        end

        if (clear_best) begin
            bestB_score <= MIN_SCORE;
            bestB_id    <= {ADDR_W{1'b0}};
        end else if (updateB) begin
            bestB_score <= scoreB_sum;
            bestB_id    <= id_in;
        end
    end
endmodule


module star_tracker_match #(
    parameter N_SEC     = 448,
    parameter SEC_W     = $clog2(N_SEC),
    parameter N_FEAT    = 64,
    parameter LOG_FEAT  = $clog2(N_FEAT),
    parameter W         = 6,
    parameter CAT_DEPTH = 4096,
    parameter ADDR_W    = 12
) (
    input  wire                             clk,
    input  wire                             rst,

    // Star catalog BRAM loader
    input  wire                             cat_shift_en,
    input  wire [W-1:0]                     cat_feat_data,
    input  wire                             cat_commit,
    input  wire [SEC_W-1:0]                 cat_sec,
    input  wire [ADDR_W-1:0]                cat_addr,

    // Dual-boresight camera descriptor loader
    input  wire                             cam_we,
    input  wire                             cam_sel,
    input  wire [LOG_FEAT-1:0]              cam_feat,
    input  wire [W-1:0]                     cam_data,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_entries,
    output reg                              busy,
    output reg                              done,

    // 2-stage pipelined readout
    input  wire [SEC_W-1:0]                 rd_sec,
    input  wire                             rd_cam_sel,
    output reg  signed [2*W+LOG_FEAT-1:0]   rd_best_score,
    output reg  [ADDR_W-1:0]                rd_best_id
);
    localparam CAT_W    = N_FEAT * W;
    localparam SCORE_W  = 2 * W + LOG_FEAT;
    // Pipeline latency from rd_addr issue to score_sum ready at comparator:
    // 1 (BRAM sync read) + 1 (mul + 4-way pre-sum reg) + (LOG_FEAT - 2) (adder tree)
    localparam PIPE_LAT = LOG_FEAT;

    // -------------------------------------------------------------------------
    // Shared star catalog staging shift register (shifts feature 0 .. N_FEAT-1)
    // -------------------------------------------------------------------------
    reg [CAT_W-1:0] cat_staging;

    always @(posedge clk) begin
        if (rst)
            cat_staging <= {CAT_W{1'b0}};
        else if (cat_shift_en)
            cat_staging <= {cat_feat_data, cat_staging[CAT_W-1:W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast dual-boresight camera descriptor registers (Cam A & Cam B)
    // -------------------------------------------------------------------------
    reg [CAT_W-1:0] camA_vec;
    reg [CAT_W-1:0] camB_vec;

    genvar f;
    generate
        for (f = 0; f < N_FEAT; f = f + 1) begin : g_cam
            localparam [LOG_FEAT-1:0] FEAT_IDX = f;
            always @(posedge clk) begin
                if (rst) begin
                    camA_vec[f*W +: W] <= {W{1'b0}};
                    camB_vec[f*W +: W] <= {W{1'b0}};
                end else if (cam_we && (cam_feat == FEAT_IDX)) begin
                    if (!cam_sel)
                        camA_vec[f*W +: W] <= cam_data;
                    else
                        camB_vec[f*W +: W] <= cam_data;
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

    wire issue_valid = scan_active;
    wire issue_first = scan_active && scan_first;
    wire issue_last  = scan_active && (scan_rem == {{ADDR_W{1'b0}}, 1'b1});

    wire pipe_valid  = valid_pipe[PIPE_LAT-1];
    wire pipe_first  = first_pipe[PIPE_LAT-1];
    wire pipe_last   = last_pipe[PIPE_LAT-1];
    wire [ADDR_W-1:0] pipe_id = id_pipe[(PIPE_LAT-1)*ADDR_W +: ADDR_W];

    wire eng_clear   = rst || clear_best_r;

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
                if (n_entries == {(ADDR_W+1){1'b0}}) begin
                    scan_active  <= 1'b0;
                    scan_first   <= 1'b0;
                    scan_rem     <= {(ADDR_W+1){1'b0}};
                    empty_done_r <= 1'b1;
                end else begin
                    scan_active  <= 1'b1;
                    scan_first   <= 1'b1;
                    scan_rem     <= n_entries;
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
    // Parallel celestial-sphere sector matching engines
    // -------------------------------------------------------------------------
    wire [N_SEC*SCORE_W-1:0] all_bestA_score;
    wire [N_SEC*ADDR_W-1:0]  all_bestA_id;
    wire [N_SEC*SCORE_W-1:0] all_bestB_score;
    wire [N_SEC*ADDR_W-1:0]  all_bestB_id;

    genvar s;
    generate
        for (s = 0; s < N_SEC; s = s + 1) begin : g_sec
            localparam [SEC_W-1:0] SEC_IDX = s;
            wire sec_wr_en = cat_commit && (cat_sec == SEC_IDX);

            wire signed [SCORE_W-1:0] sec_bestA_score;
            wire [ADDR_W-1:0]         sec_bestA_id;
            wire signed [SCORE_W-1:0] sec_bestB_score;
            wire [ADDR_W-1:0]         sec_bestB_id;

            star_sec_engine #(
                .N_FEAT    (N_FEAT),
                .LOG_FEAT  (LOG_FEAT),
                .W         (W),
                .CAT_DEPTH (CAT_DEPTH),
                .ADDR_W    (ADDR_W),
                .SCORE_W   (SCORE_W)
            ) u_sec (
                .clk         (clk),
                .wr_en       (sec_wr_en),
                .wr_addr     (cat_addr),
                .wr_data     (cat_staging),
                .rd_addr     (scan_addr),
                .camA_vec    (camA_vec),
                .camB_vec    (camB_vec),
                .clear_best  (eng_clear),
                .valid_in    (pipe_valid),
                .first_in    (pipe_first),
                .id_in       (pipe_id),
                .bestA_score (sec_bestA_score),
                .bestA_id    (sec_bestA_id),
                .bestB_score (sec_bestB_score),
                .bestB_id    (sec_bestB_id)
            );

            assign all_bestA_score[s*SCORE_W +: SCORE_W] = sec_bestA_score;
            assign all_bestA_id[s*ADDR_W +: ADDR_W]      = sec_bestA_id;
            assign all_bestB_score[s*SCORE_W +: SCORE_W] = sec_bestB_score;
            assign all_bestB_id[s*ADDR_W +: ADDR_W]      = sec_bestB_id;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux (28 groups of 16 -> 28:1 + cam_sel mux)
    // -------------------------------------------------------------------------
    localparam GRP_BITS  = (SEC_W > 4) ? 4 : SEC_W;
    localparam GRP_SIZE  = (1 << GRP_BITS);
    localparam N_GRP     = (N_SEC + GRP_SIZE - 1) / GRP_SIZE;
    localparam TOTAL_PAD = N_GRP * GRP_SIZE;

    wire [TOTAL_PAD*SCORE_W-1:0] paddedA_score;
    wire [TOTAL_PAD*ADDR_W-1:0]  paddedA_id;
    wire [TOTAL_PAD*SCORE_W-1:0] paddedB_score;
    wire [TOTAL_PAD*ADDR_W-1:0]  paddedB_id;

    generate
        if (N_SEC < TOTAL_PAD) begin : g_sec_pad
            assign paddedA_score = {{(TOTAL_PAD-N_SEC)*SCORE_W{1'b0}}, all_bestA_score};
            assign paddedA_id    = {{(TOTAL_PAD-N_SEC)*ADDR_W{1'b0}},  all_bestA_id};
            assign paddedB_score = {{(TOTAL_PAD-N_SEC)*SCORE_W{1'b0}}, all_bestB_score};
            assign paddedB_id    = {{(TOTAL_PAD-N_SEC)*ADDR_W{1'b0}},  all_bestB_id};
        end else begin : g_sec_nopad
            assign paddedA_score = all_bestA_score;
            assign paddedA_id    = all_bestA_id;
            assign paddedB_score = all_bestB_score;
            assign paddedB_id    = all_bestB_id;
        end
    endgenerate

    reg [N_GRP*SCORE_W-1:0] grpA_score_r;
    reg [N_GRP*ADDR_W-1:0]  grpA_id_r;
    reg [N_GRP*SCORE_W-1:0] grpB_score_r;
    reg [N_GRP*ADDR_W-1:0]  grpB_id_r;
    reg                     rd_cam_sel_r;

    wire [GRP_BITS-1:0] rd_lo = rd_sec[GRP_BITS-1:0];

    always @(posedge clk) begin
        rd_cam_sel_r <= rd_cam_sel;
    end

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd1
            wire [GRP_SIZE*SCORE_W-1:0] gA_score_slice =
                paddedA_score[(g*GRP_SIZE)*SCORE_W +: GRP_SIZE*SCORE_W];
            wire [GRP_SIZE*ADDR_W-1:0] gA_id_slice =
                paddedA_id[(g*GRP_SIZE)*ADDR_W +: GRP_SIZE*ADDR_W];
            wire [GRP_SIZE*SCORE_W-1:0] gB_score_slice =
                paddedB_score[(g*GRP_SIZE)*SCORE_W +: GRP_SIZE*SCORE_W];
            wire [GRP_SIZE*ADDR_W-1:0] gB_id_slice =
                paddedB_id[(g*GRP_SIZE)*ADDR_W +: GRP_SIZE*ADDR_W];

            always @(posedge clk) begin
                grpA_score_r[g*SCORE_W +: SCORE_W] <= gA_score_slice[rd_lo*SCORE_W +: SCORE_W];
                grpA_id_r[g*ADDR_W +: ADDR_W]      <= gA_id_slice[rd_lo*ADDR_W +: ADDR_W];
                grpB_score_r[g*SCORE_W +: SCORE_W] <= gB_score_slice[rd_lo*SCORE_W +: SCORE_W];
                grpB_id_r[g*ADDR_W +: ADDR_W]      <= gB_id_slice[rd_lo*ADDR_W +: ADDR_W];
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                rd_best_score <= rd_cam_sel_r ? grpB_score_r[0 +: SCORE_W] : grpA_score_r[0 +: SCORE_W];
                rd_best_id    <= rd_cam_sel_r ? grpB_id_r[0 +: ADDR_W]     : grpA_id_r[0 +: ADDR_W];
            end
        end else begin : g_rd2_multi
            localparam HI_W      = SEC_W - GRP_BITS;
            localparam N_GRP_PAD = (1 << HI_W);

            reg [HI_W-1:0] rd_hi_r;
            wire [N_GRP_PAD*SCORE_W-1:0] grpA_score_pad;
            wire [N_GRP_PAD*ADDR_W-1:0]  grpA_id_pad;
            wire [N_GRP_PAD*SCORE_W-1:0] grpB_score_pad;
            wire [N_GRP_PAD*ADDR_W-1:0]  grpB_id_pad;

            if (N_GRP < N_GRP_PAD) begin : g_grp_pad
                assign grpA_score_pad = {{(N_GRP_PAD-N_GRP)*SCORE_W{1'b0}}, grpA_score_r};
                assign grpA_id_pad    = {{(N_GRP_PAD-N_GRP)*ADDR_W{1'b0}},  grpA_id_r};
                assign grpB_score_pad = {{(N_GRP_PAD-N_GRP)*SCORE_W{1'b0}}, grpB_score_r};
                assign grpB_id_pad    = {{(N_GRP_PAD-N_GRP)*ADDR_W{1'b0}},  grpB_id_r};
            end else begin : g_grp_nopad
                assign grpA_score_pad = grpA_score_r;
                assign grpA_id_pad    = grpA_id_r;
                assign grpB_score_pad = grpB_score_r;
                assign grpB_id_pad    = grpB_id_r;
            end

            wire [2*N_GRP_PAD*SCORE_W-1:0] both_score_pad = {grpB_score_pad, grpA_score_pad};
            wire [2*N_GRP_PAD*ADDR_W-1:0]  both_id_pad    = {grpB_id_pad,    grpA_id_pad};
            wire [HI_W:0]                  rd_stage2_idx  = {rd_cam_sel_r, rd_hi_r};

            always @(posedge clk) begin
                rd_hi_r       <= rd_sec[SEC_W-1:GRP_BITS];
                rd_best_score <= both_score_pad[rd_stage2_idx*SCORE_W +: SCORE_W];
                rd_best_id    <= both_id_pad[rd_stage2_idx*ADDR_W +: ADDR_W];
            end
        end
    endgenerate
endmodule
