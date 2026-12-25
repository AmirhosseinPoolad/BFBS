// Ocean Acoustic Tomography (OAT) Green's function cross-correlation and
// travel-time sound-speed inversion array.
//
// Matches a broadcast N_TAPS-tap hydrophone acoustic arrival waveform against
// on-chip BRAM ocean-profile Green's function templates across N_RAY parallel
// acoustic ray-path engines. Each engine evaluates N_TAPS parallel signed WxW
// multipliers, combines adjacent product pairs before Stage-1 registration to
// halve product flip-flops, reduces the N_TAPS/2 pair sums through a
// (LOG_TAPS-1)-stage pipelined exact-width signed binary adder tree, and tracks
// the peak signed correlation and best sound-speed profile ID per ray path.

module oat_adder_tree #(
    parameter IN_W  = 13,
    parameter N_IN  = 32,
    parameter LOG_N = 5,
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
            oat_adder_tree #(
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


module oat_ray_engine #(
    parameter N_TAPS     = 64,
    parameter LOG_TAPS   = 6,
    parameter W          = 6,
    parameter PROF_DEPTH = 4096,
    parameter ADDR_W     = 12,
    parameter CORR_W     = 2*W + LOG_TAPS
) (
    input  wire                        clk,
    input  wire                        wr_en,
    input  wire [ADDR_W-1:0]           wr_addr,
    input  wire [N_TAPS*W-1:0]         wr_data,
    input  wire [ADDR_W-1:0]           rd_addr,
    input  wire [N_TAPS*W-1:0]         hyd_vec,
    input  wire                        clear_best,
    input  wire                        valid_in,
    input  wire                        first_in,
    input  wire [ADDR_W-1:0]           prof_in,
    output reg  signed [CORR_W-1:0]    best_corr,
    output reg  [ADDR_W-1:0]           best_prof
);
    localparam PROF_W = N_TAPS * W;
    localparam PROD_W = 2 * W;
    localparam PAIR_W = PROD_W + 1;
    localparam N_PAIR = N_TAPS / 2;
    localparam signed [CORR_W-1:0] MIN_CORR = {1'b1, {(CORR_W-1){1'b0}}};

    // Private simple dual-port BRAM (1 write port, 1 sync read port, no reset)
    reg [PROF_W-1:0] gf_mem [0:PROF_DEPTH-1];
    reg [PROF_W-1:0] gf_rd_data;

    always @(posedge clk) begin
        if (wr_en)
            gf_mem[wr_addr] <= wr_data;
        gf_rd_data <= gf_mem[rd_addr];
    end

    // Stage 1: N_TAPS signed WxW multipliers with combinational adjacent-pair
    // summation prior to registration (N_PAIR registers of PAIR_W bits).
    reg [N_PAIR*PAIR_W-1:0] pair_r;

    genvar k;
    generate
        for (k = 0; k < N_PAIR; k = k + 1) begin : g_mul_pair
            wire signed [W-1:0]      h0    = hyd_vec[(2*k)*W +: W];
            wire signed [W-1:0]      g0    = gf_rd_data[(2*k)*W +: W];
            wire signed [PROD_W-1:0] prod0 = h0 * g0;

            wire signed [W-1:0]      h1    = hyd_vec[(2*k+1)*W +: W];
            wire signed [W-1:0]      g1    = gf_rd_data[(2*k+1)*W +: W];
            wire signed [PROD_W-1:0] prod1 = h1 * g1;

            wire signed [PAIR_W-1:0] pair_sum =
                $signed({prod0[PROD_W-1], prod0}) + $signed({prod1[PROD_W-1], prod1});

            always @(posedge clk) begin
                pair_r[k*PAIR_W +: PAIR_W] <= pair_sum;
            end
        end
    endgenerate

    // Stages 2 .. LOG_TAPS: (LOG_TAPS-1)-stage pipelined exact-width signed adder tree
    wire signed [CORR_W-1:0] corr_sum;

    generate
        if (LOG_TAPS == 1) begin : g_no_tree
            assign corr_sum = pair_r;
        end else begin : g_tree
            oat_adder_tree #(
                .IN_W  (PAIR_W),
                .N_IN  (N_PAIR),
                .LOG_N (LOG_TAPS - 1),
                .OUT_W (CORR_W)
            ) u_tree (
                .clk     (clk),
                .in_vec  (pair_r),
                .out_sum (corr_sum)
            );
        end
    endgenerate

    // Top-1 signed peak-correlation tracker (lowest profile ID wins ties)
    wire corr_gt     = ($signed(corr_sum) > $signed(best_corr));
    wire update_best = valid_in && (first_in || corr_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_corr <= MIN_CORR;
            best_prof <= {ADDR_W{1'b0}};
        end else if (update_best) begin
            best_corr <= corr_sum;
            best_prof <= prof_in;
        end
    end
endmodule


module ocean_acoust_tomo #(
    parameter N_RAY      = 448,
    parameter RAY_W      = $clog2(N_RAY),
    parameter N_TAPS     = 64,
    parameter LOG_TAPS   = 6,
    parameter W          = 6,
    parameter PROF_DEPTH = 4096,
    parameter ADDR_W     = 12
) (
    input  wire                             clk,
    input  wire                             rst,

    // Green's function BRAM loader
    input  wire                             gf_shift_en,
    input  wire [W-1:0]                     gf_tap_data,
    input  wire                             gf_commit,
    input  wire [RAY_W-1:0]                 gf_ray,
    input  wire [ADDR_W-1:0]                gf_addr,

    // Hydrophone arrival waveform loader
    input  wire                             hyd_we,
    input  wire [LOG_TAPS-1:0]              hyd_tap,
    input  wire [W-1:0]                     hyd_data,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_prof,
    output reg                              busy,
    output reg                              done,

    // 2-stage pipelined readout
    input  wire [RAY_W-1:0]                 rd_ray,
    output reg  signed [2*W+LOG_TAPS-1:0]   rd_best_corr,
    output reg  [ADDR_W-1:0]                rd_best_prof
);
    localparam PROF_W   = N_TAPS * W;
    localparam CORR_W   = 2 * W + LOG_TAPS;
    // Pipeline latency from rd_addr issue to corr_sum ready at comparator:
    // 1 (BRAM sync read) + 1 (mul + pair-add reg) + (LOG_TAPS - 1) (adder tree)
    localparam PIPE_LAT = 1 + LOG_TAPS;

    // -------------------------------------------------------------------------
    // Shared Green's function staging shift register (shifts tap 0 .. N_TAPS-1)
    // -------------------------------------------------------------------------
    reg [PROF_W-1:0] gf_staging;

    always @(posedge clk) begin
        if (rst)
            gf_staging <= {PROF_W{1'b0}};
        else if (gf_shift_en)
            gf_staging <= {gf_tap_data, gf_staging[PROF_W-1:W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast hydrophone arrival waveform register
    // -------------------------------------------------------------------------
    reg [PROF_W-1:0] hyd_vec;

    genvar t;
    generate
        for (t = 0; t < N_TAPS; t = t + 1) begin : g_hyd
            localparam [LOG_TAPS-1:0] TAP_IDX = t;
            always @(posedge clk) begin
                if (rst)
                    hyd_vec[t*W +: W] <= {W{1'b0}};
                else if (hyd_we && (hyd_tap == TAP_IDX))
                    hyd_vec[t*W +: W] <= hyd_data;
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
    reg [PIPE_LAT*ADDR_W-1:0]   prof_pipe;

    wire issue_valid = scan_active;
    wire issue_first = scan_active && scan_first;
    wire issue_last  = scan_active && (scan_rem == {{ADDR_W{1'b0}}, 1'b1});

    wire pipe_valid  = valid_pipe[PIPE_LAT-1];
    wire pipe_first  = first_pipe[PIPE_LAT-1];
    wire pipe_last   = last_pipe[PIPE_LAT-1];
    wire [ADDR_W-1:0] pipe_prof = prof_pipe[(PIPE_LAT-1)*ADDR_W +: ADDR_W];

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
            prof_pipe    <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            clear_best_r <= 1'b0;
            empty_done_r <= 1'b0;

            valid_pipe <= {valid_pipe[PIPE_LAT-2:0], issue_valid};
            first_pipe <= {first_pipe[PIPE_LAT-2:0], issue_first};
            last_pipe  <= {last_pipe[PIPE_LAT-2:0],  issue_last};
            prof_pipe  <= {prof_pipe[(PIPE_LAT-1)*ADDR_W-1:0], scan_addr};

            if (start && !busy) begin
                busy         <= 1'b1;
                done         <= 1'b0;
                clear_best_r <= 1'b1;
                scan_addr    <= {ADDR_W{1'b0}};
                if (n_prof == {(ADDR_W+1){1'b0}}) begin
                    scan_active  <= 1'b0;
                    scan_first   <= 1'b0;
                    scan_rem     <= {(ADDR_W+1){1'b0}};
                    empty_done_r <= 1'b1;
                end else begin
                    scan_active  <= 1'b1;
                    scan_first   <= 1'b1;
                    scan_rem     <= n_prof;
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
    // Parallel acoustic ray-path inversion engines
    // -------------------------------------------------------------------------
    wire [N_RAY*CORR_W-1:0] all_best_corr;
    wire [N_RAY*ADDR_W-1:0] all_best_prof;

    genvar r;
    generate
        for (r = 0; r < N_RAY; r = r + 1) begin : g_ray
            localparam [RAY_W-1:0] RAY_IDX = r;
            wire ray_wr_en = gf_commit && (gf_ray == RAY_IDX);
            wire signed [CORR_W-1:0] ray_best_corr;
            wire [ADDR_W-1:0]        ray_best_prof;

            oat_ray_engine #(
                .N_TAPS     (N_TAPS),
                .LOG_TAPS   (LOG_TAPS),
                .W          (W),
                .PROF_DEPTH (PROF_DEPTH),
                .ADDR_W     (ADDR_W),
                .CORR_W     (CORR_W)
            ) u_ray (
                .clk        (clk),
                .wr_en      (ray_wr_en),
                .wr_addr    (gf_addr),
                .wr_data    (gf_staging),
                .rd_addr    (scan_addr),
                .hyd_vec    (hyd_vec),
                .clear_best (eng_clear),
                .valid_in   (pipe_valid),
                .first_in   (pipe_first),
                .prof_in    (pipe_prof),
                .best_corr  (ray_best_corr),
                .best_prof  (ray_best_prof)
            );

            assign all_best_corr[r*CORR_W +: CORR_W] = ray_best_corr;
            assign all_best_prof[r*ADDR_W +: ADDR_W] = ray_best_prof;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux (28 groups of 16 -> 28:1 mux for N_RAY=448)
    // -------------------------------------------------------------------------
    localparam GRP_BITS  = (RAY_W > 4) ? 4 : RAY_W;
    localparam GRP_SIZE  = (1 << GRP_BITS);
    localparam N_GRP     = (N_RAY + GRP_SIZE - 1) / GRP_SIZE;
    localparam TOTAL_PAD = N_GRP * GRP_SIZE;

    wire [TOTAL_PAD*CORR_W-1:0] padded_corr;
    wire [TOTAL_PAD*ADDR_W-1:0] padded_prof;

    generate
        if (N_RAY < TOTAL_PAD) begin : g_ray_pad
            assign padded_corr = {{(TOTAL_PAD-N_RAY)*CORR_W{1'b0}}, all_best_corr};
            assign padded_prof = {{(TOTAL_PAD-N_RAY)*ADDR_W{1'b0}}, all_best_prof};
        end else begin : g_ray_nopad
            assign padded_corr = all_best_corr;
            assign padded_prof = all_best_prof;
        end
    endgenerate

    reg [N_GRP*CORR_W-1:0] grp_corr_r;
    reg [N_GRP*ADDR_W-1:0] grp_prof_r;

    wire [GRP_BITS-1:0] rd_lo = rd_ray[GRP_BITS-1:0];

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd1
            wire [GRP_SIZE*CORR_W-1:0] g_corr_slice =
                padded_corr[(g*GRP_SIZE)*CORR_W +: GRP_SIZE*CORR_W];
            wire [GRP_SIZE*ADDR_W-1:0] g_prof_slice =
                padded_prof[(g*GRP_SIZE)*ADDR_W +: GRP_SIZE*ADDR_W];

            always @(posedge clk) begin
                grp_corr_r[g*CORR_W +: CORR_W] <= g_corr_slice[rd_lo*CORR_W +: CORR_W];
                grp_prof_r[g*ADDR_W +: ADDR_W] <= g_prof_slice[rd_lo*ADDR_W +: ADDR_W];
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                rd_best_corr <= grp_corr_r[0 +: CORR_W];
                rd_best_prof <= grp_prof_r[0 +: ADDR_W];
            end
        end else begin : g_rd2_multi
            localparam HI_W      = RAY_W - GRP_BITS;
            localparam N_GRP_PAD = (1 << HI_W);

            reg [HI_W-1:0] rd_hi_r;
            wire [N_GRP_PAD*CORR_W-1:0] grp_corr_pad;
            wire [N_GRP_PAD*ADDR_W-1:0] grp_prof_pad;

            if (N_GRP < N_GRP_PAD) begin : g_grp_pad
                assign grp_corr_pad = {{(N_GRP_PAD-N_GRP)*CORR_W{1'b0}}, grp_corr_r};
                assign grp_prof_pad = {{(N_GRP_PAD-N_GRP)*ADDR_W{1'b0}}, grp_prof_r};
            end else begin : g_grp_nopad
                assign grp_corr_pad = grp_corr_r;
                assign grp_prof_pad = grp_prof_r;
            end

            always @(posedge clk) begin
                rd_hi_r      <= rd_ray[RAY_W-1:GRP_BITS];
                rd_best_corr <= grp_corr_pad[rd_hi_r*CORR_W +: CORR_W];
                rd_best_prof <= grp_prof_pad[rd_hi_r*ADDR_W +: ADDR_W];
            end
        end
    endgenerate
endmodule
