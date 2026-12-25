// Cryo-EM 2D single-particle micrograph to 3D reference-projection
// cross-correlation orientation matcher.
//
// Each angular-sector engine holds a private BRAM library of precomputed
// contrast-normalized 2D reference projections (N_PIX signed W-bit pixels).
// During a scan, all N_ANG engines stream through LIB_DEPTH projections in
// lockstep, computing exact signed dot-product cross-correlations against the
// broadcast query particle patch via N_PIX parallel signed multipliers and a
// fully pipelined LOG_PIX-stage binary adder tree, tracking the maximum-score
// orientation ID and signed correlation per sector.

module cryo_adder_tree #(
    parameter IN_W  = 16,
    parameter N_IN  = 64,
    parameter LOG_N = 6,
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
            cryo_adder_tree #(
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


module cryo_ang_engine #(
    parameter N_PIX     = 64,
    parameter LOG_PIX   = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 32768,
    parameter ADDR_W    = 15,
    parameter CORR_W    = 2*W + LOG_PIX
) (
    input  wire                        clk,
    input  wire                        wr_en,
    input  wire [ADDR_W-1:0]           wr_addr,
    input  wire [N_PIX*W-1:0]          wr_data,
    input  wire [ADDR_W-1:0]           rd_addr,
    input  wire [N_PIX*W-1:0]          part_vec,
    input  wire                        clear_best,
    input  wire                        valid_in,
    input  wire                        first_in,
    input  wire [ADDR_W-1:0]           id_in,
    output reg  signed [CORR_W-1:0]    best_corr,
    output reg  [ADDR_W-1:0]           best_id
);
    localparam PROJ_W = N_PIX * W;
    localparam PROD_W = 2 * W;
    localparam signed [CORR_W-1:0] MIN_CORR = {1'b1, {(CORR_W-1){1'b0}}};

    // Private simple dual-port BRAM (no reset for clean $mem_v2 inference)
    reg [PROJ_W-1:0] proj_mem [0:LIB_DEPTH-1];
    reg [PROJ_W-1:0] proj_rd_data;

    always @(posedge clk) begin
        if (wr_en)
            proj_mem[wr_addr] <= wr_data;
        proj_rd_data <= proj_mem[rd_addr];
    end

    // Stage 1: N_PIX parallel signed W x W multipliers
    reg [N_PIX*PROD_W-1:0] prod_r;

    genvar p;
    generate
        for (p = 0; p < N_PIX; p = p + 1) begin : g_mul
            wire signed [W-1:0]      a_pix  = part_vec[p*W +: W];
            wire signed [W-1:0]      b_pix  = proj_rd_data[p*W +: W];
            wire signed [PROD_W-1:0] prod_w = a_pix * b_pix;

            always @(posedge clk) begin
                prod_r[p*PROD_W +: PROD_W] <= prod_w;
            end
        end
    endgenerate

    // Stages 2 .. 1+LOG_PIX: pipelined exact-width signed binary adder tree
    wire signed [CORR_W-1:0] corr_sum;

    cryo_adder_tree #(
        .IN_W  (PROD_W),
        .N_IN  (N_PIX),
        .LOG_N (LOG_PIX),
        .OUT_W (CORR_W)
    ) u_tree (
        .clk     (clk),
        .in_vec  (prod_r),
        .out_sum (corr_sum)
    );

    // Top-1 signed maximum correlation tracker (lowest ID wins ties)
    wire corr_gt     = ($signed(corr_sum) > $signed(best_corr));
    wire update_best = valid_in && (first_in || corr_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_corr <= MIN_CORR;
            best_id   <= {ADDR_W{1'b0}};
        end else if (update_best) begin
            best_corr <= corr_sum;
            best_id   <= id_in;
        end
    end
endmodule


module cryo_em_proj #(
    parameter N_ANG     = 512,
    parameter ENG_W     = $clog2(N_ANG),
    parameter N_PIX     = 64,
    parameter LOG_PIX   = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 32768,
    parameter ADDR_W    = 15
) (
    input  wire                             clk,
    input  wire                             rst,

    // Projection library loader
    input  wire                             proj_shift_en,
    input  wire [W-1:0]                     proj_pix_data,
    input  wire                             proj_commit,
    input  wire [ENG_W-1:0]                 proj_eng,
    input  wire [ADDR_W-1:0]                proj_addr,

    // Particle query loader
    input  wire                             part_we,
    input  wire [LOG_PIX-1:0]               part_pix,
    input  wire [W-1:0]                     part_data,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_proj,
    output reg                              busy,
    output reg                              done,

    // 2-stage pipelined readout
    input  wire [ENG_W-1:0]                 rd_eng,
    output reg  signed [2*W+LOG_PIX-1:0]    rd_best_corr,
    output reg  [ADDR_W-1:0]                rd_best_id
);
    localparam PROJ_W   = N_PIX * W;
    localparam CORR_W   = 2 * W + LOG_PIX;
    // Pipeline latency from rd_addr issue to corr_sum ready at comparator:
    // 1 (BRAM sync read) + 1 (multiply reg) + LOG_PIX (adder tree stages)
    localparam PIPE_LAT = 2 + LOG_PIX;

    // -------------------------------------------------------------------------
    // Shared projection staging shift register (shifts pixel 0 .. N_PIX-1 in order)
    // -------------------------------------------------------------------------
    reg [PROJ_W-1:0] proj_staging;

    always @(posedge clk) begin
        if (rst)
            proj_staging <= {PROJ_W{1'b0}};
        else if (proj_shift_en)
            proj_staging <= {proj_pix_data, proj_staging[PROJ_W-1:W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast particle query patch register
    // -------------------------------------------------------------------------
    reg [PROJ_W-1:0] part_vec;

    genvar p;
    generate
        for (p = 0; p < N_PIX; p = p + 1) begin : g_part
            localparam [LOG_PIX-1:0] PIX_IDX = p;
            always @(posedge clk) begin
                if (rst)
                    part_vec[p*W +: W] <= {W{1'b0}};
                else if (part_we && (part_pix == PIX_IDX))
                    part_vec[p*W +: W] <= part_data;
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
                if (n_proj == {(ADDR_W+1){1'b0}}) begin
                    scan_active  <= 1'b0;
                    scan_first   <= 1'b0;
                    scan_rem     <= {(ADDR_W+1){1'b0}};
                    empty_done_r <= 1'b1;
                end else begin
                    scan_active  <= 1'b1;
                    scan_first   <= 1'b1;
                    scan_rem     <= n_proj;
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
    // Parallel angular-sector correlation engines
    // -------------------------------------------------------------------------
    wire [N_ANG*CORR_W-1:0] all_best_corr;
    wire [N_ANG*ADDR_W-1:0] all_best_id;

    genvar e;
    generate
        for (e = 0; e < N_ANG; e = e + 1) begin : g_eng
            localparam [ENG_W-1:0] ENG_IDX = e;
            wire eng_wr_en = proj_commit && (proj_eng == ENG_IDX);
            wire signed [CORR_W-1:0] eng_best_corr;
            wire [ADDR_W-1:0]        eng_best_id;

            cryo_ang_engine #(
                .N_PIX     (N_PIX),
                .LOG_PIX   (LOG_PIX),
                .W         (W),
                .LIB_DEPTH (LIB_DEPTH),
                .ADDR_W    (ADDR_W),
                .CORR_W    (CORR_W)
            ) u_eng (
                .clk        (clk),
                .wr_en      (eng_wr_en),
                .wr_addr    (proj_addr),
                .wr_data    (proj_staging),
                .rd_addr    (scan_addr),
                .part_vec   (part_vec),
                .clear_best (eng_clear),
                .valid_in   (pipe_valid),
                .first_in   (pipe_first),
                .id_in      (pipe_id),
                .best_corr  (eng_best_corr),
                .best_id    (eng_best_id)
            );

            assign all_best_corr[e*CORR_W +: CORR_W] = eng_best_corr;
            assign all_best_id[e*ADDR_W +: ADDR_W]   = eng_best_id;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux (32 groups of 16 -> 32:1 mux for N_ANG=512)
    // -------------------------------------------------------------------------
    localparam GRP_BITS = (ENG_W > 4) ? 4 : ENG_W;
    localparam GRP_SIZE = (1 << GRP_BITS);
    localparam N_GRP    = N_ANG / GRP_SIZE;

    reg [N_GRP*CORR_W-1:0] grp_corr_r;
    reg [N_GRP*ADDR_W-1:0] grp_id_r;

    wire [GRP_BITS-1:0] rd_lo = rd_eng[GRP_BITS-1:0];

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd1
            wire [GRP_SIZE*CORR_W-1:0] g_corr_slice = all_best_corr[(g*GRP_SIZE)*CORR_W +: GRP_SIZE*CORR_W];
            wire [GRP_SIZE*ADDR_W-1:0] g_id_slice   = all_best_id[(g*GRP_SIZE)*ADDR_W   +: GRP_SIZE*ADDR_W];

            always @(posedge clk) begin
                grp_corr_r[g*CORR_W +: CORR_W] <= g_corr_slice[rd_lo*CORR_W +: CORR_W];
                grp_id_r[g*ADDR_W +: ADDR_W]   <= g_id_slice[rd_lo*ADDR_W +: ADDR_W];
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                rd_best_corr <= grp_corr_r[0 +: CORR_W];
                rd_best_id   <= grp_id_r[0 +: ADDR_W];
            end
        end else begin : g_rd2_multi
            reg [ENG_W-GRP_BITS-1:0] rd_hi_r;
            always @(posedge clk) begin
                rd_hi_r      <= rd_eng[ENG_W-1:GRP_BITS];
                rd_best_corr <= grp_corr_r[rd_hi_r*CORR_W +: CORR_W];
                rd_best_id   <= grp_id_r[rd_hi_r*ADDR_W +: ADDR_W];
            end
        end
    endgenerate
endmodule
