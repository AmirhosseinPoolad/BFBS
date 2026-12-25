// Tandem Mass Spectrometry (MS/MS) Spectral Library Search Accelerator
// Computes exact cosine dot-product similarity between a normalized N_BINS-bin
// query fragment-ion mass spectrum and N_ENG parallel on-chip BRAM spectral
// libraries (LIB_DEPTH reference spectra per engine), tracking each engine's
// top-1 matching compound ID and score (lowest ID wins ties).

module ms_search_engine #(
    parameter N_BINS    = 64,
    parameter LOG_BINS  = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 16384,
    parameter ADDR_W    = 14
) (
    input  wire                        clk,
    input  wire                        lib_we,
    input  wire [ADDR_W-1:0]           lib_waddr,
    input  wire [N_BINS*W-1:0]         lib_wdata,
    input  wire [ADDR_W-1:0]           raddr,
    input  wire [N_BINS*W-1:0]         q_vec,
    input  wire                        eng_clear,
    input  wire                        pipe_valid,
    input  wire [ADDR_W-1:0]           pipe_id,
    output reg  [2*W+LOG_BINS-1:0]     best_score,
    output reg  [ADDR_W-1:0]           best_id
);
    localparam SPEC_W  = N_BINS * W;
    localparam PROD_W  = 2 * W;
    localparam SCORE_W = PROD_W + LOG_BINS;

    // Private simple dual-port BRAM (no reset on memory array for clean $mem_v2)
    reg [SPEC_W-1:0] lib_mem [0:LIB_DEPTH-1];
    reg [SPEC_W-1:0] ref_vec;

    always @(posedge clk) begin
        if (lib_we)
            lib_mem[lib_waddr] <= lib_wdata;
        ref_vec <= lib_mem[raddr];
    end

    // Flat interconnect bus for pipelined binary adder tree
    // Level 0 holds N_BINS registered products; level LOG_BINS holds 1 final score.
    wire [(LOG_BINS+1)*N_BINS*SCORE_W-1:0] tree_bus;

    genvar b, s, k;
    generate
        // Stage 1: N_BINS parallel unsigned W x W multipliers, registered
        for (b = 0; b < N_BINS; b = b + 1) begin : gen_mul
            wire [W-1:0]      q_val   = q_vec  [b*W +: W];
            wire [W-1:0]      ref_val = ref_vec[b*W +: W];
            reg  [PROD_W-1:0] prod_r;

            always @(posedge clk) begin
                prod_r <= q_val * ref_val;
            end

            assign tree_bus[b*SCORE_W +: SCORE_W] =
                {{(SCORE_W - PROD_W){1'b0}}, prod_r};
        end

        // Stages 2 .. 1+LOG_BINS: fully pipelined binary adder tree with exact growing widths
        for (s = 0; s < LOG_BINS; s = s + 1) begin : gen_stage
            localparam N_OUT = N_BINS >> (s + 1);
            localparam W_IN  = PROD_W + s;
            localparam W_OUT = PROD_W + s + 1;

            for (k = 0; k < N_OUT; k = k + 1) begin : gen_add
                wire [W_IN-1:0]  a_in = tree_bus[(s*N_BINS + 2*k    )*SCORE_W +: W_IN];
                wire [W_IN-1:0]  b_in = tree_bus[(s*N_BINS + 2*k + 1)*SCORE_W +: W_IN];
                reg  [W_OUT-1:0] sum_r;

                always @(posedge clk) begin
                    sum_r <= {1'b0, a_in} + {1'b0, b_in};
                end

                if (SCORE_W > W_OUT) begin : gen_pad
                    assign tree_bus[((s+1)*N_BINS + k)*SCORE_W +: SCORE_W] =
                        {{(SCORE_W - W_OUT){1'b0}}, sum_r};
                end else begin : gen_nopad
                    assign tree_bus[((s+1)*N_BINS + k)*SCORE_W +: SCORE_W] = sum_r;
                end
            end
        end
    endgenerate

    wire [SCORE_W-1:0] final_score = tree_bus[(LOG_BINS*N_BINS)*SCORE_W +: SCORE_W];
    wire               is_better   = (final_score > best_score);

    // Top-1 hit tracker (strict '>' keeps lowest matching ID on ties)
    always @(posedge clk) begin
        if (eng_clear) begin
            best_score <= {SCORE_W{1'b0}};
            best_id    <= {ADDR_W{1'b0}};
        end else if (pipe_valid && is_better) begin
            best_score <= final_score;
            best_id    <= pipe_id;
        end
    end
endmodule


module mass_spec_match #(
    parameter N_ENG     = 384,
    parameter ENG_W     = 9,
    parameter N_BINS    = 64,
    parameter LOG_BINS  = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 16384,
    parameter ADDR_W    = 14
) (
    input  wire                        clk,
    input  wire                        rst,

    // Library spectrum loader: shift N_BINS x W-bit bins (bin 0 first), then commit 1 cycle
    input  wire                        lib_shift_en,
    input  wire [W-1:0]                lib_bin_data,
    input  wire                        lib_commit,
    input  wire [ENG_W-1:0]            lib_eng,
    input  wire [ADDR_W-1:0]           lib_addr,

    // Query spectrum loader
    input  wire                        q_we,
    input  wire [LOG_BINS-1:0]         q_bin,
    input  wire [W-1:0]                q_data,

    // Search control
    input  wire                        start,
    input  wire [ADDR_W:0]             n_spec,
    output wire                        busy,
    output reg                         done,

    // Pipelined 2-stage readout of per-engine top-1 match (2-cycle latency)
    input  wire [ENG_W-1:0]            rd_eng,
    output reg  [2*W+LOG_BINS-1:0]     rd_best_score,
    output reg  [ADDR_W-1:0]           rd_best_id
);
    localparam SPEC_W     = N_BINS * W;
    localparam SCORE_W    = 2 * W + LOG_BINS;
    // Pipeline latency from scan_addr to final_score: 1 (BRAM) + 1 (mul) + LOG_BINS (adder tree)
    localparam PIPE_DEPTH = 2 + LOG_BINS;
    localparam GRP_SZ     = 16;
    localparam N_GRP      = (N_ENG + GRP_SZ - 1) / GRP_SZ;
    localparam S2_GRPS    = (N_GRP + 3) / 4;

    // -------------------------------------------------------------------------
    // Shared library staging shift register (bin 0 shifted in first -> LSBs)
    // -------------------------------------------------------------------------
    reg [SPEC_W-1:0] lib_stage;
    always @(posedge clk) begin
        if (lib_shift_en)
            lib_stage <= {lib_bin_data, lib_stage[SPEC_W-1:W]};
    end

    // Factored write-enable decode for N_ENG engines (keeps depth <= 2)
    wire [ENG_W+8:0] lib_eng_ext = {9'b0, lib_eng};
    wire [3:0]       lib_eng_lo  = lib_eng_ext[3:0];
    wire [4:0]       lib_eng_hi  = lib_eng_ext[8:4];

    wire [N_GRP-1:0]  lib_grp_we;
    wire [GRP_SZ-1:0] lib_lane_en;
    wire [N_ENG-1:0]  eng_lib_we;

    genvar g, j;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_lib_grp
            assign lib_grp_we[g] = lib_commit && (lib_eng_hi == g[4:0]);
        end
        for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_lib_lane
            assign lib_lane_en[j] = (lib_eng_lo == j[3:0]);
        end
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_lib_we_g
            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_lib_we_j
                if (g * GRP_SZ + j < N_ENG) begin : gen_en
                    assign eng_lib_we[g * GRP_SZ + j] = lib_grp_we[g] && lib_lane_en[j];
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Broadcast query spectrum register
    // -------------------------------------------------------------------------
    reg [SPEC_W-1:0] q_vec;
    integer qb;
    always @(posedge clk) begin
        if (rst) begin
            q_vec <= {SPEC_W{1'b0}};
        end else if (q_we) begin
            for (qb = 0; qb < N_BINS; qb = qb + 1) begin
                if (q_bin == qb[LOG_BINS-1:0])
                    q_vec[qb*W +: W] <= q_data;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Shared scan address generator & pipeline valid/ID delay line
    // -------------------------------------------------------------------------
    reg                         busy_r;
    reg                         scan_active;
    reg                         clear_best_r;
    reg [ADDR_W-1:0]            scan_addr;
    reg [ADDR_W-1:0]            scan_rem;
    reg [PIPE_DEPTH-1:0]        pipe_valid_sr;
    reg [PIPE_DEPTH*ADDR_W-1:0] pipe_id_sr;

    wire [ADDR_W:0] n_spec_m1  = n_spec - {{ADDR_W{1'b0}}, 1'b1};
    wire            pipe_valid = pipe_valid_sr[PIPE_DEPTH-1];
    wire [ADDR_W-1:0] pipe_id  = pipe_id_sr[PIPE_DEPTH*ADDR_W-1 -: ADDR_W];
    wire            last_cycle = busy_r && !scan_active &&
                                 (pipe_valid_sr[PIPE_DEPTH-2:0] == {(PIPE_DEPTH-1){1'b0}}) &&
                                 pipe_valid_sr[PIPE_DEPTH-1];

    assign busy = busy_r;
    wire eng_clear = rst | clear_best_r;

    always @(posedge clk) begin
        if (rst) begin
            busy_r        <= 1'b0;
            scan_active   <= 1'b0;
            clear_best_r  <= 1'b0;
            scan_addr     <= {ADDR_W{1'b0}};
            scan_rem      <= {ADDR_W{1'b0}};
            pipe_valid_sr <= {PIPE_DEPTH{1'b0}};
            done          <= 1'b0;
        end else begin
            done         <= 1'b0;
            clear_best_r <= 1'b0;
            pipe_valid_sr <= {pipe_valid_sr[PIPE_DEPTH-2:0], scan_active};

            if (!busy_r) begin
                if (start) begin
                    clear_best_r <= 1'b1;
                    if (n_spec == {(ADDR_W+1){1'b0}}) begin
                        done <= 1'b1;
                    end else begin
                        busy_r      <= 1'b1;
                        scan_active <= 1'b1;
                        scan_addr   <= {ADDR_W{1'b0}};
                        scan_rem    <= n_spec_m1[ADDR_W-1:0];
                    end
                end
            end else begin
                if (scan_active) begin
                    if (scan_rem == {ADDR_W{1'b0}}) begin
                        scan_active <= 1'b0;
                    end else begin
                        scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        scan_rem  <= scan_rem  - {{(ADDR_W-1){1'b0}}, 1'b1};
                    end
                end
                if (last_cycle) begin
                    busy_r <= 1'b0;
                    done   <= 1'b1;
                end
            end
        end
    end

    always @(posedge clk) begin
        pipe_id_sr <= {pipe_id_sr[(PIPE_DEPTH-1)*ADDR_W-1:0], scan_addr};
    end

    // -------------------------------------------------------------------------
    // N_ENG parallel MS/MS spectral search engines
    // -------------------------------------------------------------------------
    wire [N_ENG*SCORE_W-1:0] eng_best_score;
    wire [N_ENG*ADDR_W-1:0]  eng_best_id;

    genvar e;
    generate
        for (e = 0; e < N_ENG; e = e + 1) begin : gen_eng
            ms_search_engine #(
                .N_BINS    (N_BINS),
                .LOG_BINS  (LOG_BINS),
                .W         (W),
                .LIB_DEPTH (LIB_DEPTH),
                .ADDR_W    (ADDR_W)
            ) u_eng (
                .clk        (clk),
                .lib_we     (eng_lib_we[e]),
                .lib_waddr  (lib_addr),
                .lib_wdata  (lib_stage),
                .raddr      (scan_addr),
                .q_vec      (q_vec),
                .eng_clear  (eng_clear),
                .pipe_valid (pipe_valid),
                .pipe_id    (pipe_id),
                .best_score (eng_best_score[e*SCORE_W +: SCORE_W]),
                .best_id    (eng_best_id   [e*ADDR_W  +: ADDR_W ])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipelined 2-stage readout mux (N_GRP groups of 16 -> N_GRP:1)
    // -------------------------------------------------------------------------
    wire [ENG_W+8:0] rd_eng_ext = {9'b0, rd_eng};
    wire [3:0]       rd_lo      = rd_eng_ext[3:0];
    wire [4:0]       rd_hi      = rd_eng_ext[8:4];

    reg  [4:0]               rd_grp_r;
    wire [N_GRP*SCORE_W-1:0] grp_score_r;
    wire [N_GRP*ADDR_W-1:0]  grp_id_r;

    always @(posedge clk) begin
        rd_grp_r <= rd_hi;
    end

    // Stage 1: 16:1 mux per group, registered (depth 2 in 6-LUTs)
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_rd_s1
            wire [GRP_SZ*SCORE_W-1:0] g_scores;
            wire [GRP_SZ*ADDR_W-1:0]  g_ids;

            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_slot
                if (g * GRP_SZ + j < N_ENG) begin : gen_valid
                    assign g_scores[j*SCORE_W +: SCORE_W] =
                        eng_best_score[(g*GRP_SZ + j)*SCORE_W +: SCORE_W];
                    assign g_ids   [j*ADDR_W  +: ADDR_W ] =
                        eng_best_id   [(g*GRP_SZ + j)*ADDR_W  +: ADDR_W ];
                end else begin : gen_zero
                    assign g_scores[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                    assign g_ids   [j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
                end
            end

            reg [SCORE_W-1:0] g_score_mux;
            reg [ADDR_W-1:0]  g_id_mux;
            always @(*) begin
                case (rd_lo)
                    4'd0:  begin g_score_mux = g_scores[ 0*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 0*ADDR_W +: ADDR_W]; end
                    4'd1:  begin g_score_mux = g_scores[ 1*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 1*ADDR_W +: ADDR_W]; end
                    4'd2:  begin g_score_mux = g_scores[ 2*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 2*ADDR_W +: ADDR_W]; end
                    4'd3:  begin g_score_mux = g_scores[ 3*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 3*ADDR_W +: ADDR_W]; end
                    4'd4:  begin g_score_mux = g_scores[ 4*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 4*ADDR_W +: ADDR_W]; end
                    4'd5:  begin g_score_mux = g_scores[ 5*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 5*ADDR_W +: ADDR_W]; end
                    4'd6:  begin g_score_mux = g_scores[ 6*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 6*ADDR_W +: ADDR_W]; end
                    4'd7:  begin g_score_mux = g_scores[ 7*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 7*ADDR_W +: ADDR_W]; end
                    4'd8:  begin g_score_mux = g_scores[ 8*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 8*ADDR_W +: ADDR_W]; end
                    4'd9:  begin g_score_mux = g_scores[ 9*SCORE_W +: SCORE_W]; g_id_mux = g_ids[ 9*ADDR_W +: ADDR_W]; end
                    4'd10: begin g_score_mux = g_scores[10*SCORE_W +: SCORE_W]; g_id_mux = g_ids[10*ADDR_W +: ADDR_W]; end
                    4'd11: begin g_score_mux = g_scores[11*SCORE_W +: SCORE_W]; g_id_mux = g_ids[11*ADDR_W +: ADDR_W]; end
                    4'd12: begin g_score_mux = g_scores[12*SCORE_W +: SCORE_W]; g_id_mux = g_ids[12*ADDR_W +: ADDR_W]; end
                    4'd13: begin g_score_mux = g_scores[13*SCORE_W +: SCORE_W]; g_id_mux = g_ids[13*ADDR_W +: ADDR_W]; end
                    4'd14: begin g_score_mux = g_scores[14*SCORE_W +: SCORE_W]; g_id_mux = g_ids[14*ADDR_W +: ADDR_W]; end
                    default: begin g_score_mux = g_scores[15*SCORE_W +: SCORE_W]; g_id_mux = g_ids[15*ADDR_W +: ADDR_W]; end
                endcase
            end

            reg [SCORE_W-1:0] s1_score_r;
            reg [ADDR_W-1:0]  s1_id_r;
            always @(posedge clk) begin
                s1_score_r <= g_score_mux;
                s1_id_r    <= g_id_mux;
            end

            assign grp_score_r[g*SCORE_W +: SCORE_W] = s1_score_r;
            assign grp_id_r   [g*ADDR_W  +: ADDR_W ] = s1_id_r;
        end
    endgenerate

    // Stage 2: balanced 4:1 -> S2_GRPS:1 mux (24:1 = six 4:1 -> 6:1, depth <= 3)
    wire [S2_GRPS*SCORE_W-1:0] s2a_score;
    wire [S2_GRPS*ADDR_W-1:0]  s2a_id;

    generate
        for (g = 0; g < S2_GRPS; g = g + 1) begin : gen_rd_s2a
            wire [4*SCORE_W-1:0] q_sc;
            wire [4*ADDR_W-1:0]  q_id;

            for (j = 0; j < 4; j = j + 1) begin : gen_q
                if (g * 4 + j < N_GRP) begin : gen_qv
                    assign q_sc[j*SCORE_W +: SCORE_W] = grp_score_r[(g*4 + j)*SCORE_W +: SCORE_W];
                    assign q_id[j*ADDR_W  +: ADDR_W ] = grp_id_r   [(g*4 + j)*ADDR_W  +: ADDR_W ];
                end else begin : gen_qz
                    assign q_sc[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                    assign q_id[j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
                end
            end

            reg [SCORE_W-1:0] m_sc;
            reg [ADDR_W-1:0]  m_id;
            always @(*) begin
                case (rd_grp_r[1:0])
                    2'd0: begin m_sc = q_sc[0*SCORE_W +: SCORE_W]; m_id = q_id[0*ADDR_W +: ADDR_W]; end
                    2'd1: begin m_sc = q_sc[1*SCORE_W +: SCORE_W]; m_id = q_id[1*ADDR_W +: ADDR_W]; end
                    2'd2: begin m_sc = q_sc[2*SCORE_W +: SCORE_W]; m_id = q_id[2*ADDR_W +: ADDR_W]; end
                    default: begin m_sc = q_sc[3*SCORE_W +: SCORE_W]; m_id = q_id[3*ADDR_W +: ADDR_W]; end
                endcase
            end

            assign s2a_score[g*SCORE_W +: SCORE_W] = m_sc;
            assign s2a_id   [g*ADDR_W  +: ADDR_W ] = m_id;
        end
    endgenerate

    wire [8*SCORE_W-1:0] s2b_score_pad;
    wire [8*ADDR_W-1:0]  s2b_id_pad;

    generate
        for (j = 0; j < 8; j = j + 1) begin : gen_rd_s2b_pad
            if (j < S2_GRPS) begin : gen_v
                assign s2b_score_pad[j*SCORE_W +: SCORE_W] = s2a_score[j*SCORE_W +: SCORE_W];
                assign s2b_id_pad   [j*ADDR_W  +: ADDR_W ] = s2a_id   [j*ADDR_W  +: ADDR_W ];
            end else begin : gen_z
                assign s2b_score_pad[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                assign s2b_id_pad   [j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
            end
        end
    endgenerate

    reg [SCORE_W-1:0] s2_score_mux;
    reg [ADDR_W-1:0]  s2_id_mux;
    always @(*) begin
        case (rd_grp_r[4:2])
            3'd0: begin s2_score_mux = s2b_score_pad[0*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[0*ADDR_W +: ADDR_W]; end
            3'd1: begin s2_score_mux = s2b_score_pad[1*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[1*ADDR_W +: ADDR_W]; end
            3'd2: begin s2_score_mux = s2b_score_pad[2*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[2*ADDR_W +: ADDR_W]; end
            3'd3: begin s2_score_mux = s2b_score_pad[3*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[3*ADDR_W +: ADDR_W]; end
            3'd4: begin s2_score_mux = s2b_score_pad[4*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[4*ADDR_W +: ADDR_W]; end
            3'd5: begin s2_score_mux = s2b_score_pad[5*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[5*ADDR_W +: ADDR_W]; end
            3'd6: begin s2_score_mux = s2b_score_pad[6*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[6*ADDR_W +: ADDR_W]; end
            default: begin s2_score_mux = s2b_score_pad[7*SCORE_W +: SCORE_W]; s2_id_mux = s2b_id_pad[7*ADDR_W +: ADDR_W]; end
        endcase
    end

    always @(posedge clk) begin
        rd_best_score <= s2_score_mux;
        rd_best_id    <= s2_id_mux;
    end
endmodule
