// Virtual screening molecular docking pharmacophore & electrostatic grid scoring
// accelerator. Scores a candidate ligand's N_FEAT signed pharmacophore weights
// against N_POCK parallel on-chip BRAM receptor binding-pocket grids, filtering
// hard-core steric clashes (grid == -128 with non-zero ligand weight) and
// tracking the highest-affinity non-clashing pose score and ID per pocket.

module dock_pock_engine #(
    parameter integer N_FEAT     = 64,
    parameter integer LOG_FEAT   = 6,
    parameter integer W          = 8,
    parameter integer POSE_DEPTH = 65536,
    parameter integer ADDR_W     = 16,
    parameter integer PROD_W     = 2 * W,
    parameter integer SCORE_W    = PROD_W + LOG_FEAT
) (
    input  wire                        clk,
    input  wire                        we,
    input  wire [ADDR_W-1:0]           wr_addr,
    input  wire [N_FEAT*W-1:0]         wr_data,
    input  wire [ADDR_W-1:0]           rd_addr,
    input  wire [N_FEAT*W-1:0]         lig_vec,
    input  wire [N_FEAT-1:0]           lig_nz,
    input  wire                        clear_best,
    input  wire                        pipe_valid,
    input  wire [ADDR_W-1:0]           pipe_id,
    output reg  signed [SCORE_W-1:0]   best_score,
    output reg  [ADDR_W-1:0]           best_id,
    output reg                         best_valid
);
    localparam integer FEAT_BUS_W = N_FEAT * W;
    localparam signed [W-1:0]       CLASH_VAL = {1'b1, {(W-1){1'b0}}};
    localparam signed [SCORE_W-1:0] MIN_SCORE = {1'b1, {(SCORE_W-1){1'b0}}};

    // Private receptor grid BRAM: simple dual-port, synchronous read, no reset
    reg [FEAT_BUS_W-1:0] grid_mem [0:POSE_DEPTH-1];
    reg [FEAT_BUS_W-1:0] grid_rd_q;

    always @(posedge clk) begin
        if (we)
            grid_mem[wr_addr] <= wr_data;
        grid_rd_q <= grid_mem[rd_addr];
    end

    // Packed bus across tree levels: level 0 = products, level LOG_FEAT = final sum
    wire [(LOG_FEAT+1)*N_FEAT*SCORE_W-1:0] tree_sum;
    wire [(LOG_FEAT+1)*N_FEAT-1:0]         tree_clash;

    // Stage 1: N_FEAT parallel signed WxW multipliers + steric clash detect
    genvar f;
    generate
        for (f = 0; f < N_FEAT; f = f + 1) begin : gen_mul
            wire signed [W-1:0]      g_f     = grid_rd_q[f*W +: W];
            wire signed [W-1:0]      l_f     = lig_vec[f*W +: W];
            wire signed [PROD_W-1:0] prod_d  = g_f * l_f;
            wire                     clash_d = (g_f == CLASH_VAL) && lig_nz[f];

            reg signed [PROD_W-1:0]  prod_q;
            reg                      clash_q;

            always @(posedge clk) begin
                prod_q  <= prod_d;
                clash_q <= clash_d;
            end

            assign tree_sum[f*SCORE_W +: PROD_W] = prod_q;
            if (PROD_W < SCORE_W) begin : gen_pad0
                assign tree_sum[f*SCORE_W + PROD_W +: (SCORE_W - PROD_W)] =
                    {(SCORE_W - PROD_W){1'b0}};
            end
            assign tree_clash[f] = clash_q;
        end
    endgenerate

    // Stages 2..LOG_FEAT+1: pipelined growing-width signed adder tree + clash OR tree
    genvar s, i;
    generate
        for (s = 0; s < LOG_FEAT; s = s + 1) begin : gen_stage
            localparam integer N_OUT = N_FEAT >> (s + 1);
            localparam integer IN_W  = PROD_W + s;
            localparam integer OUT_W = PROD_W + s + 1;

            for (i = 0; i < N_OUT; i = i + 1) begin : gen_node
                wire signed [IN_W-1:0] a = tree_sum[(s*N_FEAT + 2*i)*SCORE_W +: IN_W];
                wire signed [IN_W-1:0] b = tree_sum[(s*N_FEAT + 2*i + 1)*SCORE_W +: IN_W];
                wire ca = tree_clash[s*N_FEAT + 2*i];
                wire cb = tree_clash[s*N_FEAT + 2*i + 1];

                reg signed [OUT_W-1:0] sum_q;
                reg                    clash_or_q;

                always @(posedge clk) begin
                    sum_q      <= $signed({a[IN_W-1], a}) + $signed({b[IN_W-1], b});
                    clash_or_q <= ca | cb;
                end

                assign tree_sum[((s+1)*N_FEAT + i)*SCORE_W +: OUT_W] = sum_q;
                if (OUT_W < SCORE_W) begin : gen_pad
                    assign tree_sum[((s+1)*N_FEAT + i)*SCORE_W + OUT_W +: (SCORE_W - OUT_W)] =
                        {(SCORE_W - OUT_W){1'b0}};
                end
                assign tree_clash[(s+1)*N_FEAT + i] = clash_or_q;
            end

            // Tie off unused upper slots in this level
            for (i = N_OUT; i < N_FEAT; i = i + 1) begin : gen_unused
                assign tree_sum[((s+1)*N_FEAT + i)*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                assign tree_clash[(s+1)*N_FEAT + i] = 1'b0;
            end
        end
    endgenerate

    // Top-1 non-clashing pose tracker (strict '>' keeps lowest pose ID on ties)
    wire signed [SCORE_W-1:0] cand_score = tree_sum[LOG_FEAT*N_FEAT*SCORE_W +: SCORE_W];
    wire                      cand_clash = tree_clash[LOG_FEAT*N_FEAT];
    wire                      cand_gt    = ($signed(cand_score) > $signed(best_score));
    wire                      take_cand  = pipe_valid && !cand_clash && (!best_valid || cand_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_valid <= 1'b0;
            best_score <= MIN_SCORE;
            best_id    <= {ADDR_W{1'b0}};
        end else if (take_cand) begin
            best_valid <= 1'b1;
            best_score <= cand_score;
            best_id    <= pipe_id;
        end
    end
endmodule


module drug_dock_score #(
    parameter integer N_POCK     = 480,
    parameter integer POCK_W     = 9,
    parameter integer N_FEAT     = 64,
    parameter integer LOG_FEAT   = 6,
    parameter integer W          = 8,
    parameter integer POSE_DEPTH = 65536,
    parameter integer ADDR_W     = 16
) (
    input  wire                          clk,
    input  wire                          rst,

    // Shared 8-bit feature data bus for grid staging and ligand loading
    input  wire [W-1:0]                  feat_data,

    // Receptor grid BRAM loader (shift N_FEAT bytes ascending, then pulse grid_commit)
    input  wire                          grid_shift_en,
    input  wire                          grid_commit,
    input  wire [POCK_W-1:0]             grid_pock,
    input  wire [ADDR_W-1:0]             grid_addr,

    // Candidate ligand pharmacophore loader
    input  wire                          lig_we,
    input  wire [LOG_FEAT-1:0]           lig_feat,

    // Scan control
    input  wire                          start,
    input  wire [ADDR_W:0]               n_poses,
    output reg                           busy,
    output reg                           done,

    // Pipelined 2-cycle pocket best-pose readout
    input  wire [POCK_W-1:0]             rd_pock,
    output reg  signed [2*W+LOG_FEAT-1:0] rd_best_score,
    output reg  [ADDR_W-1:0]             rd_best_id,
    output reg                           rd_has_valid
);
    localparam integer FEAT_BUS_W = N_FEAT * W;
    localparam integer PROD_W     = 2 * W;
    localparam integer SCORE_W    = PROD_W + LOG_FEAT;
    localparam integer PIPE_LAT   = LOG_FEAT + 2;
    localparam integer RD_W       = SCORE_W + ADDR_W + 1;

    localparam integer GRP_LOG    = 4;
    localparam integer GRP_SZ     = 16;
    localparam integer N_GRP      = (N_POCK + GRP_SZ - 1) / GRP_SZ;
    localparam integer N_PAD      = N_GRP * GRP_SZ;
    localparam integer HI_W       = (POCK_W > GRP_LOG) ? (POCK_W - GRP_LOG) : 1;
    localparam integer N_GRP_PAD  = (1 << HI_W);

    // Receptor grid staging shift register (shifts right so ascending load f=0..N_FEAT-1
    // lands at feat f in [f*W +: W])
    reg [FEAT_BUS_W-1:0] grid_buf;
    always @(posedge clk) begin
        if (grid_shift_en)
            grid_buf <= {feat_data, grid_buf[FEAT_BUS_W-1:W]};
    end

    // Broadcast ligand pharmacophore vector and precomputed non-zero flags
    wire [FEAT_BUS_W-1:0] lig_vec;
    wire [N_FEAT-1:0]     lig_nz;

    genvar lf;
    generate
        for (lf = 0; lf < N_FEAT; lf = lf + 1) begin : gen_lig
            localparam [LOG_FEAT-1:0] LF_IDX = lf;
            reg [W-1:0] lig_f_q;
            reg         lig_nz_q;

            always @(posedge clk) begin
                if (rst) begin
                    lig_f_q  <= {W{1'b0}};
                    lig_nz_q <= 1'b0;
                end else if (lig_we && (lig_feat == LF_IDX)) begin
                    lig_f_q  <= feat_data;
                    lig_nz_q <= (feat_data != {W{1'b0}});
                end
            end

            assign lig_vec[lf*W +: W] = lig_f_q;
            assign lig_nz[lf]         = lig_nz_q;
        end
    endgenerate

    // Shared scan counter and valid/pose-ID pipeline delay line
    reg [ADDR_W-1:0]            rd_addr;
    reg [ADDR_W:0]              rem_cnt;
    reg                         clear_best_q;
    reg                         zero_done_q;
    reg [PIPE_LAT-1:0]          valid_sr;
    reg [PIPE_LAT*ADDR_W-1:0]   id_sr;

    wire issue_valid = busy && (rem_cnt != {(ADDR_W+1){1'b0}});
    wire pipe_valid  = valid_sr[PIPE_LAT-1];
    wire [ADDR_W-1:0] pipe_id = id_sr[(PIPE_LAT-1)*ADDR_W +: ADDR_W];
    wire pipe_draining_last = (rem_cnt == {(ADDR_W+1){1'b0}}) &&
                              (valid_sr[PIPE_LAT-2:0] == {(PIPE_LAT-1){1'b0}});

    always @(posedge clk) begin
        if (rst) begin
            busy         <= 1'b0;
            done         <= 1'b0;
            clear_best_q <= 1'b1;
            zero_done_q  <= 1'b0;
            rd_addr      <= {ADDR_W{1'b0}};
            rem_cnt      <= {(ADDR_W+1){1'b0}};
            valid_sr     <= {PIPE_LAT{1'b0}};
            id_sr        <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            clear_best_q <= 1'b0;

            if (zero_done_q) begin
                zero_done_q <= 1'b0;
                done        <= 1'b1;
            end else if (!busy && start) begin
                done         <= 1'b0;
                clear_best_q <= 1'b1;
                rd_addr      <= {ADDR_W{1'b0}};
                valid_sr     <= {PIPE_LAT{1'b0}};
                if (n_poses == {(ADDR_W+1){1'b0}}) begin
                    busy        <= 1'b0;
                    rem_cnt     <= {(ADDR_W+1){1'b0}};
                    zero_done_q <= 1'b1;
                end else begin
                    busy        <= 1'b1;
                    rem_cnt     <= n_poses;
                    zero_done_q <= 1'b0;
                end
            end else if (busy) begin
                valid_sr <= {valid_sr[PIPE_LAT-2:0], issue_valid};
                id_sr    <= {id_sr[(PIPE_LAT-1)*ADDR_W-1:0], rd_addr};

                if (issue_valid) begin
                    rd_addr <= rd_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                    rem_cnt <= rem_cnt - {{ADDR_W{1'b0}}, 1'b1};
                end

                if (pipe_draining_last) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

    // Parallel binding-pocket pose scoring engines
    wire [N_PAD*RD_W-1:0] pock_rd_bus;

    genvar p;
    generate
        for (p = 0; p < N_POCK; p = p + 1) begin : gen_pock
            localparam [POCK_W-1:0] P_IDX = p;
            wire                     pock_we = grid_commit && (grid_pock == P_IDX);
            wire signed [SCORE_W-1:0] p_score;
            wire [ADDR_W-1:0]         p_id;
            wire                      p_valid;

            dock_pock_engine #(
                .N_FEAT     (N_FEAT),
                .LOG_FEAT   (LOG_FEAT),
                .W          (W),
                .POSE_DEPTH (POSE_DEPTH),
                .ADDR_W     (ADDR_W),
                .PROD_W     (PROD_W),
                .SCORE_W    (SCORE_W)
            ) u_eng (
                .clk        (clk),
                .we         (pock_we),
                .wr_addr    (grid_addr),
                .wr_data    (grid_buf),
                .rd_addr    (rd_addr),
                .lig_vec    (lig_vec),
                .lig_nz     (lig_nz),
                .clear_best (clear_best_q),
                .pipe_valid (pipe_valid),
                .pipe_id    (pipe_id),
                .best_score (p_score),
                .best_id    (p_id),
                .best_valid (p_valid)
            );

            assign pock_rd_bus[p*RD_W +: RD_W] = {p_score, p_id, p_valid};
        end

        for (p = N_POCK; p < N_PAD; p = p + 1) begin : gen_pock_pad
            assign pock_rd_bus[p*RD_W +: RD_W] = {RD_W{1'b0}};
        end
    endgenerate

    // 2-stage pipelined readout mux: Stage 1 (N_GRP groups of 16:1) -> Stage 2 (N_GRP_PAD:1)
    wire [GRP_LOG-1:0] rd_lo = rd_pock[GRP_LOG-1:0];
    wire [HI_W-1:0]    rd_hi = rd_pock[POCK_W-1:GRP_LOG];

    reg [HI_W-1:0] rd_hi_q;
    always @(posedge clk) begin
        if (rst)
            rd_hi_q <= {HI_W{1'b0}};
        else
            rd_hi_q <= rd_hi;
    end

    wire [N_GRP_PAD*RD_W-1:0] grp_rd_bus;

    genvar g, ml, mi;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_rd_grp
            wire [(GRP_LOG+1)*GRP_SZ*RD_W-1:0] m_lvl;

            for (mi = 0; mi < GRP_SZ; mi = mi + 1) begin : gen_m0
                assign m_lvl[mi*RD_W +: RD_W] = pock_rd_bus[(g*GRP_SZ + mi)*RD_W +: RD_W];
            end

            for (ml = 0; ml < GRP_LOG; ml = ml + 1) begin : gen_ml
                localparam integer M_OUT = GRP_SZ >> (ml + 1);
                for (mi = 0; mi < M_OUT; mi = mi + 1) begin : gen_mn
                    wire [RD_W-1:0] lo_v = m_lvl[(ml*GRP_SZ + 2*mi)*RD_W +: RD_W];
                    wire [RD_W-1:0] hi_v = m_lvl[(ml*GRP_SZ + 2*mi + 1)*RD_W +: RD_W];
                    assign m_lvl[((ml+1)*GRP_SZ + mi)*RD_W +: RD_W] = rd_lo[ml] ? hi_v : lo_v;
                end
                for (mi = M_OUT; mi < GRP_SZ; mi = mi + 1) begin : gen_mu
                    assign m_lvl[((ml+1)*GRP_SZ + mi)*RD_W +: RD_W] = {RD_W{1'b0}};
                end
            end

            reg [RD_W-1:0] grp_q;
            always @(posedge clk) begin
                grp_q <= m_lvl[GRP_LOG*GRP_SZ*RD_W +: RD_W];
            end

            assign grp_rd_bus[g*RD_W +: RD_W] = grp_q;
        end

        for (g = N_GRP; g < N_GRP_PAD; g = g + 1) begin : gen_rd_grp_pad
            assign grp_rd_bus[g*RD_W +: RD_W] = {RD_W{1'b0}};
        end
    endgenerate

    // Stage 2: binary mux tree across groups (depth <= 3 in 6-LUTs for 32 groups)
    wire [(HI_W+1)*N_GRP_PAD*RD_W-1:0] s2_lvl;

    generate
        for (mi = 0; mi < N_GRP_PAD; mi = mi + 1) begin : gen_s2_0
            assign s2_lvl[mi*RD_W +: RD_W] = grp_rd_bus[mi*RD_W +: RD_W];
        end

        for (ml = 0; ml < HI_W; ml = ml + 1) begin : gen_s2_l
            localparam integer S2_OUT = N_GRP_PAD >> (ml + 1);
            for (mi = 0; mi < S2_OUT; mi = mi + 1) begin : gen_s2_n
                wire [RD_W-1:0] lo_v = s2_lvl[(ml*N_GRP_PAD + 2*mi)*RD_W +: RD_W];
                wire [RD_W-1:0] hi_v = s2_lvl[(ml*N_GRP_PAD + 2*mi + 1)*RD_W +: RD_W];
                assign s2_lvl[((ml+1)*N_GRP_PAD + mi)*RD_W +: RD_W] = rd_hi_q[ml] ? hi_v : lo_v;
            end
            for (mi = S2_OUT; mi < N_GRP_PAD; mi = mi + 1) begin : gen_s2_u
                assign s2_lvl[((ml+1)*N_GRP_PAD + mi)*RD_W +: RD_W] = {RD_W{1'b0}};
            end
        end
    endgenerate

    wire [RD_W-1:0] rd_final = s2_lvl[HI_W*N_GRP_PAD*RD_W +: RD_W];

    always @(posedge clk) begin
        if (rst) begin
            rd_best_score <= {SCORE_W{1'b0}};
            rd_best_id    <= {ADDR_W{1'b0}};
            rd_has_valid  <= 1'b0;
        end else begin
            rd_best_score <= rd_final[ADDR_W+1 +: SCORE_W];
            rd_best_id    <= rd_final[1 +: ADDR_W];
            rd_has_valid  <= rd_final[0];
        end
    end
endmodule
