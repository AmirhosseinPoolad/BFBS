// Satellite hyperspectral linear spectral unmixing (LSU) engine.
//
// Computes per-pixel material abundance maps across N_END surface endmembers
// from N_BANDS-band radiance spectra using atmospheric/illumination scene-indexed
// unmixing matrices stored in on-chip BRAM, with non-negativity clamping (ANC)
// and per-endmember abundance frame buffers.
//
// Pure Verilog-2005.

module unmix_endmember_pipe #(
    parameter N_BANDS     = 32,
    parameter BAND_AW     = 5,
    parameter W           = 10,
    parameter SCENE_DEPTH = 4096,
    parameter SCENE_AW    = 12,
    parameter PIX_DEPTH   = 2048,
    parameter PIX_AW      = 11
) (
    input  wire                   clk,
    input  wire                   rst,
    // Weight library BRAM write port
    input  wire                   w_we,
    input  wire [SCENE_AW-1:0]    w_scene,
    input  wire [N_BANDS*W-1:0]   w_row_in,
    // Pixel processing datapath
    input  wire [SCENE_AW-1:0]    s0_scene,
    input  wire [N_BANDS*W-1:0]   s1_pix,
    // Abundance frame buffer write control (aligned to clamp stage)
    input  wire                   clamp_v,
    input  wire [PIX_AW-1:0]      clamp_addr,
    // Abundance frame buffer readout
    input  wire [PIX_AW-1:0]      rd_pix,
    output reg  [15:0]            abund_rd_q
);
    localparam PROD_W   = 2 * W;
    localparam SUM_W    = PROD_W + BAND_AW;
    localparam SHIFT    = 8;
    localparam AVAIL_W  = SUM_W - 1 - SHIFT;
    localparam TREE_N   = 2 * N_BANDS - 1;
    localparam [SUM_W-1:0] ROUND_HALF = {{(SUM_W-SHIFT){1'b0}}, 1'b1, {(SHIFT-1){1'b0}}};

    // -------------------------------------------------------------------------
    // Scene-indexed spectral unmixing weight BRAM (SCENE_DEPTH x N_BANDS*W)
    // Simple 1R1W synchronous BRAM, no reset.
    // -------------------------------------------------------------------------
    reg [N_BANDS*W-1:0] w_mem [0:SCENE_DEPTH-1];
    reg [N_BANDS*W-1:0] w_row_s1;

    always @(posedge clk) begin
        if (w_we)
            w_mem[w_scene] <= w_row_in;
        w_row_s1 <= w_mem[s0_scene];
    end

    // -------------------------------------------------------------------------
    // Stage 2: Parallel signed-weight x unsigned-radiance multipliers
    // -------------------------------------------------------------------------
    wire [TREE_N*SUM_W-1:0] tree_bus;

    genvar b;
    generate
        for (b = 0; b < N_BANDS; b = b + 1) begin : gen_mul
            wire signed [W-1:0]      w_b    = w_row_s1[b*W +: W];
            wire signed [W:0]        p_b    = {1'b0, s1_pix[b*W +: W]};
            wire signed [PROD_W-1:0] prod_c = w_b * p_b;
            reg  signed [PROD_W-1:0] prod_q;

            always @(posedge clk) begin
                prod_q <= prod_c;
            end

            assign tree_bus[b*SUM_W +: SUM_W] = {{(SUM_W - PROD_W){prod_q[PROD_W-1]}}, prod_q};
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stages 3 .. 2+BAND_AW: Fully pipelined binary adder tree
    // -------------------------------------------------------------------------
    genvar s, k;
    generate
        for (s = 0; s < BAND_AW; s = s + 1) begin : gen_stg
            localparam CNT     = N_BANDS >> (s + 1);
            localparam SRC_OFF = (s == 0) ? 0 : (2 * N_BANDS - (N_BANDS >> (s - 1)));
            localparam DST_OFF = 2 * N_BANDS - (N_BANDS >> s);
            localparam IN_W    = PROD_W + s;
            localparam NODE_W  = PROD_W + s + 1;

            for (k = 0; k < CNT; k = k + 1) begin : gen_node
                wire signed [IN_W-1:0]   lhs = tree_bus[(SRC_OFF + 2*k)*SUM_W +: IN_W];
                wire signed [IN_W-1:0]   rhs = tree_bus[(SRC_OFF + 2*k + 1)*SUM_W +: IN_W];
                reg  signed [NODE_W-1:0] sum_q;

                always @(posedge clk) begin
                    if (rst)
                        sum_q <= {NODE_W{1'b0}};
                    else
                        sum_q <= $signed({lhs[IN_W-1], lhs}) + $signed({rhs[IN_W-1], rhs});
                end

                if (NODE_W == SUM_W) begin : gen_root_assign
                    assign tree_bus[(DST_OFF + k)*SUM_W +: SUM_W] = sum_q;
                end else begin : gen_ext_assign
                    assign tree_bus[(DST_OFF + k)*SUM_W +: SUM_W] =
                        {{(SUM_W - NODE_W){sum_q[NODE_W-1]}}, sum_q};
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Rounding + Abundance Non-Negativity Constraint (ANC) clamp
    // -------------------------------------------------------------------------
    wire signed [SUM_W-1:0] tree_root     = tree_bus[(TREE_N - 1)*SUM_W +: SUM_W];
    wire        [SUM_W-1:0] sum_pos_round = tree_root + ROUND_HALF;
    wire                    is_neg        = tree_root[SUM_W-1];
    wire        [15:0]      abund_clamped;

    generate
        if (AVAIL_W == 16) begin : gen_clamp_exact
            assign abund_clamped = is_neg ? 16'd0 : sum_pos_round[SHIFT +: 16];
        end else if (AVAIL_W < 16) begin : gen_clamp_narrow
            assign abund_clamped = is_neg ? 16'd0 :
                                   {{(16 - AVAIL_W){1'b0}}, sum_pos_round[SHIFT +: AVAIL_W]};
        end else begin : gen_clamp_wide
            wire overflow = |sum_pos_round[SUM_W-2:SHIFT+16];
            assign abund_clamped = is_neg   ? 16'd0 :
                                   overflow ? 16'hFFFF :
                                              sum_pos_round[SHIFT +: 16];
        end
    endgenerate

    reg [15:0] abund_s_clamp;
    always @(posedge clk) begin
        if (rst)
            abund_s_clamp <= 16'd0;
        else
            abund_s_clamp <= abund_clamped;
    end

    // -------------------------------------------------------------------------
    // Abundance output frame buffer BRAM (PIX_DEPTH x 16)
    // Simple 1R1W synchronous BRAM, no reset.
    // -------------------------------------------------------------------------
    reg [15:0] abund_mem [0:PIX_DEPTH-1];

    always @(posedge clk) begin
        if (clamp_v)
            abund_mem[clamp_addr] <= abund_s_clamp;
        abund_rd_q <= abund_mem[rd_pix];
    end
endmodule


module hyperspectral_unmix #(
    parameter N_END       = 384,
    parameter END_AW      = 9,
    parameter N_BANDS     = 32,
    parameter BAND_AW     = 5,
    parameter W           = 10,
    parameter SCENE_DEPTH = 4096,
    parameter SCENE_AW    = 12,
    parameter PIX_DEPTH   = 2048,
    parameter PIX_AW      = 11
) (
    input  wire                clk,
    input  wire                rst,
    // Weight library staging & commit interface (shift band 0 first .. N_BANDS-1 last)
    input  wire                w_shift_en,
    input  wire [W-1:0]        w_data,
    input  wire                w_commit,
    input  wire [END_AW-1:0]   w_end,
    input  wire [SCENE_AW-1:0] w_scene,
    // Pixel spectrum stream interface (shift band 0 first .. N_BANDS-1 last)
    input  wire                pix_shift_en,
    input  wire [W-1:0]        pix_data,
    input  wire                pix_valid,
    input  wire [SCENE_AW-1:0] pix_scene,
    input  wire [PIX_AW-1:0]   pix_addr,
    // Abundance frame buffer readout interface
    input  wire                rd_en,
    input  wire [END_AW-1:0]   rd_end,
    input  wire [PIX_AW-1:0]   rd_pix,
    output reg                 pix_done,
    output reg                 rd_valid,
    output reg  [15:0]         rd_abund
);
    localparam ROW_W    = N_BANDS * W;
    localparam G_SIZE   = 16;
    localparam N_GROUPS = (N_END + G_SIZE - 1) / G_SIZE;
    // Control pipeline depth from s1 (after weight BRAM read) to clamp output:
    // s2 (mul) + BAND_AW (adder tree) + 1 (clamp reg) = BAND_AW + 2 stages
    localparam PIPE_LEN = BAND_AW + 2;

    // -------------------------------------------------------------------------
    // Weight staging shift register and commit pipeline
    // -------------------------------------------------------------------------
    reg [ROW_W-1:0]    w_shift_reg;
    reg [ROW_W-1:0]    w_stage_r;
    reg                w_commit_r;
    reg [END_AW-1:0]   w_end_r;
    reg [SCENE_AW-1:0] w_scene_r;

    always @(posedge clk) begin
        if (rst) begin
            w_shift_reg <= {ROW_W{1'b0}};
            w_stage_r   <= {ROW_W{1'b0}};
            w_commit_r  <= 1'b0;
            w_end_r     <= {END_AW{1'b0}};
            w_scene_r   <= {SCENE_AW{1'b0}};
        end else begin
            if (w_shift_en)
                w_shift_reg <= {w_data, w_shift_reg[ROW_W-1:W]};
            w_commit_r <= w_commit;
            if (w_commit) begin
                w_stage_r <= w_shift_reg;
                w_end_r   <= w_end;
                w_scene_r <= w_scene;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Pixel spectrum staging shift register & broadcast pipeline (s0 -> s1)
    // -------------------------------------------------------------------------
    reg [ROW_W-1:0]    pix_shift_reg;
    reg                s0_v;
    reg [SCENE_AW-1:0] s0_scene;
    reg [PIX_AW-1:0]   s0_addr;
    reg [ROW_W-1:0]    s0_pix;

    reg                s1_v;
    reg [PIX_AW-1:0]   s1_addr;
    reg [ROW_W-1:0]    s1_pix;

    always @(posedge clk) begin
        if (rst) begin
            pix_shift_reg <= {ROW_W{1'b0}};
            s0_v          <= 1'b0;
            s0_scene      <= {SCENE_AW{1'b0}};
            s0_addr       <= {PIX_AW{1'b0}};
            s0_pix        <= {ROW_W{1'b0}};
            s1_v          <= 1'b0;
            s1_addr       <= {PIX_AW{1'b0}};
            s1_pix        <= {ROW_W{1'b0}};
        end else begin
            if (pix_shift_en)
                pix_shift_reg <= {pix_data, pix_shift_reg[ROW_W-1:W]};

            s0_v <= pix_valid;
            if (pix_valid) begin
                s0_scene <= pix_scene;
                s0_addr  <= pix_addr;
                s0_pix   <= pix_shift_reg;
            end

            s1_v    <= s0_v;
            s1_addr <= s0_addr;
            s1_pix  <= s0_pix;
        end
    end

    // -------------------------------------------------------------------------
    // Valid and pixel-address alignment shift registers through mul + tree + clamp
    // -------------------------------------------------------------------------
    reg [PIPE_LEN-1:0]        v_pipe;
    reg [PIPE_LEN*PIX_AW-1:0] addr_pipe;

    always @(posedge clk) begin
        if (rst) begin
            v_pipe    <= {PIPE_LEN{1'b0}};
            addr_pipe <= {(PIPE_LEN*PIX_AW){1'b0}};
            pix_done  <= 1'b0;
        end else begin
            v_pipe    <= {v_pipe[PIPE_LEN-2:0], s1_v};
            addr_pipe <= {addr_pipe[(PIPE_LEN-1)*PIX_AW-1:0], s1_addr};
            pix_done  <= v_pipe[PIPE_LEN-1];
        end
    end

    wire              clamp_v    = v_pipe[PIPE_LEN-1];
    wire [PIX_AW-1:0] clamp_addr = addr_pipe[(PIPE_LEN-1)*PIX_AW +: PIX_AW];

    // -------------------------------------------------------------------------
    // Readout address & control input pipeline
    // -------------------------------------------------------------------------
    reg              rd_v0, rd_v1, rd_v2;
    reg [PIX_AW-1:0] rd_pix_r0;
    reg [END_AW-1:0] rd_end_r0, rd_end_r1;

    always @(posedge clk) begin
        if (rst) begin
            rd_v0     <= 1'b0;
            rd_v1     <= 1'b0;
            rd_v2     <= 1'b0;
            rd_pix_r0 <= {PIX_AW{1'b0}};
            rd_end_r0 <= {END_AW{1'b0}};
            rd_end_r1 <= {END_AW{1'b0}};
        end else begin
            rd_v0 <= rd_en;
            if (rd_en) begin
                rd_pix_r0 <= rd_pix;
                rd_end_r0 <= rd_end;
            end
            rd_v1     <= rd_v0;
            rd_end_r1 <= rd_end_r0;
            rd_v2     <= rd_v1;
        end
    end

    // -------------------------------------------------------------------------
    // N_END parallel endmember unmixing pipelines
    // -------------------------------------------------------------------------
    wire [N_END*16-1:0] abund_rd_bus;

    genvar g;
    generate
        for (g = 0; g < N_END; g = g + 1) begin : gen_end
            localparam [END_AW-1:0] END_ID = g;
            wire w_we_g = w_commit_r && (w_end_r == END_ID);

            unmix_endmember_pipe #(
                .N_BANDS     (N_BANDS),
                .BAND_AW     (BAND_AW),
                .W           (W),
                .SCENE_DEPTH (SCENE_DEPTH),
                .SCENE_AW    (SCENE_AW),
                .PIX_DEPTH   (PIX_DEPTH),
                .PIX_AW      (PIX_AW)
            ) u_pipe (
                .clk        (clk),
                .rst        (rst),
                .w_we       (w_we_g),
                .w_scene    (w_scene_r),
                .w_row_in   (w_stage_r),
                .s0_scene   (s0_scene),
                .s1_pix     (s1_pix),
                .clamp_v    (clamp_v),
                .clamp_addr (clamp_addr),
                .rd_pix     (rd_pix_r0),
                .abund_rd_q (abund_rd_bus[g*16 +: 16])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux across N_END endmembers (shallow LUT depth)
    // -------------------------------------------------------------------------
    wire [3:0] rd_low_sel;
    generate
        if (END_AW >= 4) begin : gen_low_wide
            assign rd_low_sel = rd_end_r1[3:0];
        end else begin : gen_low_narrow
            assign rd_low_sel = {{(4 - END_AW){1'b0}}, rd_end_r1};
        end
    endgenerate

    wire [N_GROUPS*16-1:0] grp_mux_r2;

    genvar grp, j;
    generate
        for (grp = 0; grp < N_GROUPS; grp = grp + 1) begin : gen_rd_grp
            wire [G_SIZE*16-1:0] grp_slice;
            for (j = 0; j < G_SIZE; j = j + 1) begin : gen_rd_elem
                if (grp * G_SIZE + j < N_END) begin : gen_valid_elem
                    assign grp_slice[j*16 +: 16] = abund_rd_bus[(grp*G_SIZE + j)*16 +: 16];
                end else begin : gen_pad_elem
                    assign grp_slice[j*16 +: 16] = 16'd0;
                end
            end

            reg [15:0] grp_q;
            always @(posedge clk) begin
                if (rst)
                    grp_q <= 16'd0;
                else
                    grp_q <= grp_slice[rd_low_sel*16 +: 16];
            end

            assign grp_mux_r2[grp*16 +: 16] = grp_q;
        end
    endgenerate

    generate
        if (N_GROUPS == 1) begin : gen_rd_out_single
            always @(posedge clk) begin
                if (rst) begin
                    rd_abund <= 16'd0;
                    rd_valid <= 1'b0;
                end else begin
                    rd_abund <= grp_mux_r2[15:0];
                    rd_valid <= rd_v2;
                end
            end
        end else begin : gen_rd_out_multi
            reg [END_AW-5:0] rd_grp_r2;
            always @(posedge clk) begin
                if (rst)
                    rd_grp_r2 <= {(END_AW-4){1'b0}};
                else
                    rd_grp_r2 <= rd_end_r1[END_AW-1:4];
            end

            always @(posedge clk) begin
                if (rst) begin
                    rd_abund <= 16'd0;
                    rd_valid <= 1'b0;
                end else begin
                    rd_abund <= (rd_grp_r2 < N_GROUPS) ? grp_mux_r2[rd_grp_r2*16 +: 16] : 16'd0;
                    rd_valid <= rd_v2;
                end
            end
        end
    endgenerate
endmodule
