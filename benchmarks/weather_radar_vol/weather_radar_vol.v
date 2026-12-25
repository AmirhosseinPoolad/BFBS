// Dual-Polarization Phased-Array Weather Radar (NEXRAD-style) Volumetric
// Hydrometeor Classification & Storm-Cell Matched-Filter Processor
//
// Matches a broadcast N_GATES-gate dual-pol reflectivity / differential-phase
// query radar profile against N_AZ parallel on-chip volumetric BRAM hydrometeor
// reference libraries (VOL_DEPTH storm-cell profiles per azimuth-elevation beam).
// Each beam pipeline executes parallel signed WxW matched-filter products,
// sums them through a fully pipelined growing-width signed binary adder tree,
// tracks its top-1 storm-cell correlation score and ID (lowest ID wins ties),
// and flags beams exceeding the programmable severe-weather alert threshold.
//
// Host interface (114 I/O bits at default synthesis parameters):
//   - Shared 8-bit signed data bus `gate_data`:
//       * Volumetric BRAM loader: assert `vol_shift_en` for N_GATES cycles
//         (gate 0 first .. gate N_GATES-1 last), then pulse `vol_commit` with
//         `vol_az` and `vol_addr` to write the full profile in 1 cycle.
//       * Query radar profile loader: pulse `q_we` with `q_gate` and `gate_data`
//         to update a signed gate feature in the broadcast query register.
//       * Severe-weather alert threshold loader: pulse `sev_thresh_we` for
//         ceil(SCORE_W/W) cycles MSB-first to shift `gate_data` into the signed
//         `SCORE_W`-bit severe-weather threshold register (reset default 16384).
//   - Scan control: pulse `start` with `n_cells` (0..VOL_DEPTH); `busy` stays
//     high until all pipeline, severe-alert OR-tree, and readout stages drain
//     and `done` asserts.
//   - Readout (2-stage registered mux, 2-cycle latency from `rd_az`):
//       `rd_best_score` (signed), `rd_best_cell`, `rd_hyd_class` (0=light,
//       1=rain, 2=hail, 3=severe), and global `severe_any` (OR across all beams).

module wx_beam_pipe #(
    parameter integer N_GATES   = 64,
    parameter integer LOG_GATES = 6,
    parameter integer W         = 8,
    parameter integer VOL_DEPTH = 32768,
    parameter integer ADDR_W    = 15,
    parameter integer PROD_W    = 2 * W,
    parameter integer SCORE_W   = PROD_W + LOG_GATES
) (
    input  wire                        clk,
    input  wire                        vol_we,
    input  wire [ADDR_W-1:0]           vol_waddr,
    input  wire [N_GATES*W-1:0]        vol_wdata,
    input  wire [ADDR_W-1:0]           raddr,
    input  wire [N_GATES*W-1:0]        q_vec,
    input  wire signed [SCORE_W-1:0]   sev_thresh,
    input  wire                        clear_best,
    input  wire                        pipe_valid,
    input  wire                        pipe_first,
    input  wire [ADDR_W-1:0]           pipe_id,
    output reg  signed [SCORE_W-1:0]   best_score,
    output reg  [ADDR_W-1:0]           best_cell,
    output reg                         has_valid,
    output reg                         severe_flag
);
    localparam integer GATE_BUS_W = N_GATES * W;

    // Private simple dual-port volumetric BRAM: 1 write port, 1 sync read port, no reset
    reg [GATE_BUS_W-1:0] vol_mem [0:VOL_DEPTH-1];
    reg [GATE_BUS_W-1:0] vol_rd;

    always @(posedge clk) begin
        if (vol_we)
            vol_mem[vol_waddr] <= vol_wdata;
        vol_rd <= vol_mem[raddr];
    end

    // Flat interconnect bus across pipelined signed adder tree levels
    wire [(LOG_GATES+1)*N_GATES*SCORE_W-1:0] tree_bus;

    // Stage 1: N_GATES parallel signed WxW matched-filter multipliers, registered
    genvar g;
    generate
        for (g = 0; g < N_GATES; g = g + 1) begin : gen_mul
            wire signed [W-1:0]      v_g = vol_rd[g*W +: W];
            wire signed [W-1:0]      q_g = q_vec[g*W +: W];
            wire signed [PROD_W-1:0] p_d = v_g * q_g;
            reg  signed [PROD_W-1:0] p_q;

            always @(posedge clk) begin
                p_q <= p_d;
            end

            assign tree_bus[g*SCORE_W +: PROD_W] = p_q;
            if (PROD_W < SCORE_W) begin : gen_pad0
                assign tree_bus[g*SCORE_W + PROD_W +: (SCORE_W - PROD_W)] =
                    {(SCORE_W - PROD_W){1'b0}};
            end
        end
    endgenerate

    // Stages 2 .. LOG_GATES+1: fully pipelined exact-width signed binary adder tree
    genvar s, k;
    generate
        for (s = 0; s < LOG_GATES; s = s + 1) begin : gen_stage
            localparam integer N_OUT = N_GATES >> (s + 1);
            localparam integer IN_W  = PROD_W + s;
            localparam integer OUT_W = PROD_W + s + 1;

            for (k = 0; k < N_OUT; k = k + 1) begin : gen_add
                wire signed [IN_W-1:0]  a_in = tree_bus[(s*N_GATES + 2*k    )*SCORE_W +: IN_W];
                wire signed [IN_W-1:0]  b_in = tree_bus[(s*N_GATES + 2*k + 1)*SCORE_W +: IN_W];
                reg  signed [OUT_W-1:0] sum_q;

                always @(posedge clk) begin
                    sum_q <= $signed({a_in[IN_W-1], a_in}) + $signed({b_in[IN_W-1], b_in});
                end

                assign tree_bus[((s+1)*N_GATES + k)*SCORE_W +: OUT_W] = sum_q;
                if (OUT_W < SCORE_W) begin : gen_pad
                    assign tree_bus[((s+1)*N_GATES + k)*SCORE_W + OUT_W +: (SCORE_W - OUT_W)] =
                        {(SCORE_W - OUT_W){1'b0}};
                end
            end

            for (k = N_OUT; k < N_GATES; k = k + 1) begin : gen_unused
                assign tree_bus[((s+1)*N_GATES + k)*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
            end
        end
    endgenerate

    // Top-1 signed storm-cell tracker (first valid captured unconditionally;
    // strict signed '>' breaks ties toward lowest storm-cell ID)
    wire signed [SCORE_W-1:0] cand_score = tree_bus[LOG_GATES*N_GATES*SCORE_W +: SCORE_W];
    wire                      cand_gt    = ($signed(cand_score) > $signed(best_score));
    wire                      take_cand  = pipe_valid && (pipe_first || cand_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_score <= {SCORE_W{1'b0}};
            best_cell  <= {ADDR_W{1'b0}};
            has_valid  <= 1'b0;
        end else if (take_cand) begin
            best_score <= cand_score;
            best_cell  <= pipe_id;
            has_valid  <= 1'b1;
        end
    end

    // Registered per-beam severe-weather alert flag
    wire is_severe_d = has_valid && ($signed(best_score) >= $signed(sev_thresh));

    always @(posedge clk) begin
        if (clear_best)
            severe_flag <= 1'b0;
        else
            severe_flag <= is_severe_d;
    end
endmodule


module weather_radar_vol #(
    parameter integer N_AZ      = 576,
    parameter integer AZ_W      = 10,
    parameter integer N_GATES   = 64,
    parameter integer LOG_GATES = 6,
    parameter integer W         = 8,
    parameter integer VOL_DEPTH = 32768,
    parameter integer ADDR_W    = 15
) (
    input  wire                             clk,
    input  wire                             rst,

    // Shared 8-bit signed data bus (BRAM volume shift, query gate write, threshold shift)
    input  wire [W-1:0]                     gate_data,

    // Volumetric BRAM loader
    input  wire                             vol_shift_en,
    input  wire                             vol_commit,
    input  wire [AZ_W-1:0]                  vol_az,
    input  wire [ADDR_W-1:0]                vol_addr,

    // Query radar profile & severe-weather threshold loader
    input  wire                             q_we,
    input  wire [LOG_GATES-1:0]             q_gate,
    input  wire                             sev_thresh_we,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_cells,
    output reg                              busy,
    output reg                              done,

    // Readout (2-stage registered mux, 2-cycle latency from rd_az)
    input  wire [AZ_W-1:0]                  rd_az,
    output reg  signed [2*W+LOG_GATES-1:0]  rd_best_score,
    output reg  [ADDR_W-1:0]                rd_best_cell,
    output wire [1:0]                       rd_hyd_class,
    output reg                              severe_any
);
    localparam integer GATE_BUS_W = N_GATES * W;
    localparam integer PROD_W     = 2 * W;
    localparam integer SCORE_W    = PROD_W + LOG_GATES;
    // Latency from scan_addr to cand_score: 1 (BRAM) + 1 (mul) + LOG_GATES (adder tree)
    localparam integer PIPE_LAT   = 2 + LOG_GATES;
    localparam integer GRP_SZ     = 16;
    localparam integer N_GRP      = (N_AZ + GRP_SZ - 1) / GRP_SZ;
    localparam integer S2_GRPS    = (N_GRP + 3) / 4;

    localparam signed [SCORE_W-1:0] DEFAULT_SEV_THRESH =
        ({{(SCORE_W-1){1'b0}}, 1'b1} << (2*W - 2));

    // -------------------------------------------------------------------------
    // Shared volumetric BRAM staging shift register (gate 0 shifted first -> LSBs)
    // -------------------------------------------------------------------------
    reg [GATE_BUS_W-1:0] vol_stage;
    always @(posedge clk) begin
        if (vol_shift_en)
            vol_stage <= {gate_data, vol_stage[GATE_BUS_W-1:W]};
    end

    // Factored write-enable decode for N_AZ beams (shallow depth <= 3)
    wire [AZ_W+9:0]   vol_az_ext = {10'b0, vol_az};
    wire [3:0]        vol_az_lo  = vol_az_ext[3:0];
    wire [5:0]        vol_az_hi  = vol_az_ext[9:4];

    wire [N_GRP-1:0]  vol_grp_we;
    wire [GRP_SZ-1:0] vol_lane_en;
    wire [N_AZ-1:0]   beam_vol_we;

    genvar g, j;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_vol_grp
            assign vol_grp_we[g] = vol_commit && !busy && (vol_az_hi == g[5:0]);
        end
        for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_vol_lane
            assign vol_lane_en[j] = (vol_az_lo == j[3:0]);
        end
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_vol_we_g
            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_vol_we_j
                if (g * GRP_SZ + j < N_AZ) begin : gen_en
                    assign beam_vol_we[g * GRP_SZ + j] = vol_grp_we[g] && vol_lane_en[j];
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Broadcast dual-pol query radar profile register
    // -------------------------------------------------------------------------
    reg [GATE_BUS_W-1:0] q_vec;
    integer qi;
    always @(posedge clk) begin
        if (rst) begin
            q_vec <= {GATE_BUS_W{1'b0}};
        end else if (q_we) begin
            for (qi = 0; qi < N_GATES; qi = qi + 1) begin
                if (q_gate == qi[LOG_GATES-1:0])
                    q_vec[qi*W +: W] <= gate_data;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Programmable signed severe-weather threshold register (MSB-first byte shift)
    // -------------------------------------------------------------------------
    reg signed [SCORE_W-1:0] sev_thresh_reg;
    always @(posedge clk) begin
        if (rst)
            sev_thresh_reg <= DEFAULT_SEV_THRESH;
        else if (sev_thresh_we)
            sev_thresh_reg <= {sev_thresh_reg[SCORE_W-W-1:0], gate_data};
    end

    // -------------------------------------------------------------------------
    // Scan FSM & shared pipeline valid / first / cell-ID delay chain
    // -------------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_SCAN  = 2'd1;
    localparam [1:0] S_FLUSH = 2'd2;

    reg [1:0]        state;
    reg [ADDR_W-1:0] scan_addr;
    reg [ADDR_W-1:0] scan_rem;
    reg              scan_first;
    reg [4:0]        flush_cnt;
    reg              clear_best_r;

    wire [ADDR_W:0] clamped_cells =
        (n_cells > VOL_DEPTH[ADDR_W:0]) ? VOL_DEPTH[ADDR_W:0] : n_cells;
    wire [ADDR_W:0] cells_m1 = clamped_cells - {{ADDR_W{1'b0}}, 1'b1};
    wire            issue_valid = (state == S_SCAN);
    wire            beam_clear  = rst || clear_best_r;

    always @(posedge clk) begin
        if (rst) begin
            state        <= S_IDLE;
            scan_addr    <= {ADDR_W{1'b0}};
            scan_rem     <= {ADDR_W{1'b0}};
            scan_first   <= 1'b0;
            flush_cnt    <= 5'd0;
            clear_best_r <= 1'b0;
            busy         <= 1'b0;
            done         <= 1'b0;
        end else begin
            clear_best_r <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (start) begin
                        done         <= 1'b0;
                        busy         <= 1'b1;
                        clear_best_r <= 1'b1;
                        if (n_cells == {(ADDR_W+1){1'b0}}) begin
                            state      <= S_FLUSH;
                            flush_cnt  <= 5'd3;
                            scan_first <= 1'b0;
                        end else begin
                            state      <= S_SCAN;
                            scan_addr  <= {ADDR_W{1'b0}};
                            scan_rem   <= cells_m1[ADDR_W-1:0];
                            scan_first <= 1'b1;
                        end
                    end
                end

                S_SCAN: begin
                    scan_first <= 1'b0;
                    if (scan_rem == {ADDR_W{1'b0}}) begin
                        state     <= S_FLUSH;
                        flush_cnt <= PIPE_LAT[4:0] + 5'd2;
                    end else begin
                        scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        scan_rem  <= scan_rem  - {{(ADDR_W-1){1'b0}}, 1'b1};
                    end
                end

                S_FLUSH: begin
                    if (flush_cnt == 5'd0) begin
                        state <= S_IDLE;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                    end else begin
                        flush_cnt <= flush_cnt - 5'd1;
                    end
                end

                default: begin
                    state <= S_IDLE;
                    busy  <= 1'b0;
                end
            endcase
        end
    end

    // Shared pipeline delay chain (flat registers -> pure FFs)
    reg [PIPE_LAT-1:0]        v_pipe;
    reg [PIPE_LAT-1:0]        first_pipe;
    reg [PIPE_LAT*ADDR_W-1:0] id_pipe;
    integer pi;

    always @(posedge clk) begin
        if (rst) begin
            v_pipe     <= {PIPE_LAT{1'b0}};
            first_pipe <= {PIPE_LAT{1'b0}};
            id_pipe    <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            v_pipe[0]            <= issue_valid;
            first_pipe[0]        <= issue_valid && scan_first;
            id_pipe[0 +: ADDR_W] <= scan_addr;
            for (pi = 1; pi < PIPE_LAT; pi = pi + 1) begin
                v_pipe[pi]                   <= v_pipe[pi - 1];
                first_pipe[pi]               <= first_pipe[pi - 1];
                id_pipe[pi*ADDR_W +: ADDR_W] <= id_pipe[(pi - 1)*ADDR_W +: ADDR_W];
            end
        end
    end

    wire              pipe_valid = v_pipe[PIPE_LAT - 1];
    wire              pipe_first = first_pipe[PIPE_LAT - 1];
    wire [ADDR_W-1:0] pipe_id    = id_pipe[(PIPE_LAT - 1)*ADDR_W +: ADDR_W];

    // -------------------------------------------------------------------------
    // N_AZ parallel azimuth-elevation radar beam pipelines
    // -------------------------------------------------------------------------
    wire [N_AZ*SCORE_W-1:0] beam_best_score;
    wire [N_AZ*ADDR_W-1:0]  beam_best_cell;
    wire [N_AZ-1:0]         beam_has_valid;
    wire [N_AZ-1:0]         beam_severe;

    genvar az;
    generate
        for (az = 0; az < N_AZ; az = az + 1) begin : gen_beam
            wx_beam_pipe #(
                .N_GATES   (N_GATES),
                .LOG_GATES (LOG_GATES),
                .W         (W),
                .VOL_DEPTH (VOL_DEPTH),
                .ADDR_W    (ADDR_W),
                .PROD_W    (PROD_W),
                .SCORE_W   (SCORE_W)
            ) u_beam (
                .clk         (clk),
                .vol_we      (beam_vol_we[az]),
                .vol_waddr   (vol_addr),
                .vol_wdata   (vol_stage),
                .raddr       (scan_addr),
                .q_vec       (q_vec),
                .sev_thresh  (sev_thresh_reg),
                .clear_best  (beam_clear),
                .pipe_valid  (pipe_valid),
                .pipe_first  (pipe_first),
                .pipe_id     (pipe_id),
                .best_score  (beam_best_score[az*SCORE_W +: SCORE_W]),
                .best_cell   (beam_best_cell [az*ADDR_W  +: ADDR_W ]),
                .has_valid   (beam_has_valid [az]),
                .severe_flag (beam_severe    [az])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage pipelined severe_any OR reduction across all N_AZ beams
    // -------------------------------------------------------------------------
    reg [N_GRP-1:0] grp_sev_r;

    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_sev_s1
            wire [GRP_SZ-1:0] g_sev_vec;
            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_sev_slot
                if (g * GRP_SZ + j < N_AZ) begin : gen_sv
                    assign g_sev_vec[j] = beam_severe[g * GRP_SZ + j];
                end else begin : gen_sz
                    assign g_sev_vec[j] = 1'b0;
                end
            end

            always @(posedge clk) begin
                if (rst)
                    grp_sev_r[g] <= 1'b0;
                else
                    grp_sev_r[g] <= |g_sev_vec;
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            severe_any <= 1'b0;
        else
            severe_any <= |grp_sev_r;
    end

    // -------------------------------------------------------------------------
    // 2-stage pipelined readout mux (N_GRP groups of 16 -> N_GRP:1, shallow depth)
    // -------------------------------------------------------------------------
    wire [AZ_W+9:0] rd_az_ext = {10'b0, rd_az};
    wire [3:0]      rd_lo     = rd_az_ext[3:0];
    wire [5:0]      rd_hi     = rd_az_ext[9:4];

    reg  [5:0]               rd_grp_r;
    wire [N_GRP*SCORE_W-1:0] grp_score_r;
    wire [N_GRP*ADDR_W-1:0]  grp_cell_r;
    wire [N_GRP-1:0]         grp_valid_r;

    always @(posedge clk) begin
        if (rst)
            rd_grp_r <= 6'd0;
        else
            rd_grp_r <= rd_hi;
    end

    // Stage 1: 16:1 mux per group, registered (depth 2 in 6-LUTs)
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_rd_s1
            wire [GRP_SZ*SCORE_W-1:0] g_scores;
            wire [GRP_SZ*ADDR_W-1:0]  g_cells;
            wire [GRP_SZ-1:0]         g_valids;

            for (j = 0; j < GRP_SZ; j = j + 1) begin : gen_slot
                if (g * GRP_SZ + j < N_AZ) begin : gen_valid
                    assign g_scores[j*SCORE_W +: SCORE_W] =
                        beam_best_score[(g*GRP_SZ + j)*SCORE_W +: SCORE_W];
                    assign g_cells [j*ADDR_W  +: ADDR_W ] =
                        beam_best_cell [(g*GRP_SZ + j)*ADDR_W  +: ADDR_W ];
                    assign g_valids[j] = beam_has_valid[g*GRP_SZ + j];
                end else begin : gen_zero
                    assign g_scores[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                    assign g_cells [j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
                    assign g_valids[j] = 1'b0;
                end
            end

            reg [SCORE_W-1:0] g_score_mux;
            reg [ADDR_W-1:0]  g_cell_mux;
            reg               g_valid_mux;
            always @(*) begin
                case (rd_lo)
                    4'd0:  begin g_score_mux = g_scores[ 0*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 0*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 0]; end
                    4'd1:  begin g_score_mux = g_scores[ 1*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 1*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 1]; end
                    4'd2:  begin g_score_mux = g_scores[ 2*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 2*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 2]; end
                    4'd3:  begin g_score_mux = g_scores[ 3*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 3*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 3]; end
                    4'd4:  begin g_score_mux = g_scores[ 4*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 4*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 4]; end
                    4'd5:  begin g_score_mux = g_scores[ 5*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 5*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 5]; end
                    4'd6:  begin g_score_mux = g_scores[ 6*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 6*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 6]; end
                    4'd7:  begin g_score_mux = g_scores[ 7*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 7*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 7]; end
                    4'd8:  begin g_score_mux = g_scores[ 8*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 8*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 8]; end
                    4'd9:  begin g_score_mux = g_scores[ 9*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[ 9*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[ 9]; end
                    4'd10: begin g_score_mux = g_scores[10*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[10*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[10]; end
                    4'd11: begin g_score_mux = g_scores[11*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[11*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[11]; end
                    4'd12: begin g_score_mux = g_scores[12*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[12*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[12]; end
                    4'd13: begin g_score_mux = g_scores[13*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[13*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[13]; end
                    4'd14: begin g_score_mux = g_scores[14*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[14*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[14]; end
                    default: begin g_score_mux = g_scores[15*SCORE_W +: SCORE_W]; g_cell_mux = g_cells[15*ADDR_W +: ADDR_W]; g_valid_mux = g_valids[15]; end
                endcase
            end

            reg [SCORE_W-1:0] s1_score_r;
            reg [ADDR_W-1:0]  s1_cell_r;
            reg               s1_valid_r;
            always @(posedge clk) begin
                if (rst) begin
                    s1_score_r <= {SCORE_W{1'b0}};
                    s1_cell_r  <= {ADDR_W{1'b0}};
                    s1_valid_r <= 1'b0;
                end else begin
                    s1_score_r <= g_score_mux;
                    s1_cell_r  <= g_cell_mux;
                    s1_valid_r <= g_valid_mux;
                end
            end

            assign grp_score_r[g*SCORE_W +: SCORE_W] = s1_score_r;
            assign grp_cell_r [g*ADDR_W  +: ADDR_W ] = s1_cell_r;
            assign grp_valid_r[g]                    = s1_valid_r;
        end
    endgenerate

    // Stage 2: balanced 4:1 -> S2_GRPS:1 mux (36:1 = nine 4:1 -> 9:1, depth <= 3)
    wire [S2_GRPS*SCORE_W-1:0] s2a_score;
    wire [S2_GRPS*ADDR_W-1:0]  s2a_cell;
    wire [S2_GRPS-1:0]         s2a_valid;

    generate
        for (g = 0; g < S2_GRPS; g = g + 1) begin : gen_rd_s2a
            wire [4*SCORE_W-1:0] q_sc;
            wire [4*ADDR_W-1:0]  q_cl;
            wire [3:0]           q_vl;

            for (j = 0; j < 4; j = j + 1) begin : gen_q
                if (g * 4 + j < N_GRP) begin : gen_qv
                    assign q_sc[j*SCORE_W +: SCORE_W] = grp_score_r[(g*4 + j)*SCORE_W +: SCORE_W];
                    assign q_cl[j*ADDR_W  +: ADDR_W ] = grp_cell_r [(g*4 + j)*ADDR_W  +: ADDR_W ];
                    assign q_vl[j]                    = grp_valid_r [g*4 + j];
                end else begin : gen_qz
                    assign q_sc[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                    assign q_cl[j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
                    assign q_vl[j]                    = 1'b0;
                end
            end

            reg [SCORE_W-1:0] m_sc;
            reg [ADDR_W-1:0]  m_cl;
            reg               m_vl;
            always @(*) begin
                case (rd_grp_r[1:0])
                    2'd0:    begin m_sc = q_sc[0*SCORE_W +: SCORE_W]; m_cl = q_cl[0*ADDR_W +: ADDR_W]; m_vl = q_vl[0]; end
                    2'd1:    begin m_sc = q_sc[1*SCORE_W +: SCORE_W]; m_cl = q_cl[1*ADDR_W +: ADDR_W]; m_vl = q_vl[1]; end
                    2'd2:    begin m_sc = q_sc[2*SCORE_W +: SCORE_W]; m_cl = q_cl[2*ADDR_W +: ADDR_W]; m_vl = q_vl[2]; end
                    default: begin m_sc = q_sc[3*SCORE_W +: SCORE_W]; m_cl = q_cl[3*ADDR_W +: ADDR_W]; m_vl = q_vl[3]; end
                endcase
            end

            assign s2a_score[g*SCORE_W +: SCORE_W] = m_sc;
            assign s2a_cell [g*ADDR_W  +: ADDR_W ] = m_cl;
            assign s2a_valid[g]                    = m_vl;
        end
    endgenerate

    wire [16*SCORE_W-1:0] s2b_score_pad;
    wire [16*ADDR_W-1:0]  s2b_cell_pad;
    wire [15:0]           s2b_valid_pad;

    generate
        for (j = 0; j < 16; j = j + 1) begin : gen_rd_s2b_pad
            if (j < S2_GRPS) begin : gen_v
                assign s2b_score_pad[j*SCORE_W +: SCORE_W] = s2a_score[j*SCORE_W +: SCORE_W];
                assign s2b_cell_pad [j*ADDR_W  +: ADDR_W ] = s2a_cell [j*ADDR_W  +: ADDR_W ];
                assign s2b_valid_pad[j]                    = s2a_valid[j];
            end else begin : gen_z
                assign s2b_score_pad[j*SCORE_W +: SCORE_W] = {SCORE_W{1'b0}};
                assign s2b_cell_pad [j*ADDR_W  +: ADDR_W ] = {ADDR_W{1'b0}};
                assign s2b_valid_pad[j]                    = 1'b0;
            end
        end
    endgenerate

    reg [SCORE_W-1:0] s2_score_mux;
    reg [ADDR_W-1:0]  s2_cell_mux;
    reg               s2_valid_mux;
    always @(*) begin
        case (rd_grp_r[5:2])
            4'd0:  begin s2_score_mux = s2b_score_pad[ 0*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 0*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 0]; end
            4'd1:  begin s2_score_mux = s2b_score_pad[ 1*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 1*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 1]; end
            4'd2:  begin s2_score_mux = s2b_score_pad[ 2*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 2*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 2]; end
            4'd3:  begin s2_score_mux = s2b_score_pad[ 3*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 3*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 3]; end
            4'd4:  begin s2_score_mux = s2b_score_pad[ 4*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 4*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 4]; end
            4'd5:  begin s2_score_mux = s2b_score_pad[ 5*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 5*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 5]; end
            4'd6:  begin s2_score_mux = s2b_score_pad[ 6*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 6*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 6]; end
            4'd7:  begin s2_score_mux = s2b_score_pad[ 7*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 7*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 7]; end
            4'd8:  begin s2_score_mux = s2b_score_pad[ 8*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 8*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 8]; end
            4'd9:  begin s2_score_mux = s2b_score_pad[ 9*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[ 9*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[ 9]; end
            4'd10: begin s2_score_mux = s2b_score_pad[10*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[10*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[10]; end
            4'd11: begin s2_score_mux = s2b_score_pad[11*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[11*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[11]; end
            4'd12: begin s2_score_mux = s2b_score_pad[12*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[12*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[12]; end
            4'd13: begin s2_score_mux = s2b_score_pad[13*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[13*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[13]; end
            4'd14: begin s2_score_mux = s2b_score_pad[14*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[14*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[14]; end
            default: begin s2_score_mux = s2b_score_pad[15*SCORE_W +: SCORE_W]; s2_cell_mux = s2b_cell_pad[15*ADDR_W +: ADDR_W]; s2_valid_mux = s2b_valid_pad[15]; end
        endcase
    end

    reg rd_has_valid_r;
    always @(posedge clk) begin
        if (rst) begin
            rd_best_score  <= {SCORE_W{1'b0}};
            rd_best_cell   <= {ADDR_W{1'b0}};
            rd_has_valid_r <= 1'b0;
        end else begin
            rd_best_score  <= s2_score_mux;
            rd_best_cell   <= s2_cell_mux;
            rd_has_valid_r <= s2_valid_mux;
        end
    end

    // -------------------------------------------------------------------------
    // Hydrometeor severity classifier (0=light, 1=rain, 2=hail, 3=severe)
    // Thresholds: severe >= T, hail >= T/2, rain >= T/4, light < T/4
    // -------------------------------------------------------------------------
    wire signed [SCORE_W-1:0] thresh_sev  = sev_thresh_reg;
    wire signed [SCORE_W-1:0] thresh_hail = {sev_thresh_reg[SCORE_W-1], sev_thresh_reg[SCORE_W-1:1]};
    wire signed [SCORE_W-1:0] thresh_rain = {{2{sev_thresh_reg[SCORE_W-1]}}, sev_thresh_reg[SCORE_W-1:2]};

    wire rd_ge_sev  = ($signed(rd_best_score) >= $signed(thresh_sev));
    wire rd_ge_hail = ($signed(rd_best_score) >= $signed(thresh_hail));
    wire rd_ge_rain = ($signed(rd_best_score) >= $signed(thresh_rain));

    assign rd_hyd_class = !rd_has_valid_r ? 2'd0 :
                          rd_ge_sev       ? 2'd3 :
                          rd_ge_hail      ? 2'd2 :
                          rd_ge_rain      ? 2'd1 :
                                            2'd0;
endmodule
