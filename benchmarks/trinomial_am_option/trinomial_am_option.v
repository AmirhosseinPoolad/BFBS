// ============================================================================
// trinomial_am_option.v
// Kamrad-Ritchken / Boyle Trinomial Lattice American Option Pricer & Greeks
//
// Architecture:
//   - Temporal-blocking systolic wavefront pipeline across UNROLL_T=32
//     cascaded backward-induction time steps, PAR_J=64 parallel spatial price
//     nodes per cycle (6,144 unsigned 24x18 DSP multipliers), NUM_CHUNKS=8
//     chunks (MAX_NODES=512 centered at CENTER=256, supporting N_STEPS 2..255).
//   - Fixed-point arithmetic: unsigned Q8.16 (PRICE_W=24, FRAC_W=16) for spot
//     and option values; unsigned Q0.18 (PROB_W=18) for discounted risk-neutral
//     branch weights (d_u, d_m, d_d); signed Q7.16 for Delta.
//   - Dual-banked Ping/Pong & Even/Odd Spot-Price synchronous BRAMs (64 lanes
//     x 8 chunks x 24b each) delivering 64 nodes/cycle with 1D streaming halo
//     alignment per stage and exact time-aligned intrinsic payoff evaluation.
//   - Auto terminal payoff initialization, early-exercise node counter over
//     the active trinomial cone, root lattice capture (t=0,1,2), and an
//     iterative restoring divider for Q7.16 Delta plus Theta/Gamma numerators.
//   - Narrow memory-mapped host interface (132 total I/O pins).
// ============================================================================

module trinomial_stage #(
    parameter PRICE_W    = 24,
    parameter PROB_W     = 18,
    parameter PAR_J      = 64,
    parameter NUM_CHUNKS = 8,
    parameter CHUNK_W    = 3,
    parameter LANE_W     = 6,
    parameter CENTER     = 256
) (
    input  wire                        clk,
    input  wire                        rst_n,
    input  wire                        stage_en,
    input  wire [7:0]                  stage_t,
    input  wire                        cfg_american,
    input  wire [PROB_W-1:0]           cfg_du,
    input  wire [PROB_W-1:0]           cfg_dm,
    input  wire [PROB_W-1:0]           cfg_dd,
    input  wire [PAR_J*PRICE_W-1:0]    v_intr_bus,
    input  wire                        in_valid,
    input  wire [CHUNK_W-1:0]          in_chunk,
    input  wire [PAR_J*PRICE_W-1:0]    in_data,
    output reg                         out_valid,
    output reg  [CHUNK_W-1:0]          out_chunk,
    output wire [PAR_J*PRICE_W-1:0]    out_data,
    output reg                         early_cnt_valid,
    output reg  [6:0]                  early_cnt
);
    localparam PROD_W   = PRICE_W + PROB_W;        // 42 bits
    localparam SUM_W    = PROD_W + 2;              // 44 bits
    localparam IDX_W    = CHUNK_W + LANE_W;        // 9 bits
    localparam [SUM_W-1:0] ROUND_HALF = ({{(SUM_W-1){1'b0}}, 1'b1} << (PROB_W - 1));
    localparam [CHUNK_W-1:0] LAST_CHUNK = NUM_CHUNKS - 1;

    // ------------------------------------------------------------------------
    // Cycle 1: 1D Streaming Halo Alignment Register
    // ------------------------------------------------------------------------
    reg                     hold_valid;
    reg [CHUNK_W-1:0]       hold_chunk;
    reg [PAR_J*PRICE_W-1:0] hold_data;
    reg [PRICE_W-1:0]       prev_right;

    always @(posedge clk) begin
        if (!rst_n) begin
            hold_valid <= 1'b0;
            hold_chunk <= {CHUNK_W{1'b0}};
            hold_data  <= {(PAR_J*PRICE_W){1'b0}};
            prev_right <= {PRICE_W{1'b0}};
        end else begin
            hold_valid <= in_valid;
            hold_chunk <= in_chunk;
            hold_data  <= in_data;
            if (hold_valid)
                prev_right <= hold_data[(PAR_J-1)*PRICE_W +: PRICE_W];
        end
    end

    // Pipeline control signals (P1 -> P2 -> OUT)
    reg               valid_p1;
    reg [CHUNK_W-1:0] chunk_p1;
    reg               valid_p2;
    reg [CHUNK_W-1:0] chunk_p2;

    always @(posedge clk) begin
        if (!rst_n) begin
            valid_p1  <= 1'b0;
            chunk_p1  <= {CHUNK_W{1'b0}};
            valid_p2  <= 1'b0;
            chunk_p2  <= {CHUNK_W{1'b0}};
            out_valid <= 1'b0;
            out_chunk <= {CHUNK_W{1'b0}};
        end else begin
            valid_p1  <= hold_valid;
            chunk_p1  <= hold_chunk;
            valid_p2  <= valid_p1;
            chunk_p2  <= chunk_p1;
            out_valid <= valid_p2;
            out_chunk <= chunk_p2;
        end
    end

    // ------------------------------------------------------------------------
    // Parallel Spatial Nodes (PAR_J = 64 lanes)
    //   P1: 3x unsigned 24x18 multipliers (d_u * V[j+1], d_m * V[j], d_d * V[j-1])
    //   P2: 3-way sum + round-to-nearest + saturate -> V_cont
    //   OUT: American early-exercise max + stage_en bypass
    // ------------------------------------------------------------------------
    wire [PAR_J-1:0] early_flag_r;

    genvar gi;
    generate
        for (gi = 0; gi < PAR_J; gi = gi + 1) begin : gen_lane
            wire [PRICE_W-1:0] v_mid_w;
            wire [PRICE_W-1:0] v_left_w;
            wire [PRICE_W-1:0] v_right_w;

            assign v_mid_w = hold_data[gi*PRICE_W +: PRICE_W];

            if (gi == 0) begin : gen_left_edge
                assign v_left_w = (hold_chunk == {CHUNK_W{1'b0}})
                                ? {PRICE_W{1'b0}} : prev_right;
            end else begin : gen_left_int
                assign v_left_w = hold_data[(gi-1)*PRICE_W +: PRICE_W];
            end

            if (gi == PAR_J - 1) begin : gen_right_edge
                assign v_right_w = (hold_chunk == LAST_CHUNK)
                                 ? {PRICE_W{1'b0}} : in_data[0 +: PRICE_W];
            end else begin : gen_right_int
                assign v_right_w = hold_data[(gi+1)*PRICE_W +: PRICE_W];
            end

            // Stage P1: Multiplier outputs + bypass value
            reg [PROD_W-1:0]  pu_r;
            reg [PROD_W-1:0]  pm_r;
            reg [PROD_W-1:0]  pd_r;
            reg [PRICE_W-1:0] vbyp_p1_r;

            always @(posedge clk) begin
                pu_r      <= v_right_w * cfg_du;
                pm_r      <= v_mid_w   * cfg_dm;
                pd_r      <= v_left_w  * cfg_dd;
                vbyp_p1_r <= v_mid_w;
            end

            // Stage P2: 3-way discounted sum + rounding + saturation
            wire [PROD_W:0]   sum_um_w  = {1'b0, pu_r} + {1'b0, pm_r};
            wire [SUM_W-1:0]  sum_all_w = {1'b0, sum_um_w} + {2'b00, pd_r} + ROUND_HALF;
            wire [PRICE_W-1:0] v_cont_w = (sum_all_w[SUM_W-1:PROD_W] != 2'b00)
                                        ? {PRICE_W{1'b1}}
                                        : sum_all_w[PROD_W-1:PROB_W];

            reg [PRICE_W-1:0] v_cont_p2_r;
            reg [PRICE_W-1:0] vbyp_p2_r;

            always @(posedge clk) begin
                v_cont_p2_r <= v_cont_w;
                vbyp_p2_r   <= vbyp_p1_r;
            end

            // Stage OUT: Intrinsic comparison, American max, stage bypass, in-cone flag
            wire [PRICE_W-1:0] v_intr_w = v_intr_bus[gi*PRICE_W +: PRICE_W];
            wire               is_early_w = cfg_american && (v_intr_w > v_cont_p2_r);
            wire [PRICE_W-1:0] v_step_w   = is_early_w ? v_intr_w : v_cont_p2_r;
            wire [PRICE_W-1:0] v_next_w   = stage_en ? v_step_w : vbyp_p2_r;

            wire [IDX_W-1:0]   j_idx_w  = {chunk_p2, gi[LANE_W-1:0]};
            wire [IDX_W-1:0]   dist_j_w = (j_idx_w >= CENTER[IDX_W-1:0])
                                        ? (j_idx_w - CENTER[IDX_W-1:0])
                                        : (CENTER[IDX_W-1:0] - j_idx_w);
            wire               in_cone_w = (dist_j_w <= {{(IDX_W-8){1'b0}}, stage_t});

            reg [PRICE_W-1:0]  out_lane_r;
            reg                early_lane_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    out_lane_r   <= {PRICE_W{1'b0}};
                    early_lane_r <= 1'b0;
                end else begin
                    out_lane_r   <= v_next_w;
                    early_lane_r <= valid_p2 && stage_en && is_early_w && in_cone_w;
                end
            end

            assign out_data[gi*PRICE_W +: PRICE_W] = out_lane_r;
            assign early_flag_r[gi]                = early_lane_r;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Pipelined 64-bit Popcount for Early-Exercise Counter (2 cycles)
    // ------------------------------------------------------------------------
    reg       pc_v1;
    reg [3:0] pc_grp [0:7];

    integer g;
    always @(posedge clk) begin
        if (!rst_n) begin
            pc_v1           <= 1'b0;
            early_cnt_valid <= 1'b0;
            early_cnt       <= 7'd0;
            for (g = 0; g < 8; g = g + 1)
                pc_grp[g] <= 4'd0;
        end else begin
            pc_v1 <= out_valid && stage_en;
            for (g = 0; g < 8; g = g + 1) begin
                pc_grp[g] <= {3'b0, early_flag_r[g*8 + 0]}
                           + {3'b0, early_flag_r[g*8 + 1]}
                           + {3'b0, early_flag_r[g*8 + 2]}
                           + {3'b0, early_flag_r[g*8 + 3]}
                           + {3'b0, early_flag_r[g*8 + 4]}
                           + {3'b0, early_flag_r[g*8 + 5]}
                           + {3'b0, early_flag_r[g*8 + 6]}
                           + {3'b0, early_flag_r[g*8 + 7]};
            end
            early_cnt_valid <= pc_v1;
            early_cnt <= ({3'b0, pc_grp[0]} + {3'b0, pc_grp[1]})
                       + ({3'b0, pc_grp[2]} + {3'b0, pc_grp[3]})
                       + ({3'b0, pc_grp[4]} + {3'b0, pc_grp[5]})
                       + ({3'b0, pc_grp[6]} + {3'b0, pc_grp[7]});
        end
    end
endmodule


module trinomial_am_option #(
    parameter PRICE_W    = 24,
    parameter FRAC_W     = 16,
    parameter PROB_W     = 18,
    parameter UNROLL_T   = 32,
    parameter PAR_J      = 64,
    parameter NUM_CHUNKS = 8,
    parameter CHUNK_W    = 3,
    parameter LANE_W     = 6
) (
    input  wire               clk,
    input  wire               rst_n,

    // Narrow host write / lattice-readout interface
    input  wire               spot_we,
    input  wire               cfg_we,
    input  wire [8:0]         host_addr,   // spot_idx / cfg_addr / lattice rd_idx
    input  wire [PRICE_W-1:0] host_wdata,
    input  wire               start,
    input  wire [1:0]         aux_sel,     // 0:theta_num, 1:gamma_num, 2:lattice_rdata

    // Status & outputs (132 total pins)
    output reg                busy,
    output reg                done,
    output reg  [PRICE_W-1:0] opt_price,
    output reg  [PRICE_W-1:0] opt_delta,
    output reg  [15:0]        early_ex_cnt,
    output reg  [PRICE_W+1:0] aux_rdata
);
    localparam MAX_NODES    = NUM_CHUNKS * PAR_J;          // 512
    localparam CENTER       = MAX_NODES >> 1;              // 256
    localparam CENTER_CHUNK = NUM_CHUNKS >> 1;             // 4
    localparam STAGE_LAT    = 4;
    localparam PASS_END_CYC = 1 + NUM_CHUNKS + (STAGE_LAT * UNROLL_T) + 6;
    localparam DIV_BITS     = PRICE_W + FRAC_W + 1;        // 41 bits (1 extra round bit)

    // FSM states
    localparam [2:0] ST_IDLE = 3'd0;
    localparam [2:0] ST_INIT = 3'd1;
    localparam [2:0] ST_PASS = 3'd2;
    localparam [2:0] ST_PREP = 3'd3;
    localparam [2:0] ST_DIV  = 3'd4;

    reg [2:0] state;

    // ------------------------------------------------------------------------
    // Configuration registers & cached root spot prices (CENTER-2 .. CENTER+2)
    //   cfg_addr 0: cfg_strike[23:0]
    //   cfg_addr 1: cfg_du[17:0]
    //   cfg_addr 2: cfg_dm[17:0]
    //   cfg_addr 3: cfg_dd[17:0]
    //   cfg_addr 4: {cfg_american, cfg_is_put, cfg_n_steps[7:0]}
    // ------------------------------------------------------------------------
    reg [PRICE_W-1:0] cfg_strike;
    reg [PROB_W-1:0]  cfg_du;
    reg [PROB_W-1:0]  cfg_dm;
    reg [PROB_W-1:0]  cfg_dd;
    reg [7:0]         cfg_n_steps;
    reg               cfg_is_put;
    reg               cfg_american;

    reg [PRICE_W-1:0] spot_m1;
    reg [PRICE_W-1:0] spot_p1;

    wire [CHUNK_W-1:0] host_chunk = host_addr[CHUNK_W+LANE_W-1:LANE_W];
    wire [LANE_W-1:0]  host_lane  = host_addr[LANE_W-1:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            cfg_strike   <= {PRICE_W{1'b0}};
            cfg_du       <= {PROB_W{1'b0}};
            cfg_dm       <= {PROB_W{1'b0}};
            cfg_dd       <= {PROB_W{1'b0}};
            cfg_n_steps  <= 8'd2;
            cfg_is_put   <= 1'b0;
            cfg_american <= 1'b0;
            spot_m1      <= {PRICE_W{1'b0}};
            spot_p1      <= {PRICE_W{1'b0}};
        end else begin
            if (cfg_we && !busy) begin
                case (host_addr[2:0])
                    3'd0: cfg_strike <= host_wdata;
                    3'd1: cfg_du     <= host_wdata[PROB_W-1:0];
                    3'd2: cfg_dm     <= host_wdata[PROB_W-1:0];
                    3'd3: cfg_dd     <= host_wdata[PROB_W-1:0];
                    3'd4: begin
                        cfg_n_steps  <= host_wdata[7:0];
                        cfg_is_put   <= host_wdata[8];
                        cfg_american <= host_wdata[9];
                    end
                    default: ;
                endcase
            end
            if (spot_we && !busy) begin
                if (host_addr == (CENTER - 1)) spot_m1 <= host_wdata;
                if (host_addr == (CENTER + 1)) spot_p1 <= host_wdata;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Pass control & counters
    // ------------------------------------------------------------------------
    reg [3:0]  init_cnt;
    reg [8:0]  pass_cyc;
    reg [7:0]  rem_steps;
    reg        active_buf; // 0: read buf_a -> write buf_b; 1: read buf_b -> write buf_a

    wire [7:0] pass_steps = (rem_steps > UNROLL_T[7:0]) ? UNROLL_T[7:0] : rem_steps;

    // Spot BRAM even/odd read addresses (synchronized to STAGE_LAT = 4, NUM_CHUNKS = 8)
    wire [CHUNK_W-1:0] spot_raddr_even = (state == ST_INIT)
                                       ? init_cnt[CHUNK_W-1:0]
                                       : (pass_cyc[CHUNK_W-1:0] - 3'd2);
    wire [CHUNK_W-1:0] spot_raddr_odd  = (pass_cyc[CHUNK_W-1:0] - 3'd6);

    // Ping/Pong BRAM read/write control
    wire               pass_rd_en   = (state == ST_PASS) && (pass_cyc < NUM_CHUNKS[8:0]);
    wire [CHUNK_W-1:0] pass_rd_addr = pass_cyc[CHUNK_W-1:0];

    wire [CHUNK_W-1:0] buf_a_raddr  = (state == ST_PASS) ? pass_rd_addr : host_chunk;
    wire [CHUNK_W-1:0] buf_b_raddr  = (state == ST_PASS) ? pass_rd_addr : host_chunk;

    // Pipeline stage interconnects
    wire                     stage_valid [0:UNROLL_T];
    wire [CHUNK_W-1:0]       stage_chunk [0:UNROLL_T];
    wire [PAR_J*PRICE_W-1:0] stage_data  [0:UNROLL_T];
    wire                     stage_ec_v  [0:UNROLL_T-1];
    wire [6:0]               stage_ec    [0:UNROLL_T-1];

    // Registered intrinsic payoff buses (1 cycle after Spot BRAM synchronous read)
    wire [PAR_J*PRICE_W-1:0] spot_rdata_even_bus;
    wire [PAR_J*PRICE_W-1:0] spot_rdata_odd_bus;
    wire [PAR_J*PRICE_W-1:0] v_intr_even_bus;
    wire [PAR_J*PRICE_W-1:0] v_intr_odd_bus;

    // Destination write signals
    wire init_wr_en  = (state == ST_INIT) && (init_cnt >= 4'd2) && (init_cnt < (NUM_CHUNKS[3:0] + 4'd2));
    wire [CHUNK_W-1:0] init_wr_addr = init_cnt[CHUNK_W-1:0] - 3'd2;

    wire pass_wr_en  = (state == ST_PASS) && stage_valid[UNROLL_T];
    wire [CHUNK_W-1:0] pass_wr_addr = stage_chunk[UNROLL_T];

    wire                     buf_a_we    = init_wr_en || (pass_wr_en && active_buf);
    wire [CHUNK_W-1:0]       buf_a_waddr = init_wr_en ? init_wr_addr : pass_wr_addr;
    wire [PAR_J*PRICE_W-1:0] buf_a_wdata = init_wr_en ? v_intr_even_bus : stage_data[UNROLL_T];

    wire                     buf_b_we    = pass_wr_en && !active_buf;
    wire [CHUNK_W-1:0]       buf_b_waddr = pass_wr_addr;
    wire [PAR_J*PRICE_W-1:0] buf_b_wdata = stage_data[UNROLL_T];

    wire [PAR_J*PRICE_W-1:0] buf_a_rdata_bus;
    wire [PAR_J*PRICE_W-1:0] buf_b_rdata_bus;

    // ------------------------------------------------------------------------
    // Banked Synchronous BRAMs (64 lanes x 8 chunks x 24b each)
    //   - spot_even_mem & spot_odd_mem: Spot lattice S[j]
    //   - buf_a_mem (Ping) & buf_b_mem (Pong): Option value lattice V[j]
    //   Plus intrinsic payoff registers (V_intr = max(0, K-S) or max(0, S-K))
    // ------------------------------------------------------------------------
    genvar bi;
    generate
        for (bi = 0; bi < PAR_J; bi = bi + 1) begin : gen_bram_bank
            reg [PRICE_W-1:0] spot_even_mem [0:NUM_CHUNKS-1];
            reg [PRICE_W-1:0] spot_odd_mem  [0:NUM_CHUNKS-1];
            reg [PRICE_W-1:0] buf_a_mem     [0:NUM_CHUNKS-1];
            reg [PRICE_W-1:0] buf_b_mem     [0:NUM_CHUNKS-1];

            reg [PRICE_W-1:0] spot_even_q;
            reg [PRICE_W-1:0] spot_odd_q;
            reg [PRICE_W-1:0] buf_a_q;
            reg [PRICE_W-1:0] buf_b_q;

            wire lane_spot_we = spot_we && !busy && (host_lane == bi[LANE_W-1:0]);

            always @(posedge clk) begin
                if (lane_spot_we)
                    spot_even_mem[host_chunk] <= host_wdata;
                spot_even_q <= spot_even_mem[spot_raddr_even];
            end

            always @(posedge clk) begin
                if (lane_spot_we)
                    spot_odd_mem[host_chunk] <= host_wdata;
                spot_odd_q <= spot_odd_mem[spot_raddr_odd];
            end

            always @(posedge clk) begin
                if (buf_a_we)
                    buf_a_mem[buf_a_waddr] <= buf_a_wdata[bi*PRICE_W +: PRICE_W];
                buf_a_q <= buf_a_mem[buf_a_raddr];
            end

            always @(posedge clk) begin
                if (buf_b_we)
                    buf_b_mem[buf_b_waddr] <= buf_b_wdata[bi*PRICE_W +: PRICE_W];
                buf_b_q <= buf_b_mem[buf_b_raddr];
            end

            assign spot_rdata_even_bus[bi*PRICE_W +: PRICE_W] = spot_even_q;
            assign spot_rdata_odd_bus[bi*PRICE_W +: PRICE_W]  = spot_odd_q;
            assign buf_a_rdata_bus[bi*PRICE_W +: PRICE_W]     = buf_a_q;
            assign buf_b_rdata_bus[bi*PRICE_W +: PRICE_W]     = buf_b_q;

            // Registered intrinsic payoff (even & odd phases)
            wire [PRICE_W-1:0] intr_even_c = cfg_is_put
                ? ((cfg_strike > spot_even_q) ? (cfg_strike - spot_even_q) : {PRICE_W{1'b0}})
                : ((spot_even_q > cfg_strike) ? (spot_even_q - cfg_strike) : {PRICE_W{1'b0}});

            wire [PRICE_W-1:0] intr_odd_c = cfg_is_put
                ? ((cfg_strike > spot_odd_q) ? (cfg_strike - spot_odd_q) : {PRICE_W{1'b0}})
                : ((spot_odd_q > cfg_strike) ? (spot_odd_q - cfg_strike) : {PRICE_W{1'b0}});

            reg [PRICE_W-1:0] intr_even_r;
            reg [PRICE_W-1:0] intr_odd_r;

            always @(posedge clk) begin
                intr_even_r <= intr_even_c;
                intr_odd_r  <= intr_odd_c;
            end

            assign v_intr_even_bus[bi*PRICE_W +: PRICE_W] = intr_even_r;
            assign v_intr_odd_bus[bi*PRICE_W +: PRICE_W]  = intr_odd_r;
        end
    endgenerate

    // Stage 0 input registration (aligned to synchronous Ping/Pong BRAM read)
    reg               in0_valid_r;
    reg [CHUNK_W-1:0] in0_chunk_r;

    always @(posedge clk) begin
        if (!rst_n) begin
            in0_valid_r <= 1'b0;
            in0_chunk_r <= {CHUNK_W{1'b0}};
        end else begin
            in0_valid_r <= pass_rd_en;
            in0_chunk_r <= pass_rd_addr;
        end
    end

    assign stage_valid[0] = in0_valid_r;
    assign stage_chunk[0] = in0_chunk_r;
    assign stage_data[0]  = active_buf ? buf_b_rdata_bus : buf_a_rdata_bus;

    // ------------------------------------------------------------------------
    // UNROLL_T = 32 Cascaded Systolic Backward-Induction Stages
    // ------------------------------------------------------------------------
    wire [UNROLL_T-1:0] stg_en_vec;
    wire [7:0]          stg_t_vec [0:UNROLL_T-1];

    genvar si;
    generate
        for (si = 0; si < UNROLL_T; si = si + 1) begin : gen_stage
            assign stg_en_vec[si] = (si[7:0] < pass_steps);
            assign stg_t_vec[si]  = rem_steps - 8'd1 - si[7:0];

            wire [PAR_J*PRICE_W-1:0] stg_v_intr = (si % 2 == 0)
                                                ? v_intr_even_bus
                                                : v_intr_odd_bus;

            trinomial_stage #(
                .PRICE_W    (PRICE_W),
                .PROB_W     (PROB_W),
                .PAR_J      (PAR_J),
                .NUM_CHUNKS (NUM_CHUNKS),
                .CHUNK_W    (CHUNK_W),
                .LANE_W     (LANE_W),
                .CENTER     (CENTER)
            ) u_stage (
                .clk             (clk),
                .rst_n           (rst_n),
                .stage_en        (stg_en_vec[si]),
                .stage_t         (stg_t_vec[si]),
                .cfg_american    (cfg_american),
                .cfg_du          (cfg_du),
                .cfg_dm          (cfg_dm),
                .cfg_dd          (cfg_dd),
                .v_intr_bus      (stg_v_intr),
                .in_valid        (stage_valid[si]),
                .in_chunk        (stage_chunk[si]),
                .in_data         (stage_data[si]),
                .out_valid       (stage_valid[si+1]),
                .out_chunk       (stage_chunk[si+1]),
                .out_data        (stage_data[si+1]),
                .early_cnt_valid (stage_ec_v[si]),
                .early_cnt       (stage_ec[si])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Root Lattice Capture (t=0, t=1, t=2 around CENTER=256)
    //   Use generate-wired OR-reduction so all sensitivity is pure Verilog-2005
    // ------------------------------------------------------------------------
    reg [PRICE_W-1:0] v_t0_0;
    reg [PRICE_W-1:0] v_t1_m1, v_t1_0, v_t1_p1;
    reg [PRICE_W-1:0] v_t2_m2, v_t2_0, v_t2_p2;

    wire [UNROLL_T:0]               hit_t0_c4_or;
    wire [UNROLL_T:0]               hit_t1_c3_or;
    wire [UNROLL_T:0]               hit_t1_c4_or;
    wire [UNROLL_T:0]               hit_t2_c3_or;
    wire [UNROLL_T:0]               hit_t2_c4_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t0_0_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t1_m1_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t1_0_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t1_p1_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t2_m2_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t2_0_or;
    wire [(UNROLL_T+1)*PRICE_W-1:0] tap_t2_p2_or;

    assign hit_t0_c4_or[0]            = 1'b0;
    assign hit_t1_c3_or[0]            = 1'b0;
    assign hit_t1_c4_or[0]            = 1'b0;
    assign hit_t2_c3_or[0]            = 1'b0;
    assign hit_t2_c4_or[0]            = 1'b0;
    assign tap_t0_0_or[0 +: PRICE_W]  = {PRICE_W{1'b0}};
    assign tap_t1_m1_or[0 +: PRICE_W] = {PRICE_W{1'b0}};
    assign tap_t1_0_or[0 +: PRICE_W]  = {PRICE_W{1'b0}};
    assign tap_t1_p1_or[0 +: PRICE_W] = {PRICE_W{1'b0}};
    assign tap_t2_m2_or[0 +: PRICE_W] = {PRICE_W{1'b0}};
    assign tap_t2_0_or[0 +: PRICE_W]  = {PRICE_W{1'b0}};
    assign tap_t2_p2_or[0 +: PRICE_W] = {PRICE_W{1'b0}};

    localparam [CHUNK_W-1:0] C_CHUNK    = CENTER_CHUNK;
    localparam [CHUNK_W-1:0] C_CHUNK_M1 = CENTER_CHUNK - 1;

    genvar ti;
    generate
        for (ti = 0; ti < UNROLL_T; ti = ti + 1) begin : gen_root_tap
            wire s_act = stage_valid[ti+1] && stg_en_vec[ti];
            wire h_t0_c4 = s_act && (stg_t_vec[ti] == 8'd0) && (stage_chunk[ti+1] == C_CHUNK);
            wire h_t1_c3 = s_act && (stg_t_vec[ti] == 8'd1) && (stage_chunk[ti+1] == C_CHUNK_M1);
            wire h_t1_c4 = s_act && (stg_t_vec[ti] == 8'd1) && (stage_chunk[ti+1] == C_CHUNK);
            wire h_t2_c3 = s_act && (stg_t_vec[ti] == 8'd2) && (stage_chunk[ti+1] == C_CHUNK_M1);
            wire h_t2_c4 = s_act && (stg_t_vec[ti] == 8'd2) && (stage_chunk[ti+1] == C_CHUNK);

            assign hit_t0_c4_or[ti+1] = hit_t0_c4_or[ti] | h_t0_c4;
            assign hit_t1_c3_or[ti+1] = hit_t1_c3_or[ti] | h_t1_c3;
            assign hit_t1_c4_or[ti+1] = hit_t1_c4_or[ti] | h_t1_c4;
            assign hit_t2_c3_or[ti+1] = hit_t2_c3_or[ti] | h_t2_c3;
            assign hit_t2_c4_or[ti+1] = hit_t2_c4_or[ti] | h_t2_c4;

            assign tap_t0_0_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t0_0_or[ti*PRICE_W +: PRICE_W]
                | (h_t0_c4 ? stage_data[ti+1][0*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t1_m1_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t1_m1_or[ti*PRICE_W +: PRICE_W]
                | (h_t1_c3 ? stage_data[ti+1][(PAR_J-1)*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t1_0_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t1_0_or[ti*PRICE_W +: PRICE_W]
                | (h_t1_c4 ? stage_data[ti+1][0*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t1_p1_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t1_p1_or[ti*PRICE_W +: PRICE_W]
                | (h_t1_c4 ? stage_data[ti+1][1*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t2_m2_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t2_m2_or[ti*PRICE_W +: PRICE_W]
                | (h_t2_c3 ? stage_data[ti+1][(PAR_J-2)*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t2_0_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t2_0_or[ti*PRICE_W +: PRICE_W]
                | (h_t2_c4 ? stage_data[ti+1][0*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
            assign tap_t2_p2_or[(ti+1)*PRICE_W +: PRICE_W] = tap_t2_p2_or[ti*PRICE_W +: PRICE_W]
                | (h_t2_c4 ? stage_data[ti+1][2*PRICE_W +: PRICE_W] : {PRICE_W{1'b0}});
        end
    endgenerate

    wire               hit_t0_c4 = hit_t0_c4_or[UNROLL_T];
    wire               hit_t1_c3 = hit_t1_c3_or[UNROLL_T];
    wire               hit_t1_c4 = hit_t1_c4_or[UNROLL_T];
    wire               hit_t2_c3 = hit_t2_c3_or[UNROLL_T];
    wire               hit_t2_c4 = hit_t2_c4_or[UNROLL_T];
    wire [PRICE_W-1:0] tap_t0_0  = tap_t0_0_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t1_m1 = tap_t1_m1_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t1_0  = tap_t1_0_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t1_p1 = tap_t1_p1_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t2_m2 = tap_t2_m2_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t2_0  = tap_t2_0_or[UNROLL_T*PRICE_W +: PRICE_W];
    wire [PRICE_W-1:0] tap_t2_p2 = tap_t2_p2_or[UNROLL_T*PRICE_W +: PRICE_W];

    always @(posedge clk) begin
        if (!rst_n) begin
            v_t0_0  <= {PRICE_W{1'b0}};
            v_t1_m1 <= {PRICE_W{1'b0}};
            v_t1_0  <= {PRICE_W{1'b0}};
            v_t1_p1 <= {PRICE_W{1'b0}};
            v_t2_m2 <= {PRICE_W{1'b0}};
            v_t2_0  <= {PRICE_W{1'b0}};
            v_t2_p2 <= {PRICE_W{1'b0}};
        end else if (state == ST_INIT) begin
            // Handle N_STEPS == 2 where t=2 is the terminal payoff
            if (init_wr_en && (cfg_n_steps == 8'd2)) begin
                if (init_wr_addr == C_CHUNK_M1)
                    v_t2_m2 <= v_intr_even_bus[(PAR_J-2)*PRICE_W +: PRICE_W];
                if (init_wr_addr == C_CHUNK) begin
                    v_t2_0  <= v_intr_even_bus[0*PRICE_W +: PRICE_W];
                    v_t2_p2 <= v_intr_even_bus[2*PRICE_W +: PRICE_W];
                end
            end
        end else if (state == ST_PASS) begin
            if (hit_t0_c4) v_t0_0  <= tap_t0_0;
            if (hit_t1_c3) v_t1_m1 <= tap_t1_m1;
            if (hit_t1_c4) begin
                v_t1_0  <= tap_t1_0;
                v_t1_p1 <= tap_t1_p1;
            end
            if (hit_t2_c3) v_t2_m2 <= tap_t2_m2;
            if (hit_t2_c4) begin
                v_t2_0  <= tap_t2_0;
                v_t2_p2 <= tap_t2_p2;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Pipelined Adder Tree for Early-Exercise Counter across UNROLL_T Stages
    // ------------------------------------------------------------------------
    localparam HALF_T  = UNROLL_T >> 1;   // 16
    localparam QUART_T = UNROLL_T >> 2;   // 8

    reg [7:0]  ec_l1 [0:HALF_T-1];
    reg [8:0]  ec_l2 [0:QUART_T-1];
    reg [11:0] ec_l3;

    integer ei;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (ei = 0; ei < HALF_T; ei = ei + 1)
                ec_l1[ei] <= 8'd0;
            for (ei = 0; ei < QUART_T; ei = ei + 1)
                ec_l2[ei] <= 9'd0;
            ec_l3        <= 12'd0;
            early_ex_cnt <= 16'd0;
        end else if ((state == ST_IDLE) && start) begin
            for (ei = 0; ei < HALF_T; ei = ei + 1)
                ec_l1[ei] <= 8'd0;
            for (ei = 0; ei < QUART_T; ei = ei + 1)
                ec_l2[ei] <= 9'd0;
            ec_l3        <= 12'd0;
            early_ex_cnt <= 16'd0;
        end else begin
            for (ei = 0; ei < HALF_T; ei = ei + 1) begin
                ec_l1[ei] <= (stage_ec_v[2*ei]   ? {1'b0, stage_ec[2*ei]}   : 8'd0)
                           + (stage_ec_v[2*ei+1] ? {1'b0, stage_ec[2*ei+1]} : 8'd0);
            end
            for (ei = 0; ei < QUART_T; ei = ei + 1) begin
                ec_l2[ei] <= {1'b0, ec_l1[2*ei]} + {1'b0, ec_l1[2*ei+1]};
            end
            ec_l3 <= ({3'b0, ec_l2[0]} + {3'b0, ec_l2[1]})
                   + ({3'b0, ec_l2[2]} + {3'b0, ec_l2[3]})
                   + ({3'b0, ec_l2[4]} + {3'b0, ec_l2[5]})
                   + ({3'b0, ec_l2[6]} + {3'b0, ec_l2[7]});
            if (state == ST_PASS)
                early_ex_cnt <= early_ex_cnt + {4'b0, ec_l3};
        end
    end

    // ------------------------------------------------------------------------
    // Greeks & Iterative Restoring Divider (Q7.16 Delta)
    // ------------------------------------------------------------------------
    reg signed [PRICE_W:0]   opt_theta_num;
    reg signed [PRICE_W+1:0] opt_gamma_num;

    reg                 div_neg;
    reg [DIV_BITS-1:0]  div_dividend;
    reg [PRICE_W-1:0]   div_den;
    reg [PRICE_W:0]     div_rem;
    reg [DIV_BITS-1:0]  div_quot;
    reg [5:0]           div_cnt;

    wire signed [PRICE_W:0] delta_diff_w = $signed({1'b0, v_t1_p1}) - $signed({1'b0, v_t1_m1});
    wire [PRICE_W:0]        delta_abs_w  = delta_diff_w[PRICE_W]
                                         ? (~delta_diff_w + {{PRICE_W{1'b0}}, 1'b1})
                                         : delta_diff_w;
    wire [PRICE_W:0]        div_rem_next = {div_rem[PRICE_W-1:0], div_dividend[DIV_BITS-1]};
    wire                    div_ge       = (div_rem_next >= {1'b0, div_den});
    wire [DIV_BITS-1:0]     div_quot_rnd = (div_quot + {{(DIV_BITS-1){1'b0}}, 1'b1}) >> 1;
    wire [PRICE_W-2:0]      div_quot_sat = (|div_quot_rnd[DIV_BITS-2:PRICE_W-1])
                                         ? {(PRICE_W-1){1'b1}}
                                         : div_quot_rnd[PRICE_W-2:0];

    // ------------------------------------------------------------------------
    // Main Control FSM
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            busy          <= 1'b0;
            done          <= 1'b0;
            init_cnt      <= 4'd0;
            pass_cyc      <= 9'd0;
            rem_steps     <= 8'd0;
            active_buf    <= 1'b0;
            opt_price     <= {PRICE_W{1'b0}};
            opt_delta     <= {PRICE_W{1'b0}};
            opt_theta_num <= {(PRICE_W+1){1'b0}};
            opt_gamma_num <= {(PRICE_W+2){1'b0}};
            div_neg       <= 1'b0;
            div_dividend  <= {DIV_BITS{1'b0}};
            div_den       <= {{(PRICE_W-1){1'b0}}, 1'b1};
            div_rem       <= {(PRICE_W+1){1'b0}};
            div_quot      <= {DIV_BITS{1'b0}};
            div_cnt       <= 6'd0;
        end else begin
            case (state)
                ST_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        done       <= 1'b0;
                        busy       <= 1'b1;
                        init_cnt   <= 4'd0;
                        active_buf <= 1'b0;
                        rem_steps  <= (cfg_n_steps < 8'd2) ? 8'd2 : cfg_n_steps;
                        state      <= ST_INIT;
                    end
                end

                ST_INIT: begin
                    if (init_cnt == (NUM_CHUNKS[3:0] + 4'd1)) begin
                        pass_cyc <= 9'd0;
                        state    <= ST_PASS;
                    end else begin
                        init_cnt <= init_cnt + 4'd1;
                    end
                end

                ST_PASS: begin
                    if (pass_cyc == PASS_END_CYC[8:0]) begin
                        active_buf <= ~active_buf;
                        if (rem_steps <= UNROLL_T[7:0]) begin
                            rem_steps <= 8'd0;
                            state     <= ST_PREP;
                        end else begin
                            rem_steps <= rem_steps - UNROLL_T[7:0];
                            pass_cyc  <= 9'd0;
                        end
                    end else begin
                        pass_cyc <= pass_cyc + 9'd1;
                    end
                end

                ST_PREP: begin
                    opt_price     <= v_t0_0;
                    opt_theta_num <= $signed({1'b0, v_t1_0}) - $signed({1'b0, v_t0_0});
                    opt_gamma_num <= $signed({2'b00, v_t2_p2})
                                   + $signed({2'b00, v_t2_m2})
                                   - $signed({1'b0, v_t2_0, 1'b0});
                    div_neg       <= delta_diff_w[PRICE_W];
                    div_dividend  <= {delta_abs_w[PRICE_W-1:0], {(FRAC_W+1){1'b0}}};
                    div_den       <= (spot_p1 > spot_m1) ? (spot_p1 - spot_m1) : {{(PRICE_W-1){1'b0}}, 1'b1};
                    div_rem       <= {(PRICE_W+1){1'b0}};
                    div_quot      <= {DIV_BITS{1'b0}};
                    div_cnt       <= DIV_BITS[5:0];
                    state         <= ST_DIV;
                end

                ST_DIV: begin
                    if (div_cnt != 6'd0) begin
                        div_rem      <= div_ge ? (div_rem_next - {1'b0, div_den}) : div_rem_next;
                        div_quot     <= {div_quot[DIV_BITS-2:0], div_ge};
                        div_dividend <= {div_dividend[DIV_BITS-2:0], 1'b0};
                        div_cnt      <= div_cnt - 6'd1;
                    end else begin
                        opt_delta <= div_neg
                                   ? (~{1'b0, div_quot_sat} + {{(PRICE_W-1){1'b0}}, 1'b1})
                                   : {1'b0, div_quot_sat};
                        busy      <= 1'b0;
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Synchronous Lattice Readout & Auxiliary Output Mux
    // ------------------------------------------------------------------------
    reg [LANE_W-1:0] rd_lane_r;
    always @(posedge clk) begin
        if (!rst_n)
            rd_lane_r <= {LANE_W{1'b0}};
        else
            rd_lane_r <= host_lane;
    end

    wire [PAR_J*PRICE_W-1:0] final_buf_bus = active_buf ? buf_b_rdata_bus : buf_a_rdata_bus;
    reg  [PRICE_W-1:0]       lattice_rdata;

    integer ri;
    always @(*) begin
        lattice_rdata = {PRICE_W{1'b0}};
        for (ri = 0; ri < PAR_J; ri = ri + 1) begin
            if (rd_lane_r == ri[LANE_W-1:0])
                lattice_rdata = final_buf_bus[ri*PRICE_W +: PRICE_W];
        end
    end

    always @(*) begin
        case (aux_sel)
            2'd0:    aux_rdata = {opt_theta_num[PRICE_W], opt_theta_num};
            2'd1:    aux_rdata = opt_gamma_num;
            2'd2:    aux_rdata = {2'b00, lattice_rdata};
            default: aux_rdata = {2'b00, v_t1_0};
        endcase
    end
endmodule
