// Real-Time Tokamak MHD Plasma Equilibrium & Flux-Surface Reconstructor
//
// Reconstructs poloidal and toroidal magnetic-confinement flux surfaces across
// N_GRID parallel spatial flux-grid BRAM engines (512 at default) by evaluating
// BASIS_DEPTH (65,536) 64-probe Green's-function equilibrium basis rows against
// broadcast Mirnov poloidal pickup and toroidal/saddle coil measurement vectors:
//   psi_pol(g, s) = sum_{k=0}^{N_PROBES-1} G(g, s, k) * b_pol(k)
//   psi_tor(g, s) = sum_{k=0}^{N_PROBES-1} G(g, s, k) * b_tor(k)
//
// Each grid engine maintains:
//   - Input Green's-function kernel BRAM (BASIS_DEPTH x N_PROBES*W bits, 1W1R sync)
//   - 2 * N_PROBES parallel signed WxW multipliers (65,536 6x6 multipliers total)
//   - Two reset-free LOG_PROBES-stage pipelined signed binary adder trees
//   - Output poloidal-flux BRAM (BASIS_DEPTH x 16 bits, 1W1R sync) storing
//     psi_pol[17:2] at default SUM_W=18 (sign-extended psi_pol when SUM_W < 16)
//   - Magnetic-axis peak tracker (best_pol, best_tor, best_id; strict '>' breaks
//     ties toward lowest basis-state ID; handles all-negative flux scans)
//
// A single shared 2-stage registered readout mux (32 groups of 16 -> 1 at
// N_GRID=512) feeds ONE unrolled 16-step combinational restoring divider that
// computes the normalized MHD safety factor q in signed 14-bit Q5.8 format:
//   q_factor = clamp(sign * floor((|best_tor| << 8) / max(1, |best_pol|)),
//                    -8191, +8191)
//
// Host interface (176 I/O pins at default parameters):
//   - Kernel loader: shift N_PROBES signed W-bit coefficients (probe 0 first,
//     probe N_PROBES-1 last) via kern_shift_en + kern_data, then pulse
//     kern_commit with kern_grid and kern_addr while !busy.
//   - Coil loader: pulse coil_we with coil_sel (0=poloidal, 1=toroidal),
//     coil_idx, and coil_data to update the broadcast coil vectors.
//   - Scan control: pulse start with n_states (0..BASIS_DEPTH); busy stays high
//     until pipeline and readout drain, then done asserts.
//   - Readout: 4-cycle aligned latency from (rd_grid, rd_addr) to
//     (rd_flux_mem, rd_best_pol, rd_best_tor, rd_best_id, rd_q_factor); already
//     settled on the cycle done asserts for steady (rd_grid, rd_addr).

module tokamak_grid_pipe #(
    parameter N_PROBES    = 64,
    parameter LOG_PROBES  = 6,
    parameter W           = 6,
    parameter BASIS_DEPTH = 65536,
    parameter ADDR_W      = 16,
    parameter SUM_W       = 2 * W + LOG_PROBES
) (
    input  wire                        clk,
    input  wire                        kern_we,
    input  wire [ADDR_W-1:0]           kern_wr_addr,
    input  wire [N_PROBES*W-1:0]       kern_wr_data,
    input  wire [ADDR_W-1:0]           scan_addr,
    input  wire [N_PROBES*W-1:0]       b_pol_vec,
    input  wire [N_PROBES*W-1:0]       b_tor_vec,
    input  wire                        clear_best,
    input  wire                        res_valid,
    input  wire                        res_first,
    input  wire [ADDR_W-1:0]           res_id,
    input  wire [ADDR_W-1:0]           flux_rd_addr,
    output reg  [15:0]                 flux_rd,
    output reg  signed [SUM_W-1:0]     best_pol,
    output reg  signed [SUM_W-1:0]     best_tor,
    output reg  [ADDR_W-1:0]           best_id
);
    // -------------------------------------------------------------------------
    // Input Green's-function kernel BRAM (1W1R synchronous, reset-free)
    // -------------------------------------------------------------------------
    reg [N_PROBES*W-1:0] green_mem [0:BASIS_DEPTH-1];
    reg [N_PROBES*W-1:0] green_rd;

    always @(posedge clk) begin
        if (kern_we)
            green_mem[kern_wr_addr] <= kern_wr_data;
        green_rd <= green_mem[scan_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 1: Parallel signed WxW multipliers for poloidal & toroidal flux
    // -------------------------------------------------------------------------
    wire [N_PROBES*SUM_W-1:0] pol_tree [0:LOG_PROBES];
    wire [N_PROBES*SUM_W-1:0] tor_tree [0:LOG_PROBES];

    genvar k;
    generate
        for (k = 0; k < N_PROBES; k = k + 1) begin : gen_probe_mul
            wire signed [W-1:0] g_k  = green_rd[k*W +: W];
            wire signed [W-1:0] bp_k = b_pol_vec[k*W +: W];
            wire signed [W-1:0] bt_k = b_tor_vec[k*W +: W];

            reg signed [2*W-1:0] pp_r;
            reg signed [2*W-1:0] pt_r;

            always @(posedge clk) begin
                pp_r <= g_k * bp_k;
                pt_r <= g_k * bt_k;
            end

            assign pol_tree[0][k*SUM_W +: SUM_W] = {{(SUM_W - 2*W){1'b0}}, pp_r};
            assign tor_tree[0][k*SUM_W +: SUM_W] = {{(SUM_W - 2*W){1'b0}}, pt_r};
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stages 2 .. LOG_PROBES+1: Reset-free pipelined signed binary adder trees
    // -------------------------------------------------------------------------
    genvar lvl, j;
    generate
        for (lvl = 0; lvl < LOG_PROBES; lvl = lvl + 1) begin : gen_tree_lvl
            localparam N_OUT = (N_PROBES >> (lvl + 1));
            localparam IN_W  = 2 * W + lvl;
            localparam OUT_W = 2 * W + lvl + 1;

            for (j = 0; j < N_OUT; j = j + 1) begin : gen_tree_add
                wire [IN_W-1:0] pa = pol_tree[lvl][(2*j)*SUM_W +: IN_W];
                wire [IN_W-1:0] pb = pol_tree[lvl][(2*j + 1)*SUM_W +: IN_W];
                wire [IN_W-1:0] ta = tor_tree[lvl][(2*j)*SUM_W +: IN_W];
                wire [IN_W-1:0] tb = tor_tree[lvl][(2*j + 1)*SUM_W +: IN_W];

                reg [OUT_W-1:0] p_sum_r;
                reg [OUT_W-1:0] t_sum_r;

                always @(posedge clk) begin
                    p_sum_r <= {pa[IN_W-1], pa} + {pb[IN_W-1], pb};
                    t_sum_r <= {ta[IN_W-1], ta} + {tb[IN_W-1], tb};
                end

                if (OUT_W < SUM_W) begin : gen_pad
                    assign pol_tree[lvl + 1][j*SUM_W +: SUM_W] = {{(SUM_W - OUT_W){1'b0}}, p_sum_r};
                    assign tor_tree[lvl + 1][j*SUM_W +: SUM_W] = {{(SUM_W - OUT_W){1'b0}}, t_sum_r};
                end else begin : gen_nopad
                    assign pol_tree[lvl + 1][j*SUM_W +: SUM_W] = p_sum_r;
                    assign tor_tree[lvl + 1][j*SUM_W +: SUM_W] = t_sum_r;
                end
            end
        end
    endgenerate

    wire signed [SUM_W-1:0] psi_pol = pol_tree[LOG_PROBES][SUM_W-1:0];
    wire signed [SUM_W-1:0] psi_tor = tor_tree[LOG_PROBES][SUM_W-1:0];

    // -------------------------------------------------------------------------
    // Output poloidal-flux BRAM (1W1R synchronous, reset-free)
    // Stores psi_pol[17:2] at default SUM_W=18, or sign-extended psi_pol if SUM_W < 16.
    // -------------------------------------------------------------------------
    wire [15:0] psi_pol_q16;
    generate
        if (SUM_W >= 16) begin : gen_flux_trunc
            assign psi_pol_q16 = psi_pol[SUM_W-1 : SUM_W-16];
        end else begin : gen_flux_sext
            assign psi_pol_q16 = {{(16 - SUM_W){psi_pol[SUM_W-1]}}, psi_pol};
        end
    endgenerate

    reg [15:0] flux_mem [0:BASIS_DEPTH-1];

    always @(posedge clk) begin
        if (res_valid)
            flux_mem[res_id] <= psi_pol_q16;
        flux_rd <= flux_mem[flux_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Magnetic-axis peak tracker (lowest ID wins ties; handles all-negative scans)
    // -------------------------------------------------------------------------
    wire pol_gt    = ($signed(psi_pol) > $signed(best_pol));
    wire take_best = res_valid && (res_first || pol_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_pol <= {SUM_W{1'b0}};
            best_tor <= {SUM_W{1'b0}};
            best_id  <= {ADDR_W{1'b0}};
        end else if (take_best) begin
            best_pol <= psi_pol;
            best_tor <= psi_tor;
            best_id  <= res_id;
        end
    end
endmodule


module tokamak_q_div #(
    parameter SUM_W = 18
) (
    input  wire signed [SUM_W-1:0] best_pol,
    input  wire signed [SUM_W-1:0] best_tor,
    output wire signed [13:0]      q_factor
);
    // Unrolled 16-step combinational restoring divider for MHD safety factor q:
    //   q_factor = clamp(sign * floor((|best_tor| << 8) / max(1, |best_pol|)),
    //                    -8191, +8191)
    // Signed 14-bit Q5.8 output. Requires SUM_W >= 9 (18 default, 15 in small TB).
    localparam DIV_STEPS = 16;
    localparam HI_W      = SUM_W - 8;

    wire [SUM_W-1:0] pol_u   = best_pol;
    wire [SUM_W-1:0] tor_u   = best_tor;
    wire             pol_neg = pol_u[SUM_W-1];
    wire             tor_neg = tor_u[SUM_W-1];

    wire [SUM_W-1:0] abs_pol = pol_neg ? (~pol_u + {{(SUM_W-1){1'b0}}, 1'b1}) : pol_u;
    wire [SUM_W-1:0] abs_tor = tor_neg ? (~tor_u + {{(SUM_W-1){1'b0}}, 1'b1}) : tor_u;

    wire             pol_zero = (abs_pol == {SUM_W{1'b0}});
    wire [SUM_W-1:0] denom    = pol_zero ? {{(SUM_W-1){1'b0}}, 1'b1} : abs_pol;

    // Numerator = {abs_tor, 8'd0} = {num_hi, num_lo} with 16-bit num_lo.
    // Numerator >= denom * 2^16 iff init_rem >= denom.
    wire [HI_W-1:0]  num_hi   = abs_tor[SUM_W-1:8];
    wire [15:0]      num_lo   = {abs_tor[7:0], 8'd0};
    wire [SUM_W-1:0] init_rem = {{8{1'b0}}, num_hi};
    wire             ovf_pre  = (init_rem >= denom);

    wire [SUM_W-1:0] rem [0:DIV_STEPS];
    wire [15:0]      q_raw;

    assign rem[0] = init_rem;

    genvar s;
    generate
        for (s = 0; s < DIV_STEPS; s = s + 1) begin : gen_div_step
            wire [SUM_W:0]   rem_sh = {rem[s], num_lo[DIV_STEPS - 1 - s]};
            wire [SUM_W+1:0] trial  = {1'b0, rem_sh} - {2'b00, denom};
            assign q_raw[DIV_STEPS - 1 - s] = ~trial[SUM_W+1];
            assign rem[s + 1]               = trial[SUM_W+1] ? rem_sh[SUM_W-1:0] : trial[SUM_W-1:0];
        end
    endgenerate

    wire        q_ovf    = ovf_pre || (|q_raw[15:13]);
    wire [12:0] mag_13   = q_ovf ? 13'd8191 : q_raw[12:0];
    wire        sign_neg = (tor_neg ^ pol_neg) && (mag_13 != 13'd0);

    wire signed [13:0] mag_s = $signed({1'b0, mag_13});
    assign q_factor = sign_neg ? -mag_s : mag_s;
endmodule


module tokamak_mhd_recon #(
    parameter N_GRID      = 512,
    parameter GRID_W      = 9,
    parameter N_PROBES    = 64,
    parameter LOG_PROBES  = 6,
    parameter W           = 6,
    parameter BASIS_DEPTH = 65536,
    parameter ADDR_W      = 16,
    parameter SUM_W       = 2 * W + LOG_PROBES
) (
    input  wire                    clk,
    input  wire                    rst,
    // Green's-function kernel shift-in loader
    input  wire                    kern_shift_en,
    input  wire [W-1:0]            kern_data,
    input  wire                    kern_commit,
    input  wire [GRID_W-1:0]       kern_grid,
    input  wire [ADDR_W-1:0]       kern_addr,
    // Broadcast Mirnov/Rogowski coil loader (coil_sel: 0=poloidal, 1=toroidal)
    input  wire                    coil_we,
    input  wire                    coil_sel,
    input  wire [LOG_PROBES-1:0]   coil_idx,
    input  wire [W-1:0]            coil_data,
    // Equilibrium basis scan control
    input  wire                    start,
    input  wire [ADDR_W:0]         n_states,
    output reg                     busy,
    output reg                     done,
    // 4-cycle aligned pipelined readout with shared safety-factor q divider
    input  wire [GRID_W-1:0]       rd_grid,
    input  wire [ADDR_W-1:0]       rd_addr,
    output reg  [15:0]             rd_flux_mem,
    output reg  signed [SUM_W-1:0] rd_best_pol,
    output reg  signed [SUM_W-1:0] rd_best_tor,
    output reg  [ADDR_W-1:0]       rd_best_id,
    output reg  signed [13:0]      rd_q_factor
);
    localparam PIPE_LAT = LOG_PROBES + 2;
    localparam [ADDR_W:0] MAX_STATES = BASIS_DEPTH;
    localparam [4:0] FLUSH_SCAN  = PIPE_LAT + 3;
    localparam [4:0] FLUSH_EMPTY = 5'd3;

    // 2-stage readout mux geometry: at GRID_W=9 (512 grids), 32 groups of 16 -> 1
    localparam L_W    = (GRID_W <= 1) ? 1 : (GRID_W / 2);
    localparam H_W    = (GRID_W > L_W) ? (GRID_W - L_W) : 1;
    localparam GRP_SZ = (1 << L_W);
    localparam N_GRP  = (GRID_W > L_W) ? (1 << H_W) : 1;

    // -------------------------------------------------------------------------
    // Kernel row staging shift register (probe 0 shifted first, N_PROBES-1 last)
    // -------------------------------------------------------------------------
    reg [N_PROBES*W-1:0] kern_stage_reg;

    always @(posedge clk) begin
        if (rst)
            kern_stage_reg <= {(N_PROBES*W){1'b0}};
        else if (kern_shift_en)
            kern_stage_reg <= {kern_data, kern_stage_reg[N_PROBES*W-1 : W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast poloidal & toroidal magnetic pickup coil vectors
    // -------------------------------------------------------------------------
    reg [N_PROBES*W-1:0] b_pol_vec;
    reg [N_PROBES*W-1:0] b_tor_vec;
    integer ci;

    always @(posedge clk) begin
        if (rst) begin
            b_pol_vec <= {(N_PROBES*W){1'b0}};
            b_tor_vec <= {(N_PROBES*W){1'b0}};
        end else if (coil_we) begin
            for (ci = 0; ci < N_PROBES; ci = ci + 1) begin
                if (coil_idx == ci[LOG_PROBES-1:0]) begin
                    if (!coil_sel)
                        b_pol_vec[ci*W +: W] <= coil_data;
                    else
                        b_tor_vec[ci*W +: W] <= coil_data;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Basis-state scan FSM & shared pipeline control delay chain
    // -------------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_SCAN  = 2'd1;
    localparam [1:0] S_FLUSH = 2'd2;

    reg [1:0]        state;
    reg [ADDR_W-1:0] scan_addr;
    reg [ADDR_W-1:0] scan_last;
    reg [4:0]        flush_cnt;

    wire [ADDR_W:0] clamped_states = (n_states > MAX_STATES) ? MAX_STATES : n_states;
    wire [ADDR_W:0] last_state_ext = clamped_states - {{ADDR_W{1'b0}}, 1'b1};

    wire clear_best  = rst || ((state == S_IDLE) && start);
    wire issue_valid = (state == S_SCAN);
    wire issue_first = (state == S_SCAN) && (scan_addr == {ADDR_W{1'b0}});

    always @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            scan_addr <= {ADDR_W{1'b0}};
            scan_last <= {ADDR_W{1'b0}};
            flush_cnt <= 5'd0;
            busy      <= 1'b0;
            done      <= 1'b0;
        end else begin
            case (state)
                S_IDLE: begin
                    if (start) begin
                        done <= 1'b0;
                        busy <= 1'b1;
                        if (clamped_states == {(ADDR_W+1){1'b0}}) begin
                            state     <= S_FLUSH;
                            flush_cnt <= FLUSH_EMPTY;
                        end else begin
                            state     <= S_SCAN;
                            scan_addr <= {ADDR_W{1'b0}};
                            scan_last <= last_state_ext[ADDR_W-1:0];
                        end
                    end
                end

                S_SCAN: begin
                    if (scan_addr == scan_last) begin
                        state     <= S_FLUSH;
                        flush_cnt <= FLUSH_SCAN;
                    end else begin
                        scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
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

    // Shared valid, first-sample, and state-ID pipeline delay registers
    reg [PIPE_LAT-1:0]        v_pipe;
    reg [PIPE_LAT-1:0]        f_pipe;
    reg [PIPE_LAT*ADDR_W-1:0] id_pipe;
    integer pi;

    always @(posedge clk) begin
        if (rst) begin
            v_pipe  <= {PIPE_LAT{1'b0}};
            f_pipe  <= {PIPE_LAT{1'b0}};
            id_pipe <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            v_pipe[0]            <= issue_valid;
            f_pipe[0]            <= issue_first;
            id_pipe[0 +: ADDR_W] <= scan_addr;
            for (pi = 1; pi < PIPE_LAT; pi = pi + 1) begin
                v_pipe[pi]                   <= v_pipe[pi - 1];
                f_pipe[pi]                   <= f_pipe[pi - 1];
                id_pipe[pi*ADDR_W +: ADDR_W] <= id_pipe[(pi - 1)*ADDR_W +: ADDR_W];
            end
        end
    end

    wire              res_valid = v_pipe[PIPE_LAT - 1];
    wire              res_first = f_pipe[PIPE_LAT - 1];
    wire [ADDR_W-1:0] res_id    = id_pipe[(PIPE_LAT - 1)*ADDR_W +: ADDR_W];

    // -------------------------------------------------------------------------
    // Parallel spatial flux-grid BRAM reconstruction engines
    // -------------------------------------------------------------------------
    wire [N_GRID*16-1:0]     grid_flux_rd;
    wire [N_GRID*SUM_W-1:0]  grid_best_pol;
    wire [N_GRID*SUM_W-1:0]  grid_best_tor;
    wire [N_GRID*ADDR_W-1:0] grid_best_id;

    genvar gi;
    generate
        for (gi = 0; gi < N_GRID; gi = gi + 1) begin : gen_grid
            localparam [GRID_W-1:0] GRID_IDX = gi;
            wire g_we = kern_commit && !busy && (kern_grid == GRID_IDX);

            tokamak_grid_pipe #(
                .N_PROBES    (N_PROBES),
                .LOG_PROBES  (LOG_PROBES),
                .W           (W),
                .BASIS_DEPTH (BASIS_DEPTH),
                .ADDR_W      (ADDR_W),
                .SUM_W       (SUM_W)
            ) u_grid (
                .clk          (clk),
                .kern_we      (g_we),
                .kern_wr_addr (kern_addr),
                .kern_wr_data (kern_stage_reg),
                .scan_addr    (scan_addr),
                .b_pol_vec    (b_pol_vec),
                .b_tor_vec    (b_tor_vec),
                .clear_best   (clear_best),
                .res_valid    (res_valid),
                .res_first    (res_first),
                .res_id       (res_id),
                .flux_rd_addr (rd_addr),
                .flux_rd      (grid_flux_rd[gi*16 +: 16]),
                .best_pol     (grid_best_pol[gi*SUM_W +: SUM_W]),
                .best_tor     (grid_best_tor[gi*SUM_W +: SUM_W]),
                .best_id      (grid_best_id[gi*ADDR_W +: ADDR_W])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4-cycle aligned readout pipeline:
    //   Cycle 0: BRAM read (flux_rd) + rd_grid_d1
    //   Cycle 1: Stage-1 mux (N_GRP groups of GRP_SZ:1) + rd_grid_hi_d2
    //   Cycle 2: Stage-2 mux (N_GRP:1)
    //   Cycle 3: Shared safety-factor q divider -> registered rd_* outputs
    // -------------------------------------------------------------------------
    reg [GRID_W-1:0] rd_grid_d1;

    always @(posedge clk) begin
        if (rst)
            rd_grid_d1 <= {GRID_W{1'b0}};
        else
            rd_grid_d1 <= rd_grid;
    end

    reg [N_GRP*16-1:0]     grp_flux_r;
    reg [N_GRP*SUM_W-1:0]  grp_pol_r;
    reg [N_GRP*SUM_W-1:0]  grp_tor_r;
    reg [N_GRP*ADDR_W-1:0] grp_id_r;

    genvar grp;
    generate
        for (grp = 0; grp < N_GRP; grp = grp + 1) begin : gen_mux_s1
            reg [15:0]       g_flux_c;
            reg [SUM_W-1:0]  g_pol_c;
            reg [SUM_W-1:0]  g_tor_c;
            reg [ADDR_W-1:0] g_id_c;
            integer m;

            always @(*) begin
                g_flux_c = 16'd0;
                g_pol_c  = {SUM_W{1'b0}};
                g_tor_c  = {SUM_W{1'b0}};
                g_id_c   = {ADDR_W{1'b0}};
                for (m = 0; m < GRP_SZ; m = m + 1) begin
                    if (((grp * GRP_SZ + m) < N_GRID) && (rd_grid_d1[L_W-1:0] == m[L_W-1:0])) begin
                        g_flux_c = grid_flux_rd[(grp * GRP_SZ + m)*16 +: 16];
                        g_pol_c  = grid_best_pol[(grp * GRP_SZ + m)*SUM_W +: SUM_W];
                        g_tor_c  = grid_best_tor[(grp * GRP_SZ + m)*SUM_W +: SUM_W];
                        g_id_c   = grid_best_id[(grp * GRP_SZ + m)*ADDR_W +: ADDR_W];
                    end
                end
            end

            always @(posedge clk) begin
                if (rst) begin
                    grp_flux_r[grp*16 +: 16]         <= 16'd0;
                    grp_pol_r[grp*SUM_W +: SUM_W]    <= {SUM_W{1'b0}};
                    grp_tor_r[grp*SUM_W +: SUM_W]    <= {SUM_W{1'b0}};
                    grp_id_r[grp*ADDR_W +: ADDR_W]   <= {ADDR_W{1'b0}};
                end else begin
                    grp_flux_r[grp*16 +: 16]         <= g_flux_c;
                    grp_pol_r[grp*SUM_W +: SUM_W]    <= g_pol_c;
                    grp_tor_r[grp*SUM_W +: SUM_W]    <= g_tor_c;
                    grp_id_r[grp*ADDR_W +: ADDR_W]   <= g_id_c;
                end
            end
        end
    endgenerate

    reg [H_W-1:0] rd_grid_hi_d2;
    generate
        if (GRID_W > L_W) begin : gen_hi_sel
            always @(posedge clk) begin
                if (rst)
                    rd_grid_hi_d2 <= {H_W{1'b0}};
                else
                    rd_grid_hi_d2 <= rd_grid_d1[GRID_W-1 : L_W];
            end
        end else begin : gen_hi_zero
            always @(posedge clk) begin
                rd_grid_hi_d2 <= {H_W{1'b0}};
            end
        end
    endgenerate

    reg [15:0]            mux_flux_c;
    reg [SUM_W-1:0]       mux_pol_c;
    reg [SUM_W-1:0]       mux_tor_c;
    reg [ADDR_W-1:0]      mux_id_c;
    reg [15:0]            mux_flux_r;
    reg signed [SUM_W-1:0] mux_pol_r;
    reg signed [SUM_W-1:0] mux_tor_r;
    reg [ADDR_W-1:0]      mux_id_r;
    integer h;

    always @(*) begin
        mux_flux_c = 16'd0;
        mux_pol_c  = {SUM_W{1'b0}};
        mux_tor_c  = {SUM_W{1'b0}};
        mux_id_c   = {ADDR_W{1'b0}};
        for (h = 0; h < N_GRP; h = h + 1) begin
            if (rd_grid_hi_d2 == h[H_W-1:0]) begin
                mux_flux_c = grp_flux_r[h*16 +: 16];
                mux_pol_c  = grp_pol_r[h*SUM_W +: SUM_W];
                mux_tor_c  = grp_tor_r[h*SUM_W +: SUM_W];
                mux_id_c   = grp_id_r[h*ADDR_W +: ADDR_W];
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            mux_flux_r <= 16'd0;
            mux_pol_r  <= {SUM_W{1'b0}};
            mux_tor_r  <= {SUM_W{1'b0}};
            mux_id_r   <= {ADDR_W{1'b0}};
        end else begin
            mux_flux_r <= mux_flux_c;
            mux_pol_r  <= mux_pol_c;
            mux_tor_r  <= mux_tor_c;
            mux_id_r   <= mux_id_c;
        end
    end

    // -------------------------------------------------------------------------
    // Shared combinational safety-factor q divider (single instance at top)
    // -------------------------------------------------------------------------
    wire signed [13:0] q_factor_comb;

    tokamak_q_div #(
        .SUM_W (SUM_W)
    ) u_q_div (
        .best_pol (mux_pol_r),
        .best_tor (mux_tor_r),
        .q_factor (q_factor_comb)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_flux_mem <= 16'd0;
            rd_best_pol <= {SUM_W{1'b0}};
            rd_best_tor <= {SUM_W{1'b0}};
            rd_best_id  <= {ADDR_W{1'b0}};
            rd_q_factor <= 14'sd0;
        end else begin
            rd_flux_mem <= mux_flux_r;
            rd_best_pol <= mux_pol_r;
            rd_best_tor <= mux_tor_r;
            rd_best_id  <= mux_id_r;
            rd_q_factor <= q_factor_comb;
        end
    end
endmodule
