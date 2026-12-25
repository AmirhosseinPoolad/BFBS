// X-ray Diffraction (XRD) Powder-Pattern Crystal-Phase Identification Engine
//
// Scans a 64-bin 2-theta X-ray powder diffraction spectrum against massive on-chip
// ICDD crystal-phase BRAM libraries across 512 parallel phase banks, applies a
// programmable detector dark-count noise floor, computes parallel 8x8 dot products
// via pipelined binary adder trees, tracks the top-1 phase match per bank, and
// normalizes the winning phase's Q0.16 cosine similarity R-factor:
//   R = min(65535, floor((best_dot << 16) / isqrt(norm_q * ref_norm)))
// using a shared unrolled combinational integer square root and restoring divider.
//
// Host interface (< 120 I/O bits):
//   - Library loader: shift N_BINS bytes (bin 0 first, bin N_BINS-1 last) via
//     lib_shift_en + din, then pulse lib_commit with bank_sel & lib_addr.
//   - Query loader: pulse q_we with q_bin & din; updates broadcast q_vec and
//     maintains exact query squared L2 norm norm_q = sum(q[b]^2).
//   - Reference norm loader: shift ceil(DOT_W/W) bytes MSB-first via norm_shift_en
//     + din (reset default: 1 << 16).
//   - Noise floor: noise_gate[1:0] suppresses reference bins below 0, 4, 8, or 16.
//   - Scan control: pulse start with n_phases (1..LIB_DEPTH); busy stays high until
//     all pipeline & readout stages drain and done asserts.
//   - Readout: select bank via bank_sel; rd_best_dot, rd_best_id, rd_rfactor update
//     with 3-cycle latency (already valid on the cycle done asserts for steady bank_sel).

module xrd_phase_bank #(
    parameter N_BINS    = 64,
    parameter LOG_BINS  = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 16384,
    parameter ADDR_W    = 14,
    parameter DOT_W     = 2*W + LOG_BINS
) (
    input  wire                  clk,
    input  wire                  rst,
    input  wire                  wr_en,
    input  wire [ADDR_W-1:0]     wr_addr,
    input  wire [N_BINS*W-1:0]   wr_data,
    input  wire [ADDR_W-1:0]     rd_addr,
    input  wire [N_BINS*W-1:0]   q_vec,
    input  wire [1:0]            noise_gate,
    input  wire                  clear_best,
    input  wire                  res_valid,
    input  wire [ADDR_W-1:0]     res_id,
    output reg  [DOT_W-1:0]      best_dot,
    output reg  [ADDR_W-1:0]     best_id
);
    // Simple dual-port BRAM: 1 write port, 1 synchronous read port (no reset)
    reg [N_BINS*W-1:0] pat_mem [0:LIB_DEPTH-1];
    reg [N_BINS*W-1:0] pat_rd;

    always @(posedge clk) begin
        if (wr_en)
            pat_mem[wr_addr] <= wr_data;
        pat_rd <= pat_mem[rd_addr];
    end

    // Packed bus across adder tree levels; each slot has stride DOT_W,
    // only the low (2*W + lvl) bits are active and driven at level lvl.
    wire [N_BINS*DOT_W-1:0] tree_bus [0:LOG_BINS];

    // Stage 1: Dark-count noise floor gating + parallel WxW unsigned multipliers
    genvar b;
    generate
        for (b = 0; b < N_BINS; b = b + 1) begin : gen_bin_mul
            wire [W-1:0] pat_bin = pat_rd[b*W +: W];
            wire [W-1:0] q_bin   = q_vec[b*W +: W];

            // Dark-count floor suppression: 0 -> off, 1 -> <4, 2 -> <8, 3 -> <16
            wire keep_bin = (noise_gate == 2'd0) |
                            ((noise_gate == 2'd1) & (|pat_bin[W-1:2])) |
                            ((noise_gate == 2'd2) & (|pat_bin[W-1:3])) |
                            ((noise_gate == 2'd3) & (|pat_bin[W-1:4]));
            wire [W-1:0] gated_bin = keep_bin ? pat_bin : {W{1'b0}};

            reg [2*W-1:0] prod_r;
            always @(posedge clk) begin
                prod_r <= gated_bin * q_bin;
            end

            assign tree_bus[0][b*DOT_W +: DOT_W] = {{(DOT_W - 2*W){1'b0}}, prod_r};
        end
    endgenerate

    // Stages 2 .. LOG_BINS+1: Fully pipelined exact-width unsigned binary adder tree
    genvar lvl, j;
    generate
        for (lvl = 0; lvl < LOG_BINS; lvl = lvl + 1) begin : gen_tree_lvl
            localparam N_OUT = (N_BINS >> (lvl + 1));
            localparam IN_W  = 2*W + lvl;
            localparam OUT_W = 2*W + lvl + 1;

            for (j = 0; j < N_OUT; j = j + 1) begin : gen_tree_add
                wire [IN_W-1:0] op_a = tree_bus[lvl][(2*j)*DOT_W +: IN_W];
                wire [IN_W-1:0] op_b = tree_bus[lvl][(2*j + 1)*DOT_W +: IN_W];
                reg  [OUT_W-1:0] sum_r;

                always @(posedge clk) begin
                    sum_r <= {1'b0, op_a} + {1'b0, op_b};
                end

                if (OUT_W < DOT_W) begin : gen_pad
                    assign tree_bus[lvl + 1][j*DOT_W +: DOT_W] = {{(DOT_W - OUT_W){1'b0}}, sum_r};
                end else begin : gen_nopad
                    assign tree_bus[lvl + 1][j*DOT_W +: DOT_W] = sum_r;
                end
            end
        end
    endgenerate

    wire [DOT_W-1:0] dot_out = tree_bus[LOG_BINS][DOT_W-1:0];

    // Top-1 phase tracker (strict '>' breaks ties toward lowest phase ID)
    always @(posedge clk) begin
        if (rst || clear_best) begin
            best_dot <= {DOT_W{1'b0}};
            best_id  <= {ADDR_W{1'b0}};
        end else if (res_valid && (dot_out > best_dot)) begin
            best_dot <= dot_out;
            best_id  <= res_id;
        end
    end
endmodule


module xrd_rfactor_norm #(
    parameter DOT_W = 22
) (
    input  wire [DOT_W-1:0] best_dot,
    input  wire [DOT_W-1:0] norm_q,
    input  wire [DOT_W-1:0] ref_norm,
    output wire [15:0]      rfactor
);
    // 1. Squared L2 norm product: (2*DOT_W)-bit unsigned multiply
    wire [2*DOT_W-1:0] norm_prod = norm_q * ref_norm;

    // 2. Unrolled DOT_W-step digit-by-digit integer square root: denom = floor(sqrt(norm_prod))
    reg [DOT_W-1:0] denom;
    reg [DOT_W+1:0] sq_rem;
    reg [DOT_W+1:0] sq_rem_sh;
    reg [DOT_W+1:0] sq_trial;
    reg [DOT_W-1:0] sq_root;
    integer s;

    always @(*) begin
        sq_rem  = {(DOT_W+2){1'b0}};
        sq_root = {DOT_W{1'b0}};
        for (s = 0; s < DOT_W; s = s + 1) begin
            sq_rem_sh = {sq_rem[DOT_W-1:0], norm_prod[2*(DOT_W - 1 - s) +: 2]};
            sq_trial  = {sq_root, 2'b01};
            if (sq_rem_sh >= sq_trial) begin
                sq_rem  = sq_rem_sh - sq_trial;
                sq_root = {sq_root[DOT_W-2:0], 1'b1};
            end else begin
                sq_rem  = sq_rem_sh;
                sq_root = {sq_root[DOT_W-2:0], 1'b0};
            end
        end
        denom = sq_root;
    end

    // 3. Unrolled 16-step restoring divider: div_quot = floor((best_dot << 16) / denom)
    reg [DOT_W:0] div_rem;
    reg [DOT_W:0] div_rem_sh;
    reg [15:0]    div_quot;
    integer k;

    always @(*) begin
        div_rem  = {1'b0, best_dot};
        div_quot = 16'd0;
        for (k = 0; k < 16; k = k + 1) begin
            div_rem_sh = {div_rem[DOT_W-1:0], 1'b0};
            if (div_rem_sh >= {1'b0, denom}) begin
                div_rem          = div_rem_sh - {1'b0, denom};
                div_quot[15 - k] = 1'b1;
            end else begin
                div_rem          = div_rem_sh;
                div_quot[15 - k] = 1'b0;
            end
        end
    end

    // Saturate Q0.16 cosine similarity to 16'hFFFF when best_dot >= denom; 0 when denom == 0
    assign rfactor = (denom == {DOT_W{1'b0}}) ? 16'd0 :
                     (best_dot >= denom)     ? 16'hFFFF :
                                               div_quot;
endmodule


module xrd_crystal_index #(
    parameter N_BANK    = 512,
    parameter N_BINS    = 64,
    parameter LOG_BINS  = 6,
    parameter W         = 8,
    parameter LIB_DEPTH = 16384,
    parameter ADDR_W    = 14,
    parameter BANK_W    = (N_BANK <= 2)   ? 1 :
                          (N_BANK <= 4)   ? 2 :
                          (N_BANK <= 8)   ? 3 :
                          (N_BANK <= 16)  ? 4 :
                          (N_BANK <= 32)  ? 5 :
                          (N_BANK <= 64)  ? 6 :
                          (N_BANK <= 128) ? 7 :
                          (N_BANK <= 256) ? 8 :
                          (N_BANK <= 512) ? 9 : 10,
    parameter DOT_W     = 2*W + LOG_BINS
) (
    input  wire                clk,
    input  wire                rst,
    // Shared narrow data byte for library shift, query bin write, and ref_norm shift
    input  wire [W-1:0]        din,
    // Library pattern loader
    input  wire                lib_shift_en,
    input  wire                lib_commit,
    input  wire [ADDR_W-1:0]   lib_addr,
    // Query spectrum loader
    input  wire                q_we,
    input  wire [LOG_BINS-1:0] q_bin,
    // Reference norm & dark-count floor configuration
    input  wire                norm_shift_en,
    input  wire [1:0]          noise_gate,
    // Shared bank select (write target on lib_commit, read target for rd_* outputs)
    input  wire [BANK_W-1:0]   bank_sel,
    // Scan control
    input  wire                start,
    input  wire [ADDR_W:0]     n_phases,
    output reg                 busy,
    output reg                 done,
    // Readout & R-factor cosine similarity output
    output reg  [DOT_W-1:0]    rd_best_dot,
    output reg  [ADDR_W-1:0]   rd_best_id,
    output reg  [15:0]         rd_rfactor
);
    localparam PIPE_LAT = LOG_BINS + 2;
    localparam [DOT_W-1:0] DEFAULT_REF_NORM = ({{(DOT_W-1){1'b0}}, 1'b1} << 16);

    // 2-stage readout mux geometry
    localparam L_W    = (BANK_W <= 2) ? 1 :
                        (BANK_W <= 4) ? 2 :
                        (BANK_W <= 6) ? 3 :
                        (BANK_W <= 8) ? 4 : 5;
    localparam H_W    = BANK_W - L_W;
    localparam N_GRP  = (1 << H_W);
    localparam GRP_SZ = (1 << L_W);

    // -------------------------------------------------------------------------
    // Shared library staging shift register (bin 0 shifted first, bin N_BINS-1 last)
    // -------------------------------------------------------------------------
    reg [N_BINS*W-1:0] lib_stage_reg;
    always @(posedge clk) begin
        if (rst)
            lib_stage_reg <= {(N_BINS*W){1'b0}};
        else if (lib_shift_en)
            lib_stage_reg <= {din, lib_stage_reg[N_BINS*W-1:W]};
    end

    // -------------------------------------------------------------------------
    // Query diffraction spectrum & exact differential squared L2 norm accumulator
    // -------------------------------------------------------------------------
    reg [N_BINS*W-1:0] q_vec;
    reg [DOT_W-1:0]    norm_q_reg;
    reg [W-1:0]        old_q_bin;
    integer qi;

    always @(*) begin
        old_q_bin = {W{1'b0}};
        for (qi = 0; qi < N_BINS; qi = qi + 1) begin
            if (q_bin == qi[LOG_BINS-1:0])
                old_q_bin = q_vec[qi*W +: W];
        end
    end

    wire [2*W-1:0] new_q_sq = din * din;
    wire [2*W-1:0] old_q_sq = old_q_bin * old_q_bin;

    always @(posedge clk) begin
        if (rst) begin
            q_vec      <= {(N_BINS*W){1'b0}};
            norm_q_reg <= {DOT_W{1'b0}};
        end else if (q_we) begin
            for (qi = 0; qi < N_BINS; qi = qi + 1) begin
                if (q_bin == qi[LOG_BINS-1:0])
                    q_vec[qi*W +: W] <= din;
            end
            norm_q_reg <= (norm_q_reg - {{(DOT_W - 2*W){1'b0}}, old_q_sq}) +
                          {{(DOT_W - 2*W){1'b0}}, new_q_sq};
        end
    end

    // -------------------------------------------------------------------------
    // Programmable reference L2-squared normalization constant (MSB-first byte shift)
    // -------------------------------------------------------------------------
    reg [DOT_W-1:0] ref_norm_reg;
    always @(posedge clk) begin
        if (rst)
            ref_norm_reg <= DEFAULT_REF_NORM;
        else if (norm_shift_en)
            ref_norm_reg <= {ref_norm_reg[DOT_W-W-1:0], din};
    end

    // -------------------------------------------------------------------------
    // Scan FSM & shared pipeline valid/ID delay chain
    // -------------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_SCAN  = 2'd1;
    localparam [1:0] S_FLUSH = 2'd2;

    reg [1:0]        state;
    reg [ADDR_W-1:0] scan_addr;
    reg [ADDR_W-1:0] scan_last;
    reg [4:0]        flush_cnt;

    wire clear_best  = (state == S_IDLE) && start;
    wire issue_valid = (state == S_SCAN);

    wire [ADDR_W:0] clamped_phases = (n_phases > LIB_DEPTH[ADDR_W:0]) ? LIB_DEPTH[ADDR_W:0] : n_phases;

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
                        if (n_phases == {(ADDR_W+1){1'b0}}) begin
                            state     <= S_FLUSH;
                            flush_cnt <= 5'd3;
                        end else begin
                            state     <= S_SCAN;
                            scan_addr <= {ADDR_W{1'b0}};
                            scan_last <= clamped_phases[ADDR_W-1:0] - {{(ADDR_W-1){1'b0}}, 1'b1};
                        end
                    end
                end

                S_SCAN: begin
                    if (scan_addr == scan_last) begin
                        state     <= S_FLUSH;
                        flush_cnt <= PIPE_LAT[4:0] + 5'd3;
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

    // Shared valid & phase-ID shift pipeline (flat vectors -> pure FFs)
    reg [PIPE_LAT-1:0]        v_pipe;
    reg [PIPE_LAT*ADDR_W-1:0] id_pipe;
    integer pi;

    always @(posedge clk) begin
        if (rst) begin
            v_pipe  <= {PIPE_LAT{1'b0}};
            id_pipe <= {(PIPE_LAT*ADDR_W){1'b0}};
        end else begin
            v_pipe[0]           <= issue_valid;
            id_pipe[0 +: ADDR_W] <= scan_addr;
            for (pi = 1; pi < PIPE_LAT; pi = pi + 1) begin
                v_pipe[pi]                 <= v_pipe[pi - 1];
                id_pipe[pi*ADDR_W +: ADDR_W] <= id_pipe[(pi - 1)*ADDR_W +: ADDR_W];
            end
        end
    end

    wire              res_valid = v_pipe[PIPE_LAT - 1];
    wire [ADDR_W-1:0] res_id    = id_pipe[(PIPE_LAT - 1)*ADDR_W +: ADDR_W];

    // -------------------------------------------------------------------------
    // Parallel crystal-phase library banks
    // -------------------------------------------------------------------------
    wire [N_BANK*DOT_W-1:0]  bank_best_dot;
    wire [N_BANK*ADDR_W-1:0] bank_best_id;

    genvar bk;
    generate
        for (bk = 0; bk < N_BANK; bk = bk + 1) begin : gen_bank
            wire bk_we = lib_commit && !busy && (bank_sel == bk[BANK_W-1:0]);

            xrd_phase_bank #(
                .N_BINS    (N_BINS),
                .LOG_BINS  (LOG_BINS),
                .W         (W),
                .LIB_DEPTH (LIB_DEPTH),
                .ADDR_W    (ADDR_W),
                .DOT_W     (DOT_W)
            ) u_bank (
                .clk        (clk),
                .rst        (rst),
                .wr_en      (bk_we),
                .wr_addr    (lib_addr),
                .wr_data    (lib_stage_reg),
                .rd_addr    (scan_addr),
                .q_vec      (q_vec),
                .noise_gate (noise_gate),
                .clear_best (clear_best),
                .res_valid  (res_valid),
                .res_id     (res_id),
                .best_dot   (bank_best_dot[bk*DOT_W +: DOT_W]),
                .best_id    (bank_best_id[bk*ADDR_W +: ADDR_W])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2-stage registered readout mux across N_BANK phase banks
    // -------------------------------------------------------------------------
    reg [N_GRP*DOT_W-1:0]  grp_dot_r;
    reg [N_GRP*ADDR_W-1:0] grp_id_r;
    reg [H_W-1:0]          bank_hi_d1;

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_mux_s1
            reg [DOT_W-1:0]  g_dot_c;
            reg [ADDR_W-1:0] g_id_c;
            integer m;

            always @(*) begin
                g_dot_c = {DOT_W{1'b0}};
                g_id_c  = {ADDR_W{1'b0}};
                for (m = 0; m < GRP_SZ; m = m + 1) begin
                    if (((g * GRP_SZ + m) < N_BANK) && (bank_sel[L_W-1:0] == m[L_W-1:0])) begin
                        g_dot_c = bank_best_dot[(g * GRP_SZ + m)*DOT_W +: DOT_W];
                        g_id_c  = bank_best_id[(g * GRP_SZ + m)*ADDR_W +: ADDR_W];
                    end
                end
            end

            always @(posedge clk) begin
                if (rst) begin
                    grp_dot_r[g*DOT_W +: DOT_W]   <= {DOT_W{1'b0}};
                    grp_id_r[g*ADDR_W +: ADDR_W]  <= {ADDR_W{1'b0}};
                end else begin
                    grp_dot_r[g*DOT_W +: DOT_W]   <= g_dot_c;
                    grp_id_r[g*ADDR_W +: ADDR_W]  <= g_id_c;
                end
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            bank_hi_d1 <= {H_W{1'b0}};
        else
            bank_hi_d1 <= bank_sel[BANK_W-1:L_W];
    end

    reg [DOT_W-1:0]  mux_dot_c;
    reg [ADDR_W-1:0] mux_id_c;
    reg [DOT_W-1:0]  mux_dot_r;
    reg [ADDR_W-1:0] mux_id_r;
    integer h;

    always @(*) begin
        mux_dot_c = {DOT_W{1'b0}};
        mux_id_c  = {ADDR_W{1'b0}};
        for (h = 0; h < N_GRP; h = h + 1) begin
            if (bank_hi_d1 == h[H_W-1:0]) begin
                mux_dot_c = grp_dot_r[h*DOT_W +: DOT_W];
                mux_id_c  = grp_id_r[h*ADDR_W +: ADDR_W];
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            mux_dot_r <= {DOT_W{1'b0}};
            mux_id_r  <= {ADDR_W{1'b0}};
        end else begin
            mux_dot_r <= mux_dot_c;
            mux_id_r  <= mux_id_c;
        end
    end

    // -------------------------------------------------------------------------
    // Shared combinational R-factor cosine-similarity normalization post-processor
    // -------------------------------------------------------------------------
    wire [15:0] rfactor_comb;

    xrd_rfactor_norm #(
        .DOT_W (DOT_W)
    ) u_rfactor (
        .best_dot (mux_dot_r),
        .norm_q   (norm_q_reg),
        .ref_norm (ref_norm_reg),
        .rfactor  (rfactor_comb)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_best_dot <= {DOT_W{1'b0}};
            rd_best_id  <= {ADDR_W{1'b0}};
            rd_rfactor  <= 16'd0;
        end else begin
            rd_best_dot <= mux_dot_r;
            rd_best_id  <= mux_id_r;
            rd_rfactor  <= rfactor_comb;
        end
    end
endmodule
