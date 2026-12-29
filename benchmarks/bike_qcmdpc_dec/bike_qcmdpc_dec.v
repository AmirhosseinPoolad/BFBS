// NIST Round-4 Post-Quantum KEM BIKE Black-Gray-Flip (BGF) QC-MDPC Decoder
// Ring: F_2[X] / (X^R - 1), default prime R = 1021 (2 is primitive mod 1021),
// column weight DV = 15 per secret polynomial H0, H1, PAR = 64 bits per chunk.
//
// Features:
// - 15 parallel 3-stage pipelined modulo-R cyclic right-rotators (S -> 64-bit UPC slices)
// - 64 parallel 2-stage pipelined 15-input UPC popcount trees
// - 15 parallel 3-stage pipelined modulo-R cyclic left-rotators + 2-stage XOR tree
//   for exact incremental syndrome updates (S <= S ^ H * delta_e) and OP_ENCODE_SYN
// - 4-stage pipelined 1021-bit syndrome Hamming weight counter + zero-DSP shift-add
//   adaptive affine threshold unit T = max(tau, min(15, ((cfg_a * wt(S)) >> 8) + cfg_b))
// - Full 3-phase BIKE BGF controller: Main BF, Masked Black (iter 1), Masked Gray (iter 1)

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// 3-Stage Pipelined Modulo-R Cyclic Right-Rotator (R bits -> PAR=64 bits)
// Computes dout[b] = din[(b + sh) mod R] for b = 0..PAR-1, 0 <= sh < R.
// -----------------------------------------------------------------------------
module bike_cyclic_rrot #(
    parameter R   = 1021,
    parameter PAR = 64
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire [R-1:0]   din,
    input  wire [9:0]     sh,
    output reg  [PAR-1:0] dout
);
    localparam W0    = PAR + 192 + 63; // 319
    localparam W1    = PAR + 63;       // 127
    localparam W2A   = PAR + 15;       // 79
    localparam W2B   = PAR + 3;        // 67
    localparam WRAP3 = 768 + W0 - R;   // 66

    wire [1:0] sh_hi  = sh[9:8];
    wire [1:0] sh_mid = sh[7:6];
    wire [5:0] sh_lo  = sh[5:0];

    // Stage 0: cyclic shift right by {0, 256, 512, 768} mod R (4:1 mux = 1 LUT6)
    wire [W0-1:0] v0 = din[W0-1       : 0];
    wire [W0-1:0] v1 = din[256 + W0-1 : 256];
    wire [W0-1:0] v2 = din[512 + W0-1 : 512];
    wire [W0-1:0] v3 = {din[WRAP3-1:0], din[R-1:768]};

    wire [W0-1:0] s0_comb = (sh_hi == 2'd0) ? v0 :
                            (sh_hi == 2'd1) ? v1 :
                            (sh_hi == 2'd2) ? v2 : v3;
    reg  [W0-1:0] s0_reg;
    reg  [1:0]    sh_mid_s0;
    reg  [5:0]    sh_lo_s0;

    always @(posedge clk) begin
        if (!rst_n) begin
            s0_reg    <= {W0{1'b0}};
            sh_mid_s0 <= 2'd0;
            sh_lo_s0  <= 6'd0;
        end else begin
            s0_reg    <= s0_comb;
            sh_mid_s0 <= sh_mid;
            sh_lo_s0  <= sh_lo;
        end
    end

    // Stage 1: linear shift right by {0, 64, 128, 192} (4:1 mux = 1 LUT6)
    wire [W1-1:0] s1_comb = (sh_mid_s0 == 2'd0) ? s0_reg[W1-1       : 0]   :
                            (sh_mid_s0 == 2'd1) ? s0_reg[W1 + 64-1  : 64]  :
                            (sh_mid_s0 == 2'd2) ? s0_reg[W1 + 128-1 : 128] :
                                                  s0_reg[W1 + 192-1 : 192];
    reg  [W1-1:0] s1_reg;
    reg  [5:0]    sh_lo_s1;

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_reg   <= {W1{1'b0}};
            sh_lo_s1 <= 6'd0;
        end else begin
            s1_reg   <= s1_comb;
            sh_lo_s1 <= sh_lo_s0;
        end
    end

    // Stage 2: 3 cascaded 4:1 muxes for sh_lo[5:0] (depth = 3 LUT6s)
    wire [W2A-1:0] s2a = (sh_lo_s1[5:4] == 2'd0) ? s1_reg[W2A-1      : 0]  :
                         (sh_lo_s1[5:4] == 2'd1) ? s1_reg[W2A + 16-1 : 16] :
                         (sh_lo_s1[5:4] == 2'd2) ? s1_reg[W2A + 32-1 : 32] :
                                                   s1_reg[W2A + 48-1 : 48];
    wire [W2B-1:0] s2b = (sh_lo_s1[3:2] == 2'd0) ? s2a[W2B-1      : 0]  :
                         (sh_lo_s1[3:2] == 2'd1) ? s2a[W2B + 4-1  : 4]  :
                         (sh_lo_s1[3:2] == 2'd2) ? s2a[W2B + 8-1  : 8]  :
                                                   s2a[W2B + 12-1 : 12];
    wire [PAR-1:0] s2c = (sh_lo_s1[1:0] == 2'd0) ? s2b[PAR-1     : 0] :
                         (sh_lo_s1[1:0] == 2'd1) ? s2b[PAR + 1-1 : 1] :
                         (sh_lo_s1[1:0] == 2'd2) ? s2b[PAR + 2-1 : 2] :
                                                   s2b[PAR + 3-1 : 3];

    always @(posedge clk) begin
        if (!rst_n)
            dout <= {PAR{1'b0}};
        else
            dout <= s2c;
    end
endmodule

// -----------------------------------------------------------------------------
// 3-Stage Pipelined Modulo-R Cyclic Left-Rotator (PAR=64 bits -> R bits)
// Places din[b] at dout[(b + sh) mod R] for b = 0..PAR-1, 0 elsewhere.
// -----------------------------------------------------------------------------
module bike_cyclic_lrot #(
    parameter R   = 1021,
    parameter PAR = 64
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire [PAR-1:0] din,
    input  wire [9:0]     sh,
    output reg  [R-1:0]   dout
);
    localparam W0A   = PAR + 3;        // 67
    localparam W0B   = PAR + 15;       // 79
    localparam W0C   = PAR + 63;       // 127
    localparam W1    = PAR + 63 + 192; // 319
    localparam WRAP3 = 768 + W1 - R;   // 66
    localparam LO3   = R - 768;        // 253
    localparam Z3    = 768 - WRAP3;    // 702

    wire [1:0] sh_hi  = sh[9:8];
    wire [1:0] sh_mid = sh[7:6];
    wire [5:0] sh_lo  = sh[5:0];

    // Stage 0: 3 cascaded 4:1 left-shift muxes for sh_lo[5:0] (depth = 3 LUT6s)
    wire [W0A-1:0] s0a = (sh_lo[1:0] == 2'd0) ? {3'd0, din}       :
                         (sh_lo[1:0] == 2'd1) ? {2'd0, din, 1'd0} :
                         (sh_lo[1:0] == 2'd2) ? {1'd0, din, 2'd0} :
                                                {din, 3'd0};
    wire [W0B-1:0] s0b = (sh_lo[3:2] == 2'd0) ? {12'd0, s0a}       :
                         (sh_lo[3:2] == 2'd1) ? {8'd0, s0a, 4'd0}  :
                         (sh_lo[3:2] == 2'd2) ? {4'd0, s0a, 8'd0}  :
                                                {s0a, 12'd0};
    wire [W0C-1:0] s0c = (sh_lo[5:4] == 2'd0) ? {48'd0, s0b}        :
                         (sh_lo[5:4] == 2'd1) ? {32'd0, s0b, 16'd0} :
                         (sh_lo[5:4] == 2'd2) ? {16'd0, s0b, 32'd0} :
                                                {s0b, 48'd0};

    reg [W0C-1:0] s0_reg;
    reg [1:0]     sh_mid_s0;
    reg [1:0]     sh_hi_s0;

    always @(posedge clk) begin
        if (!rst_n) begin
            s0_reg    <= {W0C{1'b0}};
            sh_mid_s0 <= 2'd0;
            sh_hi_s0  <= 2'd0;
        end else begin
            s0_reg    <= s0c;
            sh_mid_s0 <= sh_mid;
            sh_hi_s0  <= sh_hi;
        end
    end

    // Stage 1: linear left shift by {0, 64, 128, 192} (4:1 mux = 1 LUT6)
    wire [W1-1:0] s1_comb = (sh_mid_s0 == 2'd0) ? {192'd0, s0_reg}        :
                            (sh_mid_s0 == 2'd1) ? {128'd0, s0_reg, 64'd0} :
                            (sh_mid_s0 == 2'd2) ? {64'd0, s0_reg, 128'd0} :
                                                  {s0_reg, 192'd0};
    reg [W1-1:0] s1_reg;
    reg [1:0]    sh_hi_s1;

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_reg   <= {W1{1'b0}};
            sh_hi_s1 <= 2'd0;
        end else begin
            s1_reg   <= s1_comb;
            sh_hi_s1 <= sh_hi_s0;
        end
    end

    // Stage 2: cyclic left shift by {0, 256, 512, 768} mod R (4:1 mux = 1 LUT6)
    wire [R-1:0] v0 = {{(R - W1){1'b0}}, s1_reg};
    wire [R-1:0] v1 = {{(R - 256 - W1){1'b0}}, s1_reg, 256'd0};
    wire [R-1:0] v2 = {{(R - 512 - W1){1'b0}}, s1_reg, 512'd0};
    wire [R-1:0] v3 = {s1_reg[LO3-1:0], {Z3{1'b0}}, s1_reg[W1-1:LO3]};

    wire [R-1:0] s2_comb = (sh_hi_s1 == 2'd0) ? v0 :
                           (sh_hi_s1 == 2'd1) ? v1 :
                           (sh_hi_s1 == 2'd2) ? v2 : v3;

    always @(posedge clk) begin
        if (!rst_n)
            dout <= {R{1'b0}};
        else
            dout <= s2_comb;
    end
endmodule

// -----------------------------------------------------------------------------
// 2-Stage Pipelined 15-Input UPC Popcount Tree
// -----------------------------------------------------------------------------
module bike_upc_popcnt15 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [14:0] bits,
    output reg  [3:0]  cnt
);
    wire [2:0] c0 = {2'b0, bits[0]}  + {2'b0, bits[1]}  + {2'b0, bits[2]}  +
                    {2'b0, bits[3]}  + {2'b0, bits[4]};
    wire [2:0] c1 = {2'b0, bits[5]}  + {2'b0, bits[6]}  + {2'b0, bits[7]}  +
                    {2'b0, bits[8]}  + {2'b0, bits[9]};
    wire [2:0] c2 = {2'b0, bits[10]} + {2'b0, bits[11]} + {2'b0, bits[12]} +
                    {2'b0, bits[13]} + {2'b0, bits[14]};

    reg [2:0] p0, p1, p2;

    always @(posedge clk) begin
        if (!rst_n) begin
            p0  <= 3'd0;
            p1  <= 3'd0;
            p2  <= 3'd0;
            cnt <= 4'd0;
        end else begin
            p0  <= c0;
            p1  <= c1;
            p2  <= c2;
            cnt <= {1'b0, p0} + {1'b0, p1} + {1'b0, p2};
        end
    end
endmodule

// -----------------------------------------------------------------------------
// 4-Stage Pipelined 1021-Bit Syndrome Hamming Weight Popcount Tree
// -----------------------------------------------------------------------------
module bike_syn_wt #(
    parameter R = 1021
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [R-1:0] syn,
    output reg  [10:0]  wt
);
    localparam G0 = 171;        // 171 * 6 = 1026 >= 1021
    localparam PAD_W = G0 * 6;  // 1026
    localparam G1 = 22;         // 22 * 8 = 176 >= 171
    localparam G2 = 6;          // 6 * 4 = 24 >= 22

    wire [PAD_W-1:0] syn_pad = {{(PAD_W - R){1'b0}}, syn};

    // Stage 0: 171 x 6-bit popcounts (0..6, 3 bits each, 1 LUT6 depth)
    reg [G0*3-1:0] l0_flat;
    wire [G0*3-1:0] l0_comb;

    genvar g;
    generate
        for (g = 0; g < G0; g = g + 1) begin : gen_w0
            wire [5:0] grp = syn_pad[g*6 +: 6];
            assign l0_comb[g*3 +: 3] = {2'b0, grp[0]} + {2'b0, grp[1]} + {2'b0, grp[2]} +
                                       {2'b0, grp[3]} + {2'b0, grp[4]} + {2'b0, grp[5]};
        end
    endgenerate

    // Pad 171 -> 176 three-bit entries for Stage 1
    wire [G1*8*3-1:0] l0_pad = {{((G1*8 - G0)*3){1'b0}}, l0_flat};
    reg  [G1*6-1:0]   l1_flat;
    wire [G1*6-1:0]   l1_comb;

    generate
        for (g = 0; g < G1; g = g + 1) begin : gen_w1
            wire [2:0] a0 = l0_pad[(g*8 + 0)*3 +: 3];
            wire [2:0] a1 = l0_pad[(g*8 + 1)*3 +: 3];
            wire [2:0] a2 = l0_pad[(g*8 + 2)*3 +: 3];
            wire [2:0] a3 = l0_pad[(g*8 + 3)*3 +: 3];
            wire [2:0] a4 = l0_pad[(g*8 + 4)*3 +: 3];
            wire [2:0] a5 = l0_pad[(g*8 + 5)*3 +: 3];
            wire [2:0] a6 = l0_pad[(g*8 + 6)*3 +: 3];
            wire [2:0] a7 = l0_pad[(g*8 + 7)*3 +: 3];
            wire [4:0] s01 = {2'b0, a0} + {2'b0, a1} + {2'b0, a2} + {2'b0, a3};
            wire [4:0] s23 = {2'b0, a4} + {2'b0, a5} + {2'b0, a6} + {2'b0, a7};
            assign l1_comb[g*6 +: 6] = {1'b0, s01} + {1'b0, s23};
        end
    endgenerate

    // Pad 22 -> 24 six-bit entries for Stage 2
    wire [G2*4*6-1:0] l1_pad = {{((G2*4 - G1)*6){1'b0}}, l1_flat};
    reg  [G2*8-1:0]   l2_flat;
    wire [G2*8-1:0]   l2_comb;

    generate
        for (g = 0; g < G2; g = g + 1) begin : gen_w2
            wire [5:0] b0 = l1_pad[(g*4 + 0)*6 +: 6];
            wire [5:0] b1 = l1_pad[(g*4 + 1)*6 +: 6];
            wire [5:0] b2 = l1_pad[(g*4 + 2)*6 +: 6];
            wire [5:0] b3 = l1_pad[(g*4 + 3)*6 +: 6];
            assign l2_comb[g*8 +: 8] = ({2'b0, b0} + {2'b0, b1}) + ({2'b0, b2} + {2'b0, b3});
        end
    endgenerate

    // Stage 3: final sum of 6 x 8-bit partial sums -> 11-bit weight
    wire [7:0] c0 = l2_flat[0*8 +: 8];
    wire [7:0] c1 = l2_flat[1*8 +: 8];
    wire [7:0] c2 = l2_flat[2*8 +: 8];
    wire [7:0] c3 = l2_flat[3*8 +: 8];
    wire [7:0] c4 = l2_flat[4*8 +: 8];
    wire [7:0] c5 = l2_flat[5*8 +: 8];
    wire [9:0] sum_a = {2'b0, c0} + {2'b0, c1} + {2'b0, c2};
    wire [9:0] sum_b = {2'b0, c3} + {2'b0, c4} + {2'b0, c5};
    wire [10:0] wt_comb = {1'b0, sum_a} + {1'b0, sum_b};

    always @(posedge clk) begin
        if (!rst_n) begin
            l0_flat <= {(G0*3){1'b0}};
            l1_flat <= {(G1*6){1'b0}};
            l2_flat <= {(G2*8){1'b0}};
            wt      <= 11'd0;
        end else begin
            l0_flat <= l0_comb;
            l1_flat <= l1_comb;
            l2_flat <= l2_comb;
            wt      <= wt_comb;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Adaptive Affine Threshold Engine (100% Shift-Add, 0 Multipliers)
// T = max(cfg_tau, min(15, ((cfg_a * syn_wt) >> 8) + cfg_b))
// T_gray = max(0, T - cfg_delta)
// -----------------------------------------------------------------------------
module bike_thresh_unit (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [10:0] syn_wt,
    input  wire [3:0]  cfg_tau,
    input  wire [3:0]  cfg_a,
    input  wire [3:0]  cfg_b,
    input  wire [3:0]  cfg_delta,
    output reg  [3:0]  thresh_T,
    output reg  [3:0]  thresh_T_gray
);
    wire [14:0] t0   = cfg_a[0] ? {4'd0, syn_wt}         : 15'd0;
    wire [14:0] t1   = cfg_a[1] ? {3'd0, syn_wt, 1'b0}   : 15'd0;
    wire [14:0] t2   = cfg_a[2] ? {2'd0, syn_wt, 2'b00}  : 15'd0;
    wire [14:0] t3   = cfg_a[3] ? {1'd0, syn_wt, 3'b000} : 15'd0;
    wire [14:0] prod = (t0 + t1) + (t2 + t3);

    wire [7:0]  lin      = {1'b0, prod[14:8]} + {4'd0, cfg_b};
    wire [3:0]  clamped  = (lin > 8'd15) ? 4'd15 : lin[3:0];
    wire [3:0]  t_next   = (clamped < cfg_tau) ? cfg_tau : clamped;
    wire [3:0]  tg_next  = (t_next > cfg_delta) ? (t_next - cfg_delta) : 4'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            thresh_T      <= 4'd8;
            thresh_T_gray <= 4'd6;
        end else begin
            thresh_T      <= t_next;
            thresh_T_gray <= tg_next;
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Top-Level BIKE QC-MDPC Black-Gray-Flip (BGF) Decoder
// -----------------------------------------------------------------------------
module bike_qcmdpc_dec #(
    parameter R   = 1021,
    parameter DV  = 15,
    parameter PAR = 64
) (
    input  wire        clk,
    input  wire        rst_n,

    // Sparse secret key load interface (H0, H1: 15 cyclic taps each in 0..R-1)
    input  wire        key_we,
    input  wire        key_poly,
    input  wire [3:0]  key_idx,
    input  wire [9:0]  key_val,

    // 32-bit syndrome & error load interface (32 words cover 1021 bits)
    input  wire        syn_we,
    input  wire [4:0]  syn_word,
    input  wire [31:0] syn_wdata,
    input  wire        e_we,

    // Configuration
    input  wire [3:0]  cfg_tau,
    input  wire [3:0]  cfg_delta,
    input  wire [3:0]  cfg_mask_thresh,
    input  wire [3:0]  cfg_a,
    input  wire [3:0]  cfg_b,
    input  wire [3:0]  cfg_max_iters,
    input  wire        cfg_bgf_en,
    input  wire        op_mode,       // 0 = BGF Decode, 1 = Encode Syndrome S = H0*E0 + H1*E1
    input  wire        start,

    // Status & 32-bit readout interface
    output wire        busy,
    output reg         done,
    output reg         decode_ok,
    output reg  [3:0]  iters_used,
    output reg  [10:0] final_syn_wt,
    input  wire        e_poly,
    input  wire [4:0]  e_word,
    input  wire        syn_rdata_sel, // 0 = read E[e_poly], 1 = read S
    output reg  [31:0] e_rdata
);
    localparam NUM_CHUNKS = (R + PAR - 1) / PAR;          // 16
    localparam LAST_W     = R - (NUM_CHUNKS - 1) * PAR;   // 61
    localparam LAST_WORD_W = R - 31 * 32;                 // 29

    // FSM states
    localparam [2:0] ST_IDLE         = 3'd0;
    localparam [2:0] ST_EVAL_WT      = 3'd1;
    localparam [2:0] ST_DEC_SH       = 3'd2;
    localparam [2:0] ST_DEC_RROT_UPC = 3'd3;
    localparam [2:0] ST_DEC_FLIP     = 3'd4;
    localparam [2:0] ST_DEC_LROT_XOR = 3'd5;
    localparam [2:0] ST_ENC_ISSUE    = 3'd6;
    localparam [2:0] ST_ENC_DRAIN    = 3'd7;

    // BGF Phases
    localparam [1:0] PH_MAIN  = 2'd0;
    localparam [1:0] PH_BLACK = 2'd1;
    localparam [1:0] PH_GRAY  = 2'd2;

    reg [2:0] state;
    reg [1:0] phase;
    reg       op_mode_reg;
    reg [3:0] iter_cnt;
    reg [4:0] step;        // 0..31: step[4]=poly, step[3:0]=chunk
    reg [2:0] pipe_cnt;
    reg [2:0] wt_cnt;
    reg [3:0] T_latched;
    reg [3:0] Tg_latched;

    // Encode pipeline valid shift register
    reg enc_v0, enc_v1, enc_v2, enc_v3, enc_v4;

    assign busy = (state != ST_IDLE);

    // Core architectural state registers
    reg [DV*10-1:0] h0_flat;
    reg [DV*10-1:0] h1_flat;
    reg [R-1:0]     S;
    reg [R-1:0]     E0, E1;
    reg [R-1:0]     BLK0, BLK1;
    reg [R-1:0]     GRY0, GRY1;

    // Registered cyclic shift amounts for the 15 taps: (64*chunk + h_k) mod R
    reg [DV*10-1:0] sh_reg_flat;
    reg [PAR-1:0]   lrot_din;

    wire       cur_poly  = step[4];
    wire [3:0] cur_chunk = step[3:0];

    // Compute (64*chunk + h[poly][k]) mod R combinationally for all DV=15 taps
    wire [DV*10-1:0] sh_next_flat;
    genvar k, b;
    generate
        for (k = 0; k < DV; k = k + 1) begin : gen_sh_calc
            wire [9:0]  hk      = cur_poly ? h1_flat[k*10 +: 10] : h0_flat[k*10 +: 10];
            wire [10:0] sum_raw = {1'b0, cur_chunk, 6'd0} + {1'b0, hk};
            wire [10:0] sum_sub = sum_raw - R[10:0];
            assign sh_next_flat[k*10 +: 10] = (sum_raw >= R[10:0]) ? sum_sub[9:0] : sum_raw[9:0];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 15 Parallel 3-Stage Pipelined Modulo-R Cyclic Right-Rotators
    // -------------------------------------------------------------------------
    wire [PAR-1:0] rrot_out [0:DV-1];
    generate
        for (k = 0; k < DV; k = k + 1) begin : gen_rrot
            bike_cyclic_rrot #(
                .R(R),
                .PAR(PAR)
            ) u_rrot (
                .clk   (clk),
                .rst_n (rst_n),
                .din   (S),
                .sh    (sh_reg_flat[k*10 +: 10]),
                .dout  (rrot_out[k])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 64 Parallel 2-Stage Pipelined 15-Input UPC Popcount Trees
    // -------------------------------------------------------------------------
    wire [3:0] upc_cnt [0:PAR-1];
    generate
        for (b = 0; b < PAR; b = b + 1) begin : gen_upc
            wire [DV-1:0] upc_bits;
            for (k = 0; k < DV; k = k + 1) begin : gen_upc_tap
                assign upc_bits[k] = rrot_out[k][b];
            end
            bike_upc_popcnt15 u_upc (
                .clk   (clk),
                .rst_n (rst_n),
                .bits  (upc_bits),
                .cnt   (upc_cnt[b])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Chunk Read Muxes for E, BLK, GRY (64 bits, zero-padded on last chunk)
    // -------------------------------------------------------------------------
    wire [R-1:0] cur_E_vec   = cur_poly ? E1   : E0;
    wire [R-1:0] cur_BLK_vec = cur_poly ? BLK1 : BLK0;
    wire [R-1:0] cur_GRY_vec = cur_poly ? GRY1 : GRY0;

    // Pad vectors to NUM_CHUNKS*PAR = 1024 bits for clean constant-slice muxing
    localparam PAD_VEC_W = NUM_CHUNKS * PAR; // 1024
    wire [PAD_VEC_W-1:0] cur_E_pad   = {{(PAD_VEC_W - R){1'b0}}, cur_E_vec};
    wire [PAD_VEC_W-1:0] cur_BLK_pad = {{(PAD_VEC_W - R){1'b0}}, cur_BLK_vec};
    wire [PAD_VEC_W-1:0] cur_GRY_pad = {{(PAD_VEC_W - R){1'b0}}, cur_GRY_vec};

    reg [PAR-1:0] e_chunk_slice;
    reg [PAR-1:0] blk_chunk_slice;
    reg [PAR-1:0] gry_chunk_slice;

    always @(*) begin
        case (cur_chunk)
            4'd0:  begin e_chunk_slice = cur_E_pad[0*64  +: 64]; blk_chunk_slice = cur_BLK_pad[0*64  +: 64]; gry_chunk_slice = cur_GRY_pad[0*64  +: 64]; end
            4'd1:  begin e_chunk_slice = cur_E_pad[1*64  +: 64]; blk_chunk_slice = cur_BLK_pad[1*64  +: 64]; gry_chunk_slice = cur_GRY_pad[1*64  +: 64]; end
            4'd2:  begin e_chunk_slice = cur_E_pad[2*64  +: 64]; blk_chunk_slice = cur_BLK_pad[2*64  +: 64]; gry_chunk_slice = cur_GRY_pad[2*64  +: 64]; end
            4'd3:  begin e_chunk_slice = cur_E_pad[3*64  +: 64]; blk_chunk_slice = cur_BLK_pad[3*64  +: 64]; gry_chunk_slice = cur_GRY_pad[3*64  +: 64]; end
            4'd4:  begin e_chunk_slice = cur_E_pad[4*64  +: 64]; blk_chunk_slice = cur_BLK_pad[4*64  +: 64]; gry_chunk_slice = cur_GRY_pad[4*64  +: 64]; end
            4'd5:  begin e_chunk_slice = cur_E_pad[5*64  +: 64]; blk_chunk_slice = cur_BLK_pad[5*64  +: 64]; gry_chunk_slice = cur_GRY_pad[5*64  +: 64]; end
            4'd6:  begin e_chunk_slice = cur_E_pad[6*64  +: 64]; blk_chunk_slice = cur_BLK_pad[6*64  +: 64]; gry_chunk_slice = cur_GRY_pad[6*64  +: 64]; end
            4'd7:  begin e_chunk_slice = cur_E_pad[7*64  +: 64]; blk_chunk_slice = cur_BLK_pad[7*64  +: 64]; gry_chunk_slice = cur_GRY_pad[7*64  +: 64]; end
            4'd8:  begin e_chunk_slice = cur_E_pad[8*64  +: 64]; blk_chunk_slice = cur_BLK_pad[8*64  +: 64]; gry_chunk_slice = cur_GRY_pad[8*64  +: 64]; end
            4'd9:  begin e_chunk_slice = cur_E_pad[9*64  +: 64]; blk_chunk_slice = cur_BLK_pad[9*64  +: 64]; gry_chunk_slice = cur_GRY_pad[9*64  +: 64]; end
            4'd10: begin e_chunk_slice = cur_E_pad[10*64 +: 64]; blk_chunk_slice = cur_BLK_pad[10*64 +: 64]; gry_chunk_slice = cur_GRY_pad[10*64 +: 64]; end
            4'd11: begin e_chunk_slice = cur_E_pad[11*64 +: 64]; blk_chunk_slice = cur_BLK_pad[11*64 +: 64]; gry_chunk_slice = cur_GRY_pad[11*64 +: 64]; end
            4'd12: begin e_chunk_slice = cur_E_pad[12*64 +: 64]; blk_chunk_slice = cur_BLK_pad[12*64 +: 64]; gry_chunk_slice = cur_GRY_pad[12*64 +: 64]; end
            4'd13: begin e_chunk_slice = cur_E_pad[13*64 +: 64]; blk_chunk_slice = cur_BLK_pad[13*64 +: 64]; gry_chunk_slice = cur_GRY_pad[13*64 +: 64]; end
            4'd14: begin e_chunk_slice = cur_E_pad[14*64 +: 64]; blk_chunk_slice = cur_BLK_pad[14*64 +: 64]; gry_chunk_slice = cur_GRY_pad[14*64 +: 64]; end
            default: begin e_chunk_slice = cur_E_pad[15*64 +: 64]; blk_chunk_slice = cur_BLK_pad[15*64 +: 64]; gry_chunk_slice = cur_GRY_pad[15*64 +: 64]; end
        endcase
    end

    // -------------------------------------------------------------------------
    // Parallel BGF Bit-Flip Decision & Black/Gray Classification (PAR=64)
    // -------------------------------------------------------------------------
    wire [PAR-1:0] is_black_d;
    wire [PAR-1:0] is_gray_d;
    wire [PAR-1:0] flip_d;

    generate
        for (b = 0; b < PAR; b = b + 1) begin : gen_decide
            wire valid_pos = (cur_chunk != 4'd15) || (b < LAST_W);
            wire ge_T      = (upc_cnt[b] >= T_latched);
            wire ge_Tg     = (upc_cnt[b] >= Tg_latched);
            wire ge_mask   = (upc_cnt[b] >= cfg_mask_thresh);

            assign is_black_d[b] = valid_pos && ge_T;
            assign is_gray_d[b]  = valid_pos && ge_Tg && !ge_T;
            assign flip_d[b]     = (phase == PH_MAIN)  ? is_black_d[b] :
                                   (phase == PH_BLACK) ? (valid_pos && blk_chunk_slice[b] && ge_mask) :
                                                         (valid_pos && gry_chunk_slice[b] && ge_mask);
        end
    endgenerate

    wire any_flip = |flip_d;

    // -------------------------------------------------------------------------
    // 15 Parallel 3-Stage Pipelined Modulo-R Cyclic Left-Rotators + 2-Stage XOR
    // -------------------------------------------------------------------------
    wire [R-1:0] lrot_out [0:DV-1];
    generate
        for (k = 0; k < DV; k = k + 1) begin : gen_lrot
            bike_cyclic_lrot #(
                .R(R),
                .PAR(PAR)
            ) u_lrot (
                .clk   (clk),
                .rst_n (rst_n),
                .din   (lrot_din),
                .sh    (sh_reg_flat[k*10 +: 10]),
                .dout  (lrot_out[k])
            );
        end
    endgenerate

    // Stage 0 of 15-to-1 XOR tree (3 groups of 5-input XOR -> 1 LUT6 depth)
    reg [R-1:0] xor_g0, xor_g1, xor_g2;
    wire [R-1:0] xor_g0_comb = lrot_out[0]  ^ lrot_out[1]  ^ lrot_out[2]  ^ lrot_out[3]  ^ lrot_out[4];
    wire [R-1:0] xor_g1_comb = lrot_out[5]  ^ lrot_out[6]  ^ lrot_out[7]  ^ lrot_out[8]  ^ lrot_out[9];
    wire [R-1:0] xor_g2_comb = lrot_out[10] ^ lrot_out[11] ^ lrot_out[12] ^ lrot_out[13] ^ lrot_out[14];

    // Stage 1: final 4-input XOR into S (1 LUT6 depth)
    wire [R-1:0] S_xored = S ^ xor_g0 ^ xor_g1 ^ xor_g2;

    // -------------------------------------------------------------------------
    // Syndrome Weight Popcount Tree & Adaptive Affine Threshold Unit
    // -------------------------------------------------------------------------
    wire [10:0] syn_wt_out;
    wire [3:0]  thresh_T;
    wire [3:0]  thresh_T_gray;

    bike_syn_wt #(.R(R)) u_syn_wt (
        .clk   (clk),
        .rst_n (rst_n),
        .syn   (S),
        .wt    (syn_wt_out)
    );

    bike_thresh_unit u_thresh (
        .clk           (clk),
        .rst_n         (rst_n),
        .syn_wt        (syn_wt_out),
        .cfg_tau       (cfg_tau),
        .cfg_a         (cfg_a),
        .cfg_b         (cfg_b),
        .cfg_delta     (cfg_delta),
        .thresh_T      (thresh_T),
        .thresh_T_gray (thresh_T_gray)
    );

    // -------------------------------------------------------------------------
    // Host 32-Bit Readout Mux (E0, E1, or S)
    // -------------------------------------------------------------------------
    localparam PAD_RD_W = 32 * 32; // 1024
    wire [R-1:0]        rd_src_raw = syn_rdata_sel ? S : (e_poly ? E1 : E0);
    wire [PAD_RD_W-1:0] rd_src_pad = {{(PAD_RD_W - R){1'b0}}, rd_src_raw};

    integer w_idx;
    always @(*) begin
        e_rdata = 32'd0;
        for (w_idx = 0; w_idx < 32; w_idx = w_idx + 1) begin
            if (e_word == w_idx[4:0])
                e_rdata = rd_src_pad[w_idx*32 +: 32];
        end
    end

    // -------------------------------------------------------------------------
    // Sequential Control, Key/Host Load, Error/Mask/Syndrome Update
    // -------------------------------------------------------------------------
    integer idx, c_idx;
    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            phase        <= PH_MAIN;
            op_mode_reg  <= 1'b0;
            iter_cnt     <= 4'd0;
            step         <= 5'd0;
            pipe_cnt     <= 3'd0;
            wt_cnt       <= 3'd0;
            T_latched    <= 4'd8;
            Tg_latched   <= 4'd6;
            enc_v0       <= 1'b0;
            enc_v1       <= 1'b0;
            enc_v2       <= 1'b0;
            enc_v3       <= 1'b0;
            enc_v4       <= 1'b0;
            done         <= 1'b0;
            decode_ok    <= 1'b0;
            iters_used   <= 4'd0;
            final_syn_wt <= 11'd0;
            h0_flat      <= {(DV*10){1'b0}};
            h1_flat      <= {(DV*10){1'b0}};
            sh_reg_flat  <= {(DV*10){1'b0}};
            lrot_din     <= {PAR{1'b0}};
            xor_g0       <= {R{1'b0}};
            xor_g1       <= {R{1'b0}};
            xor_g2       <= {R{1'b0}};
            S            <= {R{1'b0}};
            E0           <= {R{1'b0}};
            E1           <= {R{1'b0}};
            BLK0         <= {R{1'b0}};
            BLK1         <= {R{1'b0}};
            GRY0         <= {R{1'b0}};
            GRY1         <= {R{1'b0}};
        end else begin
            // Always advance the 15-to-1 XOR Stage 0 registers
            xor_g0 <= xor_g0_comb;
            xor_g1 <= xor_g1_comb;
            xor_g2 <= xor_g2_comb;

            // Encode pipeline valid shift register
            enc_v1 <= enc_v0;
            enc_v2 <= enc_v1;
            enc_v3 <= enc_v2;
            enc_v4 <= enc_v3;

            // Default enc_v0 low unless issuing in ST_ENC_ISSUE
            enc_v0 <= 1'b0;

            case (state)
                ST_IDLE: begin
                    // Host sparse key write
                    if (key_we) begin
                        for (idx = 0; idx < DV; idx = idx + 1) begin
                            if (key_idx == idx[3:0]) begin
                                if (!key_poly)
                                    h0_flat[idx*10 +: 10] <= key_val;
                                else
                                    h1_flat[idx*10 +: 10] <= key_val;
                            end
                        end
                    end

                    // Host 32-bit syndrome word write
                    if (syn_we) begin
                        for (idx = 0; idx < 31; idx = idx + 1) begin
                            if (syn_word == idx[4:0])
                                S[idx*32 +: 32] <= syn_wdata;
                        end
                        if (syn_word == 5'd31)
                            S[R-1 : 31*32] <= syn_wdata[LAST_WORD_W-1:0];
                    end

                    // Host 32-bit error word write (for OP_ENCODE_SYN)
                    if (e_we) begin
                        for (idx = 0; idx < 31; idx = idx + 1) begin
                            if (e_word == idx[4:0]) begin
                                if (!e_poly)
                                    E0[idx*32 +: 32] <= syn_wdata;
                                else
                                    E1[idx*32 +: 32] <= syn_wdata;
                            end
                        end
                        if (e_word == 5'd31) begin
                            if (!e_poly)
                                E0[R-1 : 31*32] <= syn_wdata[LAST_WORD_W-1:0];
                            else
                                E1[R-1 : 31*32] <= syn_wdata[LAST_WORD_W-1:0];
                        end
                    end

                    if (start) begin
                        done        <= 1'b0;
                        decode_ok   <= 1'b0;
                        iters_used  <= 4'd0;
                        op_mode_reg <= op_mode;
                        step        <= 5'd0;
                        wt_cnt      <= 3'd0;
                        if (op_mode) begin
                            S     <= {R{1'b0}};
                            state <= ST_ENC_ISSUE;
                        end else begin
                            E0       <= {R{1'b0}};
                            E1       <= {R{1'b0}};
                            BLK0     <= {R{1'b0}};
                            BLK1     <= {R{1'b0}};
                            GRY0     <= {R{1'b0}};
                            GRY1     <= {R{1'b0}};
                            iter_cnt <= 4'd0;
                            phase    <= PH_MAIN;
                            state    <= ST_EVAL_WT;
                        end
                    end
                end

                ST_EVAL_WT: begin
                    if (wt_cnt < 3'd5) begin
                        wt_cnt <= wt_cnt + 3'd1;
                    end else begin
                        final_syn_wt <= syn_wt_out;
                        if (op_mode_reg) begin
                            decode_ok <= (syn_wt_out == 11'd0);
                            done      <= 1'b1;
                            state     <= ST_IDLE;
                        end else if (syn_wt_out == 11'd0) begin
                            decode_ok  <= 1'b1;
                            iters_used <= iter_cnt;
                            done       <= 1'b1;
                            state      <= ST_IDLE;
                        end else if (iter_cnt == 4'd0) begin
                            if (cfg_max_iters == 4'd0) begin
                                decode_ok  <= 1'b0;
                                iters_used <= 4'd0;
                                done       <= 1'b1;
                                state      <= ST_IDLE;
                            end else begin
                                iter_cnt   <= 4'd1;
                                phase      <= PH_MAIN;
                                T_latched  <= thresh_T;
                                Tg_latched <= thresh_T_gray;
                                step       <= 5'd0;
                                state      <= ST_DEC_SH;
                            end
                        end else if (phase == PH_MAIN && iter_cnt == 4'd1 && cfg_bgf_en) begin
                            phase <= PH_BLACK;
                            step  <= 5'd0;
                            state <= ST_DEC_SH;
                        end else if (phase == PH_BLACK) begin
                            phase <= PH_GRAY;
                            step  <= 5'd0;
                            state <= ST_DEC_SH;
                        end else begin
                            if (iter_cnt >= cfg_max_iters) begin
                                decode_ok  <= 1'b0;
                                iters_used <= iter_cnt;
                                done       <= 1'b1;
                                state      <= ST_IDLE;
                            end else begin
                                iter_cnt   <= iter_cnt + 4'd1;
                                phase      <= PH_MAIN;
                                T_latched  <= thresh_T;
                                Tg_latched <= thresh_T_gray;
                                step       <= 5'd0;
                                state      <= ST_DEC_SH;
                            end
                        end
                    end
                end

                ST_DEC_SH: begin
                    sh_reg_flat <= sh_next_flat;
                    pipe_cnt    <= 3'd0;
                    state       <= ST_DEC_RROT_UPC;
                end

                ST_DEC_RROT_UPC: begin
                    if (pipe_cnt < 3'd4) begin
                        pipe_cnt <= pipe_cnt + 3'd1;
                    end else begin
                        state <= ST_DEC_FLIP;
                    end
                end

                ST_DEC_FLIP: begin
                    // Update E0/E1 and (in PH_MAIN) BLK/GRY for current chunk
                    for (c_idx = 0; c_idx < NUM_CHUNKS - 1; c_idx = c_idx + 1) begin
                        if (cur_chunk == c_idx[3:0]) begin
                            if (!cur_poly) begin
                                E0[c_idx*PAR +: PAR] <= E0[c_idx*PAR +: PAR] ^ flip_d;
                                if (phase == PH_MAIN) begin
                                    BLK0[c_idx*PAR +: PAR] <= is_black_d;
                                    GRY0[c_idx*PAR +: PAR] <= is_gray_d;
                                end
                            end else begin
                                E1[c_idx*PAR +: PAR] <= E1[c_idx*PAR +: PAR] ^ flip_d;
                                if (phase == PH_MAIN) begin
                                    BLK1[c_idx*PAR +: PAR] <= is_black_d;
                                    GRY1[c_idx*PAR +: PAR] <= is_gray_d;
                                end
                            end
                        end
                    end
                    if (cur_chunk == 4'd15) begin
                        if (!cur_poly) begin
                            E0[R-1 : 15*PAR] <= E0[R-1 : 15*PAR] ^ flip_d[LAST_W-1:0];
                            if (phase == PH_MAIN) begin
                                BLK0[R-1 : 15*PAR] <= is_black_d[LAST_W-1:0];
                                GRY0[R-1 : 15*PAR] <= is_gray_d[LAST_W-1:0];
                            end
                        end else begin
                            E1[R-1 : 15*PAR] <= E1[R-1 : 15*PAR] ^ flip_d[LAST_W-1:0];
                            if (phase == PH_MAIN) begin
                                BLK1[R-1 : 15*PAR] <= is_black_d[LAST_W-1:0];
                                GRY1[R-1 : 15*PAR] <= is_gray_d[LAST_W-1:0];
                            end
                        end
                    end

                    lrot_din <= flip_d;

                    if (any_flip) begin
                        pipe_cnt <= 3'd0;
                        state    <= ST_DEC_LROT_XOR;
                    end else if (step == 5'd31) begin
                        wt_cnt <= 3'd0;
                        state  <= ST_EVAL_WT;
                    end else begin
                        step  <= step + 5'd1;
                        state <= ST_DEC_SH;
                    end
                end

                ST_DEC_LROT_XOR: begin
                    if (pipe_cnt < 3'd4) begin
                        pipe_cnt <= pipe_cnt + 3'd1;
                    end else begin
                        S <= S_xored;
                        if (step == 5'd31) begin
                            wt_cnt <= 3'd0;
                            state  <= ST_EVAL_WT;
                        end else begin
                            step  <= step + 5'd1;
                            state <= ST_DEC_SH;
                        end
                    end
                end

                ST_ENC_ISSUE: begin
                    sh_reg_flat <= sh_next_flat;
                    lrot_din    <= e_chunk_slice;
                    enc_v0      <= 1'b1;
                    if (enc_v4)
                        S <= S_xored;
                    if (step == 5'd31) begin
                        state <= ST_ENC_DRAIN;
                    end else begin
                        step <= step + 5'd1;
                    end
                end

                ST_ENC_DRAIN: begin
                    if (enc_v4)
                        S <= S_xored;
                    if (!enc_v0 && !enc_v1 && !enc_v2 && !enc_v3 && !enc_v4) begin
                        wt_cnt <= 3'd0;
                        state  <= ST_EVAL_WT;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
