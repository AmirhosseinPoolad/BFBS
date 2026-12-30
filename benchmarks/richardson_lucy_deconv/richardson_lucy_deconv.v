// Richardson-Lucy (RL) Iterative 2D PSF Image Deconvolution Accelerator
// Pure Verilog-2005, unsigned 16-bit Q4.12 fixed-point (DATA_W=16, FRAC_W=12).
//
// Iteration equation:
//   O^(k+1) = O^(k) * ( H^T * ( I / (H * O^(k) + eps) ) )
//
// Five fused streaming pipeline subsystems (PAR_PIX=16 pixels/cycle, PSF_SZ=9):
//   1. 16-bank synchronous frame BRAMs (I, ping-pong O_A / O_B)
//   2. Forward 9x9 2D PSF convolution engine (8 circular line-buffer BRAMs +
//      +/-4 replicate-edge halo + 1,296 unsigned 16x16 multipliers + 4-stage adder tree)
//   3. 16-lane 18-stage pipelined restoring fixed-point ratio divider
//   4. Adjoint flipped-9x9 PSF correlation engine (H[8-r][8-c], 1,296 multipliers)
//   5. Multiplicative positivity update (16 multipliers -> 2,608 total) & 32-bit L1 monitor

module rl_sp_bram_bank #(
    parameter DEPTH  = 256,
    parameter ADDR_W = 8,
    parameter DATA_W = 16
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [DATA_W-1:0] wdata,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [DATA_W-1:0] rdata
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

module rl_dp_bram_bank #(
    parameter DEPTH  = 256,
    parameter ADDR_W = 8,
    parameter DATA_W = 16
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [DATA_W-1:0] wdata,
    input  wire [ADDR_W-1:0] raddr_a,
    output reg  [DATA_W-1:0] rdata_a,
    input  wire [ADDR_W-1:0] raddr_b,
    output reg  [DATA_W-1:0] rdata_b
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata_a <= mem[raddr_a];
        rdata_b <= mem[raddr_b];
    end
endmodule

module rl_lb_bram_bank #(
    parameter DEPTH  = 4,
    parameter ADDR_W = 2,
    parameter DATA_W = 256
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] addr,
    input  wire [DATA_W-1:0] wdata,
    output reg  [DATA_W-1:0] rdata
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        rdata <= mem[addr];
        if (we)
            mem[addr] <= wdata;
    end
endmodule

module rl_conv2d_9x9_par16 #(
    parameter IMG_W   = 64,
    parameter IMG_H   = 64,
    parameter PAR_PIX = 16,
    parameter PSF_SZ  = 9,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 12,
    parameter BEAT_W  = 8
) (
    input  wire                             clk,
    input  wire                             rst_n,
    input  wire                             in_valid,
    input  wire [PAR_PIX*DATA_W-1:0]        in_data,
    input  wire [PSF_SZ*PSF_SZ*DATA_W-1:0]  psf_flat,
    output wire                             out_pre_valid,
    output wire [BEAT_W-1:0]                out_pre_beat,
    output reg                              out_valid,
    output reg  [BEAT_W-1:0]                out_beat,
    output reg  [PAR_PIX*DATA_W-1:0]        out_data
);
    localparam HALF          = (PSF_SZ - 1) / 2;       // 4
    localparam NUM_LB        = PSF_SZ - 1;             // 8
    localparam PSF_TAPS      = PSF_SZ * PSF_SZ;        // 81
    localparam BEATS_PER_ROW = IMG_W / PAR_PIX;        // 4
    localparam BX_W          = (BEATS_PER_ROW > 1) ? $clog2(BEATS_PER_ROW) : 1;
    localparam ROW_W         = $clog2(IMG_H);          // 6
    localparam Y_W           = $clog2(IMG_H + HALF);   // 7
    localparam BEAT_BITS     = PAR_PIX * DATA_W;       // 256
    localparam WIN_PIX       = PAR_PIX + 2 * HALF;     // 24
    localparam WIN_BITS      = WIN_PIX * DATA_W;       // 384
    localparam HALO_BITS     = HALF * DATA_W;          // 64
    localparam [BX_W-1:0] LAST_BX      = BEATS_PER_ROW - 1;
    localparam [Y_W-1:0]  IMG_H_U      = IMG_H;
    localparam [Y_W-1:0]  LAST_REAL_Y  = IMG_H - 1;
    localparam [Y_W-1:0]  LAST_FLUSH_Y = IMG_H + HALF - 1;
    localparam [Y_W-1:0]  HALF_U       = HALF;
    localparam [Y_W:0]    HALF_EXT     = HALF;
    localparam [Y_W:0]    MAX_SUM_YR   = IMG_H - 1 + HALF;
    localparam [Y_W:0]    IMG_H_M1_EXT = IMG_H - 1;
    localparam [2:0]      LAST_BANK    = (IMG_H - 1) & 7;

    // -------------------------------------------------------------------------
    // Stage L0: 8 circular synchronous line-buffer BRAMs + 4-row vertical flush
    // -------------------------------------------------------------------------
    reg               vflush;
    reg [Y_W-1:0]     in_y;
    reg [BX_W-1:0]    in_bx;

    wire              lb_active = vflush || in_valid;
    wire              lb_we_en  = (!vflush) && in_valid;
    wire [2:0]        wr_bank   = in_y[2:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            vflush <= 1'b0;
            in_y   <= {Y_W{1'b0}};
            in_bx  <= {BX_W{1'b0}};
        end else if (lb_active) begin
            if (in_bx == LAST_BX) begin
                in_bx <= {BX_W{1'b0}};
                if (!vflush && (in_y == LAST_REAL_Y)) begin
                    vflush <= 1'b1;
                    in_y   <= IMG_H_U;
                end else if (vflush && (in_y == LAST_FLUSH_Y)) begin
                    vflush <= 1'b0;
                    in_y   <= {Y_W{1'b0}};
                end else begin
                    in_y   <= in_y + {{(Y_W-1){1'b0}}, 1'b1};
                end
            end else begin
                in_bx <= in_bx + {{(BX_W-1){1'b0}}, 1'b1};
            end
        end
    end

    wire [BEAT_BITS-1:0] lb_rd [0:NUM_LB-1];
    genvar gb;
    generate
        for (gb = 0; gb < NUM_LB; gb = gb + 1) begin : gen_lb
            localparam [2:0] GB_U = gb;
            wire bank_we = lb_we_en && (wr_bank == GB_U);
            rl_lb_bram_bank #(
                .DEPTH (BEATS_PER_ROW),
                .ADDR_W(BX_W),
                .DATA_W(BEAT_BITS)
            ) u_lb (
                .clk  (clk),
                .we   (bank_we),
                .addr (in_bx),
                .wdata(in_data),
                .rdata(lb_rd[gb])
            );
        end
    endgenerate

    reg                  lb_act_d1;
    reg [Y_W-1:0]        in_y_d1;
    reg [BX_W-1:0]       in_bx_d1;
    reg [BEAT_BITS-1:0]  in_data_d1;

    always @(posedge clk) begin
        if (!rst_n) begin
            lb_act_d1 <= 1'b0;
            in_y_d1   <= {Y_W{1'b0}};
            in_bx_d1  <= {BX_W{1'b0}};
        end else begin
            lb_act_d1 <= lb_active;
            in_y_d1   <= in_y;
            in_bx_d1  <= in_bx;
        end
        in_data_d1 <= in_data;
    end

    // -------------------------------------------------------------------------
    // Stage L1: Vertical 9-row replicate-edge clamp & bank mux
    // -------------------------------------------------------------------------
    wire                 vrow_en_c = lb_act_d1 && (in_y_d1 >= HALF_U);
    wire [Y_W-1:0]       out_y_ext = in_y_d1 - HALF_U;
    wire [ROW_W-1:0]     out_y_c   = out_y_ext[ROW_W-1:0];

    reg                  vrow_valid;
    reg [ROW_W-1:0]      vrow_y;
    reg [BX_W-1:0]       vrow_bx;
    reg [BEAT_BITS-1:0]  vrow [0:PSF_SZ-1];

    always @(posedge clk) begin
        if (!rst_n) begin
            vrow_valid <= 1'b0;
            vrow_y     <= {ROW_W{1'b0}};
            vrow_bx    <= {BX_W{1'b0}};
        end else begin
            vrow_valid <= vrow_en_c;
            vrow_y     <= out_y_c;
            vrow_bx    <= in_bx_d1;
        end
    end

    genvar gr;
    generate
        for (gr = 0; gr < PSF_SZ - 1; gr = gr + 1) begin : gen_vmux
            localparam [Y_W:0] GR_U = gr;
            wire [Y_W:0] sum_yr = {1'b0, out_y_ext} + GR_U;
            wire [Y_W:0] src_y  = (sum_yr < HALF_EXT)
                                  ? {(Y_W+1){1'b0}}
                                  : ((sum_yr >= MAX_SUM_YR)
                                     ? IMG_H_M1_EXT
                                     : (sum_yr - HALF_EXT));
            wire [2:0]   sel_b  = src_y[2:0];

            always @(posedge clk) begin
                case (sel_b)
                    3'd0: vrow[gr] <= lb_rd[0];
                    3'd1: vrow[gr] <= lb_rd[1];
                    3'd2: vrow[gr] <= lb_rd[2];
                    3'd3: vrow[gr] <= lb_rd[3];
                    3'd4: vrow[gr] <= lb_rd[4];
                    3'd5: vrow[gr] <= lb_rd[5];
                    3'd6: vrow[gr] <= lb_rd[6];
                    default: vrow[gr] <= lb_rd[7];
                endcase
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (in_y_d1 < IMG_H_U)
            vrow[PSF_SZ-1] <= in_data_d1;
        else
            vrow[PSF_SZ-1] <= lb_rd[LAST_BANK];
    end

    // -------------------------------------------------------------------------
    // Stage L2: Horizontal +/-4 halo & replicate-edge extension (zero bubbles)
    // -------------------------------------------------------------------------
    reg                  h_valid;
    reg [ROW_W-1:0]      h_y;
    reg [BX_W-1:0]       h_bx;
    reg [BEAT_BITS-1:0]  h_cur     [0:PSF_SZ-1];
    reg [HALO_BITS-1:0]  h_prev_r4 [0:PSF_SZ-1];

    reg                  win_valid;
    reg [BEAT_W-1:0]     win_beat;
    reg [WIN_BITS-1:0]   win_row   [0:PSF_SZ-1];

    always @(posedge clk) begin
        if (!rst_n) begin
            h_valid   <= 1'b0;
            h_y       <= {ROW_W{1'b0}};
            h_bx      <= {BX_W{1'b0}};
            win_valid <= 1'b0;
            win_beat  <= {BEAT_W{1'b0}};
        end else begin
            win_valid <= h_valid;
            win_beat  <= {h_y, h_bx};
            if (vrow_valid) begin
                h_valid <= 1'b1;
                h_y     <= vrow_y;
                h_bx    <= vrow_bx;
            end else begin
                h_valid <= 1'b0;
            end
        end
    end

    genvar gh;
    generate
        for (gh = 0; gh < PSF_SZ; gh = gh + 1) begin : gen_halo
            wire [DATA_W-1:0]    left_edge_pix  = h_cur[gh][0 +: DATA_W];
            wire [DATA_W-1:0]    right_edge_pix = h_cur[gh][(PAR_PIX-1)*DATA_W +: DATA_W];
            wire [HALO_BITS-1:0] left_halo  = (h_bx == {BX_W{1'b0}})
                                              ? {HALF{left_edge_pix}}
                                              : h_prev_r4[gh];
            wire [HALO_BITS-1:0] right_halo = (h_bx == LAST_BX)
                                              ? {HALF{right_edge_pix}}
                                              : vrow[gh][0 +: HALO_BITS];

            always @(posedge clk) begin
                win_row[gh] <= {right_halo, h_cur[gh], left_halo};
                if (vrow_valid) begin
                    h_cur[gh] <= vrow[gh];
                    if (h_valid)
                        h_prev_r4[gh] <= h_cur[gh][(PAR_PIX-HALF)*DATA_W +: HALO_BITS];
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stages M0 -> A0 -> A1 -> A2 -> A3 -> A4:
    //   16 parallel 9x9 MAC trees (1,296 unsigned 16x16 mults + 4-stage adder tree)
    // -------------------------------------------------------------------------
    reg              m0_valid, a0_valid, a1_valid, a2_valid, a3_valid;
    reg [BEAT_W-1:0] m0_beat,  a0_beat,  a1_beat,  a2_beat,  a3_beat;

    always @(posedge clk) begin
        if (!rst_n) begin
            m0_valid  <= 1'b0;
            a0_valid  <= 1'b0;
            a1_valid  <= 1'b0;
            a2_valid  <= 1'b0;
            a3_valid  <= 1'b0;
            out_valid <= 1'b0;
            m0_beat   <= {BEAT_W{1'b0}};
            a0_beat   <= {BEAT_W{1'b0}};
            a1_beat   <= {BEAT_W{1'b0}};
            a2_beat   <= {BEAT_W{1'b0}};
            a3_beat   <= {BEAT_W{1'b0}};
            out_beat  <= {BEAT_W{1'b0}};
        end else begin
            m0_valid  <= win_valid;
            m0_beat   <= win_beat;
            a0_valid  <= m0_valid;
            a0_beat   <= m0_beat;
            a1_valid  <= a0_valid;
            a1_beat   <= a0_beat;
            a2_valid  <= a1_valid;
            a2_beat   <= a1_beat;
            a3_valid  <= a2_valid;
            a3_beat   <= a2_beat;
            out_valid <= a3_valid;
            out_beat  <= a3_beat;
        end
    end

    assign out_pre_valid = a3_valid;
    assign out_pre_beat  = a3_beat;

    genvar gp, kr, kc, k0, k1, k2;
    generate
        for (gp = 0; gp < PAR_PIX; gp = gp + 1) begin : gen_pix
            reg [2*DATA_W-1:0] prod [0:PSF_TAPS-1];
            reg [33:0]         s0   [0:26];
            reg [35:0]         s1   [0:8];
            reg [36:0]         s2   [0:2];
            reg [38:0]         s3;

            // M0: 81 unsigned 16x16 multipliers per pixel
            for (kr = 0; kr < PSF_SZ; kr = kr + 1) begin : gen_kr
                for (kc = 0; kc < PSF_SZ; kc = kc + 1) begin : gen_kc
                    localparam TAP_IDX = kr * PSF_SZ + kc;
                    wire [DATA_W-1:0] pix_op = win_row[kr][(gp + kc)*DATA_W +: DATA_W];
                    wire [DATA_W-1:0] psf_op = psf_flat[TAP_IDX*DATA_W +: DATA_W];
                    always @(posedge clk) begin
                        prod[TAP_IDX] <= pix_op * psf_op;
                    end
                end
            end

            // A0: 81 -> 27 (34-bit)
            for (k0 = 0; k0 < 27; k0 = k0 + 1) begin : gen_a0
                always @(posedge clk) begin
                    s0[k0] <= {2'd0, prod[3*k0]} + {2'd0, prod[3*k0+1]} + {2'd0, prod[3*k0+2]};
                end
            end

            // A1: 27 -> 9 (36-bit)
            for (k1 = 0; k1 < 9; k1 = k1 + 1) begin : gen_a1
                always @(posedge clk) begin
                    s1[k1] <= {2'd0, s0[3*k1]} + {2'd0, s0[3*k1+1]} + {2'd0, s0[3*k1+2]};
                end
            end

            // A2: 9 -> 3 (37-bit)
            for (k2 = 0; k2 < 3; k2 = k2 + 1) begin : gen_a2
                always @(posedge clk) begin
                    s2[k2] <= {1'd0, s1[3*k2]} + {1'd0, s1[3*k2+1]} + {1'd0, s1[3*k2+2]};
                end
            end

            // A3: 3 -> 1 (39-bit, Q8.24)
            always @(posedge clk) begin
                s3 <= {2'd0, s2[0]} + {2'd0, s2[1]} + {2'd0, s2[2]};
            end

            // A4: Q8.24 -> Q4.12 round-to-nearest-half-up + saturate
            wire [38:0] s3_rnd = s3 + {{(39-FRAC_W){1'b0}}, 1'b1, {(FRAC_W-1){1'b0}}};
            wire        sat_hi = |s3_rnd[38 : FRAC_W + DATA_W];

            always @(posedge clk) begin
                out_data[gp*DATA_W +: DATA_W] <= sat_hi
                                                 ? {DATA_W{1'b1}}
                                                 : s3_rnd[FRAC_W +: DATA_W];
            end
        end
    endgenerate
endmodule

// 18-stage pipelined restoring fixed-point Q4.12 ratio divider:
//   ratio = sat_Q4.12( round( (I << 12) / max(blur + eps, 1) ) )
module rl_ratio_div_lane #(
    parameter DATA_W = 16,
    parameter FRAC_W = 12
) (
    input  wire              clk,
    input  wire [DATA_W-1:0] i_pix,
    input  wire [DATA_W-1:0] blur_pix,
    input  wire [DATA_W-1:0] eps,
    output reg  [DATA_W-1:0] ratio_pix
);
    // Stage 0: denominator + saturation pre-check + initial remainder
    wire [DATA_W:0] denom_raw = {1'b0, blur_pix} + {1'b0, eps};
    wire [DATA_W:0] denom_c   = (denom_raw == {(DATA_W+1){1'b0}})
                                ? {{DATA_W{1'b0}}, 1'b1}
                                : denom_raw;
    // Overflow iff (I << 12) >= (denom << 16)  <=>  I >= (denom << 4)
    wire            ovf_c     = (denom_c[DATA_W:FRAC_W] == {(DATA_W-FRAC_W+1){1'b0}}) &&
                                (i_pix >= {denom_c[FRAC_W-1:0], {(DATA_W-FRAC_W){1'b0}}});

    reg [DATA_W:0]   denom_r [0:DATA_W];
    reg [DATA_W:0]   rem_r   [0:DATA_W];
    reg [DATA_W-1:0] quot_r  [0:DATA_W];
    reg              ovf_r   [0:DATA_W];
    reg [3:0]        ilo_r   [0:3];

    always @(posedge clk) begin
        denom_r[0] <= denom_c;
        rem_r[0]   <= {{(DATA_W+1-FRAC_W){1'b0}}, i_pix[DATA_W-1 : DATA_W-FRAC_W]};
        quot_r[0]  <= {DATA_W{1'b0}};
        ovf_r[0]   <= ovf_c;
        ilo_r[0]   <= i_pix[DATA_W-FRAC_W-1 : 0];
    end

    // Stages 1..16: 16 restoring shift-and-subtract stages (MSB -> LSB of Q4.12)
    genvar gs;
    generate
        for (gs = 0; gs < DATA_W; gs = gs + 1) begin : gen_rest
            wire              shift_in = (gs == 0) ? ilo_r[0][3] :
                                         (gs == 1) ? ilo_r[1][2] :
                                         (gs == 2) ? ilo_r[2][1] :
                                         (gs == 3) ? ilo_r[3][0] : 1'b0;
            wire [DATA_W+1:0] trial    = {rem_r[gs], shift_in};
            wire [DATA_W+2:0] diff     = {1'b0, trial} - {2'd0, denom_r[gs]};
            wire              ge       = ~diff[DATA_W+2];

            always @(posedge clk) begin
                denom_r[gs+1] <= denom_r[gs];
                ovf_r[gs+1]   <= ovf_r[gs];
                rem_r[gs+1]   <= ge ? diff[DATA_W:0] : trial[DATA_W:0];
                quot_r[gs+1]  <= {quot_r[gs][DATA_W-2:0], ge};
            end

            if (gs < 3) begin : gen_ilo
                always @(posedge clk) begin
                    ilo_r[gs+1] <= ilo_r[gs];
                end
            end
        end
    endgenerate

    // Stage 17 (18th register stage): half-bit rounding + saturation
    wire [DATA_W+1:0] trial_rnd = {rem_r[DATA_W], 1'b0};
    wire [DATA_W+2:0] diff_rnd  = {1'b0, trial_rnd} - {2'd0, denom_r[DATA_W]};
    wire              q_half    = ~diff_rnd[DATA_W+2];
    wire [DATA_W:0]   q_rounded = {1'b0, quot_r[DATA_W]} + {{DATA_W{1'b0}}, q_half};

    always @(posedge clk) begin
        if (ovf_r[DATA_W] || q_rounded[DATA_W])
            ratio_pix <= {DATA_W{1'b1}};
        else
            ratio_pix <= q_rounded[DATA_W-1:0];
    end
endmodule

module rl_ratio_div_par16 #(
    parameter PAR_PIX = 16,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 12
) (
    input  wire                      clk,
    input  wire                      rst_n,
    input  wire                      in_valid,
    input  wire [PAR_PIX*DATA_W-1:0] i_data,
    input  wire [PAR_PIX*DATA_W-1:0] blur_data,
    input  wire [DATA_W-1:0]         eps,
    output wire                      out_valid,
    output wire [PAR_PIX*DATA_W-1:0] ratio_data
);
    localparam STAGES = 18;
    reg [STAGES-1:0] valid_pipe;

    always @(posedge clk) begin
        if (!rst_n)
            valid_pipe <= {STAGES{1'b0}};
        else
            valid_pipe <= {valid_pipe[STAGES-2:0], in_valid};
    end
    assign out_valid = valid_pipe[STAGES-1];

    genvar gp;
    generate
        for (gp = 0; gp < PAR_PIX; gp = gp + 1) begin : gen_div
            rl_ratio_div_lane #(
                .DATA_W(DATA_W),
                .FRAC_W(FRAC_W)
            ) u_lane (
                .clk      (clk),
                .i_pix    (i_data[gp*DATA_W +: DATA_W]),
                .blur_pix (blur_data[gp*DATA_W +: DATA_W]),
                .eps      (eps),
                .ratio_pix(ratio_data[gp*DATA_W +: DATA_W])
            );
        end
    endgenerate
endmodule

module richardson_lucy_deconv #(
    parameter IMG_W   = 64,
    parameter IMG_H   = 64,
    parameter PAR_PIX = 16,
    parameter PSF_SZ  = 9,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 12
) (
    input  wire                                  clk,
    input  wire                                  rst_n,
    // Narrow host load / config / readout interface (95 pins total at default params)
    input  wire                                  img_wr_en,
    input  wire                                  psf_wr_en,
    input  wire                                  cfg_wr_en,
    input  wire                                  out_rd_en,
    input  wire [$clog2(IMG_W*IMG_H)-1:0]        host_addr,
    input  wire [DATA_W-1:0]                     host_wdata,
    input  wire                                  start,
    output reg                                   busy,
    output reg                                   done,
    output reg                                   iter_done,
    output reg  [7:0]                            iters_run,
    output reg  [31:0]                           final_l1_delta,
    output reg  [DATA_W-1:0]                     out_rd_data,
    output reg                                   out_rd_valid
);
    localparam PSF_TAPS      = PSF_SZ * PSF_SZ;          // 81
    localparam BEATS_PER_ROW = IMG_W / PAR_PIX;          // 4
    localparam TOTAL_BEATS   = IMG_H * BEATS_PER_ROW;    // 256
    localparam BEAT_W        = $clog2(TOTAL_BEATS);      // 8
    localparam BANK_W        = $clog2(PAR_PIX);          // 4
    localparam PSF_ADDR_W    = $clog2(PSF_TAPS);         // 7
    localparam BEAT_BITS     = PAR_PIX * DATA_W;         // 256
    localparam [BEAT_W-1:0] LAST_BEAT = TOTAL_BEATS - 1;

    // -------------------------------------------------------------------------
    // Configuration registers (written via cfg_wr_en + host_addr[1:0])
    //   addr 0: cfg_max_iters[7:0]
    //   addr 1: cfg_eps[15:0]
    //   addr 2: cfg_tol[15:0]
    //   addr 3: cfg_tol[31:16]
    // -------------------------------------------------------------------------
    reg [7:0]  cfg_max_iters;
    reg [15:0] cfg_eps;
    reg [31:0] cfg_tol;

    always @(posedge clk) begin
        if (!rst_n) begin
            cfg_max_iters <= 8'd6;
            cfg_eps       <= 16'd4;
            cfg_tol       <= 32'd0;
        end else if (cfg_wr_en && !busy) begin
            case (host_addr[1:0])
                2'd0: cfg_max_iters <= host_wdata[7:0];
                2'd1: cfg_eps       <= host_wdata;
                2'd2: cfg_tol[15:0] <= host_wdata;
                2'd3: cfg_tol[31:16]<= host_wdata;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Runtime-programmable 9x9 PSF register bank (individual regs, no RAM infer)
    // -------------------------------------------------------------------------
    wire [PSF_TAPS*DATA_W-1:0] psf_fwd_flat;
    wire [PSF_TAPS*DATA_W-1:0] psf_adj_flat;

    genvar gt;
    generate
        for (gt = 0; gt < PSF_TAPS; gt = gt + 1) begin : gen_psf
            localparam [PSF_ADDR_W-1:0] GT_U = gt;
            reg [DATA_W-1:0] tap_r;
            always @(posedge clk) begin
                if (!rst_n)
                    tap_r <= {DATA_W{1'b0}};
                else if (psf_wr_en && !busy && (host_addr[PSF_ADDR_W-1:0] == GT_U))
                    tap_r <= host_wdata;
            end
            assign psf_fwd_flat[gt*DATA_W +: DATA_W]              = tap_r;
            assign psf_adj_flat[(PSF_TAPS-1-gt)*DATA_W +: DATA_W] = tap_r;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Master Control FSM
    // -------------------------------------------------------------------------
    localparam S_IDLE      = 2'd0;
    localparam S_INIT_COPY = 2'd1;
    localparam S_RUN_ITER  = 2'd2;

    reg [1:0]        state;
    reg              ping;          // 0: read O_A, write O_B; 1: read O_B, write O_A
    reg [7:0]        iter_cnt;
    reg [BEAT_W-1:0] init_beat;
    reg              init_rd_valid;
    reg              init_wr_valid;
    reg [BEAT_W-1:0] init_wr_beat;
    reg [BEAT_W-1:0] fwd_rd_beat;
    reg              fwd_rd_active;
    reg              fwd_in_valid;

    // Signals from downstream pipeline
    wire                  fwd_pre_valid;
    wire [BEAT_W-1:0]     fwd_pre_beat;
    wire                  blur_valid;
    wire [BEAT_W-1:0]     blur_beat;
    wire [BEAT_BITS-1:0]  blur_data;

    wire                  ratio_valid;
    wire [BEAT_BITS-1:0]  ratio_data;

    wire                  adj_pre_valid;
    wire [BEAT_W-1:0]     adj_pre_beat;
    wire                  corr_valid;
    wire [BEAT_W-1:0]     corr_beat;
    wire [BEAT_BITS-1:0]  corr_data;

    // Update & L1 pipeline signals
    reg                   upd_valid_d1;
    reg [BEAT_W-1:0]      upd_beat_d1;
    reg [BEAT_BITS-1:0]   o_upd_d1;
    reg                   wr_valid_r;
    reg [BEAT_W-1:0]      wr_beat_r;
    reg [BEAT_BITS-1:0]   o_next_r;
    reg [BEAT_BITS-1:0]   o_old_r;

    reg                   l1_v0, l1_v1, l1_v2;
    reg                   l1_last0, l1_last1, l1_last2;
    reg [31:0]            l1_acc;
    reg [19:0]            l1_beat_sum;
    wire [31:0]           l1_acc_next = l1_acc + {12'd0, l1_beat_sum};

    // -------------------------------------------------------------------------
    // Subsystem 1: 16-bank Synchronous Frame BRAMs (I, O_A, O_B)
    // -------------------------------------------------------------------------
    wire [BEAT_W-1:0]     host_beat = host_addr[BEAT_W+BANK_W-1 : BANK_W];
    wire [BANK_W-1:0]     host_bank = host_addr[BANK_W-1 : 0];

    wire [BEAT_W-1:0]     i_raddr   = (state == S_INIT_COPY) ? init_beat : fwd_pre_beat;
    wire [BEAT_BITS-1:0]  i_rdata;

    wire [BEAT_W-1:0]     o_raddr_a = (state == S_RUN_ITER) ? fwd_rd_beat : host_beat;
    wire [BEAT_W-1:0]     o_raddr_b = adj_pre_beat;

    wire                  oa_we     = (state == S_INIT_COPY)
                                      ? init_wr_valid
                                      : ((state == S_RUN_ITER) && ping && wr_valid_r);
    wire [BEAT_W-1:0]     oa_waddr  = (state == S_INIT_COPY) ? init_wr_beat : wr_beat_r;
    wire [BEAT_BITS-1:0]  oa_wdata  = (state == S_INIT_COPY) ? i_rdata      : o_next_r;

    wire                  ob_we     = (state == S_RUN_ITER) && (!ping) && wr_valid_r;
    wire [BEAT_W-1:0]     ob_waddr  = wr_beat_r;
    wire [BEAT_BITS-1:0]  ob_wdata  = o_next_r;

    wire [BEAT_BITS-1:0]  oa_rdata_a, oa_rdata_b;
    wire [BEAT_BITS-1:0]  ob_rdata_a, ob_rdata_b;

    genvar gbk;
    generate
        for (gbk = 0; gbk < PAR_PIX; gbk = gbk + 1) begin : gen_bram
            localparam [BANK_W-1:0] GBK_U = gbk;
            wire i_bank_we = img_wr_en && !busy && (host_bank == GBK_U);

            rl_sp_bram_bank #(
                .DEPTH (TOTAL_BEATS),
                .ADDR_W(BEAT_W),
                .DATA_W(DATA_W)
            ) u_i_bram (
                .clk  (clk),
                .we   (i_bank_we),
                .waddr(host_beat),
                .wdata(host_wdata),
                .raddr(i_raddr),
                .rdata(i_rdata[gbk*DATA_W +: DATA_W])
            );

            rl_dp_bram_bank #(
                .DEPTH (TOTAL_BEATS),
                .ADDR_W(BEAT_W),
                .DATA_W(DATA_W)
            ) u_oa_bram (
                .clk    (clk),
                .we     (oa_we),
                .waddr  (oa_waddr),
                .wdata  (oa_wdata[gbk*DATA_W +: DATA_W]),
                .raddr_a(o_raddr_a),
                .rdata_a(oa_rdata_a[gbk*DATA_W +: DATA_W]),
                .raddr_b(o_raddr_b),
                .rdata_b(oa_rdata_b[gbk*DATA_W +: DATA_W])
            );

            rl_dp_bram_bank #(
                .DEPTH (TOTAL_BEATS),
                .ADDR_W(BEAT_W),
                .DATA_W(DATA_W)
            ) u_ob_bram (
                .clk    (clk),
                .we     (ob_we),
                .waddr  (ob_waddr),
                .wdata  (ob_wdata[gbk*DATA_W +: DATA_W]),
                .raddr_a(o_raddr_a),
                .rdata_a(ob_rdata_a[gbk*DATA_W +: DATA_W]),
                .raddr_b(o_raddr_b),
                .rdata_b(ob_rdata_b[gbk*DATA_W +: DATA_W])
            );
        end
    endgenerate

    wire [BEAT_BITS-1:0] fwd_in_data = ping ? ob_rdata_a : oa_rdata_a;
    wire [BEAT_BITS-1:0] o_upd_data  = ping ? ob_rdata_b : oa_rdata_b;

    // -------------------------------------------------------------------------
    // Subsystem 2: Forward 9x9 2D PSF Convolution Engine (H * O^(k))
    // -------------------------------------------------------------------------
    rl_conv2d_9x9_par16 #(
        .IMG_W  (IMG_W),
        .IMG_H  (IMG_H),
        .PAR_PIX(PAR_PIX),
        .PSF_SZ (PSF_SZ),
        .DATA_W (DATA_W),
        .FRAC_W (FRAC_W),
        .BEAT_W (BEAT_W)
    ) u_fwd_conv (
        .clk          (clk),
        .rst_n        (rst_n),
        .in_valid     (fwd_in_valid),
        .in_data      (fwd_in_data),
        .psf_flat     (psf_fwd_flat),
        .out_pre_valid(fwd_pre_valid),
        .out_pre_beat (fwd_pre_beat),
        .out_valid    (blur_valid),
        .out_beat     (blur_beat),
        .out_data     (blur_data)
    );

    // -------------------------------------------------------------------------
    // Subsystem 3: 16-Lane 18-Stage Pipelined Restoring Ratio Divider
    //   ratio = sat_Q4.12( (I << 12) / (blur + eps) )
    // -------------------------------------------------------------------------
    rl_ratio_div_par16 #(
        .PAR_PIX(PAR_PIX),
        .DATA_W (DATA_W),
        .FRAC_W (FRAC_W)
    ) u_ratio_div (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (blur_valid),
        .i_data    (i_rdata),
        .blur_data (blur_data),
        .eps       (cfg_eps),
        .out_valid (ratio_valid),
        .ratio_data(ratio_data)
    );

    // -------------------------------------------------------------------------
    // Subsystem 4: Adjoint Flipped-9x9 PSF Correlation Engine (H^T * ratio)
    // -------------------------------------------------------------------------
    rl_conv2d_9x9_par16 #(
        .IMG_W  (IMG_W),
        .IMG_H  (IMG_H),
        .PAR_PIX(PAR_PIX),
        .PSF_SZ (PSF_SZ),
        .DATA_W (DATA_W),
        .FRAC_W (FRAC_W),
        .BEAT_W (BEAT_W)
    ) u_adj_conv (
        .clk          (clk),
        .rst_n        (rst_n),
        .in_valid     (ratio_valid),
        .in_data      (ratio_data),
        .psf_flat     (psf_adj_flat),
        .out_pre_valid(adj_pre_valid),
        .out_pre_beat (adj_pre_beat),
        .out_valid    (corr_valid),
        .out_beat     (corr_beat),
        .out_data     (corr_data)
    );

    // -------------------------------------------------------------------------
    // Subsystem 5: Multiplicative Positivity Update & 32-bit L1 Monitor
    //   O^(k+1) = sat_Q4.12( O^(k) * corr ),  16 unsigned 16x16 multipliers
    // -------------------------------------------------------------------------
    reg [2*DATA_W-1:0] upd_prod [0:PAR_PIX-1];
    reg [DATA_W-1:0]   abs_diff [0:PAR_PIX-1];
    reg [17:0]         l1_s4    [0:3];

    always @(posedge clk) begin
        if (!rst_n) begin
            upd_valid_d1 <= 1'b0;
            upd_beat_d1  <= {BEAT_W{1'b0}};
            wr_valid_r   <= 1'b0;
            wr_beat_r    <= {BEAT_W{1'b0}};
            l1_v0        <= 1'b0;
            l1_v1        <= 1'b0;
            l1_v2        <= 1'b0;
            l1_last0     <= 1'b0;
            l1_last1     <= 1'b0;
            l1_last2     <= 1'b0;
        end else begin
            upd_valid_d1 <= corr_valid;
            upd_beat_d1  <= corr_beat;
            wr_valid_r   <= upd_valid_d1;
            wr_beat_r    <= upd_beat_d1;
            l1_v0        <= wr_valid_r;
            l1_last0     <= wr_valid_r && (wr_beat_r == LAST_BEAT);
            l1_v1        <= l1_v0;
            l1_last1     <= l1_last0;
            l1_v2        <= l1_v1;
            l1_last2     <= l1_last1;
        end
        o_upd_d1 <= o_upd_data;
        o_old_r  <= o_upd_d1;
    end

    genvar gu;
    generate
        for (gu = 0; gu < PAR_PIX; gu = gu + 1) begin : gen_upd
            wire [DATA_W-1:0]   o_op    = o_upd_data[gu*DATA_W +: DATA_W];
            wire [DATA_W-1:0]   c_op    = corr_data[gu*DATA_W +: DATA_W];
            wire [2*DATA_W-1:0] p_rnd   = upd_prod[gu] +
                                          {{(2*DATA_W-FRAC_W){1'b0}}, 1'b1, {(FRAC_W-1){1'b0}}};
            wire                p_sat   = |p_rnd[2*DATA_W-1 : FRAC_W + DATA_W];

            wire [DATA_W-1:0]   new_pix = o_next_r[gu*DATA_W +: DATA_W];
            wire [DATA_W-1:0]   old_pix = o_old_r[gu*DATA_W +: DATA_W];

            always @(posedge clk) begin
                upd_prod[gu]                 <= o_op * c_op;
                o_next_r[gu*DATA_W +: DATA_W]<= p_sat ? {DATA_W{1'b1}}
                                                      : p_rnd[FRAC_W +: DATA_W];
                abs_diff[gu]                 <= (new_pix >= old_pix)
                                                ? (new_pix - old_pix)
                                                : (old_pix - new_pix);
            end
        end
    endgenerate

    // 16 -> 4 -> 1 pipelined L1 reduction tree
    genvar g4;
    generate
        for (g4 = 0; g4 < 4; g4 = g4 + 1) begin : gen_l1_4
            always @(posedge clk) begin
                l1_s4[g4] <= ({2'd0, abs_diff[4*g4]}   + {2'd0, abs_diff[4*g4+1]}) +
                             ({2'd0, abs_diff[4*g4+2]} + {2'd0, abs_diff[4*g4+3]});
            end
        end
    endgenerate

    always @(posedge clk) begin
        l1_beat_sum <= ({2'd0, l1_s4[0]} + {2'd0, l1_s4[1]}) +
                       ({2'd0, l1_s4[2]} + {2'd0, l1_s4[3]});
    end

    // -------------------------------------------------------------------------
    // Master Control FSM & L1 Accumulator
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            busy           <= 1'b0;
            done           <= 1'b0;
            iter_done      <= 1'b0;
            ping           <= 1'b0;
            iter_cnt       <= 8'd0;
            iters_run      <= 8'd0;
            final_l1_delta <= 32'd0;
            init_beat      <= {BEAT_W{1'b0}};
            init_rd_valid  <= 1'b0;
            init_wr_valid  <= 1'b0;
            init_wr_beat   <= {BEAT_W{1'b0}};
            fwd_rd_beat    <= {BEAT_W{1'b0}};
            fwd_rd_active  <= 1'b0;
            fwd_in_valid   <= 1'b0;
            l1_acc         <= 32'd0;
        end else begin
            iter_done     <= 1'b0;
            fwd_in_valid  <= fwd_rd_active;
            init_wr_valid <= init_rd_valid;
            init_wr_beat  <= init_beat;

            case (state)
                S_IDLE: begin
                    fwd_rd_active <= 1'b0;
                    init_rd_valid <= 1'b0;
                    if (start) begin
                        state          <= S_INIT_COPY;
                        busy           <= 1'b1;
                        done           <= 1'b0;
                        ping           <= 1'b0;
                        iter_cnt       <= 8'd0;
                        iters_run      <= 8'd0;
                        final_l1_delta <= 32'd0;
                        init_beat      <= {BEAT_W{1'b0}};
                        init_rd_valid  <= 1'b1;
                        l1_acc         <= 32'd0;
                    end
                end

                S_INIT_COPY: begin
                    if (init_rd_valid) begin
                        if (init_beat == LAST_BEAT)
                            init_rd_valid <= 1'b0;
                        else
                            init_beat <= init_beat + {{(BEAT_W-1){1'b0}}, 1'b1};
                    end
                    if (init_wr_valid && (init_wr_beat == LAST_BEAT)) begin
                        if (cfg_max_iters == 8'd0) begin
                            state <= S_IDLE;
                            busy  <= 1'b0;
                            done  <= 1'b1;
                        end else begin
                            state         <= S_RUN_ITER;
                            fwd_rd_beat   <= {BEAT_W{1'b0}};
                            fwd_rd_active <= 1'b1;
                            l1_acc        <= 32'd0;
                        end
                    end
                end

                S_RUN_ITER: begin
                    if (fwd_rd_active) begin
                        if (fwd_rd_beat == LAST_BEAT)
                            fwd_rd_active <= 1'b0;
                        else
                            fwd_rd_beat <= fwd_rd_beat + {{(BEAT_W-1){1'b0}}, 1'b1};
                    end

                    if (l1_v2) begin
                        l1_acc <= l1_acc_next;
                    end

                    if (l1_last2) begin
                        iter_done      <= 1'b1;
                        ping           <= ~ping;
                        iter_cnt       <= iter_cnt + 8'd1;
                        iters_run      <= iter_cnt + 8'd1;
                        final_l1_delta <= l1_acc_next;
                        if ((l1_acc_next <= cfg_tol) || ((iter_cnt + 8'd1) >= cfg_max_iters)) begin
                            state <= S_IDLE;
                            busy  <= 1'b0;
                            done  <= 1'b1;
                        end else begin
                            fwd_rd_beat   <= {BEAT_W{1'b0}};
                            fwd_rd_active <= 1'b1;
                            l1_acc        <= 32'd0;
                        end
                    end
                end

                default: begin
                    state <= S_IDLE;
                    busy  <= 1'b0;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Synchronous 2-cycle Host Readout of Deconvolved Image (from active ping bank)
    // -------------------------------------------------------------------------
    reg                  rd_v_d1;
    reg [BANK_W-1:0]     rd_bank_d1;
    reg                  rd_ping_d1;
    wire [BEAT_BITS-1:0] host_rd_beat_data = rd_ping_d1 ? ob_rdata_a : oa_rdata_a;
    wire [DATA_W-1:0]    host_rd_pix [0:PAR_PIX-1];

    genvar grd;
    generate
        for (grd = 0; grd < PAR_PIX; grd = grd + 1) begin : gen_rd_mux
            assign host_rd_pix[grd] = host_rd_beat_data[grd*DATA_W +: DATA_W];
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_v_d1      <= 1'b0;
            rd_bank_d1   <= {BANK_W{1'b0}};
            rd_ping_d1   <= 1'b0;
            out_rd_valid <= 1'b0;
            out_rd_data  <= {DATA_W{1'b0}};
        end else begin
            rd_v_d1      <= out_rd_en && !busy;
            rd_bank_d1   <= host_bank;
            rd_ping_d1   <= ping;
            out_rd_valid <= rd_v_d1;
            out_rd_data  <= host_rd_pix[rd_bank_d1];
        end
    end
endmodule
