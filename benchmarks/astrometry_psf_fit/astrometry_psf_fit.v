// Crowded-field telescope Point Spread Function (PSF) photometry and
// astrometric centroid fitter.
//
// Each sky-patch tile maintains two private synchronous BRAMs:
//   1) cut_mem  (CUT_DEPTH x N_PIX*W bits): background-subtracted 8x8 star
//      candidate cutouts (signed W-bit pixels).
//   2) phot_mem (CUT_DEPTH x 16 bits): fitted photometry flux output written
//      during each scan.
//
// During a scan, all N_TILES pipelines stream through n_cutouts cutouts in
// lockstep against broadcast reference PSF and x-gradient (dPSF/dx) templates:
//   - N_PIX parallel signed W x W multipliers for PSF flux inner product
//   - N_PIX parallel signed W x W multipliers for dPSF/dx gradient inner product
//   - Two fully pipelined LOG_PIX-stage exact-width signed binary adder trees
//   - Photometry BRAM writeback and per-tile brightest-star peak tracker
//     (lowest cutout ID wins ties; handles all-negative flux distributions)
//
// On readout, a 2-stage pipelined tile mux selects the requested tile's
// photometry BRAM value and brightest-star peak registers, followed by a
// single shared combinational restoring divider computing the normalized
// sub-pixel astrometric centroid offset:
//   centroid_dx = clamp(sign * floor((|best_grad_x| << 8) / max(1, |best_flux|)),
//                       -8191, +8191)   (signed Q5.8, 1/256-pixel units)

module astro_adder_tree #(
    parameter IN_W  = 12,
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
            assign out_sum = $signed(stage_r);
        end else begin : g_rec
            astro_adder_tree #(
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


module astro_tile_pipe #(
    parameter N_PIX     = 64,
    parameter LOG_PIX   = 6,
    parameter W         = 6,
    parameter CUT_DEPTH = 16384,
    parameter ADDR_W    = 14,
    parameter SUM_W     = 2*W + LOG_PIX
) (
    input  wire                      clk,

    // Cutout BRAM write & scan read
    input  wire                      cut_wr_en,
    input  wire [ADDR_W-1:0]         cut_wr_addr,
    input  wire [N_PIX*W-1:0]        cut_wr_data,
    input  wire [ADDR_W-1:0]         cut_rd_addr,

    // Broadcast PSF and dPSF/dx templates
    input  wire [N_PIX*W-1:0]        psf_vec,
    input  wire [N_PIX*W-1:0]        dpsf_x_vec,

    // Pipeline control for output writeback & peak tracking
    input  wire                      clear_best,
    input  wire                      valid_in,
    input  wire                      first_in,
    input  wire [ADDR_W-1:0]         id_in,

    // Photometry BRAM readout & peak registers
    input  wire [ADDR_W-1:0]         phot_rd_addr,
    output reg  [15:0]               phot_rd_data,
    output reg  signed [SUM_W-1:0]   best_flux,
    output reg  signed [SUM_W-1:0]   best_grad_x,
    output reg  [ADDR_W-1:0]         best_id
);
    localparam CUT_W  = N_PIX * W;
    localparam PROD_W = 2 * W;

    // -------------------------------------------------------------------------
    // Input cutout BRAM: CUT_DEPTH x (N_PIX * W) bits (clean 1W1R sync BRAM)
    // -------------------------------------------------------------------------
    reg [CUT_W-1:0] cut_mem [0:CUT_DEPTH-1];
    reg [CUT_W-1:0] cut_rd_data;

    always @(posedge clk) begin
        if (cut_wr_en)
            cut_mem[cut_wr_addr] <= cut_wr_data;
        cut_rd_data <= cut_mem[cut_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 1: 2 * N_PIX parallel signed W x W multipliers (PSF + dPSF/dx)
    // -------------------------------------------------------------------------
    reg [N_PIX*PROD_W-1:0] f_prod_r;
    reg [N_PIX*PROD_W-1:0] gx_prod_r;

    genvar p;
    generate
        for (p = 0; p < N_PIX; p = p + 1) begin : g_mul
            wire signed [W-1:0]      pix_w    = cut_rd_data[p*W +: W];
            wire signed [W-1:0]      psf_w    = psf_vec[p*W +: W];
            wire signed [W-1:0]      dpsf_w   = dpsf_x_vec[p*W +: W];
            wire signed [PROD_W-1:0] f_prod   = pix_w * psf_w;
            wire signed [PROD_W-1:0] gx_prod  = pix_w * dpsf_w;

            always @(posedge clk) begin
                f_prod_r[p*PROD_W +: PROD_W]  <= f_prod;
                gx_prod_r[p*PROD_W +: PROD_W] <= gx_prod;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stages 2 .. 1+LOG_PIX: pipelined exact-width signed binary adder trees
    // -------------------------------------------------------------------------
    wire signed [SUM_W-1:0] flux_sum;
    wire signed [SUM_W-1:0] grad_x_sum;

    astro_adder_tree #(
        .IN_W  (PROD_W),
        .N_IN  (N_PIX),
        .LOG_N (LOG_PIX),
        .OUT_W (SUM_W)
    ) u_flux_tree (
        .clk     (clk),
        .in_vec  (f_prod_r),
        .out_sum (flux_sum)
    );

    astro_adder_tree #(
        .IN_W  (PROD_W),
        .N_IN  (N_PIX),
        .LOG_N (LOG_PIX),
        .OUT_W (SUM_W)
    ) u_grad_tree (
        .clk     (clk),
        .in_vec  (gx_prod_r),
        .out_sum (grad_x_sum)
    );

    // -------------------------------------------------------------------------
    // Output photometry BRAM: CUT_DEPTH x 16 bits (clean 1W1R sync BRAM)
    // Stores top 16 bits of fitted flux (flux_sum[17:2] at default SUM_W=18),
    // or sign-extended flux_sum when SUM_W < 16.
    // -------------------------------------------------------------------------
    wire [15:0] flux_q;
    generate
        if (SUM_W >= 16) begin : g_fq_trunc
            assign flux_q = flux_sum[SUM_W-1 : SUM_W-16];
        end else begin : g_fq_ext
            assign flux_q = {{(16-SUM_W){flux_sum[SUM_W-1]}}, flux_sum};
        end
    endgenerate

    reg [15:0] phot_mem [0:CUT_DEPTH-1];

    always @(posedge clk) begin
        if (valid_in)
            phot_mem[id_in] <= flux_q;
        phot_rd_data <= phot_mem[phot_rd_addr];
    end

    // -------------------------------------------------------------------------
    // Brightest-star peak tracker (lowest cutout ID wins ties; handles all < 0)
    // -------------------------------------------------------------------------
    wire flux_gt     = ($signed(flux_sum) > $signed(best_flux));
    wire update_best = valid_in && (first_in || flux_gt);

    always @(posedge clk) begin
        if (clear_best) begin
            best_flux   <= {SUM_W{1'b0}};
            best_grad_x <= {SUM_W{1'b0}};
            best_id     <= {ADDR_W{1'b0}};
        end else if (update_best) begin
            best_flux   <= flux_sum;
            best_grad_x <= grad_x_sum;
            best_id     <= id_in;
        end
    end
endmodule


module astro_centroid_div #(
    parameter SUM_W = 18
) (
    input  wire signed [SUM_W-1:0] best_flux,
    input  wire signed [SUM_W-1:0] best_grad_x,
    output wire signed [13:0]      centroid_dx
);
    // Combinational 16-step unrolled restoring divider:
    //   centroid_dx = clamp(sign * floor((|best_grad_x| << 8) / max(1, |best_flux|)),
    //                       -8191, +8191)
    // where sign = best_grad_x_sign ^ best_flux_sign (0 when magnitude == 0).
    // Requires SUM_W >= 9 (18 at default, 15 in testbench).
    localparam DIV_STEPS = 16;
    localparam HI_W      = SUM_W - 8;

    wire [SUM_W-1:0] flux_u   = best_flux;
    wire [SUM_W-1:0] grad_u   = best_grad_x;
    wire             flux_neg = flux_u[SUM_W-1];
    wire             grad_neg = grad_u[SUM_W-1];

    wire [SUM_W-1:0] abs_flux = flux_neg ? (~flux_u + {{(SUM_W-1){1'b0}}, 1'b1}) : flux_u;
    wire [SUM_W-1:0] abs_grad = grad_neg ? (~grad_u + {{(SUM_W-1){1'b0}}, 1'b1}) : grad_u;

    wire             flux_zero = (abs_flux == {SUM_W{1'b0}});
    wire [SUM_W-1:0] denom     = flux_zero ? {{(SUM_W-1){1'b0}}, 1'b1} : abs_flux;

    // Numerator = {abs_grad, 8'd0} = {num_hi, num_lo} where num_lo is 16 bits.
    // num >= denom * 2^16 iff num_hi >= denom.
    wire [HI_W-1:0]  num_hi   = abs_grad[SUM_W-1:8];
    wire [15:0]      num_lo   = {abs_grad[7:0], 8'd0};
    wire [SUM_W-1:0] init_rem = {{8{1'b0}}, num_hi};
    wire             ovf_pre  = (init_rem >= denom);

    wire [SUM_W-1:0] rem [0:DIV_STEPS];
    wire [15:0]      q_raw;

    assign rem[0] = init_rem;

    genvar s;
    generate
        for (s = 0; s < DIV_STEPS; s = s + 1) begin : g_div
            wire [SUM_W:0]   rem_sh = {rem[s], num_lo[DIV_STEPS - 1 - s]};
            wire [SUM_W+1:0] trial  = {1'b0, rem_sh} - {2'b00, denom};
            assign q_raw[DIV_STEPS - 1 - s] = ~trial[SUM_W+1];
            assign rem[s + 1]               = trial[SUM_W+1] ? rem_sh[SUM_W-1:0] : trial[SUM_W-1:0];
        end
    endgenerate

    wire        q_ovf    = ovf_pre || (|q_raw[15:13]);
    wire [12:0] mag_13   = q_ovf ? 13'd8191 : q_raw[12:0];
    wire        sign_neg = (grad_neg ^ flux_neg) && (mag_13 != 13'd0);

    wire signed [13:0] mag_s = $signed({1'b0, mag_13});
    assign centroid_dx = sign_neg ? -mag_s : mag_s;
endmodule


module astrometry_psf_fit #(
    parameter N_TILES   = 448,
    parameter TILE_W    = 9,
    parameter N_PIX     = 64,
    parameter LOG_PIX   = 6,
    parameter W         = 6,
    parameter CUT_DEPTH = 16384,
    parameter ADDR_W    = 14
) (
    input  wire                             clk,
    input  wire                             rst,

    // Cutout shift-in loader
    input  wire                             cut_shift_en,
    input  wire [W-1:0]                     cut_pix_data,
    input  wire                             cut_commit,
    input  wire [TILE_W-1:0]                cut_tile,
    input  wire [ADDR_W-1:0]                cut_addr,

    // Broadcast template loader (tpl_sel: 0 = PSF, 1 = dPSF/dx)
    input  wire                             tpl_we,
    input  wire                             tpl_sel,
    input  wire [LOG_PIX-1:0]               tpl_idx,
    input  wire [W-1:0]                     tpl_data,

    // Scan control
    input  wire                             start,
    input  wire [ADDR_W:0]                  n_cutouts,
    output reg                              busy,
    output reg                              done,

    // 4-cycle aligned pipelined readout (with shared centroid divider)
    input  wire [TILE_W-1:0]                rd_tile,
    input  wire [ADDR_W-1:0]                rd_addr,
    output reg  signed [15:0]               rd_flux_mem,
    output reg  signed [2*W+LOG_PIX-1:0]    rd_best_flux,
    output reg  signed [2*W+LOG_PIX-1:0]    rd_best_grad_x,
    output reg  [ADDR_W-1:0]                rd_best_id,
    output reg  signed [13:0]               rd_centroid_dx
);
    localparam CUT_W    = N_PIX * W;
    localparam SUM_W    = 2 * W + LOG_PIX;
    // Latency from cut_rd_addr issue to flux_sum/grad_x_sum valid:
    // 1 (cut_mem sync read) + 1 (multiply reg) + LOG_PIX (adder tree stages)
    localparam PIPE_LAT = 2 + LOG_PIX;
    localparam [ADDR_W:0] MAX_CUTS = CUT_DEPTH;

    // -------------------------------------------------------------------------
    // Shared cutout staging shift register (shifts pixel 0 .. N_PIX-1 in order)
    // -------------------------------------------------------------------------
    reg [CUT_W-1:0] cut_staging;

    always @(posedge clk) begin
        if (rst)
            cut_staging <= {CUT_W{1'b0}};
        else if (cut_shift_en)
            cut_staging <= {cut_pix_data, cut_staging[CUT_W-1:W]};
    end

    // -------------------------------------------------------------------------
    // Broadcast PSF and dPSF/dx template registers (shared by all N_TILES)
    // -------------------------------------------------------------------------
    reg [CUT_W-1:0] psf_vec;
    reg [CUT_W-1:0] dpsf_x_vec;

    genvar p;
    generate
        for (p = 0; p < N_PIX; p = p + 1) begin : g_tpl
            localparam [LOG_PIX-1:0] PIX_IDX = p;
            always @(posedge clk) begin
                if (rst) begin
                    psf_vec[p*W +: W]    <= {W{1'b0}};
                    dpsf_x_vec[p*W +: W] <= {W{1'b0}};
                end else if (tpl_we && (tpl_idx == PIX_IDX)) begin
                    if (!tpl_sel)
                        psf_vec[p*W +: W]    <= tpl_data;
                    else
                        dpsf_x_vec[p*W +: W] <= tpl_data;
                end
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

    wire [ADDR_W:0] n_cutouts_eff = (n_cutouts > MAX_CUTS) ? MAX_CUTS : n_cutouts;

    wire issue_valid = scan_active;
    wire issue_first = scan_active && scan_first;
    wire issue_last  = scan_active && (scan_rem == {{ADDR_W{1'b0}}, 1'b1});

    wire pipe_valid  = valid_pipe[PIPE_LAT-1];
    wire pipe_first  = first_pipe[PIPE_LAT-1];
    wire pipe_last   = last_pipe[PIPE_LAT-1];
    wire [ADDR_W-1:0] pipe_id = id_pipe[(PIPE_LAT-1)*ADDR_W +: ADDR_W];

    wire tile_clear  = rst || clear_best_r;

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
                if (n_cutouts_eff == {(ADDR_W+1){1'b0}}) begin
                    scan_active  <= 1'b0;
                    scan_first   <= 1'b0;
                    scan_rem     <= {(ADDR_W+1){1'b0}};
                    empty_done_r <= 1'b1;
                end else begin
                    scan_active  <= 1'b1;
                    scan_first   <= 1'b1;
                    scan_rem     <= n_cutouts_eff;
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
    // Parallel sky-patch photometry & centroid gradient pipelines
    // -------------------------------------------------------------------------
    localparam GRP_BITS  = (TILE_W > 4) ? 4 : TILE_W;
    localparam GRP_SIZE  = (1 << GRP_BITS);
    localparam N_GRP     = (N_TILES + GRP_SIZE - 1) / GRP_SIZE;
    localparam PAD_TILES = N_GRP * GRP_SIZE;

    wire [PAD_TILES*16-1:0]     all_phot_rd;
    wire [PAD_TILES*SUM_W-1:0]  all_best_flux;
    wire [PAD_TILES*SUM_W-1:0]  all_best_grad;
    wire [PAD_TILES*ADDR_W-1:0] all_best_id;

    genvar t;
    generate
        for (t = 0; t < N_TILES; t = t + 1) begin : g_tile
            localparam [TILE_W-1:0] TILE_IDX = t;
            wire tile_wr_en = cut_commit && (cut_tile == TILE_IDX);
            wire [15:0]             t_phot_rd;
            wire signed [SUM_W-1:0] t_best_flux;
            wire signed [SUM_W-1:0] t_best_grad;
            wire [ADDR_W-1:0]       t_best_id;

            astro_tile_pipe #(
                .N_PIX     (N_PIX),
                .LOG_PIX   (LOG_PIX),
                .W         (W),
                .CUT_DEPTH (CUT_DEPTH),
                .ADDR_W    (ADDR_W),
                .SUM_W     (SUM_W)
            ) u_tile (
                .clk          (clk),
                .cut_wr_en    (tile_wr_en),
                .cut_wr_addr  (cut_addr),
                .cut_wr_data  (cut_staging),
                .cut_rd_addr  (scan_addr),
                .psf_vec      (psf_vec),
                .dpsf_x_vec   (dpsf_x_vec),
                .clear_best   (tile_clear),
                .valid_in     (pipe_valid),
                .first_in     (pipe_first),
                .id_in        (pipe_id),
                .phot_rd_addr (rd_addr),
                .phot_rd_data (t_phot_rd),
                .best_flux    (t_best_flux),
                .best_grad_x  (t_best_grad),
                .best_id      (t_best_id)
            );

            assign all_phot_rd[t*16 +: 16]          = t_phot_rd;
            assign all_best_flux[t*SUM_W +: SUM_W]  = t_best_flux;
            assign all_best_grad[t*SUM_W +: SUM_W]  = t_best_grad;
            assign all_best_id[t*ADDR_W +: ADDR_W]  = t_best_id;
        end

        if (PAD_TILES > N_TILES) begin : g_tile_pad
            localparam REM_T = PAD_TILES - N_TILES;
            assign all_phot_rd[N_TILES*16 +: REM_T*16]          = {(REM_T*16){1'b0}};
            assign all_best_flux[N_TILES*SUM_W +: REM_T*SUM_W]  = {(REM_T*SUM_W){1'b0}};
            assign all_best_grad[N_TILES*SUM_W +: REM_T*SUM_W]  = {(REM_T*SUM_W){1'b0}};
            assign all_best_id[N_TILES*ADDR_W +: REM_T*ADDR_W]  = {(REM_T*ADDR_W){1'b0}};
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4-cycle aligned readout pipeline + shared combinational centroid divider
    //   Cycle 0->1: per-tile phot_mem sync read; register rd_tile -> rd_tile_d1
    //   Cycle 1->2: 16:1 group muxes across N_GRP groups (28 groups for 448)
    //   Cycle 2->3: final group mux -> sel_*_r registers
    //   Cycle 3->4: shared astro_centroid_div -> rd_centroid_dx & aligned outs
    // -------------------------------------------------------------------------
    reg [TILE_W-1:0] rd_tile_d1;

    always @(posedge clk) begin
        if (rst)
            rd_tile_d1 <= {TILE_W{1'b0}};
        else
            rd_tile_d1 <= rd_tile;
    end

    wire [GRP_BITS-1:0] rd_lo_d1 = rd_tile_d1[GRP_BITS-1:0];

    reg [N_GRP*16-1:0]     grp_phot_r;
    reg [N_GRP*SUM_W-1:0]  grp_flux_r;
    reg [N_GRP*SUM_W-1:0]  grp_grad_r;
    reg [N_GRP*ADDR_W-1:0] grp_id_r;

    reg [15:0]             sel_phot_r;
    reg signed [SUM_W-1:0] sel_flux_r;
    reg signed [SUM_W-1:0] sel_grad_r;
    reg [ADDR_W-1:0]       sel_id_r;

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : g_rd1
            wire [GRP_SIZE*16-1:0]     g_phot_sl = all_phot_rd[(g*GRP_SIZE)*16 +: GRP_SIZE*16];
            wire [GRP_SIZE*SUM_W-1:0]  g_flux_sl = all_best_flux[(g*GRP_SIZE)*SUM_W +: GRP_SIZE*SUM_W];
            wire [GRP_SIZE*SUM_W-1:0]  g_grad_sl = all_best_grad[(g*GRP_SIZE)*SUM_W +: GRP_SIZE*SUM_W];
            wire [GRP_SIZE*ADDR_W-1:0] g_id_sl   = all_best_id[(g*GRP_SIZE)*ADDR_W +: GRP_SIZE*ADDR_W];

            always @(posedge clk) begin
                grp_phot_r[g*16 +: 16]         <= g_phot_sl[rd_lo_d1*16 +: 16];
                grp_flux_r[g*SUM_W +: SUM_W]   <= g_flux_sl[rd_lo_d1*SUM_W +: SUM_W];
                grp_grad_r[g*SUM_W +: SUM_W]   <= g_grad_sl[rd_lo_d1*SUM_W +: SUM_W];
                grp_id_r[g*ADDR_W +: ADDR_W]   <= g_id_sl[rd_lo_d1*ADDR_W +: ADDR_W];
            end
        end

        if (N_GRP == 1) begin : g_rd2_single
            always @(posedge clk) begin
                sel_phot_r <= grp_phot_r[0 +: 16];
                sel_flux_r <= grp_flux_r[0 +: SUM_W];
                sel_grad_r <= grp_grad_r[0 +: SUM_W];
                sel_id_r   <= grp_id_r[0 +: ADDR_W];
            end
        end else begin : g_rd2_multi
            localparam HI_W  = TILE_W - GRP_BITS;
            localparam HI_SZ = (1 << HI_W);

            wire [HI_SZ*16-1:0]     grp_phot_pad;
            wire [HI_SZ*SUM_W-1:0]  grp_flux_pad;
            wire [HI_SZ*SUM_W-1:0]  grp_grad_pad;
            wire [HI_SZ*ADDR_W-1:0] grp_id_pad;

            assign grp_phot_pad[0 +: N_GRP*16]     = grp_phot_r;
            assign grp_flux_pad[0 +: N_GRP*SUM_W]  = grp_flux_r;
            assign grp_grad_pad[0 +: N_GRP*SUM_W]  = grp_grad_r;
            assign grp_id_pad[0 +: N_GRP*ADDR_W]   = grp_id_r;

            if (HI_SZ > N_GRP) begin : g_hi_pad
                localparam REM_G = HI_SZ - N_GRP;
                assign grp_phot_pad[N_GRP*16 +: REM_G*16]         = {(REM_G*16){1'b0}};
                assign grp_flux_pad[N_GRP*SUM_W +: REM_G*SUM_W]   = {(REM_G*SUM_W){1'b0}};
                assign grp_grad_pad[N_GRP*SUM_W +: REM_G*SUM_W]   = {(REM_G*SUM_W){1'b0}};
                assign grp_id_pad[N_GRP*ADDR_W +: REM_G*ADDR_W]   = {(REM_G*ADDR_W){1'b0}};
            end

            reg [HI_W-1:0] rd_hi_d2;
            always @(posedge clk) begin
                rd_hi_d2   <= rd_tile_d1[TILE_W-1:GRP_BITS];
                sel_phot_r <= grp_phot_pad[rd_hi_d2*16 +: 16];
                sel_flux_r <= grp_flux_pad[rd_hi_d2*SUM_W +: SUM_W];
                sel_grad_r <= grp_grad_pad[rd_hi_d2*SUM_W +: SUM_W];
                sel_id_r   <= grp_id_pad[rd_hi_d2*ADDR_W +: ADDR_W];
            end
        end
    endgenerate

    // Single shared combinational astrometric centroid divider (register-to-register)
    wire signed [13:0] centroid_dx_w;

    astro_centroid_div #(
        .SUM_W (SUM_W)
    ) u_centroid_div (
        .best_flux   (sel_flux_r),
        .best_grad_x (sel_grad_r),
        .centroid_dx (centroid_dx_w)
    );

    always @(posedge clk) begin
        rd_flux_mem    <= $signed(sel_phot_r);
        rd_best_flux   <= sel_flux_r;
        rd_best_grad_x <= sel_grad_r;
        rd_best_id     <= sel_id_r;
        rd_centroid_dx <= centroid_dx_w;
    end
endmodule
