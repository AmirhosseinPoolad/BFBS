// End-to-End Single-Cell RNA-seq Barcode Demultiplexing, UMI PCR-Deduplication
// & Sparse Gene Expression Count-Matrix Accelerator.
//
// Five-subsystem heterogeneous streaming genomics pipeline (0 multipliers):
//   1. Read Ingestion & Phred/Composition QC Front-End:
//      4-bank interleaved Read-Batch Ring Buffer BRAM (Mem A), 32-bp Phred
//      low-quality base counter, homopolymer & dinucleotide low-complexity
//      detector, UMI quality check, and poly-T capture validation.
//   2. 8-Bank Pigeonhole Split-Seed Hash-Bucketed 1M-Cell Whitelist Index:
//      4 banks indexed by Half-0 (bases 0..15) hash and 4 banks indexed by
//      Half-1 (bases 16..31) hash, each 4-way associative (32 candidates in
//      parallel) with separate Barcode (Mem B1) and Cell-ID/Prior (Mem B2) BRAMs.
//   3. Exact + 1-bp Hamming Error-Correction & Prior-Weighted Resolver:
//      32-way parallel exact 2-bit base-pair Hamming-0 / Hamming-1 classifier
//      masked by per-base Phred quality, followed by a 2-stage pipelined
//      32->8->1 tournament resolver (exact > 1-bp > prior weight > lowest slot).
//   4. Reference Transcriptome 16-mer Pseudo-Aligner & 4-Way UMI Dedup Engine:
//      4-bank x 4-slot (16-way) 16-mer Transcriptome Index BRAM (Mem D) resolving
//      (gene_id, is_mito), feeding an 8-bank 4-way set-associative UMI PCR
//      deduplication BRAM (Mem C) with 1-cycle RMW hazard forwarding.
//   5. Sparse Cell x Gene Expression Count-Matrix & Per-Cell QC Monitor:
//      8-bank 4-way set-associative Expression Count-Matrix RMW BRAM (Mem E1)
//      and direct-indexed Per-Cell QC / Mitochondrial Stress BRAM (Mem E2)
//      with 1-cycle RMW hazard forwarding, shift-compare mito-stress alert
//      (mito_umis * 8 > total_umis), and 12 global telemetry counters.

// -----------------------------------------------------------------------------
// Clean reset-free 1W1R synchronous simple dual-port BRAM
// -----------------------------------------------------------------------------
module dna_sdp_bram #(
    parameter WIDTH  = 128,
    parameter DEPTH  = 1024,
    parameter ADDR_W = 10
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [WIDTH-1:0]  wdata,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [WIDTH-1:0]  rdata
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// -----------------------------------------------------------------------------
// Subsystem 3 Stage 1: Per-candidate 32-bp masked 2-bp chunk mismatch extractor
// -----------------------------------------------------------------------------
module dna_bc_cand_s1 (
    input  wire [63:0] cand_bc,
    input  wire [63:0] query_bc,
    input  wire [31:0] query_qmask,
    output wire [15:0] chunk_nz,
    output wire [15:0] chunk_multi
);
    genvar c;
    generate
        for (c = 0; c < 16; c = c + 1) begin : g_chunk
            wire [1:0] d0 = (cand_bc[4*c +: 2]     ^ query_bc[4*c +: 2])     & {2{query_qmask[2*c]}};
            wire [1:0] d1 = (cand_bc[4*c + 2 +: 2] ^ query_bc[4*c + 2 +: 2]) & {2{query_qmask[2*c + 1]}};
            wire bp0_mis  = d0[0] | d0[1];
            wire bp1_mis  = d1[0] | d1[1];
            assign chunk_nz[c]    = bp0_mis | bp1_mis;
            assign chunk_multi[c] = bp0_mis & bp1_mis;
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Subsystem 3 Stage 2: Exact 0-bp and 1-bp Hamming classifier from 16 chunks
// -----------------------------------------------------------------------------
module dna_bc_cand_s2 (
    input  wire [15:0] chunk_nz,
    input  wire [15:0] chunk_multi,
    input  wire        slot_valid,
    output wire        exact_hit,
    output wire        one_mis_hit
);
    wire [3:0] q_any;
    wire [3:0] q_two;

    genvar q;
    generate
        for (q = 0; q < 4; q = q + 1) begin : g_quad
            wire n0 = chunk_nz[4*q + 0];
            wire n1 = chunk_nz[4*q + 1];
            wire n2 = chunk_nz[4*q + 2];
            wire n3 = chunk_nz[4*q + 3];
            wire m_any = |chunk_multi[4*q +: 4];
            wire n_ge2 = (n0 & n1) | (n0 & n2) | (n0 & n3) |
                         (n1 & n2) | (n1 & n3) | (n2 & n3);
            assign q_any[q] = n0 | n1 | n2 | n3;
            assign q_two[q] = m_any | n_ge2;
        end
    endgenerate

    wire q0 = q_any[0];
    wire q1 = q_any[1];
    wire q2 = q_any[2];
    wire q3 = q_any[3];
    wire exactly_one_q = ( q0 & ~q1 & ~q2 & ~q3) |
                         (~q0 &  q1 & ~q2 & ~q3) |
                         (~q0 & ~q1 &  q2 & ~q3) |
                         (~q0 & ~q1 & ~q2 &  q3);

    assign exact_hit   = slot_valid & (~(|q_any));
    assign one_mis_hit = slot_valid & (~(|q_two)) & exactly_one_q;
endmodule

// -----------------------------------------------------------------------------
// Subsystem 3 Resolver primitive: 2-way tournament (exact > 1-bp > prior > A)
// -----------------------------------------------------------------------------
module dna_bc_cmp2 (
    input  wire [1:0]  cls_a,
    input  wire [10:0] pri_a,
    input  wire [19:0] id_a,
    input  wire [1:0]  cls_b,
    input  wire [10:0] pri_b,
    input  wire [19:0] id_b,
    output wire [1:0]  cls_out,
    output wire [10:0] pri_out,
    output wire [19:0] id_out
);
    wire b_wins = ({cls_b, pri_b} > {cls_a, pri_a});
    assign cls_out = b_wins ? cls_b : cls_a;
    assign pri_out = b_wins ? pri_b : pri_a;
    assign id_out  = b_wins ? id_b  : id_a;
endmodule

// -----------------------------------------------------------------------------
// Subsystem 3 Resolver: 4-way tournament (index 0..3; lower index wins ties)
// -----------------------------------------------------------------------------
module dna_bc_tourney4 (
    input  wire [7:0]  cls_in,
    input  wire [43:0] pri_in,
    input  wire [79:0] id_in,
    output wire [1:0]  cls_out,
    output wire [10:0] pri_out,
    output wire [19:0] id_out
);
    wire [1:0]  c01, c23;
    wire [10:0] p01, p23;
    wire [19:0] i01, i23;

    dna_bc_cmp2 u_01 (
        .cls_a(cls_in[1:0]),   .pri_a(pri_in[10:0]),   .id_a(id_in[19:0]),
        .cls_b(cls_in[3:2]),   .pri_b(pri_in[21:11]),  .id_b(id_in[39:20]),
        .cls_out(c01),         .pri_out(p01),          .id_out(i01)
    );
    dna_bc_cmp2 u_23 (
        .cls_a(cls_in[5:4]),   .pri_a(pri_in[32:22]),  .id_a(id_in[59:40]),
        .cls_b(cls_in[7:6]),   .pri_b(pri_in[43:33]),  .id_b(id_in[79:60]),
        .cls_out(c23),         .pri_out(p23),          .id_out(i23)
    );
    dna_bc_cmp2 u_top (
        .cls_a(c01), .pri_a(p01), .id_a(i01),
        .cls_b(c23), .pri_b(p23), .id_b(i23),
        .cls_out(cls_out), .pri_out(pri_out), .id_out(id_out)
    );
endmodule

// -----------------------------------------------------------------------------
// Subsystem 3 Resolver: 8-way tournament (index 0..7; lower index wins ties)
// -----------------------------------------------------------------------------
module dna_bc_tourney8 (
    input  wire [15:0]  cls_in,
    input  wire [87:0]  pri_in,
    input  wire [159:0] id_in,
    output wire [1:0]   cls_out,
    output wire [10:0]  pri_out,
    output wire [19:0]  id_out
);
    wire [1:0]  c_lo, c_hi;
    wire [10:0] p_lo, p_hi;
    wire [19:0] i_lo, i_hi;

    dna_bc_tourney4 u_lo (
        .cls_in(cls_in[7:0]),    .pri_in(pri_in[43:0]),   .id_in(id_in[79:0]),
        .cls_out(c_lo),          .pri_out(p_lo),          .id_out(i_lo)
    );
    dna_bc_tourney4 u_hi (
        .cls_in(cls_in[15:8]),   .pri_in(pri_in[87:44]),  .id_in(id_in[159:80]),
        .cls_out(c_hi),          .pri_out(p_hi),          .id_out(i_hi)
    );
    dna_bc_cmp2 u_final (
        .cls_a(c_lo), .pri_a(p_lo), .id_a(i_lo),
        .cls_b(c_hi), .pri_b(p_hi), .id_b(i_hi),
        .cls_out(cls_out), .pri_out(pri_out), .id_out(id_out)
    );
endmodule

// -----------------------------------------------------------------------------
// Top-level End-to-End scRNA-seq Demultiplexer, UMI Dedup & Gene-Count System
// -----------------------------------------------------------------------------
module dna_barcode_demux #(
    parameter READ_DEPTH   = 262144,
    parameter READ_ADDR_W  = 18,
    parameter WL_DEPTH     = 1048576,
    parameter WL_ADDR_W    = 20,
    parameter GENE_DEPTH   = 2097152,
    parameter GENE_ADDR_W  = 21,
    parameter UMI_DEPTH    = 1048576,
    parameter UMI_ADDR_W   = 20,
    parameter EXPR_DEPTH   = 2097152,
    parameter EXPR_ADDR_W  = 21,
    parameter CELL_DEPTH   = 1048576,
    parameter CELL_ADDR_W  = 20
) (
    input  wire        clk,
    input  wire        rst,

    // QC & mitochondrial stress threshold configuration
    input  wire        cfg_we,
    input  wire [15:0] cfg_data,

    // Unified 32-bit staging shift-in loader for all 5 memory subsystems
    input  wire        load_shift_en,
    input  wire [31:0] load_data,
    input  wire        load_commit,
    input  wire [2:0]  load_target,
    input  wire [2:0]  load_bank,
    input  wire [23:0] load_addr,

    // Batch run control
    input  wire        start,
    input  wire [23:0] n_reads,
    output reg         busy,
    output reg         done,

    // 2-cycle registered host readout (telemetry / Expr / Cell QC / UMI)
    input  wire [1:0]  rd_sel,
    input  wire [2:0]  rd_bank,
    input  wire [23:0] rd_addr,
    input  wire [3:0]  rd_word,
    output reg  [31:0] rd_dout
);
    localparam integer READ_PTR_W = READ_ADDR_W + 2;

    // -------------------------------------------------------------------------
    // Configuration registers & unified 256-bit host staging register
    // -------------------------------------------------------------------------
    reg [3:0]   cfg_max_bc_lowq;
    reg [3:0]   cfg_max_umi_lowq;
    reg [1:0]   cfg_min_polyt;
    reg [5:0]   cfg_min_mito_umis;
    reg [255:0] load_staging;

    always @(posedge clk) begin
        if (rst) begin
            cfg_max_bc_lowq   <= 4'd2;
            cfg_max_umi_lowq  <= 4'd1;
            cfg_min_polyt     <= 2'd2;
            cfg_min_mito_umis <= 6'd8;
            load_staging      <= 256'd0;
        end else begin
            if (cfg_we) begin
                cfg_max_bc_lowq   <= cfg_data[3:0];
                cfg_max_umi_lowq  <= cfg_data[7:4];
                cfg_min_polyt     <= cfg_data[9:8];
                cfg_min_mito_umis <= cfg_data[15:10];
            end
            if (load_shift_en)
                load_staging <= {load_data, load_staging[255:32]};
        end
    end

    // Host write-enable decodes per target (gated by !busy for RMW tables)
    wire host_wr_rd   = load_commit && !busy && (load_target == 3'd0);
    wire host_wr_wlb  = load_commit && !busy && (load_target == 3'd1);
    wire host_wr_wlm  = load_commit && !busy && (load_target == 3'd2);
    wire host_wr_gene = load_commit && !busy && (load_target == 3'd3);
    wire host_wr_umi  = load_commit && !busy && (load_target == 3'd4);
    wire host_wr_expr = load_commit && !busy && (load_target == 3'd5);
    wire host_wr_cell = load_commit && !busy && (load_target == 3'd6);

    // -------------------------------------------------------------------------
    // Global Run Telemetry Counters (12 x 32-bit)
    // -------------------------------------------------------------------------
    reg [31:0] reads_total;
    reg [31:0] reads_qc_fail;
    reg [31:0] bc_exact_cnt;
    reg [31:0] bc_1bp_cnt;
    reg [31:0] bc_unmatched_cnt;
    reg [31:0] gene_unmapped_cnt;
    reg [31:0] pcr_dup_cnt;
    reg [31:0] unique_umi_cnt;
    reg [31:0] mito_alert_cnt;
    reg [31:0] expr_evict_cnt;
    reg [31:0] umi_evict_cnt;
    reg [31:0] qc_homopoly_cnt;

    // -------------------------------------------------------------------------
    // Stage S0: Batch Fetch Controller & Mem A (4-bank 160-bit Read Buffer)
    // -------------------------------------------------------------------------
    reg                  fetch_active;
    reg                  empty_done_r;
    reg [READ_PTR_W-1:0] read_ptr;
    reg [23:0]           rem_reads;

    wire                 s0_valid   = fetch_active;
    wire                 s0_last    = fetch_active && (rem_reads == 24'd1);
    wire [1:0]           s0_rd_bank = read_ptr[1:0];
    wire [READ_ADDR_W-1:0] s0_rd_row = read_ptr[READ_PTR_W-1:2];

    wire [159:0] memA_q0, memA_q1, memA_q2, memA_q3;

    dna_sdp_bram #(.WIDTH(160), .DEPTH(READ_DEPTH), .ADDR_W(READ_ADDR_W)) u_memA_0 (
        .clk(clk), .we(host_wr_rd && (load_bank[1:0] == 2'd0)),
        .waddr(load_addr[READ_ADDR_W-1:0]), .wdata(load_staging[255:96]),
        .raddr(s0_rd_row), .rdata(memA_q0)
    );
    dna_sdp_bram #(.WIDTH(160), .DEPTH(READ_DEPTH), .ADDR_W(READ_ADDR_W)) u_memA_1 (
        .clk(clk), .we(host_wr_rd && (load_bank[1:0] == 2'd1)),
        .waddr(load_addr[READ_ADDR_W-1:0]), .wdata(load_staging[255:96]),
        .raddr(s0_rd_row), .rdata(memA_q1)
    );
    dna_sdp_bram #(.WIDTH(160), .DEPTH(READ_DEPTH), .ADDR_W(READ_ADDR_W)) u_memA_2 (
        .clk(clk), .we(host_wr_rd && (load_bank[1:0] == 2'd2)),
        .waddr(load_addr[READ_ADDR_W-1:0]), .wdata(load_staging[255:96]),
        .raddr(s0_rd_row), .rdata(memA_q2)
    );
    dna_sdp_bram #(.WIDTH(160), .DEPTH(READ_DEPTH), .ADDR_W(READ_ADDR_W)) u_memA_3 (
        .clk(clk), .we(host_wr_rd && (load_bank[1:0] == 2'd3)),
        .waddr(load_addr[READ_ADDR_W-1:0]), .wdata(load_staging[255:96]),
        .raddr(s0_rd_row), .rdata(memA_q3)
    );

    reg       s1_valid;
    reg       s1_last;
    reg [1:0] s1_rd_bank;

    // -------------------------------------------------------------------------
    // Stage S1: Read Bank Mux & Subsystem 1 QC Part 1 (Popcount + Complexity)
    // -------------------------------------------------------------------------
    reg [159:0] s1_read;
    always @(*) begin
        case (s1_rd_bank)
            2'd0:    s1_read = memA_q0;
            2'd1:    s1_read = memA_q1;
            2'd2:    s1_read = memA_q2;
            default: s1_read = memA_q3;
        endcase
    end

    wire [63:0] s1_bc          = s1_read[63:0];
    wire [23:0] s1_umi         = s1_read[87:64];
    wire [31:0] s1_kmer        = s1_read[119:88];
    wire [31:0] s1_qmask       = s1_read[151:120];
    wire [3:0]  s1_umi_lowq    = s1_read[155:152];
    wire [1:0]  s1_polyt       = s1_read[157:156];
    wire        s1_adapter_ok  = s1_read[158];
    wire        s1_kmer_valid  = s1_read[159];

    // 8 groups of 4-bit low-Q popcounts on ~s1_qmask
    wire [23:0] s1_pop4;
    genvar p;
    generate
        for (p = 0; p < 8; p = p + 1) begin : g_pop4
            wire [3:0] inv_q = ~s1_qmask[4*p +: 4];
            assign s1_pop4[3*p +: 3] = {2'b00, inv_q[0]} + {2'b00, inv_q[1]} +
                                       {2'b00, inv_q[2]} + {2'b00, inv_q[3]};
        end
    endgenerate

    // Homopolymer & dinucleotide repeat low-complexity checks
    wire [1:0]  bc_b0 = s1_bc[1:0];
    wire [1:0]  bc_b1 = s1_bc[3:2];
    wire [15:0] bc_even_eq;
    wire [15:0] bc_odd_eq;
    genvar d;
    generate
        for (d = 0; d < 16; d = d + 1) begin : g_bc_lc
            assign bc_even_eq[d] = (s1_bc[4*d +: 2]     == bc_b0);
            assign bc_odd_eq[d]  = (s1_bc[4*d + 2 +: 2] == bc_b1);
        end
    endgenerate
    wire s1_bc_lowcomp = (&bc_even_eq) & (&bc_odd_eq);

    wire [1:0]  umi_b0 = s1_umi[1:0];
    wire [11:0] umi_eq;
    genvar u;
    generate
        for (u = 0; u < 12; u = u + 1) begin : g_umi_lc
            assign umi_eq[u] = (s1_umi[2*u +: 2] == umi_b0);
        end
    endgenerate
    wire s1_umi_homopoly = (&umi_eq);

    wire s1_homopoly_flag = s1_bc_lowcomp | s1_umi_homopoly;
    wire s1_qc_base_ok    = s1_adapter_ok &&
                            (s1_polyt >= cfg_min_polyt) &&
                            (s1_umi_lowq <= cfg_max_umi_lowq) &&
                            !s1_homopoly_flag;

    reg        s2_valid;
    reg        s2_last;
    reg [63:0] s2_bc;
    reg [23:0] s2_umi;
    reg [31:0] s2_kmer;
    reg [31:0] s2_qmask;
    reg        s2_kmer_valid;
    reg [23:0] s2_pop4;
    reg        s2_qc_base_ok;
    reg        s2_homopoly_flag;

    // -------------------------------------------------------------------------
    // Stage S2: Final QC Decision + Split-Seed Whitelist & K-mer BRAM Issue
    // -------------------------------------------------------------------------
    wire [3:0] s2_p01 = {1'b0, s2_pop4[2:0]}   + {1'b0, s2_pop4[5:3]};
    wire [3:0] s2_p23 = {1'b0, s2_pop4[8:6]}   + {1'b0, s2_pop4[11:9]};
    wire [3:0] s2_p45 = {1'b0, s2_pop4[14:12]} + {1'b0, s2_pop4[17:15]};
    wire [3:0] s2_p67 = {1'b0, s2_pop4[20:18]} + {1'b0, s2_pop4[23:21]};
    wire [4:0] s2_p03 = {1'b0, s2_p01} + {1'b0, s2_p23};
    wire [4:0] s2_p47 = {1'b0, s2_p45} + {1'b0, s2_p67};
    wire [5:0] s2_bc_lowq_cnt = {1'b0, s2_p03} + {1'b0, s2_p47};

    wire s2_qc_pass = s2_qc_base_ok && (s2_bc_lowq_cnt <= {2'b00, cfg_max_bc_lowq});

    // Pigeonhole split-seed hash: Half-0 (bases 0..15) and Half-1 (bases 16..31)
    wire [31:0] s2_bc_lo = s2_bc[31:0];
    wire [31:0] s2_bc_hi = s2_bc[63:32];
    wire [31:0] s2_lo_mix = s2_bc_lo ^ {s2_bc_lo[18:0], s2_bc_lo[31:19]} ^
                                       {s2_bc_lo[6:0],  s2_bc_lo[31:7]};
    wire [31:0] s2_hi_mix = s2_bc_hi ^ {s2_bc_hi[20:0], s2_bc_hi[31:21]} ^
                                       {s2_bc_hi[10:0], s2_bc_hi[31:11]};
    wire [WL_ADDR_W-1:0] s2_wl_addr_lo = s2_lo_mix[WL_ADDR_W-1:0];
    wire [WL_ADDR_W-1:0] s2_wl_addr_hi = s2_hi_mix[WL_ADDR_W-1:0];

    // Transcriptome 16-mer hash
    wire [31:0] s2_kmer_mix = s2_kmer ^ {s2_kmer[16:0], s2_kmer[31:17]} ^
                                        {s2_kmer[8:0],  s2_kmer[31:9]};
    wire [GENE_ADDR_W-1:0] s2_gene_addr = s2_kmer_mix[GENE_ADDR_W-1:0];

    // Mem B1 (8 banks x 256b barcodes) & Mem B2 (8 banks x 128b cell_id+prior)
    wire [8*256-1:0] memB1_all;
    wire [8*128-1:0] memB2_all;

    genvar wb;
    generate
        for (wb = 0; wb < 8; wb = wb + 1) begin : g_wl_bank
            localparam [2:0] WB_IDX = wb;
            wire [WL_ADDR_W-1:0] wl_raddr = (wb < 4) ? s2_wl_addr_lo : s2_wl_addr_hi;

            dna_sdp_bram #(.WIDTH(256), .DEPTH(WL_DEPTH), .ADDR_W(WL_ADDR_W)) u_memB1 (
                .clk(clk),
                .we(host_wr_wlb && (load_bank == WB_IDX)),
                .waddr(load_addr[WL_ADDR_W-1:0]),
                .wdata(load_staging[255:0]),
                .raddr(wl_raddr),
                .rdata(memB1_all[wb*256 +: 256])
            );

            dna_sdp_bram #(.WIDTH(128), .DEPTH(WL_DEPTH), .ADDR_W(WL_ADDR_W)) u_memB2 (
                .clk(clk),
                .we(host_wr_wlm && (load_bank == WB_IDX)),
                .waddr(load_addr[WL_ADDR_W-1:0]),
                .wdata(load_staging[255:128]),
                .raddr(wl_raddr),
                .rdata(memB2_all[wb*128 +: 128])
            );
        end
    endgenerate

    // Mem D (4 banks x 256b transcriptome 16-mer index)
    wire [4*256-1:0] memD_all;

    genvar gb;
    generate
        for (gb = 0; gb < 4; gb = gb + 1) begin : g_gene_bank
            localparam [1:0] GB_IDX = gb;
            dna_sdp_bram #(.WIDTH(256), .DEPTH(GENE_DEPTH), .ADDR_W(GENE_ADDR_W)) u_memD (
                .clk(clk),
                .we(host_wr_gene && (load_bank[1:0] == GB_IDX)),
                .waddr(load_addr[GENE_ADDR_W-1:0]),
                .wdata(load_staging[255:0]),
                .raddr(s2_gene_addr),
                .rdata(memD_all[gb*256 +: 256])
            );
        end
    endgenerate

    reg        s3_valid;
    reg        s3_last;
    reg [63:0] s3_bc;
    reg [23:0] s3_umi;
    reg [31:0] s3_kmer;
    reg [31:0] s3_qmask;
    reg        s3_kmer_valid;

    // -------------------------------------------------------------------------
    // Stage S3: 32-Way Barcode Matcher S1 + 16-Way Transcriptome K-mer Compare
    // -------------------------------------------------------------------------
    wire [32*16-1:0] s3_nz_all;
    wire [32*16-1:0] s3_multi_all;

    genvar cand;
    generate
        for (cand = 0; cand < 32; cand = cand + 1) begin : g_cand_s1
            dna_bc_cand_s1 u_s1 (
                .cand_bc     (memB1_all[cand*64 +: 64]),
                .query_bc    (s3_bc),
                .query_qmask (s3_qmask),
                .chunk_nz    (s3_nz_all[cand*16 +: 16]),
                .chunk_multi (s3_multi_all[cand*16 +: 16])
            );
        end
    endgenerate

    wire [15:0]      s3_km_hit;
    wire [16*17-1:0] s3_km_info; // {is_mito, gene_id[15:0]}

    genvar ks;
    generate
        for (ks = 0; ks < 16; ks = ks + 1) begin : g_kmer_cmp
            wire [63:0] kentry = memD_all[ks*64 +: 64];
            assign s3_km_hit[ks]           = s3_kmer_valid && kentry[63] && (kentry[31:0] == s3_kmer);
            assign s3_km_info[ks*17 +: 17] = {kentry[62], kentry[47:32]};
        end
    endgenerate

    reg             s4_valid;
    reg             s4_last;
    reg [23:0]      s4_umi;
    reg [32*16-1:0] s4_nz_all;
    reg [32*16-1:0] s4_multi_all;
    reg [32*32-1:0] s4_meta_all;
    reg [15:0]      s4_km_hit;
    reg [16*17-1:0] s4_km_info;

    // -------------------------------------------------------------------------
    // Stage S4: 32-Way Barcode Matcher S2 + 16-Way K-mer Priority Select
    // -------------------------------------------------------------------------
    wire [32*2-1:0]  s4_cls_all;
    wire [32*11-1:0] s4_pri_all;
    wire [32*20-1:0] s4_id_all;

    generate
        for (cand = 0; cand < 32; cand = cand + 1) begin : g_cand_s2
            wire [31:0] meta = s4_meta_all[cand*32 +: 32];
            wire c_exact, c_one;
            dna_bc_cand_s2 u_s2 (
                .chunk_nz    (s4_nz_all[cand*16 +: 16]),
                .chunk_multi (s4_multi_all[cand*16 +: 16]),
                .slot_valid  (meta[31]),
                .exact_hit   (c_exact),
                .one_mis_hit (c_one)
            );
            wire c_any = c_exact | c_one;
            assign s4_cls_all[cand*2  +: 2]  = c_exact ? 2'b10 : (c_one ? 2'b01 : 2'b00);
            assign s4_pri_all[cand*11 +: 11] = c_any ? meta[30:20] : 11'd0;
            assign s4_id_all[cand*20  +: 20] = c_any ? meta[19:0]  : 20'd0;
        end
    endgenerate

    // 16-way k-mer priority encoder (lowest matching slot wins)
    reg        s4_gene_hit;
    reg [15:0] s4_gene_id;
    reg        s4_is_mito;
    integer    ki;
    always @(*) begin
        s4_gene_hit = 1'b0;
        s4_gene_id  = 16'd0;
        s4_is_mito  = 1'b0;
        for (ki = 15; ki >= 0; ki = ki - 1) begin
            if (s4_km_hit[ki]) begin
                s4_gene_hit = 1'b1;
                s4_gene_id  = s4_km_info[ki*17 +: 16];
                s4_is_mito  = s4_km_info[ki*17 + 16];
            end
        end
    end

    reg             s5_valid;
    reg             s5_last;
    reg [23:0]      s5_umi;
    reg [32*2-1:0]  s5_cls_all;
    reg [32*11-1:0] s5_pri_all;
    reg [32*20-1:0] s5_id_all;
    reg             s5_gene_hit;
    reg [15:0]      s5_gene_id;
    reg             s5_is_mito;

    // -------------------------------------------------------------------------
    // Stage S5: Barcode Resolver Stage 1 (8 parallel 4-way tournaments: 32 -> 8)
    // -------------------------------------------------------------------------
    wire [8*2-1:0]  s5_bcls;
    wire [8*11-1:0] s5_bpri;
    wire [8*20-1:0] s5_bid;

    genvar tb;
    generate
        for (tb = 0; tb < 8; tb = tb + 1) begin : g_tourney4
            dna_bc_tourney4 u_t4 (
                .cls_in  (s5_cls_all[tb*8  +: 8]),
                .pri_in  (s5_pri_all[tb*44 +: 44]),
                .id_in   (s5_id_all[tb*80  +: 80]),
                .cls_out (s5_bcls[tb*2     +: 2]),
                .pri_out (s5_bpri[tb*11    +: 11]),
                .id_out  (s5_bid[tb*20     +: 20])
            );
        end
    endgenerate

    reg            s6_valid;
    reg            s6_last;
    reg [23:0]     s6_umi;
    reg [8*2-1:0]  s6_bcls;
    reg [8*11-1:0] s6_bpri;
    reg [8*20-1:0] s6_bid;
    reg            s6_gene_hit;
    reg [15:0]     s6_gene_id;
    reg            s6_is_mito;

    // -------------------------------------------------------------------------
    // Stage S6: Barcode Resolver Stage 2 (8-way tournament: 8 -> 1)
    // -------------------------------------------------------------------------
    wire [1:0]  s6_win_cls;
    wire [10:0] s6_win_pri;
    wire [19:0] s6_win_id;

    dna_bc_tourney8 u_t8 (
        .cls_in  (s6_bcls),
        .pri_in  (s6_bpri),
        .id_in   (s6_bid),
        .cls_out (s6_win_cls),
        .pri_out (s6_win_pri),
        .id_out  (s6_win_id)
    );

    reg        s7_valid;
    reg        s7_last;
    reg [23:0] s7_umi;
    reg [1:0]  s7_win_cls;
    reg [19:0] s7_cell_id;
    reg        s7_gene_hit;
    reg [15:0] s7_gene_id;
    reg        s7_is_mito;

    // -------------------------------------------------------------------------
    // Stage S7: UMI Set-Associative Hash & Mem C (8-bank 256-bit) Read Issue
    // -------------------------------------------------------------------------
    wire s7_bc_matched = (s7_win_cls != 2'b00);
    wire s7_bc_exact   = (s7_win_cls == 2'b10);
    wire s7_to_umi     = s7_valid && s7_bc_matched && s7_gene_hit;

    wire [31:0] u_a = {s7_cell_id[19:0], s7_gene_id[11:0]};
    wire [31:0] u_b = {s7_gene_id[15:0], s7_cell_id[15:0]};
    wire [31:0] u_c = {s7_cell_id[3:0],  s7_gene_id[15:0], s7_cell_id[19:8]};
    wire [31:0] s7_umi_hash = u_a ^ {u_b[18:0], u_b[31:19]} ^ {u_c[9:0], u_c[31:10]};
    wire [2:0]  s7_umi_bank = s7_umi_hash[2:0];
    wire [UMI_ADDR_W-1:0] s7_umi_idx = s7_umi_hash[3 +: UMI_ADDR_W];

    // Forward declarations of S8 signals for Mem C writeback & hazard check
    reg                  s8_valid;
    reg                  s8_last;
    reg [23:0]           s8_umi;
    reg [19:0]           s8_cell_id;
    reg [15:0]           s8_gene_id;
    reg                  s8_is_mito;
    reg                  s8_bc_exact;
    reg [2:0]            s8_umi_bank;
    reg [UMI_ADDR_W-1:0] s8_umi_idx;
    reg                  s8_umi_fwd_hit;
    reg [255:0]          umi_fwd_data;

    wire [255:0] s8_umi_wdata;
    wire         s7_umi_fwd_next = s8_valid && (s8_umi_bank == s7_umi_bank) &&
                                   (s8_umi_idx == s7_umi_idx);

    wire [UMI_ADDR_W-1:0] memC_raddr = busy ? s7_umi_idx : rd_addr[UMI_ADDR_W-1:0];
    wire [UMI_ADDR_W-1:0] memC_waddr = busy ? s8_umi_idx : load_addr[UMI_ADDR_W-1:0];
    wire [255:0]          memC_wdata = busy ? s8_umi_wdata : load_staging[255:0];
    wire [2:0]            memC_wbank = busy ? s8_umi_bank : load_bank;
    wire                  memC_we    = busy ? s8_valid : host_wr_umi;

    wire [8*256-1:0] memC_all;
    genvar ub;
    generate
        for (ub = 0; ub < 8; ub = ub + 1) begin : g_umi_bank
            localparam [2:0] UB_IDX = ub;
            dna_sdp_bram #(.WIDTH(256), .DEPTH(UMI_DEPTH), .ADDR_W(UMI_ADDR_W)) u_memC (
                .clk   (clk),
                .we    (memC_we && (memC_wbank == UB_IDX)),
                .waddr (memC_waddr),
                .wdata (memC_wdata),
                .raddr (memC_raddr),
                .rdata (memC_all[ub*256 +: 256])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage S8: 4-Way Set-Associative UMI PCR-Deduplication + Forwarding
    // -------------------------------------------------------------------------
    reg [255:0] s8_memC_sel;
    always @(*) begin
        case (s8_umi_bank)
            3'd0:    s8_memC_sel = memC_all[0*256 +: 256];
            3'd1:    s8_memC_sel = memC_all[1*256 +: 256];
            3'd2:    s8_memC_sel = memC_all[2*256 +: 256];
            3'd3:    s8_memC_sel = memC_all[3*256 +: 256];
            3'd4:    s8_memC_sel = memC_all[4*256 +: 256];
            3'd5:    s8_memC_sel = memC_all[5*256 +: 256];
            3'd6:    s8_memC_sel = memC_all[6*256 +: 256];
            default: s8_memC_sel = memC_all[7*256 +: 256];
        endcase
    end

    wire [255:0] s8_cur_line = s8_umi_fwd_hit ? umi_fwd_data : s8_memC_sel;

    wire [62:0] uslot0 = s8_cur_line[0*63 +: 63];
    wire [62:0] uslot1 = s8_cur_line[1*63 +: 63];
    wire [62:0] uslot2 = s8_cur_line[2*63 +: 63];
    wire [62:0] uslot3 = s8_cur_line[3*63 +: 63];
    wire [1:0]  u_rr   = s8_cur_line[253:252];
    wire        u_ev_old = s8_cur_line[254];

    wire [59:0] s8_utag = {s8_gene_id, s8_cell_id, s8_umi};
    wire um0 = uslot0[60] && (uslot0[59:0] == s8_utag);
    wire um1 = uslot1[60] && (uslot1[59:0] == s8_utag);
    wire um2 = uslot2[60] && (uslot2[59:0] == s8_utag);
    wire um3 = uslot3[60] && (uslot3[59:0] == s8_utag);

    wire s8_is_dup    = um0 | um1 | um2 | um3;
    wire s8_is_unique = ~s8_is_dup;

    // Empty slot priority, else round-robin eviction
    wire u_has_empty = (~uslot0[60]) | (~uslot1[60]) | (~uslot2[60]) | (~uslot3[60]);
    wire [1:0] u_empty_idx = (~uslot0[60]) ? 2'd0 :
                             (~uslot1[60]) ? 2'd1 :
                             (~uslot2[60]) ? 2'd2 : 2'd3;
    wire [1:0] u_ins_idx   = u_has_empty ? u_empty_idx : u_rr;
    wire       s8_umi_evict = s8_is_unique && !u_has_empty;
    wire [1:0] u_rr_next   = s8_umi_evict ? (u_rr + 2'd1) : u_rr;

    wire [62:0] u_new_entry = {2'd0, 1'b1, s8_utag};

    wire [1:0] us0_dc = (uslot0[62:61] == 2'd3) ? 2'd3 : (uslot0[62:61] + 2'd1);
    wire [1:0] us1_dc = (uslot1[62:61] == 2'd3) ? 2'd3 : (uslot1[62:61] + 2'd1);
    wire [1:0] us2_dc = (uslot2[62:61] == 2'd3) ? 2'd3 : (uslot2[62:61] + 2'd1);
    wire [1:0] us3_dc = (uslot3[62:61] == 2'd3) ? 2'd3 : (uslot3[62:61] + 2'd1);

    wire [62:0] uslot0_n = um0 ? {us0_dc, uslot0[60:0]} :
                           (s8_is_unique && (u_ins_idx == 2'd0)) ? u_new_entry : uslot0;
    wire [62:0] uslot1_n = um1 ? {us1_dc, uslot1[60:0]} :
                           (s8_is_unique && (u_ins_idx == 2'd1)) ? u_new_entry : uslot1;
    wire [62:0] uslot2_n = um2 ? {us2_dc, uslot2[60:0]} :
                           (s8_is_unique && (u_ins_idx == 2'd2)) ? u_new_entry : uslot2;
    wire [62:0] uslot3_n = um3 ? {us3_dc, uslot3[60:0]} :
                           (s8_is_unique && (u_ins_idx == 2'd3)) ? u_new_entry : uslot3;

    assign s8_umi_wdata = {1'b0, (u_ev_old | s8_umi_evict), u_rr_next,
                           uslot3_n, uslot2_n, uslot1_n, uslot0_n};

    reg        s9_valid;
    reg        s9_last;
    reg        s9_is_unique;
    reg [19:0] s9_cell_id;
    reg [15:0] s9_gene_id;
    reg        s9_is_mito;
    reg        s9_bc_exact;

    // -------------------------------------------------------------------------
    // Stage S9: Expression Count-Matrix (Mem E1) & Per-Cell QC (Mem E2) Issue
    // -------------------------------------------------------------------------
    wire [31:0] e_a = {s9_gene_id[15:0], s9_cell_id[15:0]};
    wire [31:0] e_b = {s9_cell_id[19:0], s9_gene_id[11:0]};
    wire [31:0] e_c = {s9_gene_id[7:0],  s9_cell_id[19:0], s9_gene_id[15:12]};
    wire [31:0] s9_expr_hash = e_a ^ {e_b[22:0], e_b[31:23]} ^ {e_c[13:0], e_c[31:14]};
    wire [2:0]             s9_expr_bank = s9_expr_hash[2:0];
    wire [EXPR_ADDR_W-1:0] s9_expr_idx  = s9_expr_hash[3 +: EXPR_ADDR_W];
    wire [CELL_ADDR_W-1:0] s9_cell_idx  = s9_cell_id[CELL_ADDR_W-1:0];

    // Forward declarations of S10 signals for Mem E1/E2 writeback & hazard check
    reg                   s10_valid;
    reg                   s10_last;
    reg                   s10_is_unique;
    reg [19:0]            s10_cell_id;
    reg [15:0]            s10_gene_id;
    reg                   s10_is_mito;
    reg                   s10_bc_exact;
    reg [2:0]             s10_expr_bank;
    reg [EXPR_ADDR_W-1:0] s10_expr_idx;
    reg [CELL_ADDR_W-1:0] s10_cell_idx;
    reg                   s10_expr_fwd_hit;
    reg                   s10_cell_fwd_hit;
    reg [255:0]           expr_fwd_data;
    reg [127:0]           cell_fwd_data;

    wire [255:0] s10_expr_wdata;
    wire [127:0] s10_cell_wdata;
    wire         s10_expr_we = s10_valid && s10_is_unique;

    wire s9_expr_fwd_next = s10_expr_we && (s10_expr_bank == s9_expr_bank) &&
                            (s10_expr_idx == s9_expr_idx);
    wire s9_cell_fwd_next = s10_valid && (s10_cell_idx == s9_cell_idx);

    wire [EXPR_ADDR_W-1:0] memE1_raddr = busy ? s9_expr_idx : rd_addr[EXPR_ADDR_W-1:0];
    wire [EXPR_ADDR_W-1:0] memE1_waddr = busy ? s10_expr_idx : load_addr[EXPR_ADDR_W-1:0];
    wire [255:0]           memE1_wdata = busy ? s10_expr_wdata : load_staging[255:0];
    wire [2:0]             memE1_wbank = busy ? s10_expr_bank : load_bank;
    wire                   memE1_we    = busy ? s10_expr_we : host_wr_expr;

    wire [8*256-1:0] memE1_all;
    genvar eb;
    generate
        for (eb = 0; eb < 8; eb = eb + 1) begin : g_expr_bank
            localparam [2:0] EB_IDX = eb;
            dna_sdp_bram #(.WIDTH(256), .DEPTH(EXPR_DEPTH), .ADDR_W(EXPR_ADDR_W)) u_memE1 (
                .clk   (clk),
                .we    (memE1_we && (memE1_wbank == EB_IDX)),
                .waddr (memE1_waddr),
                .wdata (memE1_wdata),
                .raddr (memE1_raddr),
                .rdata (memE1_all[eb*256 +: 256])
            );
        end
    endgenerate

    wire [CELL_ADDR_W-1:0] memE2_raddr = busy ? s9_cell_idx : rd_addr[CELL_ADDR_W-1:0];
    wire [CELL_ADDR_W-1:0] memE2_waddr = busy ? s10_cell_idx : load_addr[CELL_ADDR_W-1:0];
    wire [127:0]           memE2_wdata = busy ? s10_cell_wdata : load_staging[255:128];
    wire                   memE2_we    = busy ? s10_valid : host_wr_cell;
    wire [127:0]           memE2_q;

    dna_sdp_bram #(.WIDTH(128), .DEPTH(CELL_DEPTH), .ADDR_W(CELL_ADDR_W)) u_memE2 (
        .clk   (clk),
        .we    (memE2_we),
        .waddr (memE2_waddr),
        .wdata (memE2_wdata),
        .raddr (memE2_raddr),
        .rdata (memE2_q)
    );

    // -------------------------------------------------------------------------
    // Stage S10: Expression Count-Matrix RMW + Per-Cell QC / Mito Monitor RMW
    // -------------------------------------------------------------------------
    reg [255:0] s10_memE1_sel;
    always @(*) begin
        case (s10_expr_bank)
            3'd0:    s10_memE1_sel = memE1_all[0*256 +: 256];
            3'd1:    s10_memE1_sel = memE1_all[1*256 +: 256];
            3'd2:    s10_memE1_sel = memE1_all[2*256 +: 256];
            3'd3:    s10_memE1_sel = memE1_all[3*256 +: 256];
            3'd4:    s10_memE1_sel = memE1_all[4*256 +: 256];
            3'd5:    s10_memE1_sel = memE1_all[5*256 +: 256];
            3'd6:    s10_memE1_sel = memE1_all[6*256 +: 256];
            default: s10_memE1_sel = memE1_all[7*256 +: 256];
        endcase
    end

    wire [255:0] s10_expr_line = s10_expr_fwd_hit ? expr_fwd_data : s10_memE1_sel;

    wire [63:0] eslot0 = s10_expr_line[0*64 +: 64];
    wire [63:0] eslot1 = s10_expr_line[1*64 +: 64];
    wire [63:0] eslot2 = s10_expr_line[2*64 +: 64];
    wire [63:0] eslot3 = s10_expr_line[3*64 +: 64];
    wire [1:0]  e_rr     = eslot0[55:54];
    wire        e_ev_old = eslot0[56];

    wire [35:0] s10_etag = {s10_gene_id, s10_cell_id};
    wire em0 = eslot0[63] && (eslot0[35:0] == s10_etag);
    wire em1 = eslot1[63] && (eslot1[35:0] == s10_etag);
    wire em2 = eslot2[63] && (eslot2[35:0] == s10_etag);
    wire em3 = eslot3[63] && (eslot3[35:0] == s10_etag);

    wire s10_expr_hit      = em0 | em1 | em2 | em3;
    wire s10_expr_new_gene = ~s10_expr_hit;

    wire e_has_empty = (~eslot0[63]) | (~eslot1[63]) | (~eslot2[63]) | (~eslot3[63]);
    wire [1:0] e_empty_idx = (~eslot0[63]) ? 2'd0 :
                             (~eslot1[63]) ? 2'd1 :
                             (~eslot2[63]) ? 2'd2 : 2'd3;
    wire [1:0] e_ins_idx   = e_has_empty ? e_empty_idx : e_rr;
    wire       s10_expr_evict = s10_expr_we && s10_expr_new_gene && !e_has_empty;
    wire [1:0] e_rr_next   = s10_expr_evict ? (e_rr + 2'd1) : e_rr;
    wire       e_ev_next   = e_ev_old | s10_expr_evict;

    wire [15:0] es0_cnt_n = (eslot0[51:36] == 16'hFFFF) ? 16'hFFFF : (eslot0[51:36] + 16'd1);
    wire [15:0] es1_cnt_n = (eslot1[51:36] == 16'hFFFF) ? 16'hFFFF : (eslot1[51:36] + 16'd1);
    wire [15:0] es2_cnt_n = (eslot2[51:36] == 16'hFFFF) ? 16'hFFFF : (eslot2[51:36] + 16'd1);
    wire [15:0] es3_cnt_n = (eslot3[51:36] == 16'hFFFF) ? 16'hFFFF : (eslot3[51:36] + 16'd1);

    wire es0_sat_n = eslot0[53] | (eslot0[51:36] == 16'hFFFF);
    wire es1_sat_n = eslot1[53] | (eslot1[51:36] == 16'hFFFF);
    wire es2_sat_n = eslot2[53] | (eslot2[51:36] == 16'hFFFF);
    wire es3_sat_n = eslot3[53] | (eslot3[51:36] == 16'hFFFF);

    wire [63:0] e_new_slot0 = {1'b1, 6'd0, e_ev_next, e_rr_next, 1'b0, s10_is_mito, 16'd1, s10_etag};
    wire [63:0] e_new_slotx = {1'b1, 9'd0,                       1'b0, s10_is_mito, 16'd1, s10_etag};

    wire [63:0] eslot0_n = em0 ? {1'b1, 6'd0, e_ev_next, e_rr_next, es0_sat_n, eslot0[52], es0_cnt_n, eslot0[35:0]} :
                           (s10_expr_new_gene && (e_ins_idx == 2'd0)) ? e_new_slot0 :
                           {eslot0[63:57], e_ev_next, e_rr_next, eslot0[53:0]};
    wire [63:0] eslot1_n = em1 ? {1'b1, 9'd0, es1_sat_n, eslot1[52], es1_cnt_n, eslot1[35:0]} :
                           (s10_expr_new_gene && (e_ins_idx == 2'd1)) ? e_new_slotx : eslot1;
    wire [63:0] eslot2_n = em2 ? {1'b1, 9'd0, es2_sat_n, eslot2[52], es2_cnt_n, eslot2[35:0]} :
                           (s10_expr_new_gene && (e_ins_idx == 2'd2)) ? e_new_slotx : eslot2;
    wire [63:0] eslot3_n = em3 ? {1'b1, 9'd0, es3_sat_n, eslot3[52], es3_cnt_n, eslot3[35:0]} :
                           (s10_expr_new_gene && (e_ins_idx == 2'd3)) ? e_new_slotx : eslot3;

    assign s10_expr_wdata = {eslot3_n, eslot2_n, eslot1_n, eslot0_n};

    // Per-Cell QC & Mitochondrial Stress Monitor RMW (Mem E2)
    wire [127:0] s10_cell_line = s10_cell_fwd_hit ? cell_fwd_data : memE2_q;

    wire [23:0] c_tot_old   = s10_cell_line[23:0];
    wire [23:0] c_mito_old  = s10_cell_line[55:32];
    wire [23:0] c_dups_old  = s10_cell_line[87:64];
    wire [15:0] c_genes_old = s10_cell_line[111:96];
    wire [14:0] c_1bp_old   = s10_cell_line[126:112];
    wire        c_alert_old = s10_cell_line[127];

    wire [23:0] c_tot_inc   = (c_tot_old   == 24'hFFFFFF) ? 24'hFFFFFF : (c_tot_old   + 24'd1);
    wire [23:0] c_mito_inc  = (c_mito_old  == 24'hFFFFFF) ? 24'hFFFFFF : (c_mito_old  + 24'd1);
    wire [23:0] c_dups_inc  = (c_dups_old  == 24'hFFFFFF) ? 24'hFFFFFF : (c_dups_old  + 24'd1);
    wire [15:0] c_genes_inc = (c_genes_old == 16'hFFFF)   ? 16'hFFFF   : (c_genes_old + 16'd1);
    wire [14:0] c_1bp_inc   = (c_1bp_old   == 15'h7FFF)   ? 15'h7FFF   : (c_1bp_old   + 15'd1);

    wire [23:0] c_tot_new   = s10_is_unique ? c_tot_inc : c_tot_old;
    wire [23:0] c_mito_new  = (s10_is_unique && s10_is_mito)       ? c_mito_inc  : c_mito_old;
    wire [23:0] c_dups_new  = (!s10_is_unique)                     ? c_dups_inc  : c_dups_old;
    wire [15:0] c_genes_new = (s10_is_unique && s10_expr_new_gene) ? c_genes_inc : c_genes_old;
    wire [14:0] c_1bp_new   = (s10_is_unique && !s10_bc_exact)     ? c_1bp_inc   : c_1bp_old;

    // Shift-compare mitochondrial stress threshold: mito_umis * 8 > total_umis (0 multipliers)
    wire c_alert_new = (c_tot_new >= {18'd0, cfg_min_mito_umis}) &&
                       ({c_mito_new, 3'b000} > {3'b000, c_tot_new});

    wire s10_mito_rise = s10_valid && (!c_alert_old) && c_alert_new;
    wire s10_mito_fall = s10_valid && c_alert_old && (!c_alert_new);

    assign s10_cell_wdata = {c_alert_new, c_1bp_new, c_genes_new,
                             8'd0, c_dups_new,
                             8'd0, c_mito_new,
                             8'd0, c_tot_new};

    // -------------------------------------------------------------------------
    // Main Pipeline Registers, Run Control & Telemetry Counters
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            busy              <= 1'b0;
            done              <= 1'b0;
            fetch_active      <= 1'b0;
            empty_done_r      <= 1'b0;
            read_ptr          <= {READ_PTR_W{1'b0}};
            rem_reads         <= 24'd0;

            s1_valid          <= 1'b0;
            s1_last           <= 1'b0;
            s1_rd_bank        <= 2'd0;

            s2_valid          <= 1'b0;
            s2_last           <= 1'b0;
            s2_bc             <= 64'd0;
            s2_umi            <= 24'd0;
            s2_kmer           <= 32'd0;
            s2_qmask          <= 32'd0;
            s2_kmer_valid     <= 1'b0;
            s2_pop4           <= 24'd0;
            s2_qc_base_ok     <= 1'b0;
            s2_homopoly_flag  <= 1'b0;

            s3_valid          <= 1'b0;
            s3_last           <= 1'b0;
            s3_bc             <= 64'd0;
            s3_umi            <= 24'd0;
            s3_kmer           <= 32'd0;
            s3_qmask          <= 32'd0;
            s3_kmer_valid     <= 1'b0;

            s4_valid          <= 1'b0;
            s4_last           <= 1'b0;
            s4_umi            <= 24'd0;
            s4_nz_all         <= 512'd0;
            s4_multi_all      <= 512'd0;
            s4_meta_all       <= 1024'd0;
            s4_km_hit         <= 16'd0;
            s4_km_info        <= 272'd0;

            s5_valid          <= 1'b0;
            s5_last           <= 1'b0;
            s5_umi            <= 24'd0;
            s5_cls_all        <= 64'd0;
            s5_pri_all        <= 352'd0;
            s5_id_all         <= 640'd0;
            s5_gene_hit       <= 1'b0;
            s5_gene_id        <= 16'd0;
            s5_is_mito        <= 1'b0;

            s6_valid          <= 1'b0;
            s6_last           <= 1'b0;
            s6_umi            <= 24'd0;
            s6_bcls           <= 16'd0;
            s6_bpri           <= 88'd0;
            s6_bid            <= 160'd0;
            s6_gene_hit       <= 1'b0;
            s6_gene_id        <= 16'd0;
            s6_is_mito        <= 1'b0;

            s7_valid          <= 1'b0;
            s7_last           <= 1'b0;
            s7_umi            <= 24'd0;
            s7_win_cls        <= 2'd0;
            s7_cell_id        <= 20'd0;
            s7_gene_hit       <= 1'b0;
            s7_gene_id        <= 16'd0;
            s7_is_mito        <= 1'b0;

            s8_valid          <= 1'b0;
            s8_last           <= 1'b0;
            s8_umi            <= 24'd0;
            s8_cell_id        <= 20'd0;
            s8_gene_id        <= 16'd0;
            s8_is_mito        <= 1'b0;
            s8_bc_exact       <= 1'b0;
            s8_umi_bank       <= 3'd0;
            s8_umi_idx        <= {UMI_ADDR_W{1'b0}};
            s8_umi_fwd_hit    <= 1'b0;
            umi_fwd_data      <= 256'd0;

            s9_valid          <= 1'b0;
            s9_last           <= 1'b0;
            s9_is_unique      <= 1'b0;
            s9_cell_id        <= 20'd0;
            s9_gene_id        <= 16'd0;
            s9_is_mito        <= 1'b0;
            s9_bc_exact       <= 1'b0;

            s10_valid         <= 1'b0;
            s10_last          <= 1'b0;
            s10_is_unique     <= 1'b0;
            s10_cell_id       <= 20'd0;
            s10_gene_id       <= 16'd0;
            s10_is_mito       <= 1'b0;
            s10_bc_exact      <= 1'b0;
            s10_expr_bank     <= 3'd0;
            s10_expr_idx      <= {EXPR_ADDR_W{1'b0}};
            s10_cell_idx      <= {CELL_ADDR_W{1'b0}};
            s10_expr_fwd_hit  <= 1'b0;
            s10_cell_fwd_hit  <= 1'b0;
            expr_fwd_data     <= 256'd0;
            cell_fwd_data     <= 128'd0;

            reads_total       <= 32'd0;
            reads_qc_fail     <= 32'd0;
            bc_exact_cnt      <= 32'd0;
            bc_1bp_cnt        <= 32'd0;
            bc_unmatched_cnt  <= 32'd0;
            gene_unmapped_cnt <= 32'd0;
            pcr_dup_cnt       <= 32'd0;
            unique_umi_cnt    <= 32'd0;
            mito_alert_cnt    <= 32'd0;
            expr_evict_cnt    <= 32'd0;
            umi_evict_cnt     <= 32'd0;
            qc_homopoly_cnt   <= 32'd0;
        end else begin
            empty_done_r <= 1'b0;

            // Fetch control
            if (start && !busy) begin
                busy              <= 1'b1;
                done              <= 1'b0;
                read_ptr          <= {READ_PTR_W{1'b0}};
                reads_total       <= 32'd0;
                reads_qc_fail     <= 32'd0;
                bc_exact_cnt      <= 32'd0;
                bc_1bp_cnt        <= 32'd0;
                bc_unmatched_cnt  <= 32'd0;
                gene_unmapped_cnt <= 32'd0;
                pcr_dup_cnt       <= 32'd0;
                unique_umi_cnt    <= 32'd0;
                mito_alert_cnt    <= 32'd0;
                expr_evict_cnt    <= 32'd0;
                umi_evict_cnt     <= 32'd0;
                qc_homopoly_cnt   <= 32'd0;
                if (n_reads == 24'd0) begin
                    fetch_active <= 1'b0;
                    rem_reads    <= 24'd0;
                    empty_done_r <= 1'b1;
                end else begin
                    fetch_active <= 1'b1;
                    rem_reads    <= n_reads;
                end
            end else if (fetch_active) begin
                if (rem_reads == 24'd1) begin
                    fetch_active <= 1'b0;
                    rem_reads    <= 24'd0;
                end else begin
                    read_ptr  <= read_ptr  + {{(READ_PTR_W-1){1'b0}}, 1'b1};
                    rem_reads <= rem_reads - 24'd1;
                end
            end

            // Stage S0 -> S1
            s1_valid   <= s0_valid;
            s1_last    <= s0_last;
            s1_rd_bank <= s0_rd_bank;

            // Stage S1 -> S2
            s2_valid         <= s1_valid;
            s2_last          <= s1_last;
            s2_bc            <= s1_bc;
            s2_umi           <= s1_umi;
            s2_kmer          <= s1_kmer;
            s2_qmask         <= s1_qmask;
            s2_kmer_valid    <= s1_kmer_valid;
            s2_pop4          <= s1_pop4;
            s2_qc_base_ok    <= s1_qc_base_ok;
            s2_homopoly_flag <= s1_homopoly_flag;

            // Stage S2 -> S3 (and QC telemetry)
            s3_valid      <= s2_valid && s2_qc_pass;
            s3_last       <= s2_last;
            s3_bc         <= s2_bc;
            s3_umi        <= s2_umi;
            s3_kmer       <= s2_kmer;
            s3_qmask      <= s2_qmask;
            s3_kmer_valid <= s2_kmer_valid;

            if (s2_valid) begin
                reads_total <= reads_total + 32'd1;
                if (!s2_qc_pass)
                    reads_qc_fail <= reads_qc_fail + 32'd1;
                if (s2_homopoly_flag)
                    qc_homopoly_cnt <= qc_homopoly_cnt + 32'd1;
            end

            // Stage S3 -> S4
            s4_valid     <= s3_valid;
            s4_last      <= s3_last;
            s4_umi       <= s3_umi;
            s4_nz_all    <= s3_nz_all;
            s4_multi_all <= s3_multi_all;
            s4_meta_all  <= memB2_all;
            s4_km_hit    <= s3_km_hit;
            s4_km_info   <= s3_km_info;

            // Stage S4 -> S5
            s5_valid    <= s4_valid;
            s5_last     <= s4_last;
            s5_umi      <= s4_umi;
            s5_cls_all  <= s4_cls_all;
            s5_pri_all  <= s4_pri_all;
            s5_id_all   <= s4_id_all;
            s5_gene_hit <= s4_gene_hit;
            s5_gene_id  <= s4_gene_id;
            s5_is_mito  <= s4_is_mito;

            // Stage S5 -> S6
            s6_valid    <= s5_valid;
            s6_last     <= s5_last;
            s6_umi      <= s5_umi;
            s6_bcls     <= s5_bcls;
            s6_bpri     <= s5_bpri;
            s6_bid      <= s5_bid;
            s6_gene_hit <= s5_gene_hit;
            s6_gene_id  <= s5_gene_id;
            s6_is_mito  <= s5_is_mito;

            // Stage S6 -> S7
            s7_valid    <= s6_valid;
            s7_last     <= s6_last;
            s7_umi      <= s6_umi;
            s7_win_cls  <= s6_win_cls;
            s7_cell_id  <= s6_win_id;
            s7_gene_hit <= s6_gene_hit;
            s7_gene_id  <= s6_gene_id;
            s7_is_mito  <= s6_is_mito;

            // Stage S7 -> S8 (and Barcode / Gene telemetry)
            s8_valid       <= s7_to_umi;
            s8_last        <= s7_last;
            s8_umi         <= s7_umi;
            s8_cell_id     <= s7_cell_id;
            s8_gene_id     <= s7_gene_id;
            s8_is_mito     <= s7_is_mito;
            s8_bc_exact    <= s7_bc_exact;
            s8_umi_bank    <= s7_umi_bank;
            s8_umi_idx     <= s7_umi_idx;
            s8_umi_fwd_hit <= s7_umi_fwd_next;

            if (s7_valid) begin
                if (s7_win_cls == 2'b10)
                    bc_exact_cnt <= bc_exact_cnt + 32'd1;
                else if (s7_win_cls == 2'b01)
                    bc_1bp_cnt <= bc_1bp_cnt + 32'd1;
                else
                    bc_unmatched_cnt <= bc_unmatched_cnt + 32'd1;

                if (s7_bc_matched && !s7_gene_hit)
                    gene_unmapped_cnt <= gene_unmapped_cnt + 32'd1;
            end

            // Stage S8 -> S9 (and UMI dedup telemetry & forwarding latch)
            s9_valid     <= s8_valid;
            s9_last      <= s8_last;
            s9_is_unique <= s8_is_unique;
            s9_cell_id   <= s8_cell_id;
            s9_gene_id   <= s8_gene_id;
            s9_is_mito   <= s8_is_mito;
            s9_bc_exact  <= s8_bc_exact;

            if (s8_valid) begin
                umi_fwd_data <= s8_umi_wdata;
                if (s8_is_dup)
                    pcr_dup_cnt <= pcr_dup_cnt + 32'd1;
                else
                    unique_umi_cnt <= unique_umi_cnt + 32'd1;
                if (s8_umi_evict)
                    umi_evict_cnt <= umi_evict_cnt + 32'd1;
            end

            // Stage S9 -> S10
            s10_valid        <= s9_valid;
            s10_last         <= s9_last;
            s10_is_unique    <= s9_is_unique;
            s10_cell_id      <= s9_cell_id;
            s10_gene_id      <= s9_gene_id;
            s10_is_mito      <= s9_is_mito;
            s10_bc_exact     <= s9_bc_exact;
            s10_expr_bank    <= s9_expr_bank;
            s10_expr_idx     <= s9_expr_idx;
            s10_cell_idx     <= s9_cell_idx;
            s10_expr_fwd_hit <= s9_expr_fwd_next;
            s10_cell_fwd_hit <= s9_cell_fwd_next;

            // Stage S10 telemetry & forwarding latches
            if (s10_expr_we)
                expr_fwd_data <= s10_expr_wdata;
            if (s10_valid)
                cell_fwd_data <= s10_cell_wdata;
            if (s10_expr_evict)
                expr_evict_cnt <= expr_evict_cnt + 32'd1;
            if (s10_mito_rise)
                mito_alert_cnt <= mito_alert_cnt + 32'd1;
            else if (s10_mito_fall && (mito_alert_cnt != 32'd0))
                mito_alert_cnt <= mito_alert_cnt - 32'd1;

            if (s10_last || empty_done_r) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2-Stage Registered Host Readout Port (Telemetry / Expr / Cell QC / UMI)
    // -------------------------------------------------------------------------
    reg [1:0] rd_sel_r;
    reg [2:0] rd_bank_r;
    reg [3:0] rd_word_r;

    reg [255:0] rd_expr_line;
    reg [255:0] rd_umi_line;
    reg [31:0]  rd_expr_word;
    reg [31:0]  rd_umi_word;
    reg [31:0]  rd_cell_word;
    reg [31:0]  rd_telem_word;

    always @(*) begin
        case (rd_bank_r)
            3'd0:    rd_expr_line = memE1_all[0*256 +: 256];
            3'd1:    rd_expr_line = memE1_all[1*256 +: 256];
            3'd2:    rd_expr_line = memE1_all[2*256 +: 256];
            3'd3:    rd_expr_line = memE1_all[3*256 +: 256];
            3'd4:    rd_expr_line = memE1_all[4*256 +: 256];
            3'd5:    rd_expr_line = memE1_all[5*256 +: 256];
            3'd6:    rd_expr_line = memE1_all[6*256 +: 256];
            default: rd_expr_line = memE1_all[7*256 +: 256];
        endcase

        case (rd_bank_r)
            3'd0:    rd_umi_line = memC_all[0*256 +: 256];
            3'd1:    rd_umi_line = memC_all[1*256 +: 256];
            3'd2:    rd_umi_line = memC_all[2*256 +: 256];
            3'd3:    rd_umi_line = memC_all[3*256 +: 256];
            3'd4:    rd_umi_line = memC_all[4*256 +: 256];
            3'd5:    rd_umi_line = memC_all[5*256 +: 256];
            3'd6:    rd_umi_line = memC_all[6*256 +: 256];
            default: rd_umi_line = memC_all[7*256 +: 256];
        endcase

        case (rd_word_r[2:0])
            3'd0:    rd_expr_word = rd_expr_line[0*32 +: 32];
            3'd1:    rd_expr_word = rd_expr_line[1*32 +: 32];
            3'd2:    rd_expr_word = rd_expr_line[2*32 +: 32];
            3'd3:    rd_expr_word = rd_expr_line[3*32 +: 32];
            3'd4:    rd_expr_word = rd_expr_line[4*32 +: 32];
            3'd5:    rd_expr_word = rd_expr_line[5*32 +: 32];
            3'd6:    rd_expr_word = rd_expr_line[6*32 +: 32];
            default: rd_expr_word = rd_expr_line[7*32 +: 32];
        endcase

        case (rd_word_r[2:0])
            3'd0:    rd_umi_word = rd_umi_line[0*32 +: 32];
            3'd1:    rd_umi_word = rd_umi_line[1*32 +: 32];
            3'd2:    rd_umi_word = rd_umi_line[2*32 +: 32];
            3'd3:    rd_umi_word = rd_umi_line[3*32 +: 32];
            3'd4:    rd_umi_word = rd_umi_line[4*32 +: 32];
            3'd5:    rd_umi_word = rd_umi_line[5*32 +: 32];
            3'd6:    rd_umi_word = rd_umi_line[6*32 +: 32];
            default: rd_umi_word = rd_umi_line[7*32 +: 32];
        endcase

        case (rd_word_r[1:0])
            2'd0:    rd_cell_word = memE2_q[0*32 +: 32];
            2'd1:    rd_cell_word = memE2_q[1*32 +: 32];
            2'd2:    rd_cell_word = memE2_q[2*32 +: 32];
            default: rd_cell_word = memE2_q[3*32 +: 32];
        endcase

        case (rd_word_r)
            4'd0:    rd_telem_word = reads_total;
            4'd1:    rd_telem_word = reads_qc_fail;
            4'd2:    rd_telem_word = bc_exact_cnt;
            4'd3:    rd_telem_word = bc_1bp_cnt;
            4'd4:    rd_telem_word = bc_unmatched_cnt;
            4'd5:    rd_telem_word = gene_unmapped_cnt;
            4'd6:    rd_telem_word = pcr_dup_cnt;
            4'd7:    rd_telem_word = unique_umi_cnt;
            4'd8:    rd_telem_word = mito_alert_cnt;
            4'd9:    rd_telem_word = expr_evict_cnt;
            4'd10:   rd_telem_word = umi_evict_cnt;
            4'd11:   rd_telem_word = qc_homopoly_cnt;
            default: rd_telem_word = 32'd0;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            rd_sel_r  <= 2'd0;
            rd_bank_r <= 3'd0;
            rd_word_r <= 4'd0;
            rd_dout   <= 32'd0;
        end else begin
            rd_sel_r  <= rd_sel;
            rd_bank_r <= rd_bank;
            rd_word_r <= rd_word;
            case (rd_sel_r)
                2'd0:    rd_dout <= rd_telem_word;
                2'd1:    rd_dout <= rd_expr_word;
                2'd2:    rd_dout <= rd_cell_word;
                default: rd_dout <= rd_umi_word;
            endcase
        end
    end
endmodule
