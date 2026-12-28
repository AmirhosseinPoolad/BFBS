`timescale 1ns/1ps

module tb_dna_barcode_demux;
    // Small depths for fast, exhaustive Icarus simulation (full 64b BC, 24b UMI, 32b kmer)
    localparam READ_DEPTH  = 32;
    localparam READ_ADDR_W = 5;
    localparam WL_DEPTH    = 16;
    localparam WL_ADDR_W   = 4;
    localparam GENE_DEPTH  = 16;
    localparam GENE_ADDR_W = 4;
    localparam UMI_DEPTH   = 16;
    localparam UMI_ADDR_W  = 4;
    localparam EXPR_DEPTH  = 16;
    localparam EXPR_ADDR_W = 4;
    localparam CELL_DEPTH  = 32;
    localparam CELL_ADDR_W = 5;

    reg         clk;
    reg         rst;
    reg         cfg_we;
    reg  [15:0] cfg_data;
    reg         load_shift_en;
    reg  [31:0] load_data;
    reg         load_commit;
    reg  [2:0]  load_target;
    reg  [2:0]  load_bank;
    reg  [23:0] load_addr;
    reg         start;
    reg  [23:0] n_reads;
    wire        busy;
    wire        done;
    reg  [1:0]  rd_sel;
    reg  [2:0]  rd_bank;
    reg  [23:0] rd_addr;
    reg  [3:0]  rd_word;
    wire [31:0] rd_dout;

    dna_barcode_demux #(
        .READ_DEPTH  (READ_DEPTH),
        .READ_ADDR_W (READ_ADDR_W),
        .WL_DEPTH    (WL_DEPTH),
        .WL_ADDR_W   (WL_ADDR_W),
        .GENE_DEPTH  (GENE_DEPTH),
        .GENE_ADDR_W (GENE_ADDR_W),
        .UMI_DEPTH   (UMI_DEPTH),
        .UMI_ADDR_W  (UMI_ADDR_W),
        .EXPR_DEPTH  (EXPR_DEPTH),
        .EXPR_ADDR_W (EXPR_ADDR_W),
        .CELL_DEPTH  (CELL_DEPTH),
        .CELL_ADDR_W (CELL_ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .cfg_we        (cfg_we),
        .cfg_data      (cfg_data),
        .load_shift_en (load_shift_en),
        .load_data     (load_data),
        .load_commit   (load_commit),
        .load_target   (load_target),
        .load_bank     (load_bank),
        .load_addr     (load_addr),
        .start         (start),
        .n_reads       (n_reads),
        .busy          (busy),
        .done          (done),
        .rd_sel        (rd_sel),
        .rd_bank       (rd_bank),
        .rd_addr       (rd_addr),
        .rd_word       (rd_word),
        .rd_dout       (rd_dout)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;

    // -------------------------------------------------------------------------
    // Exact Hash Functions (matching DUT)
    // -------------------------------------------------------------------------
    function [WL_ADDR_W-1:0] hash_wl_lo;
        input [31:0] bc_lo;
        reg [31:0] m;
        begin
            m = bc_lo ^ {bc_lo[18:0], bc_lo[31:19]} ^ {bc_lo[6:0], bc_lo[31:7]};
            hash_wl_lo = m[WL_ADDR_W-1:0];
        end
    endfunction

    function [WL_ADDR_W-1:0] hash_wl_hi;
        input [31:0] bc_hi;
        reg [31:0] m;
        begin
            m = bc_hi ^ {bc_hi[20:0], bc_hi[31:21]} ^ {bc_hi[10:0], bc_hi[31:11]};
            hash_wl_hi = m[WL_ADDR_W-1:0];
        end
    endfunction

    function [GENE_ADDR_W-1:0] hash_kmer;
        input [31:0] km;
        reg [31:0] m;
        begin
            m = km ^ {km[16:0], km[31:17]} ^ {km[8:0], km[31:9]};
            hash_kmer = m[GENE_ADDR_W-1:0];
        end
    endfunction

    function [31:0] hash_umi_raw;
        input [19:0] cid;
        input [15:0] gid;
        reg [31:0] a, b, c;
        begin
            a = {cid[19:0], gid[11:0]};
            b = {gid[15:0], cid[15:0]};
            c = {cid[3:0],  gid[15:0], cid[19:8]};
            hash_umi_raw = a ^ {b[18:0], b[31:19]} ^ {c[9:0], c[31:10]};
        end
    endfunction

    function [31:0] hash_expr_raw;
        input [19:0] cid;
        input [15:0] gid;
        reg [31:0] a, b, c;
        begin
            a = {gid[15:0], cid[15:0]};
            b = {cid[19:0], gid[11:0]};
            c = {gid[7:0],  cid[19:0], gid[15:12]};
            hash_expr_raw = a ^ {b[22:0], b[31:23]} ^ {c[13:0], c[31:14]};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Golden Reference Model State
    // -------------------------------------------------------------------------
    reg [3:0]   g_cfg_max_bc_lowq;
    reg [3:0]   g_cfg_max_umi_lowq;
    reg [1:0]   g_cfg_min_polyt;
    reg [5:0]   g_cfg_min_mito_umis;

    reg [159:0] g_memA  [0:4*READ_DEPTH-1];
    reg [255:0] g_memB1 [0:8*WL_DEPTH-1];
    reg [127:0] g_memB2 [0:8*WL_DEPTH-1];
    reg [255:0] g_memD  [0:4*GENE_DEPTH-1];
    reg [255:0] g_memC  [0:8*UMI_DEPTH-1];
    reg [255:0] g_memE1 [0:8*EXPR_DEPTH-1];
    reg [127:0] g_memE2 [0:CELL_DEPTH-1];

    reg [31:0]  g_telem [0:11];

    // -------------------------------------------------------------------------
    // Low-Level Bus Tasks
    // -------------------------------------------------------------------------
    task do_reset;
        begin
            rst           = 1'b1;
            cfg_we        = 1'b0;
            cfg_data      = 16'd0;
            load_shift_en = 1'b0;
            load_data     = 32'd0;
            load_commit   = 1'b0;
            load_target   = 3'd0;
            load_bank     = 3'd0;
            load_addr     = 24'd0;
            start         = 1'b0;
            n_reads       = 24'd0;
            rd_sel        = 2'd0;
            rd_bank       = 3'd0;
            rd_addr       = 24'd0;
            rd_word       = 4'd0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            @(posedge clk);
            g_cfg_max_bc_lowq   = 4'd2;
            g_cfg_max_umi_lowq  = 4'd1;
            g_cfg_min_polyt     = 2'd2;
            g_cfg_min_mito_umis = 6'd8;
        end
    endtask

    task write_cfg;
        input [3:0] max_bc_lq;
        input [3:0] max_umi_lq;
        input [1:0] min_pt;
        input [5:0] min_mito;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_data = {min_mito, min_pt, max_umi_lq, max_bc_lq};
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
            g_cfg_max_bc_lowq   = max_bc_lq;
            g_cfg_max_umi_lowq  = max_umi_lq;
            g_cfg_min_polyt     = min_pt;
            g_cfg_min_mito_umis = min_mito;
        end
    endtask

    task shift_word;
        input [31:0] w;
        begin
            @(negedge clk);
            load_shift_en = 1'b1;
            load_data     = w;
            @(posedge clk);
            @(negedge clk);
            load_shift_en = 1'b0;
        end
    endtask

    task commit_load;
        input [2:0]  tgt;
        input [2:0]  bnk;
        input [23:0] adr;
        begin
            @(negedge clk);
            load_commit = 1'b1;
            load_target = tgt;
            load_bank   = bnk;
            load_addr   = adr;
            @(posedge clk);
            @(negedge clk);
            load_commit = 1'b0;
        end
    endtask

    task load_read_entry;
        input integer idx;
        input [63:0]  bc;
        input [23:0]  umi;
        input [31:0]  kmer;
        input [31:0]  qmask;
        input [3:0]   umi_lq;
        input [1:0]   polyt;
        input         adap_ok;
        input         km_val;
        reg [159:0]   rec;
        begin
            rec = {km_val, adap_ok, polyt, umi_lq, qmask, kmer, umi, bc};
            shift_word(rec[31:0]);
            shift_word(rec[63:32]);
            shift_word(rec[95:64]);
            shift_word(rec[127:96]);
            shift_word(rec[159:128]);
            commit_load(3'd0, {1'b0, idx[1:0]}, idx >> 2);
            g_memA[idx] = rec;
        end
    endtask

    task load_wl_line;
        input [2:0]   bnk;
        input [23:0]  adr;
        input [255:0] bcs;
        input [127:0] metas;
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1)
                shift_word(bcs[k*32 +: 32]);
            commit_load(3'd1, bnk, adr);
            g_memB1[bnk * WL_DEPTH + adr] = bcs;

            for (k = 0; k < 4; k = k + 1)
                shift_word(metas[k*32 +: 32]);
            commit_load(3'd2, bnk, adr);
            g_memB2[bnk * WL_DEPTH + adr] = metas;
        end
    endtask

    task load_gene_line;
        input [1:0]   bnk;
        input [23:0]  adr;
        input [255:0] entries;
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1)
                shift_word(entries[k*32 +: 32]);
            commit_load(3'd3, {1'b0, bnk}, adr);
            g_memD[bnk * GENE_DEPTH + adr] = entries;
        end
    endtask

    task clear_all_tables;
        integer b, r, k;
        begin
            // Shift 8 zero words once: load_staging stays 0 across all commits!
            for (k = 0; k < 8; k = k + 1)
                shift_word(32'd0);

            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < WL_DEPTH; r = r + 1) begin
                    commit_load(3'd1, b[2:0], r[23:0]);
                    commit_load(3'd2, b[2:0], r[23:0]);
                    g_memB1[b * WL_DEPTH + r] = 256'd0;
                    g_memB2[b * WL_DEPTH + r] = 128'd0;
                end
            end
            for (b = 0; b < 4; b = b + 1) begin
                for (r = 0; r < GENE_DEPTH; r = r + 1) begin
                    commit_load(3'd3, b[2:0], r[23:0]);
                    g_memD[b * GENE_DEPTH + r] = 256'd0;
                end
            end
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < UMI_DEPTH; r = r + 1) begin
                    commit_load(3'd4, b[2:0], r[23:0]);
                    g_memC[b * UMI_DEPTH + r] = 256'd0;
                end
            end
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < EXPR_DEPTH; r = r + 1) begin
                    commit_load(3'd5, b[2:0], r[23:0]);
                    g_memE1[b * EXPR_DEPTH + r] = 256'd0;
                end
            end
            for (r = 0; r < CELL_DEPTH; r = r + 1) begin
                commit_load(3'd6, 3'd0, r[23:0]);
                g_memE2[r] = 128'd0;
            end
        end
    endtask

    task clear_dynamic_tables;
        integer b, r, k;
        begin
            for (k = 0; k < 8; k = k + 1)
                shift_word(32'd0);
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < UMI_DEPTH; r = r + 1) begin
                    commit_load(3'd4, b[2:0], r[23:0]);
                    g_memC[b * UMI_DEPTH + r] = 256'd0;
                end
            end
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < EXPR_DEPTH; r = r + 1) begin
                    commit_load(3'd5, b[2:0], r[23:0]);
                    g_memE1[b * EXPR_DEPTH + r] = 256'd0;
                end
            end
            for (r = 0; r < CELL_DEPTH; r = r + 1) begin
                commit_load(3'd6, 3'd0, r[23:0]);
                g_memE2[r] = 128'd0;
            end
        end
    endtask

    // Insert a single whitelist barcode into both Half-0 and Half-1 tables (or chosen bank/slot)
    task put_wl_slot;
        input [2:0]  bnk;
        input [WL_ADDR_W-1:0] adr;
        input [1:0]  slot;
        input [63:0] bc;
        input [19:0] cid;
        input [10:0] pri;
        input        val;
        reg [255:0]  bcs;
        reg [127:0]  metas;
        begin
            bcs   = g_memB1[bnk * WL_DEPTH + adr];
            metas = g_memB2[bnk * WL_DEPTH + adr];
            bcs[slot*64 +: 64]   = bc;
            metas[slot*32 +: 32] = {val, pri, cid};
            load_wl_line(bnk, {{(24-WL_ADDR_W){1'b0}}, adr}, bcs, metas);
        end
    endtask

    task put_gene_slot;
        input [1:0]  bnk;
        input [GENE_ADDR_W-1:0] adr;
        input [1:0]  slot;
        input [31:0] kmer;
        input [15:0] gid;
        input [13:0] eqc;
        input        is_m;
        input        val;
        reg [255:0]  entries;
        begin
            entries = g_memD[bnk * GENE_DEPTH + adr];
            entries[slot*64 +: 64] = {val, is_m, eqc, gid, kmer};
            load_gene_line(bnk, {{(24-GENE_ADDR_W){1'b0}}, adr}, entries);
        end
    endtask

    task run_batch;
        input integer count;
        integer guard;
        begin
            @(negedge clk);
            start   = 1'b1;
            n_reads = count[23:0];
            @(posedge clk);
            @(negedge clk);
            start   = 1'b0;
            guard   = 0;
            while (!done && guard < 10000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (!done) begin
                $display("FAIL: timeout waiting for done (count=%0d)", count);
                err_cnt = err_cnt + 1;
            end
            @(posedge clk);
        end
    endtask

    task host_read;
        input  [1:0]  sel;
        input  [2:0]  bnk;
        input  [23:0] adr;
        input  [3:0]  wrd;
        output [31:0] val;
        begin
            @(negedge clk);
            rd_sel  = sel;
            rd_bank = bnk;
            rd_addr = adr;
            rd_word = wrd;
            @(posedge clk); // stage 1: BRAM sync read
            @(posedge clk); // stage 2: mux -> rd_dout
            #1;
            val = rd_dout;
        end
    endtask

    // -------------------------------------------------------------------------
    // Exact Golden Reference Execution for a Batch of `count` Reads
    // -------------------------------------------------------------------------
    task run_golden;
        input integer count;
        integer i, b, s, j, bp, mismatches;
        reg [159:0] rec;
        reg [63:0]  bc, cand_bc;
        reg [23:0]  umi;
        reg [31:0]  kmer, qmask, meta;
        reg [3:0]   umi_lq;
        reg [1:0]   polyt;
        reg         adap_ok, km_val;
        integer     bc_lq_cnt;
        reg         bc_lc, umi_hp, hp_flag, qc_ok;
        reg [WL_ADDR_W-1:0]   a_lo, a_hi, w_adr;
        reg [GENE_ADDR_W-1:0] g_adr;
        reg [1:0]   best_cls, c_cls;
        reg [10:0]  best_pri, c_pri;
        reg [19:0]  best_cid, c_cid;
        reg         g_hit, g_mito;
        reg [15:0]  g_id;
        reg [63:0]  ke;
        reg [31:0]  uh, eh;
        reg [2:0]   ub, eb;
        reg [UMI_ADDR_W-1:0]  ui;
        reg [EXPR_ADDR_W-1:0] ei;
        reg [CELL_ADDR_W-1:0] ci;
        reg [255:0] uline, eline;
        reg [127:0] cline;
        reg [59:0]  utag;
        reg [35:0]  etag;
        reg [62:0]  usl;
        reg [63:0]  esl;
        reg         u_hit, e_hit, is_uniq, new_gene;
        integer     u_emp, e_emp, ins_s;
        reg [1:0]   urr, err;
        reg         uev, eev;
        reg [23:0]  ctot, cmito, cdup;
        reg [15:0]  cgen;
        reg [14:0]  c1bp;
        reg         calert_old, calert_new;
        begin
            for (i = 0; i < 12; i = i + 1)
                g_telem[i] = 32'd0;

            for (i = 0; i < count; i = i + 1) begin
                rec     = g_memA[i];
                bc      = rec[63:0];
                umi     = rec[87:64];
                kmer    = rec[119:88];
                qmask   = rec[151:120];
                umi_lq  = rec[155:152];
                polyt   = rec[157:156];
                adap_ok = rec[158];
                km_val  = rec[159];

                g_telem[0] = g_telem[0] + 32'd1; // reads_total

                // QC
                bc_lq_cnt = 0;
                for (bp = 0; bp < 32; bp = bp + 1)
                    if (!qmask[bp]) bc_lq_cnt = bc_lq_cnt + 1;

                bc_lc = 1'b1;
                for (j = 0; j < 16; j = j + 1) begin
                    if (bc[4*j +: 2] != bc[1:0])     bc_lc = 1'b0;
                    if (bc[4*j + 2 +: 2] != bc[3:2]) bc_lc = 1'b0;
                end
                umi_hp = 1'b1;
                for (j = 0; j < 12; j = j + 1) begin
                    if (umi[2*j +: 2] != umi[1:0]) umi_hp = 1'b0;
                end
                hp_flag = bc_lc | umi_hp;
                if (hp_flag)
                    g_telem[11] = g_telem[11] + 32'd1; // qc_homopoly_cnt

                qc_ok = adap_ok && (polyt >= g_cfg_min_polyt) &&
                        (umi_lq <= g_cfg_max_umi_lowq) &&
                        (bc_lq_cnt <= g_cfg_max_bc_lowq) && !hp_flag;

                if (!qc_ok) begin
                    g_telem[1] = g_telem[1] + 32'd1; // reads_qc_fail
                end else begin
                    // Whitelist pigeonhole lookup
                    a_lo = hash_wl_lo(bc[31:0]);
                    a_hi = hash_wl_hi(bc[63:32]);
                    best_cls = 2'd0;
                    best_pri = 11'd0;
                    best_cid = 20'd0;

                    for (b = 0; b < 8; b = b + 1) begin
                        w_adr = (b < 4) ? a_lo : a_hi;
                        for (s = 0; s < 4; s = s + 1) begin
                            cand_bc = g_memB1[b * WL_DEPTH + w_adr][s*64 +: 64];
                            meta    = g_memB2[b * WL_DEPTH + w_adr][s*32 +: 32];
                            if (meta[31]) begin
                                mismatches = 0;
                                for (bp = 0; bp < 32; bp = bp + 1) begin
                                    if (qmask[bp] && (cand_bc[2*bp +: 2] != bc[2*bp +: 2]))
                                        mismatches = mismatches + 1;
                                end
                                if (mismatches == 0) begin
                                    c_cls = 2'b10;
                                    c_pri = meta[30:20];
                                    c_cid = meta[19:0];
                                end else if (mismatches == 1) begin
                                    c_cls = 2'b01;
                                    c_pri = meta[30:20];
                                    c_cid = meta[19:0];
                                end else begin
                                    c_cls = 2'b00;
                                    c_pri = 11'd0;
                                    c_cid = 20'd0;
                                end
                                // Strictly greater replaces (lower bank/slot wins ties!)
                                if ({c_cls, c_pri} > {best_cls, best_pri}) begin
                                    best_cls = c_cls;
                                    best_pri = c_pri;
                                    best_cid = c_cid;
                                end
                            end
                        end
                    end

                    // Transcriptome 16-mer lookup
                    g_adr  = hash_kmer(kmer);
                    g_hit  = 1'b0;
                    g_id   = 16'd0;
                    g_mito = 1'b0;
                    if (km_val) begin
                        for (b = 3; b >= 0; b = b - 1) begin
                            for (s = 3; s >= 0; s = s - 1) begin
                                ke = g_memD[b * GENE_DEPTH + g_adr][s*64 +: 64];
                                if (ke[63] && (ke[31:0] == kmer)) begin
                                    g_hit  = 1'b1;
                                    g_id   = ke[47:32];
                                    g_mito = ke[62];
                                end
                            end
                        end
                    end

                    if (best_cls == 2'b10)
                        g_telem[2] = g_telem[2] + 32'd1; // bc_exact_cnt
                    else if (best_cls == 2'b01)
                        g_telem[3] = g_telem[3] + 32'd1; // bc_1bp_cnt
                    else
                        g_telem[4] = g_telem[4] + 32'd1; // bc_unmatched_cnt

                    if ((best_cls != 2'b00) && !g_hit) begin
                        g_telem[5] = g_telem[5] + 32'd1; // gene_unmapped_cnt
                    end else if ((best_cls != 2'b00) && g_hit) begin
                        // UMI Dedup (Mem C)
                        uh    = hash_umi_raw(best_cid, g_id);
                        ub    = uh[2:0];
                        ui    = uh[3 +: UMI_ADDR_W];
                        uline = g_memC[ub * UMI_DEPTH + ui];
                        utag  = {g_id, best_cid, umi};
                        urr   = uline[253:252];
                        uev   = uline[254];
                        u_hit = 1'b0;
                        u_emp = -1;
                        for (s = 0; s < 4; s = s + 1) begin
                            usl = uline[s*63 +: 63];
                            if (usl[60] && (usl[59:0] == utag)) begin
                                u_hit = 1'b1;
                                if (usl[62:61] != 2'd3)
                                    usl[62:61] = usl[62:61] + 2'd1;
                                uline[s*63 +: 63] = usl;
                            end else if (!usl[60] && (u_emp == -1)) begin
                                u_emp = s;
                            end
                        end
                        if (u_hit) begin
                            is_uniq    = 1'b0;
                            g_telem[6] = g_telem[6] + 32'd1; // pcr_dup_cnt
                        end else begin
                            is_uniq    = 1'b1;
                            g_telem[7] = g_telem[7] + 32'd1; // unique_umi_cnt
                            if (u_emp != -1) begin
                                ins_s = u_emp;
                            end else begin
                                ins_s      = urr;
                                urr        = urr + 2'd1;
                                uev        = 1'b1;
                                g_telem[10] = g_telem[10] + 32'd1; // umi_evict_cnt
                            end
                            uline[ins_s*63 +: 63] = {2'd0, 1'b1, utag};
                            uline[253:252] = urr;
                            uline[254]     = uev;
                        end
                        g_memC[ub * UMI_DEPTH + ui] = uline;

                        // Expression Count-Matrix (Mem E1) when unique
                        new_gene = 1'b0;
                        if (is_uniq) begin
                            eh    = hash_expr_raw(best_cid, g_id);
                            eb    = eh[2:0];
                            ei    = eh[3 +: EXPR_ADDR_W];
                            eline = g_memE1[eb * EXPR_DEPTH + ei];
                            etag  = {g_id, best_cid};
                            err   = eline[55:54];
                            eev   = eline[56];
                            e_hit = 1'b0;
                            e_emp = -1;
                            for (s = 0; s < 4; s = s + 1) begin
                                esl = eline[s*64 +: 64];
                                if (esl[63] && (esl[35:0] == etag)) begin
                                    e_hit = 1'b1;
                                    if (esl[51:36] == 16'hFFFF)
                                        esl[53] = 1'b1;
                                    else
                                        esl[51:36] = esl[51:36] + 16'd1;
                                    eline[s*64 +: 64] = esl;
                                end else if (!esl[63] && (e_emp == -1)) begin
                                    e_emp = s;
                                end
                            end
                            if (!e_hit) begin
                                new_gene = 1'b1;
                                if (e_emp != -1) begin
                                    ins_s = e_emp;
                                end else begin
                                    ins_s      = err;
                                    err        = err + 2'd1;
                                    eev        = 1'b1;
                                    g_telem[9] = g_telem[9] + 32'd1; // expr_evict_cnt
                                end
                                eline[ins_s*64 +: 64] = {1'b1, 9'd0, 1'b0, g_mito, 16'd1, etag};
                            end
                            eline[55:54] = err;
                            eline[56]    = eev;
                            g_memE1[eb * EXPR_DEPTH + ei] = eline;
                        end

                        // Per-Cell QC & Mito Monitor (Mem E2)
                        ci         = best_cid[CELL_ADDR_W-1:0];
                        cline      = g_memE2[ci];
                        ctot       = cline[23:0];
                        cmito      = cline[55:32];
                        cdup       = cline[87:64];
                        cgen       = cline[111:96];
                        c1bp       = cline[126:112];
                        calert_old = cline[127];

                        if (is_uniq) begin
                            if (ctot != 24'hFFFFFF) ctot = ctot + 24'd1;
                            if (g_mito && (cmito != 24'hFFFFFF)) cmito = cmito + 24'd1;
                            if (new_gene && (cgen != 16'hFFFF)) cgen = cgen + 16'd1;
                            if ((best_cls == 2'b01) && (c1bp != 15'h7FFF)) c1bp = c1bp + 15'd1;
                        end else begin
                            if (cdup != 24'hFFFFFF) cdup = cdup + 24'd1;
                        end

                        calert_new = (ctot >= {18'd0, g_cfg_min_mito_umis}) &&
                                     ({cmito, 3'b000} > {3'b000, ctot});
                        if (!calert_old && calert_new)
                            g_telem[8] = g_telem[8] + 32'd1;
                        else if (calert_old && !calert_new && (g_telem[8] != 32'd0))
                            g_telem[8] = g_telem[8] - 32'd1;

                        g_memE2[ci] = {calert_new, c1bp, cgen,
                                       8'd0, cdup,
                                       8'd0, cmito,
                                       8'd0, ctot};
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Full Hardware vs Golden Verification Task
    // -------------------------------------------------------------------------
    task verify_all;
        input [8*24-1:0] tag;
        integer k, b, r, w;
        reg [31:0] got, exp;
        begin
            // Check all 12 telemetry counters
            for (k = 0; k < 12; k = k + 1) begin
                host_read(2'd0, 3'd0, 24'd0, k[3:0], got);
                exp = g_telem[k];
                if (got !== exp) begin
                    $display("FAIL [%0s]: telem[%0d] got=%0d exp=%0d", tag, k, got, exp);
                    err_cnt = err_cnt + 1;
                end
            end

            // Check all Mem E2 (Per-Cell QC) entries
            for (r = 0; r < CELL_DEPTH; r = r + 1) begin
                for (w = 0; w < 4; w = w + 1) begin
                    host_read(2'd2, 3'd0, r[23:0], w[3:0], got);
                    exp = g_memE2[r][w*32 +: 32];
                    if (got !== exp) begin
                        $display("FAIL [%0s]: MemE2[%0d] w%0d got=%08h exp=%08h", tag, r, w, got, exp);
                        err_cnt = err_cnt + 1;
                    end
                end
            end

            // Check all Mem E1 (Expression Count-Matrix) entries
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < EXPR_DEPTH; r = r + 1) begin
                    for (w = 0; w < 8; w = w + 1) begin
                        host_read(2'd1, b[2:0], r[23:0], w[3:0], got);
                        exp = g_memE1[b * EXPR_DEPTH + r][w*32 +: 32];
                        if (got !== exp) begin
                            $display("FAIL [%0s]: MemE1[b%0d][%0d] w%0d got=%08h exp=%08h", tag, b, r, w, got, exp);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end

            // Check all Mem C (UMI Dedup Table) entries
            for (b = 0; b < 8; b = b + 1) begin
                for (r = 0; r < UMI_DEPTH; r = r + 1) begin
                    for (w = 0; w < 8; w = w + 1) begin
                        host_read(2'd3, b[2:0], r[23:0], w[3:0], got);
                        exp = g_memC[b * UMI_DEPTH + r][w*32 +: 32];
                        if (got !== exp) begin
                            $display("FAIL [%0s]: MemC[b%0d][%0d] w%0d got=%08h exp=%08h", tag, b, r, w, got, exp);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
        end
    endtask

    // Simple deterministic PRNG
    reg [31:0] prng;
    function [31:0] next_rand;
        input [31:0] s;
        begin
            next_rand = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    // Non-low-complexity base barcodes & UMIs
    reg [63:0] base_bc, mut_bc;
    reg [23:0] base_umi;
    reg [31:0] base_kmer, kmer_pool [0:15];
    reg [63:0] wl_pool [0:15];
    reg [19:0] cid_pool [0:15];
    reg [10:0] pri_pool [0:15];
    reg [15:0] gid_pool [0:15];
    reg        mito_pool [0:15];

    integer t, idx, bp, n_r, pick_w, pick_g, err_pos, err_pos2, mode;
    reg [31:0] r1, r2, qm;
    reg [23:0] u_val;
    reg [31:0] km_val_v;
    reg [3:0]  ulq;
    reg [1:0]  pt;
    reg        aok, kv;
    reg [19:0] cid_t;
    reg [15:0] gid_t;
    reg [31:0] tv;
    reg [2:0]  eb_t;
    reg [EXPR_ADDR_W-1:0] ei_t;
    integer    col_cnt;

    initial begin
        err_cnt = 0;
        prng    = 32'hACE1_BEEF;

        do_reset();
        clear_all_tables();

        // =====================================================================
        // TEST 1: Empty batch (n_reads = 0)
        // =====================================================================
        run_batch(0);
        run_golden(0);
        verify_all("T1_EMPTY");

        // =====================================================================
        // TEST 2: Subsystem 1 QC Front-End Filtering
        // =====================================================================
        base_bc   = 64'hE4B1_9C27_D36A_48F1;
        base_umi  = 24'h9E3A4C;
        base_kmer = 32'hA5C3_6F19;
        put_wl_slot(3'd0, hash_wl_lo(base_bc[31:0]),  2'd0, base_bc, 20'd5, 11'd100, 1'b1);
        put_wl_slot(3'd4, hash_wl_hi(base_bc[63:32]), 2'd0, base_bc, 20'd5, 11'd100, 1'b1);
        put_gene_slot(2'd0, hash_kmer(base_kmer), 2'd0, base_kmer, 16'h0101, 14'd1, 1'b0, 1'b1);

        // Read 0: Clean passing read (2 low-Q bases <= 2)
        load_read_entry(0, base_bc, base_umi, base_kmer, 32'hFFFF_FFFC, 4'd1, 2'd2, 1'b1, 1'b1);
        // Read 1: 3 low-Q barcode bases (> 2) -> FAIL QC
        load_read_entry(1, base_bc, 24'h123456, base_kmer, 32'hFFFF_FFF8, 4'd0, 2'd3, 1'b1, 1'b1);
        // Read 2: umi_lowq = 2 (> 1) -> FAIL QC
        load_read_entry(2, base_bc, 24'h123457, base_kmer, 32'hFFFF_FFFF, 4'd2, 2'd3, 1'b1, 1'b1);
        // Read 3: poly_t = 1 (< 2) -> FAIL QC
        load_read_entry(3, base_bc, 24'h123458, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd1, 1'b1, 1'b1);
        // Read 4: adapter_ok = 0 -> FAIL QC
        load_read_entry(4, base_bc, 24'h123459, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b0, 1'b1);
        // Read 5: All-G homopolymer barcode -> FAIL QC + homopoly
        load_read_entry(5, 64'hAAAA_AAAA_AAAA_AAAA, 24'h12345A, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Read 6: Dinucleotide repeat barcode (01_10 repeated) -> FAIL QC + homopoly
        load_read_entry(6, 64'h6666_6666_6666_6666, 24'h12345B, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Read 7: All-T homopolymer UMI -> FAIL QC + homopoly
        load_read_entry(7, base_bc, 24'hFFFFFF, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);

        run_batch(8);
        run_golden(8);
        verify_all("T2_QC");

        // =====================================================================
        // TEST 3: Exhaustive 32-bp 1-bp Mismatch (1-bit & 2-bit), 2-bp Reject,
        //         Wildcard Q-Mask & Prior Tie-Breaking
        // =====================================================================
        clear_all_tables();
        base_bc   = 64'h1B2E_3C4D_5A6F_7892;
        base_kmer = 32'h55AA_33CC;
        put_wl_slot(3'd1, hash_wl_lo(base_bc[31:0]),  2'd2, base_bc, 20'd7, 11'd250, 1'b1);
        put_wl_slot(3'd6, hash_wl_hi(base_bc[63:32]), 2'd1, base_bc, 20'd7, 11'd250, 1'b1);
        put_gene_slot(2'd2, hash_kmer(base_kmer), 2'd3, base_kmer, 16'h0202, 14'd5, 1'b0, 1'b1);

        // 3A: All 32 base positions with 1-bit flip (0..31) AND 2-bit flip (32..63)
        for (bp = 0; bp < 32; bp = bp + 1) begin
            mut_bc = base_bc ^ (64'd1 << (2 * bp)); // 1-bit diff inside bp
            load_read_entry(bp, mut_bc, 24'h100000 + bp[23:0], base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
            mut_bc = base_bc ^ (64'd3 << (2 * bp)); // 2-bit diff inside SAME bp (still 1 bp!)
            load_read_entry(32 + bp, mut_bc, 24'h200000 + bp[23:0], base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        end
        // 3B: 2-bp mismatches (same chunk, same quad, cross quad) -> MUST REJECT
        // Same chunk (bp 0 & bp 1)
        load_read_entry(64, base_bc ^ 64'h0000_0000_0000_0005, 24'h300001, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Same quad, diff chunks (bp 0 & bp 4)
        load_read_entry(65, base_bc ^ 64'h0000_0000_0000_0101, 24'h300002, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Cross quad (bp 0 & bp 12)
        load_read_entry(66, base_bc ^ 64'h0000_0000_0100_0001, 24'h300003, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // 3C: Q-mask wildcarding: 2-bp diff (bp 0 & bp 1) with bp 0 masked -> 1-bp match!
        load_read_entry(67, base_bc ^ 64'h0000_0000_0000_0005, 24'h300004, base_kmer, 32'hFFFF_FFFE, 4'd0, 2'd3, 1'b1, 1'b1);
        // 2-bp diff (bp 0 & bp 1) with BOTH bp 0 & bp 1 masked -> EXACT match!
        load_read_entry(68, base_bc ^ 64'h0000_0000_0000_0005, 24'h300005, base_kmer, 32'hFFFF_FFFC, 4'd0, 2'd3, 1'b1, 1'b1);

        run_batch(69);
        run_golden(69);
        verify_all("T3A_32BP");
        // Verify exact counts explicitly: 64+1=65 1-bp hits, 1 exact hit, 3 unmatched!
        host_read(2'd0, 3'd0, 24'd0, 4'd2, tv);
        if (tv !== 32'd1) begin $display("FAIL T3A exact=%0d exp=1", tv); err_cnt = err_cnt + 1; end
        host_read(2'd0, 3'd0, 24'd0, 4'd3, tv);
        if (tv !== 32'd65) begin $display("FAIL T3A 1bp=%0d exp=65", tv); err_cnt = err_cnt + 1; end
        host_read(2'd0, 3'd0, 24'd0, 4'd4, tv);
        if (tv !== 32'd3) begin $display("FAIL T3A unm=%0d exp=3", tv); err_cnt = err_cnt + 1; end

        // 3D: Tie-breaking: exact beats higher-prior 1-bp; higher-prior 1-bp beats lower-prior 1-bp;
        //     equal-prior 1-bp picks lower bank/slot!
        clear_all_tables();
        base_bc   = 64'h89AB_CDEF_1357_2468;
        base_kmer = 32'h7711_99EE;
        put_gene_slot(2'd0, hash_kmer(base_kmer), 2'd0, base_kmer, 16'h0303, 14'd0, 1'b0, 1'b1);
        // Two 1-bp neighbors of base_bc (both share lo half, differ by 1 bp in hi half)
        put_wl_slot(3'd0, hash_wl_lo(base_bc[31:0]), 2'd0, base_bc ^ (64'd1 << 34), 20'd10, 11'd400, 1'b1);
        put_wl_slot(3'd0, hash_wl_lo(base_bc[31:0]), 2'd1, base_bc ^ (64'd1 << 36), 20'd11, 11'd900, 1'b1);
        // Exact match with LOW prior (10) in bank 3 slot 3 -> MUST beat prior=900 1-bp match!
        put_wl_slot(3'd3, hash_wl_lo(base_bc[31:0]), 2'd3, base_bc,                 20'd12, 11'd10,  1'b1);
        // Equal-prior competing 1-bp matches for another query (base_bc2):
        mut_bc = 64'h4567_89AB_CDEF_0123;
        put_wl_slot(3'd1, hash_wl_lo(mut_bc[31:0]), 2'd2, mut_bc ^ (64'd1 << 40), 20'd13, 11'd500, 1'b1);
        put_wl_slot(3'd2, hash_wl_lo(mut_bc[31:0]), 2'd0, mut_bc ^ (64'd1 << 42), 20'd14, 11'd500, 1'b1);

        // Read 0: base_bc -> must pick cell 12 (exact beats prior=900 1-bp!)
        load_read_entry(0, base_bc, 24'h400001, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Read 1: base_bc with bp 17 flipped -> matches cell 10 (exact!) — instead flip bp 19 so
        //         it's 1-bp from base_bc (cell 12, pri=10) AND 2-bp from cell 10/11 -> Wait:
        //         better test: put another bc3 with ONLY two 1-bp neighbors (pri 400 vs pri 900)
        // Read 1: mut_bc -> both cell 13 (bank 1, pri 500) and cell 14 (bank 2, pri 500) are 1-bp -> cell 13 wins!
        load_read_entry(1, mut_bc,  24'h400002, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
        // Read 2: base_bc with bp 17 & bp 18 flipped? Wait: if we query base_bc^(1<<34)^(1<<36),
        //         it's 1-bp from cell 10 (pri 400), 1-bp from cell 11 (pri 900), and 2-bp from cell 12!
        //         So cell 11 (pri 900) MUST win!
        load_read_entry(2, base_bc ^ (64'd1 << 34) ^ (64'd1 << 36), 24'h400003, base_kmer, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);

        run_batch(3);
        run_golden(3);
        verify_all("T3D_TIEBREAK");

        // =====================================================================
        // TEST 4 & 5 & 6: Back-to-Back UMI Forwarding, Eviction, Unmapped K-mer,
        //                 Back-to-Back Expr Forwarding & Mito Alert Rise/Fall/Rise
        // =====================================================================
        clear_all_tables();
        write_cfg(4'd2, 4'd1, 2'd2, 6'd8); // min_mito_umis = 8
        base_bc = 64'h3456_789A_BCDE_F123;
        put_wl_slot(3'd0, hash_wl_lo(base_bc[31:0]),  2'd0, base_bc, 20'd3, 11'd100, 1'b1);
        put_wl_slot(3'd4, hash_wl_hi(base_bc[63:32]), 2'd0, base_bc, 20'd3, 11'd100, 1'b1);
        // Gene 1: nuclear (is_mito = 0), Gene 2: mitochondrial (is_mito = 1)
        put_gene_slot(2'd1, hash_kmer(32'h1122_3344), 2'd1, 32'h1122_3344, 16'h0010, 14'd1, 1'b0, 1'b1);
        put_gene_slot(2'd3, hash_kmer(32'h9988_7766), 2'd2, 32'h9988_7766, 16'h0020, 14'd2, 1'b1, 1'b1);

        idx = 0;
        // 3 back-to-back identical (cell 3, gene 0x20 mito, umi 0x100001) -> 1 unique + 2 PCR dups!
        load_read_entry(idx, base_bc, 24'h100001, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        load_read_entry(idx, base_bc, 24'h100001, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        load_read_entry(idx, base_bc, 24'h100001, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        // 2nd unique mito UMI (back-to-back!) -> mito_umis = 2
        load_read_entry(idx, base_bc, 24'h100002, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        // Unmapped k-mer & kmer_valid=0 -> gene_unmapped_cnt = 2
        load_read_entry(idx, base_bc, 24'h100003, 32'hDEAD_BEEF, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        load_read_entry(idx, base_bc, 24'h100004, 32'h1122_3344, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b0); idx = idx + 1;
        // 6 back-to-back unique nuclear UMIs (gene 0x10) -> triggers UMI eviction (5th & 6th in 4-way set!)
        // and brings total_umis=8, mito_umis=2 -> 2*8=16 > 8 -> mito_alert RISES (mito_alert_cnt=1)!
        for (t = 0; t < 6; t = t + 1) begin
            load_read_entry(idx, base_bc, 24'h200010 + t[23:0], 32'h1122_3344, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
            idx = idx + 1;
        end
        run_batch(idx);
        run_golden(idx);
        verify_all("T456_MITO_RISE");
        host_read(2'd0, 3'd0, 24'd0, 4'd8, tv);
        if (tv !== 32'd1) begin $display("FAIL T456 mito_alert_cnt=%0d exp=1", tv); err_cnt = err_cnt + 1; end

        // Now add 8 more nuclear UMIs in a fresh batch (on clean dynamic tables -> 2 mito + 14 nuc = 16 total,
        // 2*8 = 16 NOT > 16 -> mito_alert rises at 8 and FALLS at 16!), then 1 more mito -> RISES again!
        clear_dynamic_tables();
        idx = 0;
        load_read_entry(idx, base_bc, 24'h300001, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        load_read_entry(idx, base_bc, 24'h300002, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        for (t = 0; t < 14; t = t + 1) begin
            load_read_entry(idx, base_bc, 24'h400010 + t[23:0], 32'h1122_3344, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
            idx = idx + 1;
        end
        run_batch(idx);
        run_golden(idx);
        verify_all("T6_MITO_FALL");
        host_read(2'd0, 3'd0, 24'd0, 4'd8, tv);
        if (tv !== 32'd0) begin $display("FAIL T6_FALL mito_alert_cnt=%0d exp=0", tv); err_cnt = err_cnt + 1; end

        // Add 1 more mito read (17 total, 3 mito -> 24 > 17 -> RISES again!)
        clear_dynamic_tables();
        load_read_entry(idx, base_bc, 24'h300003, 32'h9988_7766, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1); idx = idx + 1;
        run_batch(idx);
        run_golden(idx);
        verify_all("T6_MITO_RERISE");
        host_read(2'd0, 3'd0, 24'd0, 4'd8, tv);
        if (tv !== 32'd1) begin $display("FAIL T6_RERISE mito_alert_cnt=%0d exp=1", tv); err_cnt = err_cnt + 1; end

        // Test Mem E1 4-way set eviction: find 5 genes hashing to the SAME (expr_bank, expr_idx) for cell 3
        clear_all_tables();
        put_wl_slot(3'd0, hash_wl_lo(base_bc[31:0]), 2'd0, base_bc, 20'd3, 11'd100, 1'b1);
        eb_t = hash_expr_raw(20'd3, 16'h0001) & 32'h7;
        ei_t = (hash_expr_raw(20'd3, 16'h0001) >> 3) & ((1 << EXPR_ADDR_W) - 1);
        col_cnt = 0;
        for (t = 1; (t < 2000) && (col_cnt < 5); t = t + 1) begin
            if (((hash_expr_raw(20'd3, t[15:0]) & 32'h7) == eb_t) &&
                (((hash_expr_raw(20'd3, t[15:0]) >> 3) & ((1 << EXPR_ADDR_W) - 1)) == ei_t)) begin
                km_val_v = 32'h5100_0000 | t[15:0];
                put_gene_slot(col_cnt[1:0], hash_kmer(km_val_v), col_cnt[1:0], km_val_v, t[15:0], 14'd0, 1'b0, 1'b1);
                load_read_entry(col_cnt, base_bc, 24'h500001 + col_cnt[23:0], km_val_v, 32'hFFFF_FFFF, 4'd0, 2'd3, 1'b1, 1'b1);
                col_cnt = col_cnt + 1;
            end
        end
        run_batch(col_cnt);
        run_golden(col_cnt);
        verify_all("T6_EXPR_EVICT");
        host_read(2'd0, 3'd0, 24'd0, 4'd9, tv);
        if (tv !== 32'd1) begin $display("FAIL T6_EXPR_EVICT cnt=%0d exp=1", tv); err_cnt = err_cnt + 1; end

        // =====================================================================
        // TEST 7: 24 Randomized End-to-End Sequencing Stream Trials
        // =====================================================================
        for (t = 0; t < 24; t = t + 1) begin
            clear_all_tables();
            prng = next_rand(prng);
            write_cfg(4'd2, 4'd1, 2'd2, 6'd4 + prng[2:0]);

            // Populate 12 random whitelist barcodes across both halves
            for (idx = 0; idx < 12; idx = idx + 1) begin
                prng = next_rand(prng); r1 = prng;
                prng = next_rand(prng); r2 = prng;
                wl_pool[idx]  = {r2, r1} | 64'h0000_0000_0000_001B; // avoid homopolymer
                cid_pool[idx] = idx[19:0] + 20'd1;
                pri_pool[idx] = r1[10:0] | 11'd1;
                put_wl_slot(idx[1:0],           hash_wl_lo(wl_pool[idx][31:0]),  idx[3:2], wl_pool[idx], cid_pool[idx], pri_pool[idx], 1'b1);
                put_wl_slot(3'd4 + idx[1:0],    hash_wl_hi(wl_pool[idx][63:32]), idx[3:2], wl_pool[idx], cid_pool[idx], pri_pool[idx], 1'b1);
            end

            // Populate 12 random transcriptome 16-mers (mix of nuclear & mito)
            for (idx = 0; idx < 12; idx = idx + 1) begin
                prng = next_rand(prng);
                kmer_pool[idx] = prng ^ (idx * 32'h0101_0101);
                gid_pool[idx]  = 16'h1000 + idx[15:0];
                mito_pool[idx] = (idx < 4) ? 1'b1 : 1'b0;
                put_gene_slot(idx[1:0], hash_kmer(kmer_pool[idx]), idx[3:2],
                              kmer_pool[idx], gid_pool[idx], idx[13:0], mito_pool[idx], 1'b1);
            end

            prng = next_rand(prng);
            n_r = 32 + (prng[4:0]); // 32..63 reads per trial

            for (idx = 0; idx < n_r; idx = idx + 1) begin
                prng = next_rand(prng);
                pick_w = prng[3:0] % 12;
                prng = next_rand(prng);
                pick_g = prng[3:0] % 12;
                prng = next_rand(prng);
                mode = prng[3:0];

                mut_bc   = wl_pool[pick_w];
                km_val_v = kmer_pool[pick_g];
                qm       = 32'hFFFF_FFFF;
                ulq      = 4'd0;
                pt       = 2'd3;
                aok      = 1'b1;
                kv       = 1'b1;

                // Small UMI pool so PCR duplicates & back-to-back hazards happen frequently!
                prng = next_rand(prng);
                u_val = (24'hA50000 | {20'd0, prng[3:0]});

                if (mode == 0) begin
                    // 1-bp error (1-bit or 2-bit)
                    err_pos = prng[9:5];
                    mut_bc  = mut_bc ^ (((prng[10] ? 64'd3 : 64'd1)) << (2 * err_pos));
                end else if (mode == 1) begin
                    // 2-bp error (unmatched unless masked)
                    err_pos  = prng[9:5];
                    err_pos2 = (err_pos + 1 + prng[13:11]) & 5'h1F;
                    mut_bc   = mut_bc ^ (64'd1 << (2 * err_pos)) ^ (64'd2 << (2 * err_pos2));
                    if (prng[14]) qm[err_pos] = 1'b0; // mask one -> rescued as 1-bp!
                end else if (mode == 2) begin
                    // Repeat exact previous read for back-to-back hazard stress!
                    if (idx > 0) begin
                        mut_bc   = g_memA[idx-1][63:0];
                        u_val    = g_memA[idx-1][87:64];
                        km_val_v = g_memA[idx-1][119:88];
                        qm       = g_memA[idx-1][151:120];
                        ulq      = g_memA[idx-1][155:152];
                        pt       = g_memA[idx-1][157:156];
                        aok      = g_memA[idx-1][158];
                        kv       = g_memA[idx-1][159];
                    end
                end else if (mode == 3) begin
                    // Same cell & gene as previous read, NEW UMI (back-to-back Expr & Cell QC hazard!)
                    if (idx > 0) begin
                        mut_bc   = g_memA[idx-1][63:0];
                        km_val_v = g_memA[idx-1][119:88];
                        u_val    = 24'hC30000 | idx[15:0];
                    end
                end else if (mode == 4) begin
                    // QC failure variant
                    case (prng[12:11])
                        2'd0: qm    = 32'hFFFF_FF00; // 8 low-Q bases
                        2'd1: ulq   = 4'd3;
                        2'd2: pt    = 2'd0;
                        2'd3: u_val = 24'h555555;    // UMI homopolymer
                    endcase
                end else if (mode == 5) begin
                    // Unmapped k-mer
                    km_val_v = 32'hBAD0_0000 ^ prng;
                end

                load_read_entry(idx, mut_bc, u_val, km_val_v, qm, ulq, pt, aok, kv);
            end

            run_batch(n_r);
            run_golden(n_r);
            verify_all("T7_RAND");
        end

        if (err_cnt == 0) begin
            $display("PASS (all directed + 24 randomized scRNA-seq end-to-end trials matched golden)");
        end else begin
            $display("FAIL (%0d errors)", err_cnt);
        end
        $finish;
    end
endmodule
