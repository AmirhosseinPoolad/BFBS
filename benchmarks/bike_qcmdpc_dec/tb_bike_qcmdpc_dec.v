// Self-checking testbench for bike_qcmdpc_dec (R=1021, DV=15, PAR=64)
// Independent golden F_2[X]/(X^1021 - 1) QC-MDPC encoder & BGF decoder reference.

`timescale 1ns/1ps

module tb_bike_qcmdpc_dec;
    localparam R   = 1021;
    localparam DV  = 15;
    localparam PAR = 64;

    reg         clk;
    reg         rst_n;
    reg         key_we;
    reg         key_poly;
    reg  [3:0]  key_idx;
    reg  [9:0]  key_val;
    reg         syn_we;
    reg  [4:0]  syn_word;
    reg  [31:0] syn_wdata;
    reg         e_we;
    reg  [3:0]  cfg_tau;
    reg  [3:0]  cfg_delta;
    reg  [3:0]  cfg_mask_thresh;
    reg  [3:0]  cfg_a;
    reg  [3:0]  cfg_b;
    reg  [3:0]  cfg_max_iters;
    reg         cfg_bgf_en;
    reg         op_mode;
    reg         start;
    wire        busy;
    wire        done;
    wire        decode_ok;
    wire [3:0]  iters_used;
    wire [10:0] final_syn_wt;
    reg         e_poly;
    reg  [4:0]  e_word;
    reg         syn_rdata_sel;
    wire [31:0] e_rdata;

    bike_qcmdpc_dec #(
        .R(R),
        .DV(DV),
        .PAR(PAR)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .key_we          (key_we),
        .key_poly        (key_poly),
        .key_idx         (key_idx),
        .key_val         (key_val),
        .syn_we          (syn_we),
        .syn_word        (syn_word),
        .syn_wdata       (syn_wdata),
        .e_we            (e_we),
        .cfg_tau         (cfg_tau),
        .cfg_delta       (cfg_delta),
        .cfg_mask_thresh (cfg_mask_thresh),
        .cfg_a           (cfg_a),
        .cfg_b           (cfg_b),
        .cfg_max_iters   (cfg_max_iters),
        .cfg_bgf_en      (cfg_bgf_en),
        .op_mode         (op_mode),
        .start           (start),
        .busy            (busy),
        .done            (done),
        .decode_ok       (decode_ok),
        .iters_used      (iters_used),
        .final_syn_wt    (final_syn_wt),
        .e_poly          (e_poly),
        .e_word          (e_word),
        .syn_rdata_sel   (syn_rdata_sel),
        .e_rdata         (e_rdata)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden state & test vectors
    reg [31:0] rng_state;
    reg [9:0]  h0_g [0:DV-1];
    reg [9:0]  h1_g [0:DV-1];
    reg [R-1:0] e0_true, e1_true;
    reg [R-1:0] s_gold;
    reg [R-1:0] s_hw;
    reg [R-1:0] e0_hw, e1_hw;

    // Golden BGF decoder model state
    reg [R-1:0] g_s, g_e0, g_e1, g_blk0, g_blk1, g_gry0, g_gry1;
    integer g_iters, g_final_wt, g_blk_flips, g_gry_flips;
    reg     g_ok;

    integer err_count;

    // Deterministic xorshift32 PRNG
    task next_rng;
        output [31:0] val;
        reg [31:0] x;
        begin
            x = rng_state;
            x = x ^ (x << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            rng_state = x;
            val = x;
        end
    endtask

    // Generate unique sparse indices in 0..R-1 for H0 and H1
    task gen_key;
        integer i, j, cand;
        reg [31:0] rv;
        reg dup;
        begin
            for (i = 0; i < DV; i = i + 1) begin
                dup = 1'b1;
                while (dup) begin
                    next_rng(rv);
                    cand = rv % R;
                    dup = 1'b0;
                    for (j = 0; j < i; j = j + 1)
                        if (h0_g[j] == cand[9:0]) dup = 1'b1;
                end
                h0_g[i] = cand[9:0];
            end
            for (i = 0; i < DV; i = i + 1) begin
                dup = 1'b1;
                while (dup) begin
                    next_rng(rv);
                    cand = rv % R;
                    dup = 1'b0;
                    for (j = 0; j < i; j = j + 1)
                        if (h1_g[j] == cand[9:0]) dup = 1'b1;
                end
                h1_g[i] = cand[9:0];
            end
        end
    endtask

    // Generate sparse error vectors with w0 errors in e0 and w1 errors in e1
    task gen_errors;
        input integer w0;
        input integer w1;
        integer cnt, cand;
        reg [31:0] rv;
        begin
            e0_true = {R{1'b0}};
            e1_true = {R{1'b0}};
            cnt = 0;
            while (cnt < w0) begin
                next_rng(rv);
                cand = rv % R;
                if (!e0_true[cand]) begin
                    e0_true[cand] = 1'b1;
                    cnt = cnt + 1;
                end
            end
            cnt = 0;
            while (cnt < w1) begin
                next_rng(rv);
                cand = rv % R;
                if (!e1_true[cand]) begin
                    e1_true[cand] = 1'b1;
                    cnt = cnt + 1;
                end
            end
        end
    endtask

    // Independent golden cyclic polynomial syndrome encoder:
    // s(X) = H0(X)*e0(X) + H1(X)*e1(X) mod (X^R - 1)
    task golden_encode_syn;
        input  [R-1:0] e0_in;
        input  [R-1:0] e1_in;
        output [R-1:0] s_out;
        integer j, k, pos;
        begin
            s_out = {R{1'b0}};
            for (j = 0; j < R; j = j + 1) begin
                if (e0_in[j]) begin
                    for (k = 0; k < DV; k = k + 1) begin
                        pos = j + h0_g[k];
                        if (pos >= R) pos = pos - R;
                        s_out[pos] = s_out[pos] ^ 1'b1;
                    end
                end
                if (e1_in[j]) begin
                    for (k = 0; k < DV; k = k + 1) begin
                        pos = j + h1_g[k];
                        if (pos >= R) pos = pos - R;
                        s_out[pos] = s_out[pos] ^ 1'b1;
                    end
                end
            end
        end
    endtask

    function integer popcnt_R;
        input [R-1:0] v;
        integer i, acc;
        begin
            acc = 0;
            for (i = 0; i < R; i = i + 1)
                acc = acc + v[i];
            popcnt_R = acc;
        end
    endfunction

    // Independent golden BGF decoder model (chunk-incremental mod-R arithmetic)
    task golden_bgf_decode;
        input [R-1:0] s_init;
        input integer p_tau;
        input integer p_delta;
        input integer p_mt;
        input integer p_a;
        input integer p_b;
        input integer p_max_iters;
        input         p_bgf_en;
        integer it, ph, poly, ch, b_i, j, k, pos, upc, ws, T, Tg, lin;
        reg [PAR-1:0] fmask;
        reg flip_bit, is_b, is_g;
        reg done_flag;
        begin
            g_s         = s_init;
            g_e0        = {R{1'b0}};
            g_e1        = {R{1'b0}};
            g_blk0      = {R{1'b0}};
            g_blk1      = {R{1'b0}};
            g_gry0      = {R{1'b0}};
            g_gry1      = {R{1'b0}};
            g_blk_flips = 0;
            g_gry_flips = 0;
            g_iters     = 0;
            g_ok        = 1'b0;
            done_flag   = 1'b0;

            ws = popcnt_R(g_s);
            if (ws == 0) begin
                g_ok       = 1'b1;
                g_final_wt = 0;
                done_flag  = 1'b1;
            end

            for (it = 1; it <= p_max_iters; it = it + 1) begin
                if (!done_flag) begin
                    g_iters = it;
                    ws  = popcnt_R(g_s);
                    lin = ((p_a * ws) >> 8) + p_b;
                    if (lin > 15) lin = 15;
                    T  = (lin < p_tau) ? p_tau : lin;
                    Tg = (T > p_delta) ? (T - p_delta) : 0;

                    for (ph = 0; ph < 3; ph = ph + 1) begin
                        if (!done_flag && (ph == 0 || (it == 1 && p_bgf_en))) begin
                            for (poly = 0; poly < 2; poly = poly + 1) begin
                                for (ch = 0; ch < 16; ch = ch + 1) begin
                                    fmask = {PAR{1'b0}};
                                    for (b_i = 0; b_i < PAR; b_i = b_i + 1) begin
                                        j = ch * PAR + b_i;
                                        if (j < R) begin
                                            upc = 0;
                                            for (k = 0; k < DV; k = k + 1) begin
                                                pos = j + (poly ? h1_g[k] : h0_g[k]);
                                                if (pos >= R) pos = pos - R;
                                                upc = upc + g_s[pos];
                                            end
                                            if (ph == 0) begin
                                                is_b = (upc >= T);
                                                is_g = (upc >= Tg) && (upc < T);
                                                flip_bit = is_b;
                                                if (!poly) begin
                                                    g_blk0[j] = is_b;
                                                    g_gry0[j] = is_g;
                                                end else begin
                                                    g_blk1[j] = is_b;
                                                    g_gry1[j] = is_g;
                                                end
                                            end else if (ph == 1) begin
                                                flip_bit = (poly ? g_blk1[j] : g_blk0[j]) && (upc >= p_mt);
                                                if (flip_bit) g_blk_flips = g_blk_flips + 1;
                                            end else begin
                                                flip_bit = (poly ? g_gry1[j] : g_gry0[j]) && (upc >= p_mt);
                                                if (flip_bit) g_gry_flips = g_gry_flips + 1;
                                            end
                                            if (flip_bit) begin
                                                fmask[b_i] = 1'b1;
                                                if (!poly) g_e0[j] = g_e0[j] ^ 1'b1;
                                                else       g_e1[j] = g_e1[j] ^ 1'b1;
                                            end
                                        end
                                    end
                                    // Incremental syndrome update for chunk
                                    for (b_i = 0; b_i < PAR; b_i = b_i + 1) begin
                                        if (fmask[b_i]) begin
                                            j = ch * PAR + b_i;
                                            for (k = 0; k < DV; k = k + 1) begin
                                                pos = j + (poly ? h1_g[k] : h0_g[k]);
                                                if (pos >= R) pos = pos - R;
                                                g_s[pos] = g_s[pos] ^ 1'b1;
                                            end
                                        end
                                    end
                                end
                            end
                            ws = popcnt_R(g_s);
                            if (ws == 0) begin
                                g_ok       = 1'b1;
                                g_final_wt = 0;
                                done_flag  = 1'b1;
                            end
                        end
                    end
                end
            end
            if (!done_flag) begin
                g_final_wt = popcnt_R(g_s);
                g_ok       = (g_final_wt == 0);
            end
        end
    endtask

    // DUT Host Interface Tasks
    task load_key_to_dut;
        integer k;
        begin
            for (k = 0; k < DV; k = k + 1) begin
                @(negedge clk);
                key_we   = 1'b1;
                key_poly = 1'b0;
                key_idx  = k[3:0];
                key_val  = h0_g[k];
                @(posedge clk);
            end
            for (k = 0; k < DV; k = k + 1) begin
                @(negedge clk);
                key_we   = 1'b1;
                key_poly = 1'b1;
                key_idx  = k[3:0];
                key_val  = h1_g[k];
                @(posedge clk);
            end
            @(negedge clk);
            key_we = 1'b0;
        end
    endtask

    task load_syn_to_dut;
        input [R-1:0] syn_vec;
        integer w;
        begin
            for (w = 0; w < 31; w = w + 1) begin
                @(negedge clk);
                syn_we    = 1'b1;
                syn_word  = w[4:0];
                syn_wdata = syn_vec[w*32 +: 32];
                @(posedge clk);
            end
            @(negedge clk);
            syn_we    = 1'b1;
            syn_word  = 5'd31;
            syn_wdata = {3'b000, syn_vec[R-1 : 31*32]};
            @(posedge clk);
            @(negedge clk);
            syn_we = 1'b0;
        end
    endtask

    task load_err_to_dut;
        input [R-1:0] e0_vec;
        input [R-1:0] e1_vec;
        integer w;
        begin
            for (w = 0; w < 31; w = w + 1) begin
                @(negedge clk);
                e_we      = 1'b1;
                e_poly    = 1'b0;
                e_word    = w[4:0];
                syn_wdata = e0_vec[w*32 +: 32];
                @(posedge clk);
            end
            @(negedge clk);
            e_we      = 1'b1;
            e_poly    = 1'b0;
            e_word    = 5'd31;
            syn_wdata = {3'b000, e0_vec[R-1 : 31*32]};
            @(posedge clk);

            for (w = 0; w < 31; w = w + 1) begin
                @(negedge clk);
                e_we      = 1'b1;
                e_poly    = 1'b1;
                e_word    = w[4:0];
                syn_wdata = e1_vec[w*32 +: 32];
                @(posedge clk);
            end
            @(negedge clk);
            e_we      = 1'b1;
            e_poly    = 1'b1;
            e_word    = 5'd31;
            syn_wdata = {3'b000, e1_vec[R-1 : 31*32]};
            @(posedge clk);
            @(negedge clk);
            e_we = 1'b0;
        end
    endtask

    task run_dut;
        input mode;
        integer cyc;
        begin
            @(negedge clk);
            op_mode = mode;
            start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start   = 1'b0;

            cyc = 0;
            while (!done && cyc < 50000) begin
                @(posedge clk);
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: DUT timed out after %0d cycles!", cyc);
                err_count = err_count + 1;
            end
        end
    endtask

    task read_err_from_dut;
        output [R-1:0] r_e0;
        output [R-1:0] r_e1;
        integer w;
        begin
            syn_rdata_sel = 1'b0;
            for (w = 0; w < 31; w = w + 1) begin
                e_poly = 1'b0;
                e_word = w[4:0];
                #1;
                r_e0[w*32 +: 32] = e_rdata;
            end
            e_poly = 1'b0;
            e_word = 5'd31;
            #1;
            r_e0[R-1 : 31*32] = e_rdata[28:0];

            for (w = 0; w < 31; w = w + 1) begin
                e_poly = 1'b1;
                e_word = w[4:0];
                #1;
                r_e1[w*32 +: 32] = e_rdata;
            end
            e_poly = 1'b1;
            e_word = 5'd31;
            #1;
            r_e1[R-1 : 31*32] = e_rdata[28:0];
        end
    endtask

    task read_syn_from_dut;
        output [R-1:0] r_s;
        integer w;
        begin
            syn_rdata_sel = 1'b1;
            for (w = 0; w < 31; w = w + 1) begin
                e_word = w[4:0];
                #1;
                r_s[w*32 +: 32] = e_rdata;
            end
            e_word = 5'd31;
            #1;
            r_s[R-1 : 31*32] = e_rdata[28:0];
            syn_rdata_sel = 1'b0;
        end
    endtask

    integer sw_gold;

    initial begin
        err_count       = 0;
        rst_n           = 1'b0;
        key_we          = 1'b0;
        key_poly        = 1'b0;
        key_idx         = 4'd0;
        key_val         = 10'd0;
        syn_we          = 1'b0;
        syn_word        = 5'd0;
        syn_wdata       = 32'd0;
        e_we            = 1'b0;
        cfg_tau         = 4'd8;
        cfg_delta       = 4'd2;
        cfg_mask_thresh = 4'd8;
        cfg_a           = 4'd4;
        cfg_b           = 4'd6;
        cfg_max_iters   = 4'd5;
        cfg_bgf_en      = 1'b1;
        op_mode         = 1'b0;
        start           = 1'b0;
        e_poly          = 1'b0;
        e_word          = 5'd0;
        syn_rdata_sel   = 1'b0;

        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 0 & Test 1: Hardware OP_ENCODE_SYN + BGF Decode at t = 32 (16+16)
        // ---------------------------------------------------------------------
        rng_state = 32'h13579BDF;
        gen_key();
        gen_errors(16, 16);
        golden_encode_syn(e0_true, e1_true, s_gold);
        sw_gold = popcnt_R(s_gold);

        load_key_to_dut();
        load_err_to_dut(e0_true, e1_true);
        run_dut(1'b1); // OP_ENCODE_SYN
        read_syn_from_dut(s_hw);

        if (s_hw !== s_gold || final_syn_wt !== sw_gold[10:0]) begin
            $display("FAIL [Test 0 OP_ENCODE_SYN]: syn mismatch (hw_wt=%0d gold_wt=%0d)",
                     final_syn_wt, sw_gold);
            err_count = err_count + 1;
        end else begin
            $display("INFO [Test 0 OP_ENCODE_SYN]: PASS exact 1021-bit cyclic syndrome (wt=%0d)", sw_gold);
        end

        // Now run BGF decoder on the same syndrome (t = 32)
        golden_bgf_decode(s_gold, 8, 2, 8, 4, 6, 5, 1'b1);
        load_syn_to_dut(s_gold);
        run_dut(1'b0); // OP_DECODE
        read_err_from_dut(e0_hw, e1_hw);

        if (!decode_ok || final_syn_wt !== 11'd0 || e0_hw !== e0_true || e1_hw !== e1_true ||
            iters_used !== g_iters[3:0]) begin
            $display("FAIL [Test 1 t=32]: ok=%0b wt=%0d iters=%0d (gold_ok=%0b gold_it=%0d) e0_eq=%0b e1_eq=%0b",
                     decode_ok, final_syn_wt, iters_used, g_ok, g_iters, (e0_hw === e0_true), (e1_hw === e1_true));
            err_count = err_count + 1;
        end else begin
            $display("INFO [Test 1 t=32]: PASS 2042/2042 bit-exact recovery in %0d iters (blk_flips=%0d gry_flips=%0d)",
                     iters_used, g_blk_flips, g_gry_flips);
        end

        // ---------------------------------------------------------------------
        // Test 2: Higher error weight t = 44 (22+22) exercising Black + Gray flips
        // ---------------------------------------------------------------------
        rng_state = 32'h66666666;
        cfg_b     = 4'd5;
        gen_key();
        gen_errors(22, 22);
        golden_encode_syn(e0_true, e1_true, s_gold);
        golden_bgf_decode(s_gold, 8, 2, 8, 4, 5, 5, 1'b1);

        if (!g_ok || g_blk_flips == 0 || g_gry_flips == 0) begin
            $display("FAIL [Test 2 setup]: golden did not converge with Black+Gray flips (ok=%0b blk=%0d gry=%0d)",
                     g_ok, g_blk_flips, g_gry_flips);
            err_count = err_count + 1;
        end

        load_key_to_dut();
        load_syn_to_dut(s_gold);
        run_dut(1'b0);
        read_err_from_dut(e0_hw, e1_hw);

        if (!decode_ok || final_syn_wt !== 11'd0 || iters_used > 4'd5 ||
            iters_used !== g_iters[3:0] || e0_hw !== e0_true || e1_hw !== e1_true) begin
            $display("FAIL [Test 2 t=44]: ok=%0b wt=%0d iters=%0d (gold_it=%0d) e0_eq=%0b e1_eq=%0b",
                     decode_ok, final_syn_wt, iters_used, g_iters, (e0_hw === e0_true), (e1_hw === e1_true));
            err_count = err_count + 1;
        end else begin
            $display("INFO [Test 2 t=44]: PASS 2042/2042 bit-exact recovery in %0d iters (blk_flips=%0d gry_flips=%0d)",
                     iters_used, g_blk_flips, g_gry_flips);
        end

        // ---------------------------------------------------------------------
        // Test 3: Zero-error fast path (s == 0 -> decode_ok=1, iters=0, e==0)
        // ---------------------------------------------------------------------
        load_syn_to_dut({R{1'b0}});
        run_dut(1'b0);
        read_err_from_dut(e0_hw, e1_hw);

        if (!decode_ok || final_syn_wt !== 11'd0 || iters_used !== 4'd0 ||
            e0_hw !== {R{1'b0}} || e1_hw !== {R{1'b0}}) begin
            $display("FAIL [Test 3 t=0]: ok=%0b wt=%0d iters=%0d", decode_ok, final_syn_wt, iters_used);
            err_count = err_count + 1;
        end else begin
            $display("INFO [Test 3 t=0]: PASS immediate zero-error decode (iters=0, e=0)");
        end

        // ---------------------------------------------------------------------
        // Test 4: Over-capacity error test (t = 180 -> clean decode_ok=0 at max_iters)
        // ---------------------------------------------------------------------
        rng_state = 32'hCAFEBABE;
        cfg_b     = 4'd6;
        gen_errors(90, 90);
        golden_encode_syn(e0_true, e1_true, s_gold);
        golden_bgf_decode(s_gold, 8, 2, 8, 4, 6, 5, 1'b1);

        load_syn_to_dut(s_gold);
        run_dut(1'b0);
        read_err_from_dut(e0_hw, e1_hw);

        if (decode_ok !== 1'b0 || iters_used !== cfg_max_iters ||
            final_syn_wt !== g_final_wt[10:0] || final_syn_wt == 11'd0 ||
            e0_hw !== g_e0 || e1_hw !== g_e1) begin
            $display("FAIL [Test 4 t=180]: ok=%0b iters=%0d wt=%0d (gold_wt=%0d) e_match=%0b",
                     decode_ok, iters_used, final_syn_wt, g_final_wt, (e0_hw === g_e0 && e1_hw === g_e1));
            err_count = err_count + 1;
        end else begin
            $display("INFO [Test 4 t=180]: PASS clean termination at max_iters=%0d (final_syn_wt=%0d)",
                     iters_used, final_syn_wt);
        end

        if (err_count == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_count);

        $finish;
    end
endmodule
