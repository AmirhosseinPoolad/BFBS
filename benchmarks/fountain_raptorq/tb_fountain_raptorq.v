`timescale 1ns/1ps

module tb_fountain_raptorq;
    localparam K          = 64;
    localparam M_MAX      = 96;
    localparam SYM_BYTES  = 32;
    localparam MAX_INACT  = 32;
    localparam DENSE_ROWS = 48;
    localparam SYM_BITS   = SYM_BYTES * 8;
    localparam COEF_BITS  = K * 8;

    reg         clk;
    reg         rst_n;
    reg         op_mode;
    reg         start;
    reg         host_we;
    reg         host_re;
    reg  [1:0]  host_target;
    reg  [6:0]  host_idx;
    reg  [2:0]  host_beat;
    reg  [63:0] host_wdata;
    wire        host_rvalid;
    wire [63:0] host_rdata;
    wire        busy;
    wire        done;
    wire        decode_ok;
    wire [6:0]  peeled_cnt;
    wire [6:0]  inact_cnt;

    fountain_raptorq #(
        .K         (K),
        .M_MAX     (M_MAX),
        .SYM_BYTES (SYM_BYTES),
        .MAX_INACT (MAX_INACT),
        .DENSE_ROWS(DENSE_ROWS)
    ) dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .op_mode    (op_mode),
        .start      (start),
        .host_we    (host_we),
        .host_re    (host_re),
        .host_target(host_target),
        .host_idx   (host_idx),
        .host_beat  (host_beat),
        .host_wdata (host_wdata),
        .host_rvalid(host_rvalid),
        .host_rdata (host_rdata),
        .busy       (busy),
        .done       (done),
        .decode_ok  (decode_ok),
        .peeled_cnt (peeled_cnt),
        .inact_cnt  (inact_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent Golden GF(2^8) Reference (Russian-peasant shift/XOR mod 0x1D)
    // -------------------------------------------------------------------------
    function [7:0] gold_gf_mul;
        input [7:0] a_in;
        input [7:0] b_in;
        reg   [7:0] a;
        reg   [7:0] b;
        reg   [7:0] p;
        integer     k;
        begin
            a = a_in;
            b = b_in;
            p = 8'd0;
            for (k = 0; k < 8; k = k + 1) begin
                if (b[0])
                    p = p ^ a;
                if (a[7])
                    a = {a[6:0], 1'b0} ^ 8'h1D;
                else
                    a = {a[6:0], 1'b0};
                b = {1'b0, b[7:1]};
            end
            gold_gf_mul = p;
        end
    endfunction

    // Storage for test vectors and captured encoded packets
    reg [SYM_BITS-1:0]  orig_src    [0:K-1];
    reg [SYM_BITS-1:0]  pkt_sym     [0:M_MAX-1];
    reg [COEF_BITS-1:0] pkt_coef    [0:M_MAX-1];

    reg [SYM_BITS-1:0]  tmp_sym;
    reg [COEF_BITS-1:0] tmp_coef;
    reg [SYM_BITS-1:0]  gold_sym;
    reg [SYM_BITS-1:0]  read_sym;
    reg [63:0]          prng64;

    integer errors;
    integer i, j, b, eq_cnt, deg_chk;

    // -------------------------------------------------------------------------
    // Host Bus Helper Tasks
    // -------------------------------------------------------------------------
    task host_write_cfg;
        input [6:0]  k_val;
        input [6:0]  m_val;
        input [15:0] esi_val;
        begin
            @(negedge clk);
            host_we     = 1'b1;
            host_target = 2'd3;
            host_idx    = 7'd0;
            host_beat   = 3'd0;
            host_wdata  = {32'd0, esi_val, 1'b0, m_val, 1'b0, k_val};
            @(posedge clk);
            @(negedge clk);
            host_we     = 1'b0;
        end
    endtask

    task host_write_sym;
        input [1:0]          tgt; // 0=src_mem, 1=eq_sym_mem
        input [6:0]          idx;
        input [SYM_BITS-1:0] data;
        integer bt;
        begin
            for (bt = 0; bt < 4; bt = bt + 1) begin
                @(negedge clk);
                host_we     = 1'b1;
                host_target = tgt;
                host_idx    = idx;
                host_beat   = bt[2:0];
                host_wdata  = data[bt*64 +: 64];
                @(posedge clk);
            end
            @(negedge clk);
            host_we = 1'b0;
        end
    endtask

    task host_write_coef;
        input [6:0]           idx;
        input [COEF_BITS-1:0] data;
        integer bt;
        begin
            for (bt = 0; bt < 8; bt = bt + 1) begin
                @(negedge clk);
                host_we     = 1'b1;
                host_target = 2'd2;
                host_idx    = idx;
                host_beat   = bt[2:0];
                host_wdata  = data[bt*64 +: 64];
                @(posedge clk);
            end
            @(negedge clk);
            host_we = 1'b0;
        end
    endtask

    task host_read_sym;
        input  [1:0]          tgt; // 0=src_mem, 1=enc_sym
        input  [6:0]          idx;
        output [SYM_BITS-1:0] data;
        integer bt;
        begin
            data = {SYM_BITS{1'b0}};
            for (bt = 0; bt < 4; bt = bt + 1) begin
                @(negedge clk);
                host_re     = 1'b1;
                host_target = tgt;
                host_idx    = idx;
                host_beat   = bt[2:0];
                @(posedge clk);
                @(negedge clk);
                host_re     = 1'b0;
                while (!host_rvalid) @(posedge clk);
                data[bt*64 +: 64] = host_rdata;
            end
        end
    endtask

    task host_read_coef;
        output [COEF_BITS-1:0] data;
        integer bt;
        begin
            data = {COEF_BITS{1'b0}};
            for (bt = 0; bt < 8; bt = bt + 1) begin
                @(negedge clk);
                host_re     = 1'b1;
                host_target = 2'd2;
                host_idx    = 7'd0;
                host_beat   = bt[2:0];
                @(posedge clk);
                @(negedge clk);
                host_re     = 1'b0;
                while (!host_rvalid) @(posedge clk);
                data[bt*64 +: 64] = host_rdata;
            end
        end
    endtask

    task run_op;
        input mode; // 0=ENCODE, 1=DECODE
        integer timeout_cnt;
        begin
            @(negedge clk);
            op_mode = mode;
            start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start   = 1'b0;
            timeout_cnt = 0;
            while (!done) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
                if (timeout_cnt > 200000) begin
                    $display("FAIL: timeout waiting for done (mode=%0d)", mode);
                    $finish;
                end
            end
            @(negedge clk);
        end
    endtask

    // Compute independent golden linear combination: sum_c coef[c] * orig_src[c]
    task compute_golden_sym;
        input  [6:0]           k_cnt;
        input  [COEF_BITS-1:0] coef_vec;
        output [SYM_BITS-1:0]  out_sym;
        integer c_i, b_i;
        reg [7:0] c_byte;
        begin
            out_sym = {SYM_BITS{1'b0}};
            for (c_i = 0; c_i < K; c_i = c_i + 1) begin
                if (c_i < k_cnt) begin
                    c_byte = coef_vec[c_i*8 +: 8];
                    if (c_byte != 8'd0) begin
                        for (b_i = 0; b_i < SYM_BYTES; b_i = b_i + 1) begin
                            out_sym[b_i*8 +: 8] = out_sym[b_i*8 +: 8] ^
                                gold_gf_mul(c_byte, orig_src[c_i][b_i*8 +: 8]);
                        end
                    end
                end
            end
        end
    endtask

    // Simple deterministic 64-bit xorshift for generating source payload bytes
    function [63:0] next_rand64;
        input [63:0] s;
        reg   [63:0] x;
        begin
            x = s;
            x = x ^ (x << 13);
            x = x ^ (x >> 7);
            x = x ^ (x << 17);
            next_rand64 = x;
        end
    endfunction

    initial begin
        rst_n       = 1'b0;
        op_mode     = 1'b0;
        start       = 1'b0;
        host_we     = 1'b0;
        host_re     = 1'b0;
        host_target = 2'd0;
        host_idx    = 7'd0;
        host_beat   = 3'd0;
        host_wdata  = 64'd0;
        errors      = 0;
        prng64      = 64'h0123_4567_89AB_CDEF;

        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // TEST 1: Full K=64 Encode (88 pkts), Drop 20 Systematic, Decode via
        //         Hybrid Peeling + Inactivation (peeled_cnt > 0, inact_cnt > 0)
        // =====================================================================
        $display("[TEST 1] K=64 systematic+repair encode, drop 20 systematic, hybrid decode...");

        for (i = 0; i < K; i = i + 1) begin
            for (b = 0; b < 4; b = b + 1) begin
                prng64 = next_rand64(prng64);
                orig_src[i][b*64 +: 64] = prng64;
            end
            host_write_sym(2'd0, i[6:0], orig_src[i]);
        end

        // Encode 64 systematic + 24 repair = 88 packets and verify every packet against golden GF(2^8)
        for (i = 0; i < 88; i = i + 1) begin
            host_write_cfg(7'd64, 7'd68, i[15:0]);
            run_op(1'b0);
            host_read_sym(2'd1, 7'd0, tmp_sym);
            host_read_coef(tmp_coef);
            pkt_sym[i]  = tmp_sym;
            pkt_coef[i] = tmp_coef;

            // Independent golden check of encoded packet
            compute_golden_sym(7'd64, tmp_coef, gold_sym);
            if (tmp_sym !== gold_sym) begin
                $display("FAIL: Test 1 encoder mismatch at ESI=%0d", i);
                errors = errors + 1;
            end
            if (i < 64) begin
                if (tmp_coef[i*8 +: 8] !== 8'h01 || tmp_sym !== orig_src[i]) begin
                    $display("FAIL: Test 1 systematic check failed at ESI=%0d", i);
                    errors = errors + 1;
                end
            end else begin
                deg_chk = 0;
                for (j = 0; j < 64; j = j + 1)
                    if (tmp_coef[j*8 +: 8] != 8'd0) deg_chk = deg_chk + 1;
                if (deg_chk < 6) begin
                    $display("FAIL: Test 1 repair ESI=%0d degree=%0d < 6", i, deg_chk);
                    errors = errors + 1;
                end
            end
        end

        // Poison src_mem to prove decoder reconstructs from received packets alone
        for (i = 0; i < K; i = i + 1) begin
            host_write_sym(2'd0, i[6:0], {4{64'hDEAD_BEEF_CAFE_BABE}});
        end

        // Load 68 packets: drop 20 systematic packets (0, 3, 6, ..., 57)
        eq_cnt = 0;
        for (i = 0; i < 88; i = i + 1) begin
            if (!((i < 60) && ((i % 3) == 0))) begin
                host_write_sym(2'd1, eq_cnt[6:0], pkt_sym[i]);
                host_write_coef(eq_cnt[6:0], pkt_coef[i]);
                eq_cnt = eq_cnt + 1;
            end
        end
        if (eq_cnt != 68) begin
            $display("FAIL: Test 1 expected 68 received packets, got %0d", eq_cnt);
            errors = errors + 1;
        end

        host_write_cfg(7'd64, 7'd68, 16'd0);
        run_op(1'b1);

        $display("  -> Test 1 result: decode_ok=%0d peeled_cnt=%0d inact_cnt=%0d",
                 decode_ok, peeled_cnt, inact_cnt);

        if (decode_ok !== 1'b1 || peeled_cnt == 7'd0 || inact_cnt == 7'd0 ||
            (peeled_cnt + inact_cnt) != 7'd64) begin
            $display("FAIL: Test 1 expected decode_ok=1, peeled>0, inact>0, sum=64");
            errors = errors + 1;
        end

        for (i = 0; i < K; i = i + 1) begin
            host_read_sym(2'd0, i[6:0], read_sym);
            if (read_sym !== orig_src[i]) begin
                $display("FAIL: Test 1 decoded symbol %0d mismatch!", i);
                errors = errors + 1;
            end
        end

        // =====================================================================
        // TEST 2: Pure Dense 2-Core Test (cfg_k=32, 40 repair eqs with deg>=6,
        //         peeled_cnt == 0, inactivation solves all 32 dense unknowns)
        // =====================================================================
        $display("[TEST 2] Pure dense 2-core (32 unknowns, 40 deg>=6 eqs, peeled=0, inact=32)...");

        for (i = 0; i < 32; i = i + 1) begin
            for (b = 0; b < 4; b = b + 1) begin
                prng64 = next_rand64(prng64);
                orig_src[i][b*64 +: 64] = prng64;
            end
            host_write_sym(2'd0, i[6:0], orig_src[i]);
        end

        for (i = 0; i < 40; i = i + 1) begin
            host_write_cfg(7'd32, 7'd40, 16'd32 + i[15:0]);
            run_op(1'b0);
            host_read_sym(2'd1, 7'd0, tmp_sym);
            host_read_coef(tmp_coef);
            pkt_sym[i]  = tmp_sym;
            pkt_coef[i] = tmp_coef;

            compute_golden_sym(7'd32, tmp_coef, gold_sym);
            if (tmp_sym !== gold_sym) begin
                $display("FAIL: Test 2 encoder mismatch at eq=%0d", i);
                errors = errors + 1;
            end
            deg_chk = 0;
            for (j = 0; j < 32; j = j + 1)
                if (tmp_coef[j*8 +: 8] != 8'd0) deg_chk = deg_chk + 1;
            if (deg_chk < 3) begin
                $display("FAIL: Test 2 eq=%0d degree=%0d < 3", i, deg_chk);
                errors = errors + 1;
            end
        end

        // Poison src_mem[0..31]
        for (i = 0; i < 32; i = i + 1) begin
            host_write_sym(2'd0, i[6:0], {4{64'hBAD0_0BAD_F00D_1234}});
        end

        for (i = 0; i < 40; i = i + 1) begin
            host_write_sym(2'd1, i[6:0], pkt_sym[i]);
            host_write_coef(i[6:0], pkt_coef[i]);
        end

        host_write_cfg(7'd32, 7'd40, 16'd0);
        run_op(1'b1);

        $display("  -> Test 2 result: decode_ok=%0d peeled_cnt=%0d inact_cnt=%0d",
                 decode_ok, peeled_cnt, inact_cnt);

        if (decode_ok !== 1'b1 || peeled_cnt !== 7'd0 || inact_cnt !== 7'd32) begin
            $display("FAIL: Test 2 expected decode_ok=1, peeled_cnt=0, inact_cnt=32");
            errors = errors + 1;
        end

        for (i = 0; i < 32; i = i + 1) begin
            host_read_sym(2'd0, i[6:0], read_sym);
            if (read_sym !== orig_src[i]) begin
                $display("FAIL: Test 2 decoded symbol %0d mismatch!", i);
                errors = errors + 1;
            end
        end

        // =====================================================================
        // TEST 3: Rank-Deficient Test (55 packets for K=64 -> decode_ok == 0)
        // =====================================================================
        $display("[TEST 3] Rank-deficient test (55 packets for K=64 -> decode_ok == 0)...");

        // Reload 64 source symbols and encode 35 systematic + 20 repair = 55 packets
        for (i = 0; i < K; i = i + 1) begin
            host_write_sym(2'd0, i[6:0], orig_src[i]);
        end

        eq_cnt = 0;
        for (i = 0; i < 35; i = i + 1) begin
            host_write_cfg(7'd64, 7'd55, i[15:0]);
            run_op(1'b0);
            host_read_sym(2'd1, 7'd0, tmp_sym);
            host_read_coef(tmp_coef);
            host_write_sym(2'd1, eq_cnt[6:0], tmp_sym);
            host_write_coef(eq_cnt[6:0], tmp_coef);
            eq_cnt = eq_cnt + 1;
        end
        for (i = 64; i < 84; i = i + 1) begin
            host_write_cfg(7'd64, 7'd55, i[15:0]);
            run_op(1'b0);
            host_read_sym(2'd1, 7'd0, tmp_sym);
            host_read_coef(tmp_coef);
            host_write_sym(2'd1, eq_cnt[6:0], tmp_sym);
            host_write_coef(eq_cnt[6:0], tmp_coef);
            eq_cnt = eq_cnt + 1;
        end

        host_write_cfg(7'd64, 7'd55, 16'd0);
        run_op(1'b1);

        $display("  -> Test 3 result: decode_ok=%0d peeled_cnt=%0d inact_cnt=%0d",
                 decode_ok, peeled_cnt, inact_cnt);

        if (decode_ok !== 1'b0) begin
            $display("FAIL: Test 3 expected decode_ok=0 for 55 packets / 64 symbols");
            errors = errors + 1;
        end

        // =====================================================================
        // TEST 4: Dense Singular Matrix Test (32 unknowns, 32 equations where
        //         row 31 = row 0 ^ row 1 -> rank <= 31 -> decode_ok == 0)
        // =====================================================================
        $display("[TEST 4] Singular 32x32 dense matrix test (decode_ok == 0)...");

        for (i = 0; i < 31; i = i + 1) begin
            host_write_sym(2'd1, i[6:0], pkt_sym[i]);
            host_write_coef(i[6:0], pkt_coef[i]);
        end
        host_write_sym(2'd1, 7'd31, pkt_sym[0] ^ pkt_sym[1]);
        host_write_coef(7'd31, pkt_coef[0] ^ pkt_coef[1]);

        host_write_cfg(7'd32, 7'd32, 16'd0);
        run_op(1'b1);

        $display("  -> Test 4 result: decode_ok=%0d peeled_cnt=%0d inact_cnt=%0d",
                 decode_ok, peeled_cnt, inact_cnt);

        if (decode_ok !== 1'b0) begin
            $display("FAIL: Test 4 expected decode_ok=0 for singular 32x32 matrix");
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL (%0d errors)", errors);
        end
        $finish;
    end
endmodule
