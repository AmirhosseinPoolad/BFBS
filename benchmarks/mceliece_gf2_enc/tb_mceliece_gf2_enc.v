`timescale 1ns/1ps

module tb_mceliece_gf2_enc;
    localparam K = 512;
    localparam M = 1024;
    localparam MSG_WORDS = K >> 5;
    localparam PAR_WORDS = M >> 5;
    localparam CT_WORDS  = MSG_WORDS + PAR_WORDS;

    reg         clk;
    reg         rst;
    reg         msg_we;
    reg         err_we;
    reg  [5:0]  widx;
    reg  [31:0] wdata;
    reg         enc_en;
    wire        out_valid;
    reg  [5:0]  rd_widx;
    wire [31:0] rd_data;
    wire        ct_parity;

    mceliece_gf2_enc #(
        .K(K),
        .M(M)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .msg_we    (msg_we),
        .err_we    (err_we),
        .widx      (widx),
        .wdata     (wdata),
        .enc_en    (enc_en),
        .out_valid (out_valid),
        .rd_widx   (rd_widx),
        .rd_data   (rd_data),
        .ct_parity (ct_parity)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Independent golden matrix word P[r][cw*32 +: 32]
    function [31:0] p_word;
        input integer r;
        input integer cw;
        reg [31:0] r32;
        reg [31:0] cw32;
        reg [31:0] h0;
        reg [31:0] h1;
        reg [31:0] h2;
        begin
            r32    = r + 1;
            cw32   = cw + 1;
            h0     = (r32 * 32'h9e3779b1) ^ (cw32 * 32'h85ebca77);
            h1     = (h0 ^ (h0 >> 16)) * 32'h85ebca6b;
            h2     = (h1 ^ (h1 >> 13)) * 32'hc2b2ae35;
            p_word = h2 ^ (h2 >> 16);
        end
    endfunction

    // PRNG (xorshift32) for deterministic test vectors
    reg [31:0] prng_state;
    function [31:0] next_rand;
        input [31:0] s;
        reg [31:0] x;
        begin
            x = s;
            x = x ^ (x << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            next_rand = x;
        end
    endfunction

    reg [K-1:0]   vec_m;
    reg [K-1:0]   vec_em;
    reg [M-1:0]   vec_ep;
    reg [K+M-1:0] golden_ct;
    reg [K+M-1:0] dut_ct;

    // Storage for linearity & error-additivity checks
    reg [K-1:0]   m1, m2;
    reg [K+M-1:0] ct1, ct2, ct12;
    reg [K+M-1:0] ct_no_err, ct_with_err;

    integer errors;

    task compute_golden;
        input  [K-1:0]   m_in;
        input  [K-1:0]   em_in;
        input  [M-1:0]   ep_in;
        output [K+M-1:0] ct_out;
        integer r, cw, b;
        reg     acc;
        reg [31:0] pw;
        reg [K-1:0] sys_exp;
        reg [M-1:0] par_exp;
        begin
            sys_exp = m_in ^ em_in;
            for (r = 0; r < M; r = r + 1) begin
                acc = ep_in[r];
                for (cw = 0; cw < MSG_WORDS; cw = cw + 1) begin
                    pw = p_word(r, cw);
                    for (b = 0; b < 32; b = b + 1) begin
                        if (pw[b] && m_in[cw*32 + b]) begin
                            acc = acc ^ 1'b1;
                        end
                    end
                end
                par_exp[r] = acc;
            end
            ct_out = {par_exp, sys_exp};
        end
    endtask

    task run_encode;
        input  [K-1:0]   m_in;
        input  [K-1:0]   em_in;
        input  [M-1:0]   ep_in;
        output [K+M-1:0] ct_got;
        integer i;
        begin
            // Load message words
            for (i = 0; i < MSG_WORDS; i = i + 1) begin
                @(negedge clk);
                msg_we = 1'b1;
                err_we = 1'b0;
                widx   = i[5:0];
                wdata  = m_in[i*32 +: 32];
            end
            @(negedge clk);
            msg_we = 1'b0;

            // Load error words (0..15: e_m, 16..47: e_p)
            for (i = 0; i < MSG_WORDS; i = i + 1) begin
                @(negedge clk);
                err_we = 1'b1;
                widx   = i[5:0];
                wdata  = em_in[i*32 +: 32];
            end
            for (i = 0; i < PAR_WORDS; i = i + 1) begin
                @(negedge clk);
                err_we = 1'b1;
                widx   = (MSG_WORDS + i);
                wdata  = ep_in[i*32 +: 32];
            end
            @(negedge clk);
            err_we = 1'b0;

            // Pulse enc_en for 1 cycle
            enc_en = 1'b1;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL: out_valid expected 1 after enc_en, got %b", out_valid);
                errors = errors + 1;
            end
            @(negedge clk);
            enc_en = 1'b0;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL: out_valid expected 0 when enc_en deasserted, got %b", out_valid);
                errors = errors + 1;
            end

            // Read back all 48 words
            ct_got = {(K+M){1'b0}};
            for (i = 0; i < CT_WORDS; i = i + 1) begin
                rd_widx = i[5:0];
                #1;
                ct_got[i*32 +: 32] = rd_data;
            end
        end
    endtask

    task check_vector;
        input [127:0] label;
        input [K-1:0] m_in;
        input [K-1:0] em_in;
        input [M-1:0] ep_in;
        reg           exp_par;
        begin
            compute_golden(m_in, em_in, ep_in, golden_ct);
            run_encode(m_in, em_in, ep_in, dut_ct);
            exp_par = ^golden_ct;

            if (dut_ct !== golden_ct) begin
                $display("FAIL [%0s]: ciphertext mismatch", label);
                $display("  exp sys[63:0]=%h got=%h", golden_ct[63:0], dut_ct[63:0]);
                $display("  exp par[63:0]=%h got=%h", golden_ct[K +: 64], dut_ct[K +: 64]);
                errors = errors + 1;
            end
            if (ct_parity !== exp_par) begin
                $display("FAIL [%0s]: ct_parity exp=%b got=%b", label, exp_par, ct_parity);
                errors = errors + 1;
            end
        end
    endtask

    integer t, w, basis_idx;
    reg [31:0] tmp_r;

    initial begin
        errors     = 0;
        prng_state = 32'h13579bdf;
        rst        = 1'b1;
        msg_we     = 1'b0;
        err_we     = 1'b0;
        widx       = 6'd0;
        wdata      = 32'd0;
        enc_en     = 1'b0;
        rd_widx    = 6'd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);
        #1;
        if (out_valid !== 1'b0 || ct_parity !== 1'b0) begin
            $display("FAIL: post-reset outputs non-zero (out_valid=%b ct_parity=%b)", out_valid, ct_parity);
            errors = errors + 1;
        end

        // 1. All-zero vector: enc(0, 0) == 0
        check_vector("zero_vec", {K{1'b0}}, {K{1'b0}}, {M{1'b0}});

        // 2. Unit basis vectors: verify exact columns of P across message span
        for (t = 0; t < 8; t = t + 1) begin
            case (t)
                0: basis_idx = 0;
                1: basis_idx = 1;
                2: basis_idx = 31;
                3: basis_idx = 32;
                4: basis_idx = 127;
                5: basis_idx = 256;
                6: basis_idx = 383;
                default: basis_idx = 511;
            endcase
            vec_m = {K{1'b0}};
            vec_m[basis_idx] = 1'b1;
            check_vector("unit_basis", vec_m, {K{1'b0}}, {M{1'b0}});
        end

        // 3. GF(2) linearity: enc(m1 ^ m2, 0) == enc(m1, 0) ^ enc(m2, 0)
        for (w = 0; w < MSG_WORDS; w = w + 1) begin
            prng_state = next_rand(prng_state);
            m1[w*32 +: 32] = prng_state;
            prng_state = next_rand(prng_state);
            m2[w*32 +: 32] = prng_state;
        end
        run_encode(m1, {K{1'b0}}, {M{1'b0}}, ct1);
        run_encode(m2, {K{1'b0}}, {M{1'b0}}, ct2);
        run_encode(m1 ^ m2, {K{1'b0}}, {M{1'b0}}, ct12);
        if (ct12 !== (ct1 ^ ct2)) begin
            $display("FAIL [linearity]: enc(m1^m2,0) != enc(m1,0)^enc(m2,0)");
            errors = errors + 1;
        end

        // 4. Error-vector injection: e_m only, e_p only, and combined e = (e_m, e_p)
        vec_em = {K{1'b0}};
        vec_ep = {M{1'b0}};
        vec_em[0] = 1'b1; vec_em[73] = 1'b1; vec_em[511] = 1'b1;
        check_vector("err_m_only", m1, vec_em, {M{1'b0}});

        vec_ep[0] = 1'b1; vec_ep[500] = 1'b1; vec_ep[1023] = 1'b1;
        check_vector("err_p_only", m1, {K{1'b0}}, vec_ep);

        run_encode(m1, {K{1'b0}}, {M{1'b0}}, ct_no_err);
        run_encode(m1, vec_em, vec_ep, ct_with_err);
        if (ct_with_err !== (ct_no_err ^ {vec_ep, vec_em})) begin
            $display("FAIL [err_add]: enc(m,e) != enc(m,0) ^ e");
            errors = errors + 1;
        end

        // 5. 10 random (m, e_m, e_p) vectors against independent golden reference
        for (t = 0; t < 10; t = t + 1) begin
            for (w = 0; w < MSG_WORDS; w = w + 1) begin
                prng_state = next_rand(prng_state);
                vec_m[w*32 +: 32] = prng_state;
                prng_state = next_rand(prng_state);
                tmp_r = prng_state;
                prng_state = next_rand(prng_state);
                // Sparse-ish McEliece error pattern (AND of two random words)
                vec_em[w*32 +: 32] = tmp_r & prng_state;
            end
            for (w = 0; w < PAR_WORDS; w = w + 1) begin
                prng_state = next_rand(prng_state);
                tmp_r = prng_state;
                prng_state = next_rand(prng_state);
                vec_ep[w*32 +: 32] = tmp_r & prng_state;
            end
            check_vector("rand_vec", vec_m, vec_em, vec_ep);
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
