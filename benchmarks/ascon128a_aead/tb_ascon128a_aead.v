// =============================================================================
// tb_ascon128a_aead.v
// Self-checking testbench for ascon128a_aead (Ascon-128a v1.2 AEAD core)
//
// Verification strategy:
//   1. Independent behavioral Ascon-128a v1.2 reference model using the
//      32-entry Ascon S-box lookup table directly (distinct from the RTL's
//      bit-sliced affine + Chi S-box).
//   2. Hardcoded Ascon-128a v1.2 KAT vectors cross-checked with Python.
//   3. Full test matrix:
//      - Empty AD + empty PT (both explicit 0-byte AD beat and omitted AD)
//      - Non-empty AD (aligned & partial: 1..17, 24, 32 bytes) + empty PT
//      - Empty AD + multi-block PT (16, 24, 32, 48, 64 bytes)
//      - Partial-byte AD (1..15 bytes) + partial-byte PT (1..31 bytes)
//      - Full encrypt -> decrypt roundtrip verification
//      - Corrupted ciphertext, corrupted AD, and corrupted tag detection
//      - Heavy output backpressure (out_ready stalls on msg and tag beats)
//      - Back-to-back sessions without reset
//      - Alternate parameterization check (ROUNDS_PER_CYCLE = 1 and 4)
// =============================================================================
`timescale 1ns/1ps

module tb_ascon128a_aead;
    localparam [2:0] TYPE_KEY   = 3'd0;
    localparam [2:0] TYPE_NONCE = 3'd1;
    localparam [2:0] TYPE_AD    = 3'd2;
    localparam [2:0] TYPE_MSG   = 3'd3;
    localparam [2:0] TYPE_TAG   = 3'd4;

    reg        clk;
    reg        rst_n;
    reg        in_valid;
    wire       in_ready;
    reg [63:0] in_data;
    reg [7:0]  in_keep;
    reg [2:0]  in_type;
    reg        in_last;
    reg        decrypt_mode;

    wire       out_valid;
    reg        out_ready;
    wire [63:0] out_data;
    wire [7:0]  out_keep;
    wire       out_last;
    wire       tag_valid;
    wire       auth_valid;
    wire       auth_ok;
    wire       busy;

    // Default DUT (ROUNDS_PER_CYCLE = 2)
    ascon128a_aead #(.ROUNDS_PER_CYCLE(2)) dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .in_valid    (in_valid),
        .in_ready    (in_ready),
        .in_data     (in_data),
        .in_keep     (in_keep),
        .in_type     (in_type),
        .in_last     (in_last),
        .decrypt_mode(decrypt_mode),
        .out_valid   (out_valid),
        .out_ready   (out_ready),
        .out_data    (out_data),
        .out_keep    (out_keep),
        .out_last    (out_last),
        .tag_valid   (tag_valid),
        .auth_valid  (auth_valid),
        .auth_ok     (auth_ok),
        .busy        (busy)
    );

    // Secondary DUTs to verify ROUNDS_PER_CYCLE = 1 and 4 parameterization
    reg        in_valid_p;
    wire       in_ready_p1, in_ready_p4;
    wire       out_valid_p1, out_valid_p4;
    wire [63:0] out_data_p1, out_data_p4;
    wire [7:0]  out_keep_p1, out_keep_p4;
    wire       out_last_p1, out_last_p4;
    wire       tag_valid_p1, tag_valid_p4;
    wire       auth_valid_p1, auth_valid_p4;
    wire       auth_ok_p1, auth_ok_p4;
    wire       busy_p1, busy_p4;

    ascon128a_aead #(.ROUNDS_PER_CYCLE(1)) dut_rpc1 (
        .clk         (clk),
        .rst_n       (rst_n),
        .in_valid    (in_valid_p),
        .in_ready    (in_ready_p1),
        .in_data     (in_data),
        .in_keep     (in_keep),
        .in_type     (in_type),
        .in_last     (in_last),
        .decrypt_mode(decrypt_mode),
        .out_valid   (out_valid_p1),
        .out_ready   (1'b1),
        .out_data    (out_data_p1),
        .out_keep    (out_keep_p1),
        .out_last    (out_last_p1),
        .tag_valid   (tag_valid_p1),
        .auth_valid  (auth_valid_p1),
        .auth_ok     (auth_ok_p1),
        .busy        (busy_p1)
    );

    ascon128a_aead #(.ROUNDS_PER_CYCLE(4)) dut_rpc4 (
        .clk         (clk),
        .rst_n       (rst_n),
        .in_valid    (in_valid_p),
        .in_ready    (in_ready_p4),
        .in_data     (in_data),
        .in_keep     (in_keep),
        .in_type     (in_type),
        .in_last     (in_last),
        .decrypt_mode(decrypt_mode),
        .out_valid   (out_valid_p4),
        .out_ready   (1'b1),
        .out_data    (out_data_p4),
        .out_keep    (out_keep_p4),
        .out_last    (out_last_p4),
        .tag_valid   (tag_valid_p4),
        .auth_valid  (auth_valid_p4),
        .auth_ok     (auth_ok_p4),
        .busy        (busy_p4)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Independent golden reference model (table-driven Ascon S-box)
    // -------------------------------------------------------------------------
    function [4:0] ref_sbox;
        input [4:0] x;
        begin
            case (x)
                5'h00: ref_sbox = 5'h04; 5'h01: ref_sbox = 5'h0b;
                5'h02: ref_sbox = 5'h1f; 5'h03: ref_sbox = 5'h14;
                5'h04: ref_sbox = 5'h1a; 5'h05: ref_sbox = 5'h15;
                5'h06: ref_sbox = 5'h09; 5'h07: ref_sbox = 5'h02;
                5'h08: ref_sbox = 5'h1b; 5'h09: ref_sbox = 5'h05;
                5'h0a: ref_sbox = 5'h08; 5'h0b: ref_sbox = 5'h12;
                5'h0c: ref_sbox = 5'h1d; 5'h0d: ref_sbox = 5'h03;
                5'h0e: ref_sbox = 5'h06; 5'h0f: ref_sbox = 5'h1c;
                5'h10: ref_sbox = 5'h1e; 5'h11: ref_sbox = 5'h13;
                5'h12: ref_sbox = 5'h07; 5'h13: ref_sbox = 5'h0e;
                5'h14: ref_sbox = 5'h00; 5'h15: ref_sbox = 5'h0d;
                5'h16: ref_sbox = 5'h11; 5'h17: ref_sbox = 5'h18;
                5'h18: ref_sbox = 5'h10; 5'h19: ref_sbox = 5'h0c;
                5'h1a: ref_sbox = 5'h01; 5'h1b: ref_sbox = 5'h19;
                5'h1c: ref_sbox = 5'h16; 5'h1d: ref_sbox = 5'h0a;
                5'h1e: ref_sbox = 5'h0f; 5'h1f: ref_sbox = 5'h17;
            endcase
        end
    endfunction

    function [63:0] rotr64;
        input [63:0] v;
        input integer r;
        begin
            rotr64 = (v >> r) | (v << (64 - r));
        end
    endfunction

    reg [63:0] ref_s0, ref_s1, ref_s2, ref_s3, ref_s4;

    task ref_perm;
        input integer rounds;
        integer r, b;
        reg [7:0] rc;
        reg [4:0] col_in, col_out;
        reg [63:0] n0, n1, n2, n3, n4;
        begin
            for (r = 12 - rounds; r < 12; r = r + 1) begin
                rc = ((15 - r) << 4) | r;
                ref_s2 = ref_s2 ^ {56'd0, rc};
                for (b = 0; b < 64; b = b + 1) begin
                    col_in  = {ref_s0[b], ref_s1[b], ref_s2[b], ref_s3[b], ref_s4[b]};
                    col_out = ref_sbox(col_in);
                    n0[b] = col_out[4];
                    n1[b] = col_out[3];
                    n2[b] = col_out[2];
                    n3[b] = col_out[1];
                    n4[b] = col_out[0];
                end
                ref_s0 = n0 ^ rotr64(n0, 19) ^ rotr64(n0, 28);
                ref_s1 = n1 ^ rotr64(n1, 61) ^ rotr64(n1, 39);
                ref_s2 = n2 ^ rotr64(n2,  1) ^ rotr64(n2,  6);
                ref_s3 = n3 ^ rotr64(n3, 10) ^ rotr64(n3, 17);
                ref_s4 = n4 ^ rotr64(n4,  7) ^ rotr64(n4, 41);
            end
        end
    endtask

    // Test buffers (up to 128 bytes)
    reg [7:0] ad_buf    [0:127];
    reg [7:0] pt_buf    [0:127];
    reg [7:0] ref_ct    [0:127];
    reg [7:0] dut_out   [0:127];
    reg [7:0] dec_in    [0:127];
    reg [63:0] ref_tag0, ref_tag1;
    reg [63:0] dut_tag0, dut_tag1;
    reg        dut_auth_valid;
    reg        dut_auth_ok;
    integer    dut_out_len;
    integer    tag_beats_rcvd;
    integer    err_cnt;
    integer    test_cnt;
    reg [31:0] prng;
    reg        bp_enable;

    // Independent Ascon-128a v1.2 encryption reference on ad_buf[0..ad_len-1], pt_buf[0..pt_len-1]
    task ref_ascon128a_encrypt;
        input [63:0] k0, k1;
        input [63:0] n0, n1;
        input integer ad_len;
        input integer pt_len;
        integer pos, j, rem;
        reg [7:0] blk [0:15];
        reg [63:0] w0, w1;
        reg [127:0] rate_bytes;
        begin
            ref_s0 = 64'h80800c0800000000;
            ref_s1 = k0;
            ref_s2 = k1;
            ref_s3 = n0;
            ref_s4 = n1;
            ref_perm(12);
            ref_s3 = ref_s3 ^ k0;
            ref_s4 = ref_s4 ^ k1;

            if (ad_len > 0) begin
                pos = 0;
                while (pos + 16 <= ad_len) begin
                    for (j = 0; j < 16; j = j + 1) blk[j] = ad_buf[pos + j];
                    w0 = {blk[0], blk[1], blk[2], blk[3], blk[4], blk[5], blk[6], blk[7]};
                    w1 = {blk[8], blk[9], blk[10], blk[11], blk[12], blk[13], blk[14], blk[15]};
                    ref_s0 = ref_s0 ^ w0;
                    ref_s1 = ref_s1 ^ w1;
                    ref_perm(8);
                    pos = pos + 16;
                end
                rem = ad_len - pos;
                for (j = 0; j < 16; j = j + 1) begin
                    if (j < rem)       blk[j] = ad_buf[pos + j];
                    else if (j == rem) blk[j] = 8'h80;
                    else               blk[j] = 8'h00;
                end
                w0 = {blk[0], blk[1], blk[2], blk[3], blk[4], blk[5], blk[6], blk[7]};
                w1 = {blk[8], blk[9], blk[10], blk[11], blk[12], blk[13], blk[14], blk[15]};
                ref_s0 = ref_s0 ^ w0;
                ref_s1 = ref_s1 ^ w1;
                ref_perm(8);
            end
            ref_s4 = ref_s4 ^ 64'd1;

            pos = 0;
            while (pos + 16 <= pt_len) begin
                for (j = 0; j < 16; j = j + 1) blk[j] = pt_buf[pos + j];
                w0 = {blk[0], blk[1], blk[2], blk[3], blk[4], blk[5], blk[6], blk[7]};
                w1 = {blk[8], blk[9], blk[10], blk[11], blk[12], blk[13], blk[14], blk[15]};
                ref_s0 = ref_s0 ^ w0;
                ref_s1 = ref_s1 ^ w1;
                rate_bytes = {ref_s0, ref_s1};
                for (j = 0; j < 16; j = j + 1) begin
                    ref_ct[pos + j] = rate_bytes[(15 - j) * 8 +: 8];
                end
                ref_perm(8);
                pos = pos + 16;
            end
            rem = pt_len - pos;
            for (j = 0; j < 16; j = j + 1) begin
                if (j < rem)       blk[j] = pt_buf[pos + j];
                else if (j == rem) blk[j] = 8'h80;
                else               blk[j] = 8'h00;
            end
            w0 = {blk[0], blk[1], blk[2], blk[3], blk[4], blk[5], blk[6], blk[7]};
            w1 = {blk[8], blk[9], blk[10], blk[11], blk[12], blk[13], blk[14], blk[15]};
            ref_s0 = ref_s0 ^ w0;
            ref_s1 = ref_s1 ^ w1;
            rate_bytes = {ref_s0, ref_s1};
            for (j = 0; j < rem; j = j + 1) begin
                ref_ct[pos + j] = rate_bytes[(15 - j) * 8 +: 8];
            end

            // Ascon-128a finalization (rate=128 -> key XORed into x2, x3)
            ref_s2 = ref_s2 ^ k0;
            ref_s3 = ref_s3 ^ k1;
            ref_perm(12);
            ref_tag0 = ref_s3 ^ k0;
            ref_tag1 = ref_s4 ^ k1;
        end
    endtask

    function [7:0] bytes_to_keep;
        input integer n;
        begin
            case (n)
                0: bytes_to_keep = 8'h00;
                1: bytes_to_keep = 8'h80;
                2: bytes_to_keep = 8'hC0;
                3: bytes_to_keep = 8'hE0;
                4: bytes_to_keep = 8'hF0;
                5: bytes_to_keep = 8'hF8;
                6: bytes_to_keep = 8'hFC;
                7: bytes_to_keep = 8'hFE;
                default: bytes_to_keep = 8'hFF;
            endcase
        end
    endfunction

    // Background output collector + optional pseudo-random backpressure
    reg collect_active;
    always @(posedge clk) begin
        if (!rst_n) begin
            out_ready      <= 1'b1;
            prng           <= 32'hACE1_BEEF;
        end else begin
            if (bp_enable) begin
                prng <= {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};
                out_ready <= prng[0] | (prng[2] & prng[3]);
            end else begin
                out_ready <= 1'b1;
            end

            if (collect_active && out_valid && out_ready) begin
                if (tag_valid) begin
                    if (tag_beats_rcvd == 0) begin
                        dut_tag0 <= out_data;
                        if (out_keep !== 8'hFF || out_last !== 1'b0) begin
                            $display("FAIL: bad tag beat 0 metadata keep=%h last=%b", out_keep, out_last);
                            err_cnt <= err_cnt + 1;
                        end
                    end else if (tag_beats_rcvd == 1) begin
                        dut_tag1       <= out_data;
                        dut_auth_valid <= auth_valid;
                        dut_auth_ok    <= auth_ok;
                        if (out_keep !== 8'hFF || out_last !== 1'b1) begin
                            $display("FAIL: bad tag beat 1 metadata keep=%h last=%b", out_keep, out_last);
                            err_cnt <= err_cnt + 1;
                        end
                    end else begin
                        $display("FAIL: unexpected extra tag beat");
                        err_cnt <= err_cnt + 1;
                    end
                    tag_beats_rcvd <= tag_beats_rcvd + 1;
                end else begin
                    // Check masked trailing bytes are zeroed
                    begin : check_msg_beat
                        integer k;
                        for (k = 0; k < 8; k = k + 1) begin
                            if (out_keep[7 - k]) begin
                                dut_out[dut_out_len] = out_data[(7 - k) * 8 +: 8];
                                dut_out_len = dut_out_len + 1;
                            end else if (out_data[(7 - k) * 8 +: 8] !== 8'h00) begin
                                $display("FAIL: non-zero masked trailing byte lane %0d: %h", k, out_data);
                                err_cnt = err_cnt + 1;
                            end
                        end
                    end
                end
            end
        end
    end

    task send_beat;
        input [2:0]  t;
        input [63:0] d;
        input [7:0]  k;
        input        l;
        input        dec;
        integer guard;
        begin
            @(negedge clk);
            in_valid     = 1'b1;
            in_type      = t;
            in_data      = d;
            in_keep      = k;
            in_last      = l;
            decrypt_mode = dec;
            guard        = 0;
            @(posedge clk);
            while (!in_ready) begin
                guard = guard + 1;
                if (guard > 500) begin
                    $display("FAIL: timeout waiting for in_ready (type=%0d)", t);
                    $finish;
                end
                @(posedge clk);
            end
            @(negedge clk);
            in_valid = 1'b0;
        end
    endtask

    task run_dut_session;
        input        is_dec;
        input        omit_empty_ad;
        input [63:0] k0, k1;
        input [63:0] n0, n1;
        input integer ad_len;
        input integer msg_len;
        input [63:0] exp_t0, exp_t1;
        integer pos, chunk, j, guard;
        reg [63:0] word;
        reg        last_flag;
        begin
            dut_out_len    = 0;
            tag_beats_rcvd = 0;
            dut_auth_valid = 1'b0;
            dut_auth_ok    = 1'b0;
            collect_active = 1'b1;

            // Key & Nonce
            send_beat(TYPE_KEY,   k0, 8'hFF, 1'b0, is_dec);
            send_beat(TYPE_KEY,   k1, 8'hFF, 1'b1, is_dec);
            send_beat(TYPE_NONCE, n0, 8'hFF, 1'b0, is_dec);
            send_beat(TYPE_NONCE, n1, 8'hFF, 1'b1, is_dec);

            // Associated Data
            if (ad_len == 0) begin
                if (!omit_empty_ad) begin
                    send_beat(TYPE_AD, 64'd0, 8'h00, 1'b1, is_dec);
                end
            end else begin
                pos = 0;
                while (pos < ad_len) begin
                    chunk = ((ad_len - pos) >= 8) ? 8 : (ad_len - pos);
                    word  = 64'd0;
                    for (j = 0; j < chunk; j = j + 1) begin
                        word[(7 - j) * 8 +: 8] = ad_buf[pos + j];
                    end
                    // Put non-zero garbage in masked-off lanes to ensure RTL masks them
                    for (j = chunk; j < 8; j = j + 1) begin
                        word[(7 - j) * 8 +: 8] = 8'hA5;
                    end
                    last_flag = ((pos + chunk) == ad_len);
                    send_beat(TYPE_AD, word, bytes_to_keep(chunk), last_flag, is_dec);
                    pos = pos + chunk;
                end
            end

            // Message (PT on encrypt, CT on decrypt)
            if (msg_len == 0) begin
                send_beat(TYPE_MSG, 64'hDEAD_BEEF_CAFE_BABE, 8'h00, 1'b1, is_dec);
            end else begin
                pos = 0;
                while (pos < msg_len) begin
                    chunk = ((msg_len - pos) >= 8) ? 8 : (msg_len - pos);
                    word  = 64'd0;
                    for (j = 0; j < chunk; j = j + 1) begin
                        word[(7 - j) * 8 +: 8] = is_dec ? dec_in[pos + j] : pt_buf[pos + j];
                    end
                    for (j = chunk; j < 8; j = j + 1) begin
                        word[(7 - j) * 8 +: 8] = 8'h5A;
                    end
                    last_flag = ((pos + chunk) == msg_len);
                    send_beat(TYPE_MSG, word, bytes_to_keep(chunk), last_flag, is_dec);
                    pos = pos + chunk;
                end
            end

            // Expected tag on decrypt
            if (is_dec) begin
                send_beat(TYPE_TAG, exp_t0, 8'hFF, 1'b0, is_dec);
                send_beat(TYPE_TAG, exp_t1, 8'hFF, 1'b1, is_dec);
            end

            // Wait for session completion
            guard = 0;
            while (tag_beats_rcvd < 2 || busy) begin
                @(posedge clk);
                guard = guard + 1;
                if (guard > 2000) begin
                    $display("FAIL: timeout waiting for session completion (tag_beats=%0d busy=%b)",
                             tag_beats_rcvd, busy);
                    $finish;
                end
            end
            collect_active = 1'b0;
        end
    endtask

    // Full encrypt + decrypt roundtrip check against independent golden model
    task check_roundtrip;
        input [63:0] k0, k1;
        input [63:0] n0, n1;
        input integer ad_len;
        input integer pt_len;
        input        omit_empty_ad;
        input        use_bp;
        integer i;
        begin
            test_cnt = test_cnt + 1;
            bp_enable = use_bp;

            // Golden reference
            ref_ascon128a_encrypt(k0, k1, n0, n1, ad_len, pt_len);

            // 1. Encrypt on DUT
            run_dut_session(1'b0, omit_empty_ad, k0, k1, n0, n1, ad_len, pt_len, 64'd0, 64'd0);

            if (dut_out_len != pt_len) begin
                $display("FAIL [T%0d ENC]: len mismatch got=%0d exp=%0d (ad=%0d pt=%0d)",
                         test_cnt, dut_out_len, pt_len, ad_len, pt_len);
                err_cnt = err_cnt + 1;
            end
            for (i = 0; i < pt_len; i = i + 1) begin
                if (dut_out[i] !== ref_ct[i]) begin
                    $display("FAIL [T%0d ENC]: CT[%0d] got=%02h exp=%02h (ad=%0d pt=%0d)",
                             test_cnt, i, dut_out[i], ref_ct[i], ad_len, pt_len);
                    err_cnt = err_cnt + 1;
                end
                dec_in[i] = dut_out[i];
            end
            if (dut_tag0 !== ref_tag0 || dut_tag1 !== ref_tag1) begin
                $display("FAIL [T%0d ENC]: TAG got=%016h_%016h exp=%016h_%016h (ad=%0d pt=%0d)",
                         test_cnt, dut_tag0, dut_tag1, ref_tag0, ref_tag1, ad_len, pt_len);
                err_cnt = err_cnt + 1;
            end
            if (dut_auth_valid !== 1'b0 || dut_auth_ok !== 1'b0) begin
                $display("FAIL [T%0d ENC]: unexpected auth flags valid=%b ok=%b",
                         test_cnt, dut_auth_valid, dut_auth_ok);
                err_cnt = err_cnt + 1;
            end

            // 2. Decrypt on DUT (valid CT and tag)
            run_dut_session(1'b1, omit_empty_ad, k0, k1, n0, n1, ad_len, pt_len, ref_tag0, ref_tag1);

            if (dut_out_len != pt_len) begin
                $display("FAIL [T%0d DEC]: len mismatch got=%0d exp=%0d", test_cnt, dut_out_len, pt_len);
                err_cnt = err_cnt + 1;
            end
            for (i = 0; i < pt_len; i = i + 1) begin
                if (dut_out[i] !== pt_buf[i]) begin
                    $display("FAIL [T%0d DEC]: PT[%0d] got=%02h exp=%02h (ad=%0d pt=%0d)",
                             test_cnt, i, dut_out[i], pt_buf[i], ad_len, pt_len);
                    err_cnt = err_cnt + 1;
                end
            end
            if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b1) begin
                $display("FAIL [T%0d DEC]: auth failed valid=%b ok=%b (ad=%0d pt=%0d)",
                         test_cnt, dut_auth_valid, dut_auth_ok, ad_len, pt_len);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // Verify alternate ROUNDS_PER_CYCLE=1 and ROUNDS_PER_CYCLE=4 produce identical tag
    task check_alt_rpc;
        input [63:0] k0, k1, n0, n1;
        input [63:0] exp_t0, exp_t1;
        reg [63:0] t1_0, t1_1, t4_0, t4_1;
        integer c1, c4, guard;
        begin
            c1 = 0; c4 = 0;
            // Drive KEY0, KEY1, NONCE0, NONCE1 cleanly on negedge clk
            @(negedge clk);
            in_valid_p   = 1'b1;
            decrypt_mode = 1'b0;
            in_type = TYPE_KEY;   in_data = k0;   in_keep = 8'hFF; in_last = 1'b0; @(posedge clk);
            @(negedge clk);
            in_type = TYPE_KEY;   in_data = k1;   in_keep = 8'hFF; in_last = 1'b1; @(posedge clk);
            @(negedge clk);
            in_type = TYPE_NONCE; in_data = n0;   in_keep = 8'hFF; in_last = 1'b0; @(posedge clk);
            @(negedge clk);
            in_type = TYPE_NONCE; in_data = n1;   in_keep = 8'hFF; in_last = 1'b1; @(posedge clk);
            @(negedge clk); in_valid_p = 1'b0;

            // Wait until both rpc1 (12 cyc) and rpc4 (3 cyc) finish init p^12 (ready for AD)
            guard = 0;
            @(posedge clk);
            while (!in_ready_p1 || !in_ready_p4) begin
                @(posedge clk);
                guard = guard + 1;
                if (guard > 100) begin $display("FAIL: alt_rpc init timeout"); $finish; end
            end
            @(negedge clk);
            in_valid_p = 1'b1;
            in_type = TYPE_AD;  in_data = 64'd0; in_keep = 8'h00; in_last = 1'b1; @(posedge clk);
            @(negedge clk);
            in_type = TYPE_MSG; in_data = 64'd0; in_keep = 8'h00; in_last = 1'b1; @(posedge clk);
            @(negedge clk); in_valid_p = 1'b0;

            guard = 0;
            while (c1 < 2 || c4 < 2) begin
                @(posedge clk);
                if (out_valid_p1 && tag_valid_p1) begin
                    if (c1 == 0) t1_0 = out_data_p1; else t1_1 = out_data_p1;
                    c1 = c1 + 1;
                end
                if (out_valid_p4 && tag_valid_p4) begin
                    if (c4 == 0) t4_0 = out_data_p4; else t4_1 = out_data_p4;
                    c4 = c4 + 1;
                end
                guard = guard + 1;
                if (guard > 100) begin $display("FAIL: alt_rpc tag timeout (c1=%0d c4=%0d)", c1, c4); $finish; end
            end
            if (t1_0 !== exp_t0 || t1_1 !== exp_t1) begin
                $display("FAIL: ROUNDS_PER_CYCLE=1 tag mismatch got=%016h_%016h exp=%016h_%016h",
                         t1_0, t1_1, exp_t0, exp_t1);
                err_cnt = err_cnt + 1;
            end
            if (t4_0 !== exp_t0 || t4_1 !== exp_t1) begin
                $display("FAIL: ROUNDS_PER_CYCLE=4 tag mismatch got=%016h_%016h exp=%016h_%016h",
                         t4_0, t4_1, exp_t0, exp_t1);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    integer idx, al, pl;
    reg [63:0] kat_k0, kat_k1, kat_n0, kat_n1;

    initial begin
        rst_n          = 1'b0;
        in_valid       = 1'b0;
        in_valid_p     = 1'b0;
        in_data        = 64'd0;
        in_keep        = 8'd0;
        in_type        = 3'd0;
        in_last        = 1'b0;
        decrypt_mode   = 1'b0;
        out_ready      = 1'b1;
        bp_enable      = 1'b0;
        collect_active = 1'b0;
        err_cnt        = 0;
        test_cnt       = 0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        kat_k0 = 64'h0001020304050607;
        kat_k1 = 64'h08090A0B0C0D0E0F;
        kat_n0 = 64'h0001020304050607;
        kat_n1 = 64'h08090A0B0C0D0E0F;

        for (idx = 0; idx < 128; idx = idx + 1) begin
            ad_buf[idx] = idx[7:0];
            pt_buf[idx] = idx[7:0];
        end

        // ---------------------------------------------------------------------
        // 1. Official-format Ascon-128a v1.2 KAT vectors (Python cross-checked)
        // ---------------------------------------------------------------------
        // KAT1: AD=0, PT=0 (explicit empty AD)
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 0, 0, 1'b0, 1'b0);
        if (ref_tag0 !== 64'h7A834E6F09210957 || ref_tag1 !== 64'h067B10FD831F0078) begin
            $display("FAIL: KAT1 mismatch"); err_cnt = err_cnt + 1;
        end
        // KAT1b: AD=0, PT=0 (omitted AD beat)
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 0, 0, 1'b1, 1'b0);

        // KAT2: AD=16, PT=0
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 16, 0, 1'b0, 1'b0);
        if (ref_tag0 !== 64'h56C15EB024DE91CA || ref_tag1 !== 64'h0165362A49B31EBD) begin
            $display("FAIL: KAT2 mismatch"); err_cnt = err_cnt + 1;
        end

        // KAT3: AD=0, PT=16
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 0, 16, 1'b1, 1'b0);
        if (ref_tag0 !== 64'hB10F611B7D79278B || ref_tag1 !== 64'hD8067FC1BCDF39BE) begin
            $display("FAIL: KAT3 mismatch"); err_cnt = err_cnt + 1;
        end

        // KAT4: AD=5, PT=23
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 5, 23, 1'b0, 1'b0);
        if (ref_tag0 !== 64'hE8A066C6AB0E7AD5 || ref_tag1 !== 64'h539B2B1FCE5C28C1) begin
            $display("FAIL: KAT4 mismatch"); err_cnt = err_cnt + 1;
        end

        // KAT5: AD=16, PT=32
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 16, 32, 1'b0, 1'b0);
        if (ref_tag0 !== 64'h5CF880605D0353B9 || ref_tag1 !== 64'h840A606B6502A6AC) begin
            $display("FAIL: KAT5 mismatch"); err_cnt = err_cnt + 1;
        end

        // KAT6: AD=8, PT=8
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 8, 8, 1'b0, 1'b0);
        if (ref_tag0 !== 64'h69711093B89517C4 || ref_tag1 !== 64'hC8AAEF102B8910BA) begin
            $display("FAIL: KAT6 mismatch"); err_cnt = err_cnt + 1;
        end

        // Verify ROUNDS_PER_CYCLE=1 and ROUNDS_PER_CYCLE=4 against KAT1
        check_alt_rpc(kat_k0, kat_k1, kat_n0, kat_n1, 64'h7A834E6F09210957, 64'h067B10FD831F0078);

        // ---------------------------------------------------------------------
        // 2. Sweep partial-byte AD (1..17, 24, 32) with empty PT
        // ---------------------------------------------------------------------
        for (al = 1; al <= 17; al = al + 1) begin
            check_roundtrip(64'hFEDCBA9876543210, 64'h0123456789ABCDEF,
                            64'h1122334455667788, 64'h99AABBCCDDEEFF00,
                            al, 0, 1'b0, 1'b0);
        end
        check_roundtrip(64'hFEDCBA9876543210, 64'h0123456789ABCDEF,
                        64'h1122334455667788, 64'h99AABBCCDDEEFF00, 24, 0, 1'b0, 1'b0);
        check_roundtrip(64'hFEDCBA9876543210, 64'h0123456789ABCDEF,
                        64'h1122334455667788, 64'h99AABBCCDDEEFF00, 32, 0, 1'b0, 1'b0);

        // ---------------------------------------------------------------------
        // 3. Sweep partial-byte PT (1..32) with empty AD (both omitted & explicit)
        // ---------------------------------------------------------------------
        for (pl = 1; pl <= 32; pl = pl + 1) begin
            check_roundtrip(64'hA55A_C33C_0F0F_F0F0, 64'h1357_9BDF_2468_ACE0,
                            64'hCAFE_BABE_DEAD_BEEF, 64'h0102_0304_0506_0708,
                            0, pl, pl[0], 1'b0);
        end

        // Multi-block PT (48 and 64 bytes) with empty AD
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 0, 48, 1'b1, 1'b0);
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 0, 64, 1'b0, 1'b0);

        // ---------------------------------------------------------------------
        // 4. Combined partial AD (1..15) + partial PT (1..31) with non-trivial data
        // ---------------------------------------------------------------------
        for (idx = 0; idx < 128; idx = idx + 1) begin
            ad_buf[idx] = (idx * 37 + 11) & 8'hFF;
            pt_buf[idx] = (idx * 53 + 29) & 8'hFF;
        end
        for (al = 1; al <= 15; al = al + 1) begin
            pl = ((al * 2) % 31) + 1;
            check_roundtrip(64'h0F1E2D3C4B5A6978, 64'h8796A5B4C3D2E1F0,
                            64'h55AA55AA55AA55AA, 64'hAA55AA55AA55AA55,
                            al, pl, 1'b0, 1'b0);
        end

        // ---------------------------------------------------------------------
        // 5. Output backpressure stress test (out_ready toggling on msg & tag)
        // ---------------------------------------------------------------------
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1,  0, 32, 1'b1, 1'b1);
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 16, 45, 1'b0, 1'b1);
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 19,  7, 1'b0, 1'b1);
        check_roundtrip(kat_k0, kat_k1, kat_n0, kat_n1, 24,  0, 1'b0, 1'b1);
        bp_enable = 1'b0;

        // ---------------------------------------------------------------------
        // 6. Authentication failure tests: corrupted CT, corrupted AD, corrupted tag
        // ---------------------------------------------------------------------
        ref_ascon128a_encrypt(kat_k0, kat_k1, kat_n0, kat_n1, 13, 27);

        // 6a. Flip 1 bit in ciphertext byte 0
        for (idx = 0; idx < 27; idx = idx + 1) dec_in[idx] = ref_ct[idx];
        dec_in[0] = dec_in[0] ^ 8'h01;
        run_dut_session(1'b1, 1'b0, kat_k0, kat_k1, kat_n0, kat_n1, 13, 27, ref_tag0, ref_tag1);
        if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b0) begin
            $display("FAIL: corrupted CT[0] not rejected (valid=%b ok=%b)", dut_auth_valid, dut_auth_ok);
            err_cnt = err_cnt + 1;
        end

        // 6b. Flip 1 bit in last partial ciphertext byte (byte 26)
        for (idx = 0; idx < 27; idx = idx + 1) dec_in[idx] = ref_ct[idx];
        dec_in[26] = dec_in[26] ^ 8'h80;
        run_dut_session(1'b1, 1'b0, kat_k0, kat_k1, kat_n0, kat_n1, 13, 27, ref_tag0, ref_tag1);
        if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b0) begin
            $display("FAIL: corrupted CT[26] not rejected (valid=%b ok=%b)", dut_auth_valid, dut_auth_ok);
            err_cnt = err_cnt + 1;
        end

        // 6c. Flip 1 bit in AD
        for (idx = 0; idx < 27; idx = idx + 1) dec_in[idx] = ref_ct[idx];
        ad_buf[12] = ad_buf[12] ^ 8'h04;
        run_dut_session(1'b1, 1'b0, kat_k0, kat_k1, kat_n0, kat_n1, 13, 27, ref_tag0, ref_tag1);
        ad_buf[12] = ad_buf[12] ^ 8'h04; // restore
        if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b0) begin
            $display("FAIL: corrupted AD not rejected (valid=%b ok=%b)", dut_auth_valid, dut_auth_ok);
            err_cnt = err_cnt + 1;
        end

        // 6d. Flip 1 bit in expected tag word 0
        run_dut_session(1'b1, 1'b0, kat_k0, kat_k1, kat_n0, kat_n1, 13, 27, ref_tag0 ^ 64'h1, ref_tag1);
        if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b0) begin
            $display("FAIL: corrupted tag0 not rejected (valid=%b ok=%b)", dut_auth_valid, dut_auth_ok);
            err_cnt = err_cnt + 1;
        end

        // 6e. Flip 1 bit in expected tag word 1 (with backpressure active!)
        bp_enable = 1'b1;
        run_dut_session(1'b1, 1'b0, kat_k0, kat_k1, kat_n0, kat_n1, 13, 27, ref_tag0, ref_tag1 ^ 64'h8000000000000000);
        bp_enable = 1'b0;
        if (dut_auth_valid !== 1'b1 || dut_auth_ok !== 1'b0) begin
            $display("FAIL: corrupted tag1 not rejected (valid=%b ok=%b)", dut_auth_valid, dut_auth_ok);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS (%0d AEAD roundtrip cases + KAT + tamper + backpressure + RPC=1/4 checks)", test_cnt);
        end else begin
            $display("FAIL (%0d errors)", err_cnt);
        end
        $finish;
    end
endmodule
