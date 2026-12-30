`timescale 1ns/1ps

// =============================================================================
// ascon128a_aead.v
// Authentic Ascon-128a (Ascon v1.2 specification, NIST LWC winner)
// Authenticated Encryption with Associated Data (AEAD) Hardware Core
//
// Specification parameters (Ascon-128a v1.2, big-endian byte ordering):
//   - State width:  320 bits (five 64-bit words: x0, x1, x2, x3, x4)
//   - Key size:     128 bits (K0 || K1)
//   - Nonce size:   128 bits (N0 || N1)
//   - Tag size:     128 bits (T0 || T1)
//   - Rate:         128 bits (16 bytes = two 64-bit words x0, x1 per block)
//   - Capacity:     192 bits (x2, x3, x4)
//   - Rounds:       a = 12 (initialization & finalization), b = 8 (AD & MSG)
//   - IV:           64'h80800c0800000000 (k=0x80, r=0x80, a=0x0c, b=0x08, 0^32)
//   - Padding:      1 || 0* (byte 0x80 followed by 0x00 bytes, big-endian)
//   - Domain sep:   x4 ^= 64'h0000000000000001 after AD phase
//   - Finalization: (x2, x3) ^= (K0, K1), p^12, Tag = (x3 ^ K0) || (x4 ^ K1)
//
// Architecture:
//   - Parameterized unrolled Ascon permutation (default ROUNDS_PER_CYCLE = 2,
//     valid values: 1, 2, 4). At default 2 rounds/cycle, p^12 completes in
//     6 cycles and p^8 completes in 4 cycles.
//   - 64-bit streaming ready/valid input and output interfaces with per-byte
//     keep masks (big-endian: in_keep[7] = byte 0 = in_data[63:56], ...,
//     in_keep[0] = byte 7 = in_data[7:0]).
//   - Supports encryption and decryption, empty/partial/multi-block AD and
//     message payloads, output backpressure, and constant-time 128-bit tag
//     verification.
//
// Streaming Input Protocol (per AEAD packet):
//   1. TYPE_KEY   (3'd0): 2 beats (K0, then K1). decrypt_mode latched on beat 0.
//   2. TYPE_NONCE (3'd1): 2 beats (N0, then N1).
//   3. TYPE_AD    (3'd2): 0 or more beats. Empty AD may be sent as 1 beat with
//                         in_keep=8'h00, in_last=1, or omitted by proceeding
//                         directly to TYPE_MSG.
//   4. TYPE_MSG   (3'd3): 1 or more beats (PT on encrypt, CT on decrypt).
//                         For empty message, send 1 beat with in_keep=8'h00,
//                         in_last=1 (emits no message output beat).
//   5. TYPE_TAG   (3'd4): Decrypt mode only: 2 beats of expected tag (T0, T1).
//
// Streaming Output Protocol (per AEAD packet):
//   - Message beats (tag_valid=0): 1 beat per non-empty TYPE_MSG beat (invalid
//     trailing bytes masked to 0), out_last=1 on final message beat.
//   - Tag beats (tag_valid=1): 2 beats (T0 with out_last=0, T1 with out_last=1,
//     out_keep=8'hFF). On decrypt mode, auth_valid=1 and auth_ok indicates
//     constant-time 128-bit tag equality on the second tag beat.
// =============================================================================

module ascon_round (
    input  wire [63:0] x0_in,
    input  wire [63:0] x1_in,
    input  wire [63:0] x2_in,
    input  wire [63:0] x3_in,
    input  wire [63:0] x4_in,
    input  wire [3:0]  round_idx,
    output wire [63:0] x0_out,
    output wire [63:0] x1_out,
    output wire [63:0] x2_out,
    output wire [63:0] x3_out,
    output wire [63:0] x4_out
);
    // 1. Constant addition layer p_C: c_r = ((0xF - r) << 4) | r
    wire [7:0]  rc = {~round_idx, round_idx};
    wire [63:0] c2 = {x2_in[63:8], x2_in[7:0] ^ rc};

    // 2. Substitution layer p_S: 5-bit bit-sliced affine + Chi S-box across 64 lanes
    wire [63:0] a0 = x0_in ^ x4_in;
    wire [63:0] a1 = x1_in;
    wire [63:0] a2 = c2    ^ x1_in;
    wire [63:0] a3 = x3_in;
    wire [63:0] a4 = x4_in ^ x3_in;

    wire [63:0] t0 = (~a0) & a1;
    wire [63:0] t1 = (~a1) & a2;
    wire [63:0] t2 = (~a2) & a3;
    wire [63:0] t3 = (~a3) & a4;
    wire [63:0] t4 = (~a4) & a0;

    wire [63:0] b0 = a0 ^ t1;
    wire [63:0] b1 = a1 ^ t2;
    wire [63:0] b2 = a2 ^ t3;
    wire [63:0] b3 = a3 ^ t4;
    wire [63:0] b4 = a4 ^ t0;

    wire [63:0] s0 = b0 ^ b4;
    wire [63:0] s1 = b1 ^ b0;
    wire [63:0] s2 = ~b2;
    wire [63:0] s3 = b3 ^ b2;
    wire [63:0] s4 = b4;

    // 3. Linear diffusion layer p_L
    assign x0_out = s0 ^ {s0[18:0], s0[63:19]} ^ {s0[27:0], s0[63:28]};
    assign x1_out = s1 ^ {s1[60:0], s1[63:61]} ^ {s1[38:0], s1[63:39]};
    assign x2_out = s2 ^ {s2[0],    s2[63:1]}  ^ {s2[5:0],  s2[63:6]};
    assign x3_out = s3 ^ {s3[9:0],  s3[63:10]} ^ {s3[16:0], s3[63:17]};
    assign x4_out = s4 ^ {s4[6:0],  s4[63:7]}  ^ {s4[40:0], s4[63:41]};
endmodule


module ascon128a_aead #(
    parameter ROUNDS_PER_CYCLE = 2
) (
    input  wire        clk,
    input  wire        rst_n,

    // Streaming input interface
    input  wire        in_valid,
    output reg         in_ready,
    input  wire [63:0] in_data,
    input  wire [7:0]  in_keep,
    input  wire [2:0]  in_type,
    input  wire        in_last,
    input  wire        decrypt_mode,

    // Streaming output interface
    output wire        out_valid,
    input  wire        out_ready,
    output wire [63:0] out_data,
    output wire [7:0]  out_keep,
    output wire        out_last,
    output wire        tag_valid,
    output wire        auth_valid,
    output wire        auth_ok,
    output wire        busy
);
    // Input segment types
    localparam [2:0] TYPE_KEY   = 3'd0;
    localparam [2:0] TYPE_NONCE = 3'd1;
    localparam [2:0] TYPE_AD    = 3'd2;
    localparam [2:0] TYPE_MSG   = 3'd3;
    localparam [2:0] TYPE_TAG   = 3'd4;

    // Ascon-128a v1.2 initialization vector (k=128, r=128, a=12, b=8)
    localparam [63:0] ASCON128A_IV = 64'h80800c0800000000;
    localparam [63:0] PAD_MSB_BYTE = 64'h8000000000000000;

    // Permutation loop bounds (valid ROUNDS_PER_CYCLE: 1, 2, 4)
    localparam [3:0] RPC_STEP   = ROUNDS_PER_CYCLE;
    localparam [3:0] LAST_ROUND = 4'd12 - RPC_STEP;

    // FSM states
    localparam [3:0] ST_IDLE       = 4'd0;
    localparam [3:0] ST_KEY1       = 4'd1;
    localparam [3:0] ST_NONCE0     = 4'd2;
    localparam [3:0] ST_NONCE1     = 4'd3;
    localparam [3:0] ST_PERM_INIT  = 4'd4;
    localparam [3:0] ST_AD         = 4'd5;
    localparam [3:0] ST_PERM_AD    = 4'd6;
    localparam [3:0] ST_MSG        = 4'd7;
    localparam [3:0] ST_PERM_MSG   = 4'd8;
    localparam [3:0] ST_PERM_FINAL = 4'd9;
    localparam [3:0] ST_TAG_IN0    = 4'd10;
    localparam [3:0] ST_TAG_IN1    = 4'd11;
    localparam [3:0] ST_TAG_OUT0   = 4'd12;
    localparam [3:0] ST_TAG_OUT1   = 4'd13;
    localparam [3:0] ST_DONE       = 4'd14;

    // Core state registers
    reg [3:0]  state;
    reg [3:0]  round_cnt;
    reg        dec_mode;
    reg        word_idx;      // 0: x0 (first 8B of 16B rate), 1: x1 (second 8B)
    reg        ad_seen;       // 1 if at least one AD byte/beat was absorbed
    reg        ad_last_perm;  // 1 if current AD p^8 is the final AD block
    reg        pad_pending;   // 1 if a 16B-aligned final block still needs 0x80 pad

    reg [63:0] x0, x1, x2, x3, x4;
    reg [63:0] k0, k1;
    reg [63:0] exp_tag0, exp_tag1;

    // Registered streaming output buffer
    reg        out_valid_r;
    reg [63:0] out_data_r;
    reg [7:0]  out_keep_r;
    reg        out_last_r;
    reg        tag_valid_r;
    reg        auth_valid_r;
    reg        auth_ok_r;

    assign out_valid  = out_valid_r;
    assign out_data   = out_data_r;
    assign out_keep   = out_keep_r;
    assign out_last   = out_last_r;
    assign tag_valid  = tag_valid_r;
    assign auth_valid = auth_valid_r;
    assign auth_ok    = auth_ok_r;
    assign busy       = (state != ST_IDLE) || out_valid_r;

    // -------------------------------------------------------------------------
    // Unrolled Ascon permutation chain (ROUNDS_PER_CYCLE rounds per clock)
    // -------------------------------------------------------------------------
    wire [63:0] p_x0 [0:ROUNDS_PER_CYCLE];
    wire [63:0] p_x1 [0:ROUNDS_PER_CYCLE];
    wire [63:0] p_x2 [0:ROUNDS_PER_CYCLE];
    wire [63:0] p_x3 [0:ROUNDS_PER_CYCLE];
    wire [63:0] p_x4 [0:ROUNDS_PER_CYCLE];

    assign p_x0[0] = x0;
    assign p_x1[0] = x1;
    assign p_x2[0] = x2;
    assign p_x3[0] = x3;
    assign p_x4[0] = x4;

    genvar gi;
    generate
        for (gi = 0; gi < ROUNDS_PER_CYCLE; gi = gi + 1) begin : gen_round
            localparam [3:0] R_OFF = gi;
            wire [3:0] r_idx = round_cnt + R_OFF;
            ascon_round u_round (
                .x0_in    (p_x0[gi]),
                .x1_in    (p_x1[gi]),
                .x2_in    (p_x2[gi]),
                .x3_in    (p_x3[gi]),
                .x4_in    (p_x4[gi]),
                .round_idx(r_idx),
                .x0_out   (p_x0[gi+1]),
                .x1_out   (p_x1[gi+1]),
                .x2_out   (p_x2[gi+1]),
                .x3_out   (p_x3[gi+1]),
                .x4_out   (p_x4[gi+1])
            );
        end
    endgenerate

    wire [63:0] p_x0_end = p_x0[ROUNDS_PER_CYCLE];
    wire [63:0] p_x1_end = p_x1[ROUNDS_PER_CYCLE];
    wire [63:0] p_x2_end = p_x2[ROUNDS_PER_CYCLE];
    wire [63:0] p_x3_end = p_x3[ROUNDS_PER_CYCLE];
    wire [63:0] p_x4_end = p_x4[ROUNDS_PER_CYCLE];

    // -------------------------------------------------------------------------
    // Byte masking, 0x80 padding, and rate absorb/squeeze datapath
    // -------------------------------------------------------------------------
    wire [63:0] data_mask = {
        {8{in_keep[7]}}, {8{in_keep[6]}}, {8{in_keep[5]}}, {8{in_keep[4]}},
        {8{in_keep[3]}}, {8{in_keep[2]}}, {8{in_keep[1]}}, {8{in_keep[0]}}
    };

    // Place 0x80 pad byte at the first zero-keep byte lane (MSB-first)
    wire [63:0] pad_mask = {
        (~in_keep[7]),                 7'd0,
        ( in_keep[7] & ~in_keep[6]),   7'd0,
        ( in_keep[6] & ~in_keep[5]),   7'd0,
        ( in_keep[5] & ~in_keep[4]),   7'd0,
        ( in_keep[4] & ~in_keep[3]),   7'd0,
        ( in_keep[3] & ~in_keep[2]),   7'd0,
        ( in_keep[2] & ~in_keep[1]),   7'd0,
        ( in_keep[1] & ~in_keep[0]),   7'd0
    };

    wire [63:0] s_cur        = word_idx ? x1 : x0;
    wire [63:0] m_masked     = in_data & data_mask;
    wire [63:0] msg_out_word = (s_cur ^ m_masked) & data_mask;

    wire [63:0] pad_eff      = in_last ? pad_mask : 64'd0;
    wire [63:0] s_next_enc   = s_cur ^ m_masked ^ pad_eff;
    wire [63:0] s_next_dec   = ((s_cur & ~data_mask) | m_masked) ^ pad_eff;
    wire [63:0] s_next_msg   = dec_mode ? s_next_dec : s_next_enc;

    // Constant-time 128-bit tag verification (evaluated across all 128 bits)
    wire [63:0] tag_diff     = (x3 ^ exp_tag0) | (x4 ^ exp_tag1);
    wire        tag_match    = (tag_diff == 64'd0);

    // Output buffer acceptance condition
    wire out_can_push = (!out_valid_r) || out_ready;

    // Combinational input ready (never depends on in_valid)
    always @(*) begin
        case (state)
            ST_IDLE,
            ST_KEY1,
            ST_NONCE0,
            ST_NONCE1,
            ST_AD,
            ST_TAG_IN0,
            ST_TAG_IN1: in_ready = 1'b1;
            ST_MSG:     in_ready = out_can_push;
            default:    in_ready = 1'b0;
        endcase
    end

    wire in_fire = in_valid && in_ready;

    // -------------------------------------------------------------------------
    // Main AEAD control FSM & state updates
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            round_cnt    <= 4'd0;
            dec_mode     <= 1'b0;
            word_idx     <= 1'b0;
            ad_seen      <= 1'b0;
            ad_last_perm <= 1'b0;
            pad_pending  <= 1'b0;
            x0           <= 64'd0;
            x1           <= 64'd0;
            x2           <= 64'd0;
            x3           <= 64'd0;
            x4           <= 64'd0;
            k0           <= 64'd0;
            k1           <= 64'd0;
            exp_tag0     <= 64'd0;
            exp_tag1     <= 64'd0;
            out_valid_r  <= 1'b0;
            out_data_r   <= 64'd0;
            out_keep_r   <= 8'd0;
            out_last_r   <= 1'b0;
            tag_valid_r  <= 1'b0;
            auth_valid_r <= 1'b0;
            auth_ok_r    <= 1'b0;
        end else begin
            // Clear output buffer when downstream accepts the beat
            if (out_valid_r && out_ready) begin
                out_valid_r  <= 1'b0;
                out_last_r   <= 1'b0;
                tag_valid_r  <= 1'b0;
                auth_valid_r <= 1'b0;
                auth_ok_r    <= 1'b0;
            end

            case (state)
                // -------------------------------------------------------------
                // Load 128-bit Key and 128-bit Nonce
                // -------------------------------------------------------------
                ST_IDLE: begin
                    if (in_fire && (in_type == TYPE_KEY)) begin
                        k0           <= in_data;
                        dec_mode     <= decrypt_mode;
                        word_idx     <= 1'b0;
                        ad_seen      <= 1'b0;
                        ad_last_perm <= 1'b0;
                        pad_pending  <= 1'b0;
                        state        <= ST_KEY1;
                    end
                end

                ST_KEY1: begin
                    if (in_fire && (in_type == TYPE_KEY)) begin
                        k1    <= in_data;
                        state <= ST_NONCE0;
                    end
                end

                ST_NONCE0: begin
                    if (in_fire && (in_type == TYPE_NONCE)) begin
                        x0    <= ASCON128A_IV;
                        x1    <= k0;
                        x2    <= k1;
                        x3    <= in_data;
                        state <= ST_NONCE1;
                    end
                end

                ST_NONCE1: begin
                    if (in_fire && (in_type == TYPE_NONCE)) begin
                        x4        <= in_data;
                        round_cnt <= 4'd0;
                        state     <= ST_PERM_INIT;
                    end
                end

                // -------------------------------------------------------------
                // Initialization: p^12 followed by (x3, x4) ^= (K0, K1)
                // -------------------------------------------------------------
                ST_PERM_INIT: begin
                    x0 <= p_x0_end;
                    x1 <= p_x1_end;
                    x2 <= p_x2_end;
                    if (round_cnt == LAST_ROUND) begin
                        x3           <= p_x3_end ^ k0;
                        x4           <= p_x4_end ^ k1;
                        word_idx     <= 1'b0;
                        ad_seen      <= 1'b0;
                        ad_last_perm <= 1'b0;
                        pad_pending  <= 1'b0;
                        state        <= ST_AD;
                    end else begin
                        x3        <= p_x3_end;
                        x4        <= p_x4_end;
                        round_cnt <= round_cnt + RPC_STEP;
                    end
                end

                // -------------------------------------------------------------
                // Associated Data absorption (128-bit rate, p^8 per block)
                // -------------------------------------------------------------
                ST_AD: begin
                    if (in_fire && (in_type == TYPE_AD)) begin
                        if (!ad_seen && !word_idx && (in_keep == 8'h00) && in_last) begin
                            // Explicit empty AD: skip permutation, apply domain separation
                            x4       <= x4 ^ 64'd1;
                            word_idx <= 1'b0;
                            state    <= ST_MSG;
                        end else if (!word_idx) begin
                            ad_seen <= 1'b1;
                            if (!in_last) begin
                                x0       <= x0 ^ m_masked;
                                word_idx <= 1'b1;
                            end else if (in_keep == 8'hFF) begin
                                // 8-byte final AD beat: pad byte goes to MSB of x1
                                x0           <= x0 ^ in_data;
                                x1           <= x1 ^ PAD_MSB_BYTE;
                                ad_last_perm <= 1'b1;
                                pad_pending  <= 1'b0;
                                round_cnt    <= 4'd4;
                                state        <= ST_PERM_AD;
                            end else begin
                                // 0..7-byte final AD beat in word 0
                                x0           <= x0 ^ m_masked ^ pad_mask;
                                ad_last_perm <= 1'b1;
                                pad_pending  <= 1'b0;
                                round_cnt    <= 4'd4;
                                state        <= ST_PERM_AD;
                            end
                        end else begin
                            // word_idx == 1 (second 64-bit word of 128-bit AD block)
                            ad_seen  <= 1'b1;
                            word_idx <= 1'b0;
                            if (!in_last) begin
                                x1           <= x1 ^ m_masked;
                                ad_last_perm <= 1'b0;
                                pad_pending  <= 1'b0;
                                round_cnt    <= 4'd4;
                                state        <= ST_PERM_AD;
                            end else if (in_keep == 8'hFF) begin
                                // Exact 16-byte multiple: run p^8, then extra 0x80 block + p^8
                                x1           <= x1 ^ in_data;
                                ad_last_perm <= 1'b1;
                                pad_pending  <= 1'b1;
                                round_cnt    <= 4'd4;
                                state        <= ST_PERM_AD;
                            end else begin
                                // 0..7-byte final AD beat in word 1
                                x1           <= x1 ^ m_masked ^ pad_mask;
                                ad_last_perm <= 1'b1;
                                pad_pending  <= 1'b0;
                                round_cnt    <= 4'd4;
                                state        <= ST_PERM_AD;
                            end
                        end
                    end else if (in_fire && (in_type == TYPE_MSG) && !ad_seen && !word_idx) begin
                        // Omitted empty AD: apply domain separation and process first MSG beat
                        x4 <= x4 ^ 64'd1;
                        x0 <= s_next_msg;
                        if (in_keep != 8'h00) begin
                            out_valid_r  <= 1'b1;
                            out_data_r   <= msg_out_word;
                            out_keep_r   <= in_keep;
                            out_last_r   <= in_last;
                            tag_valid_r  <= 1'b0;
                            auth_valid_r <= 1'b0;
                            auth_ok_r    <= 1'b0;
                        end
                        if (!in_last) begin
                            word_idx <= 1'b1;
                            state    <= ST_MSG;
                        end else begin
                            if (in_keep == 8'hFF) begin
                                x1 <= x1 ^ PAD_MSB_BYTE;
                            end
                            x2        <= x2 ^ k0;
                            x3        <= x3 ^ k1;
                            round_cnt <= 4'd0;
                            state     <= ST_PERM_FINAL;
                        end
                    end
                end

                ST_PERM_AD: begin
                    if (round_cnt == LAST_ROUND) begin
                        if (pad_pending) begin
                            // Absorb extra 0x80 padding block after 16B-aligned AD
                            x0          <= p_x0_end ^ PAD_MSB_BYTE;
                            x1          <= p_x1_end;
                            x2          <= p_x2_end;
                            x3          <= p_x3_end;
                            x4          <= p_x4_end;
                            pad_pending <= 1'b0;
                            round_cnt   <= 4'd4;
                        end else if (ad_last_perm) begin
                            // AD finished: apply domain separation x4 ^= 1
                            x0       <= p_x0_end;
                            x1       <= p_x1_end;
                            x2       <= p_x2_end;
                            x3       <= p_x3_end;
                            x4       <= p_x4_end ^ 64'd1;
                            word_idx <= 1'b0;
                            state    <= ST_MSG;
                        end else begin
                            x0       <= p_x0_end;
                            x1       <= p_x1_end;
                            x2       <= p_x2_end;
                            x3       <= p_x3_end;
                            x4       <= p_x4_end;
                            word_idx <= 1'b0;
                            state    <= ST_AD;
                        end
                    end else begin
                        x0        <= p_x0_end;
                        x1        <= p_x1_end;
                        x2        <= p_x2_end;
                        x3        <= p_x3_end;
                        x4        <= p_x4_end;
                        round_cnt <= round_cnt + RPC_STEP;
                    end
                end

                // -------------------------------------------------------------
                // Plaintext encryption / Ciphertext decryption (128-bit rate)
                // -------------------------------------------------------------
                ST_MSG: begin
                    if (in_fire && (in_type == TYPE_MSG)) begin
                        if (in_keep != 8'h00) begin
                            out_valid_r  <= 1'b1;
                            out_data_r   <= msg_out_word;
                            out_keep_r   <= in_keep;
                            out_last_r   <= in_last;
                            tag_valid_r  <= 1'b0;
                            auth_valid_r <= 1'b0;
                            auth_ok_r    <= 1'b0;
                        end

                        if (!word_idx) begin
                            x0 <= s_next_msg;
                            if (!in_last) begin
                                word_idx <= 1'b1;
                            end else begin
                                // 0..8 byte final block: no p^8, finalize directly
                                if (in_keep == 8'hFF) begin
                                    x1 <= x1 ^ PAD_MSB_BYTE;
                                end
                                x2        <= x2 ^ k0;
                                x3        <= x3 ^ k1;
                                round_cnt <= 4'd0;
                                state     <= ST_PERM_FINAL;
                            end
                        end else begin
                            x1       <= s_next_msg;
                            word_idx <= 1'b0;
                            if (!in_last) begin
                                // Full 16-byte block with more message following
                                pad_pending <= 1'b0;
                                round_cnt   <= 4'd4;
                                state       <= ST_PERM_MSG;
                            end else if (in_keep == 8'hFF) begin
                                // 16-byte aligned final block: p^8, then 0x80 pad + finalize
                                pad_pending <= 1'b1;
                                round_cnt   <= 4'd4;
                                state       <= ST_PERM_MSG;
                            end else begin
                                // 9..15 byte final block: no p^8, finalize directly
                                x2        <= x2 ^ k0;
                                x3        <= x3 ^ k1;
                                round_cnt <= 4'd0;
                                state     <= ST_PERM_FINAL;
                            end
                        end
                    end
                end

                ST_PERM_MSG: begin
                    if (round_cnt == LAST_ROUND) begin
                        if (pad_pending) begin
                            // Final 0-byte pad (x0 ^= 0x80..) + finalization key XOR (x2,x3) ^= K
                            x0          <= p_x0_end ^ PAD_MSB_BYTE;
                            x1          <= p_x1_end;
                            x2          <= p_x2_end ^ k0;
                            x3          <= p_x3_end ^ k1;
                            x4          <= p_x4_end;
                            pad_pending <= 1'b0;
                            round_cnt   <= 4'd0;
                            state       <= ST_PERM_FINAL;
                        end else begin
                            x0       <= p_x0_end;
                            x1       <= p_x1_end;
                            x2       <= p_x2_end;
                            x3       <= p_x3_end;
                            x4       <= p_x4_end;
                            word_idx <= 1'b0;
                            state    <= ST_MSG;
                        end
                    end else begin
                        x0        <= p_x0_end;
                        x1        <= p_x1_end;
                        x2        <= p_x2_end;
                        x3        <= p_x3_end;
                        x4        <= p_x4_end;
                        round_cnt <= round_cnt + RPC_STEP;
                    end
                end

                // -------------------------------------------------------------
                // Finalization: p^12 followed by Tag = (x3 ^ K0) || (x4 ^ K1)
                // -------------------------------------------------------------
                ST_PERM_FINAL: begin
                    x0 <= p_x0_end;
                    x1 <= p_x1_end;
                    x2 <= p_x2_end;
                    if (round_cnt == LAST_ROUND) begin
                        x3 <= p_x3_end ^ k0;
                        x4 <= p_x4_end ^ k1;
                        if (dec_mode) begin
                            state <= ST_TAG_IN0;
                        end else begin
                            state <= ST_TAG_OUT0;
                        end
                    end else begin
                        x3        <= p_x3_end;
                        x4        <= p_x4_end;
                        round_cnt <= round_cnt + RPC_STEP;
                    end
                end

                // -------------------------------------------------------------
                // Load expected 128-bit authentication tag (decrypt mode)
                // -------------------------------------------------------------
                ST_TAG_IN0: begin
                    if (in_fire && (in_type == TYPE_TAG)) begin
                        exp_tag0 <= in_data;
                        state    <= ST_TAG_IN1;
                    end
                end

                ST_TAG_IN1: begin
                    if (in_fire && (in_type == TYPE_TAG)) begin
                        exp_tag1 <= in_data;
                        state    <= ST_TAG_OUT0;
                    end
                end

                // -------------------------------------------------------------
                // Emit 128-bit tag (2 x 64-bit beats) + auth_ok on decrypt
                // -------------------------------------------------------------
                ST_TAG_OUT0: begin
                    if (out_can_push) begin
                        out_valid_r  <= 1'b1;
                        out_data_r   <= x3;
                        out_keep_r   <= 8'hFF;
                        out_last_r   <= 1'b0;
                        tag_valid_r  <= 1'b1;
                        auth_valid_r <= 1'b0;
                        auth_ok_r    <= 1'b0;
                        state        <= ST_TAG_OUT1;
                    end
                end

                ST_TAG_OUT1: begin
                    if (out_can_push) begin
                        out_valid_r  <= 1'b1;
                        out_data_r   <= x4;
                        out_keep_r   <= 8'hFF;
                        out_last_r   <= 1'b1;
                        tag_valid_r  <= 1'b1;
                        auth_valid_r <= dec_mode;
                        auth_ok_r    <= dec_mode ? tag_match : 1'b0;
                        state        <= ST_DONE;
                    end
                end

                ST_DONE: begin
                    if (out_can_push) begin
                        state <= ST_IDLE;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
