// Reed-Solomon RS(255,239) codec front end over GF(2^8) (primitive polynomial x^8+x^4+x^3+x^2+1,
// 0x11D, alpha = 2), generator g(x) = prod_{i=0..15} (x - alpha^i) -- the common t = 8 code.
//
// Encoder (systematic, one symbol per cycle): feed 239 message symbols (enc_in_valid while
// enc_in_ready); the codeword streams out on enc_out_* -- the message symbols pass through,
// then the 16 parity symbols follow (enc_in_ready low meanwhile); enc_out_last marks symbol 255.
// Polynomial division by g(x) in a 16-symbol LFSR with constant GF multipliers.
//
// Syndrome checker (one symbol per cycle): feed 255 received symbols (first = highest degree);
// S_j = r(alpha^j), j = 0..15, by Horner's rule. After the last symbol syn_valid pulses with
// syn_err = any S_j != 0, and all 16 syndromes are latched for readout through syn_sel/syn_val
// (they would feed a Berlekamp-Massey decoder).
module rs255_encsyn (
    input  logic       clk,
    input  logic       rst,
    // encoder
    input  logic       enc_in_valid,
    input  logic [7:0] enc_in_sym,
    output logic       enc_in_ready,
    output logic       enc_out_valid,
    output logic [7:0] enc_out_sym,
    output logic       enc_out_last,
    // syndrome checker
    input  logic       dec_in_valid,
    input  logic [7:0] dec_in_sym,
    output logic       syn_valid,
    output logic       syn_err,
    input  logic [3:0] syn_sel,
    output logic [7:0] syn_val
);
    localparam int N = 255, K = 239, NP = N - K;

    function automatic logic [7:0] gf_mul(input logic [7:0] a, input logic [7:0] b);
        logic [7:0] r, x;
        r = '0; x = a;
        for (int i = 0; i < 8; i++) begin
            if (b[i]) r ^= x;
            x = {x[6:0], 1'b0} ^ (x[7] ? 8'h1d : 8'h00);
        end
        return r;
    endfunction
    function automatic logic [7:0] gf_pow2(input int e);          // alpha^e
        logic [7:0] r;
        r = 8'd1;
        for (int i = 0; i < e; i++) r = gf_mul(r, 8'd2);
        return r;
    endfunction
    function automatic logic [7:0] gen_coef(input int i);          // g(x) coefficient of x^i
        case (i)
            0: gen_coef = 8'd59;   1: gen_coef = 8'd36;   2: gen_coef = 8'd50;   3: gen_coef = 8'd98;
            4: gen_coef = 8'd229;  5: gen_coef = 8'd41;   6: gen_coef = 8'd65;   7: gen_coef = 8'd163;
            8: gen_coef = 8'd8;    9: gen_coef = 8'd30;  10: gen_coef = 8'd209; 11: gen_coef = 8'd68;
           12: gen_coef = 8'd189; 13: gen_coef = 8'd104; 14: gen_coef = 8'd13;  15: gen_coef = 8'd59;
           default: gen_coef = 8'd1;
        endcase
    endfunction

    // ------------------------------------------------------------ encoder
    logic [NP-1:0][7:0] lfsr;
    logic [7:0]         ecnt;           // symbols of the current codeword so far
    wire                in_msg = ecnt < 8'(K);
    wire                take   = in_msg && enc_in_valid;
    wire  [7:0]         fb     = enc_in_sym ^ lfsr[NP-1];
    assign enc_in_ready = in_msg;

    always_ff @(posedge clk) begin
        if (rst) begin
            ecnt <= '0; lfsr <= '0; enc_out_valid <= 1'b0; enc_out_last <= 1'b0; enc_out_sym <= '0;
        end else if (take) begin                    // message symbol: divide, pass through
            for (int i = NP - 1; i > 0; i--) lfsr[i] <= lfsr[i-1] ^ gf_mul(fb, gen_coef(i));
            lfsr[0]       <= gf_mul(fb, gen_coef(0));
            enc_out_valid <= 1'b1;
            enc_out_sym   <= enc_in_sym;
            enc_out_last  <= 1'b0;
            ecnt          <= ecnt + 1'b1;
        end else if (!in_msg) begin                 // parity symbols, highest first
            lfsr          <= {lfsr[NP-2:0], 8'h00};
            enc_out_valid <= 1'b1;
            enc_out_sym   <= lfsr[NP-1];
            enc_out_last  <= ecnt == 8'(N - 1);
            ecnt          <= (ecnt == 8'(N - 1)) ? 8'd0 : ecnt + 1'b1;
        end else begin
            enc_out_valid <= 1'b0;
            enc_out_last  <= 1'b0;
        end
    end

    // ------------------------------------------------------------ syndromes
    logic [NP-1:0][7:0] syn, syn_q;
    logic [7:0]         dcnt;
    always_ff @(posedge clk) begin
        if (rst) begin
            dcnt <= '0; syn <= '0; syn_q <= '0; syn_valid <= 1'b0; syn_err <= 1'b0;
        end else begin
            syn_valid <= 1'b0;
            if (dec_in_valid) begin
                logic [NP-1:0][7:0] nxt;
                for (int j = 0; j < NP; j++)
                    nxt[j] = gf_mul((dcnt == 0) ? 8'h00 : syn[j], gf_pow2(j)) ^ dec_in_sym;
                syn <= nxt;
                if (dcnt == 8'(N - 1)) begin
                    dcnt      <= '0;
                    syn_q     <= nxt;
                    syn_valid <= 1'b1;
                    syn_err   <= |nxt;
                end else
                    dcnt <= dcnt + 1'b1;
            end
        end
    end
    assign syn_val = syn_q[syn_sel];
endmodule
