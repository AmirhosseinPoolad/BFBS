// Classic McEliece / Niederreiter systematic GF(2) linear-code encoder
// Computes ciphertext c = (c_sys, p) in a single combinational cycle between
// input and output registers:
//   c_sys = m ^ e_m              (K-bit systematic message part)
//   p     = (P * m) ^ e_p        (M-bit parity part over GF(2))
// where P is a dense M x K binary public-key parity matrix.
//
// Host interface (83 I/O bits total):
//   msg_we + widx[3:0] + wdata[31:0] : write 32-bit message words (0 .. K/32-1)
//   err_we + widx[5:0] + wdata[31:0] : write 32-bit error words
//                                      0 .. K/32-1      -> e_m
//                                      K/32 .. (K+M)/32-1 -> e_p
//   enc_en                           : latch encoded ciphertext in 1 cycle
//   out_valid                        : pulses high the cycle after enc_en
//   rd_widx[5:0] -> rd_data[31:0]    : read 32-bit ciphertext words
//                                      0 .. K/32-1      -> c_sys
//                                      K/32 .. (K+M)/32-1 -> p
//   ct_parity                        : overall XOR parity of all K+M ciphertext bits

module mceliece_gf2_enc #(
    parameter K = 512,
    parameter M = 1024
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        msg_we,
    input  wire        err_we,
    input  wire [5:0]  widx,
    input  wire [31:0] wdata,
    input  wire        enc_en,
    output reg         out_valid,
    input  wire [5:0]  rd_widx,
    output wire [31:0] rd_data,
    output wire        ct_parity
);
    localparam MSG_WORDS = K >> 5;
    localparam PAR_WORDS = M >> 5;
    localparam CT_WORDS  = MSG_WORDS + PAR_WORDS;

    // Input and output state registers
    reg [K-1:0] msg_reg;
    reg [K-1:0] err_m_reg;
    reg [M-1:0] err_p_reg;
    reg [K-1:0] sys_reg;
    reg [M-1:0] p_reg;

    // Single-cycle combinational GF(2) matrix-vector product: parity_comb = P * msg_reg
    // Dense deterministic public-key parity matrix P[r][c] generated 32 bits per column
    // word via 32-bit Murmur3 finalizer (no / or % operators).
    wire [M-1:0] parity_comb;
    genvar r, cw;
    generate
        for (r = 0; r < M; r = r + 1) begin : gen_parity_row
            wire [MSG_WORDS-1:0] word_par;
            for (cw = 0; cw < MSG_WORDS; cw = cw + 1) begin : gen_col_word
                localparam [31:0] R32  = r + 1;
                localparam [31:0] CW32 = cw + 1;
                localparam [31:0] H0   = (R32 * 32'h9e3779b1) ^ (CW32 * 32'h85ebca77);
                localparam [31:0] H1   = (H0 ^ (H0 >> 16)) * 32'h85ebca6b;
                localparam [31:0] H2   = (H1 ^ (H1 >> 13)) * 32'hc2b2ae35;
                localparam [31:0] MASK = H2 ^ (H2 >> 16);
                assign word_par[cw] = ^(msg_reg[cw*32 +: 32] & MASK);
            end
            assign parity_comb[r] = ^word_par;
        end
    endgenerate

    // Sequential load of message/error words and 1-cycle encode latch
    integer wi;
    always @(posedge clk) begin
        if (rst) begin
            msg_reg   <= {K{1'b0}};
            err_m_reg <= {K{1'b0}};
            err_p_reg <= {M{1'b0}};
            sys_reg   <= {K{1'b0}};
            p_reg     <= {M{1'b0}};
            out_valid <= 1'b0;
        end else begin
            if (msg_we) begin
                for (wi = 0; wi < MSG_WORDS; wi = wi + 1) begin
                    if ({26'd0, widx[3:0]} == wi) begin
                        msg_reg[wi*32 +: 32] <= wdata;
                    end
                end
            end

            if (err_we) begin
                for (wi = 0; wi < MSG_WORDS; wi = wi + 1) begin
                    if ({26'd0, widx} == wi) begin
                        err_m_reg[wi*32 +: 32] <= wdata;
                    end
                end
                for (wi = 0; wi < PAR_WORDS; wi = wi + 1) begin
                    if ({26'd0, widx} == (MSG_WORDS + wi)) begin
                        err_p_reg[wi*32 +: 32] <= wdata;
                    end
                end
            end

            out_valid <= enc_en;
            if (enc_en) begin
                sys_reg <= msg_reg ^ err_m_reg;
                p_reg   <= parity_comb ^ err_p_reg;
            end
        end
    end

    // Ciphertext readback mux and overall XOR parity
    wire [K+M-1:0] ct_all;
    assign ct_all = {p_reg, sys_reg};
    assign ct_parity = ^ct_all;

    reg [31:0] rd_data_r;
    integer ri;
    always @(*) begin
        rd_data_r = 32'd0;
        for (ri = 0; ri < CT_WORDS; ri = ri + 1) begin
            if ({26'd0, rd_widx} == ri) begin
                rd_data_r = ct_all[ri*32 +: 32];
            end
        end
    end
    assign rd_data = rd_data_r;

endmodule
