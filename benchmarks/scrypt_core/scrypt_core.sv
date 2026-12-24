// scrypt ROMix kernel (RFC 7914) for r = 1, p = 1, N = 2^LN (the Litecoin / password-hashing inner
// loop between the two PBKDF2 calls). LANES independent lanes each own a 128 N-byte scratchpad in
// block RAM and a Salsa20/8 core computing one double round per clock. A lane runs
//   for i in 0..N-1: V[i] = X; X = BlockMix(X)
//   for i in 0..N-1: j = Integerify(X) mod N; X = BlockMix(X xor V[j])
module scrypt_double_round (input logic [511:0] x, output logic [511:0] y);
    // column round then row round; words little endian, word i = x[32*i +: 32]
    function automatic logic [31:0] rl(input logic [31:0] v, input int n);
        rl = (v << n) | (v >> (32 - n));
    endfunction
    logic [511:0] m;
    for (genvar q = 0; q < 4; q++) begin : qr
        // columns: quarterround(x0,x4,x8,x12), (x5,x9,x13,x1), (x10,x14,x2,x6), (x15,x3,x7,x11)
        localparam int A = (5 * q) % 16, B = (5 * q + 4) % 16, C = (5 * q + 8) % 16, D = (5 * q + 12) % 16;
        wire [31:0] a = x[32*A +: 32], b = x[32*B +: 32], c = x[32*C +: 32], d = x[32*D +: 32];
        wire [31:0] s1 = a + d;   wire [31:0] nb = b ^ rl(s1, 7);
        wire [31:0] s2 = nb + a;  wire [31:0] nc = c ^ rl(s2, 9);
        wire [31:0] s3 = nc + nb; wire [31:0] nd = d ^ rl(s3, 13);
        wire [31:0] s4 = nd + nc; wire [31:0] na = a ^ rl(s4, 18);
        assign m[32*A +: 32] = na; assign m[32*B +: 32] = nb; assign m[32*C +: 32] = nc; assign m[32*D +: 32] = nd;
        // rows: quarterround(x0,x1,x2,x3), (x5,x6,x7,x4), (x10,x11,x8,x9), (x15,x12,x13,x14)
        localparam int E = 4 * q + q, F = 4 * q + (q + 1) % 4, G = 4 * q + (q + 2) % 4, H = 4 * q + (q + 3) % 4;
        wire [31:0] e = m[32*E +: 32], f = m[32*F +: 32], g = m[32*G +: 32], h = m[32*H +: 32];
        wire [31:0] t1 = e + h;   wire [31:0] nf = f ^ rl(t1, 7);
        wire [31:0] t2 = nf + e;  wire [31:0] ng = g ^ rl(t2, 9);
        wire [31:0] t3 = ng + nf; wire [31:0] nh = h ^ rl(t3, 13);
        wire [31:0] t4 = nh + ng; wire [31:0] ne = e ^ rl(t4, 18);
        assign y[32*E +: 32] = ne; assign y[32*F +: 32] = nf; assign y[32*G +: 32] = ng; assign y[32*H +: 32] = nh;
    end
endmodule

module scrypt_lane #(parameter LN = 10) (
    input  logic          clk,
    input  logic          rst,
    input  logic          shift,            // X shifts by one 32-bit word (load and unload)
    input  logic [31:0]   sin,
    output logic [31:0]   sout,
    input  logic          start,
    output logic          busy
);
    logic [511:0] x0, x1;                   // X = B0 || B1
    logic [511:0] s, z, s_in, s_next, add_r;
    logic [LN-1:0] i;
    logic phase2;
    typedef enum logic [2:0] {IDLE, STORE, RDATA, XORV, SALSA, FEED} state_t;
    state_t st;
    logic half;                             // which Salsa of the BlockMix
    logic [1:0] dr;                         // double round counter
    logic [1023:0] mem [0:(1<<LN)-1];
    logic [1023:0] vq;
    wire [LN-1:0] j = x1[LN-1:0];           // Integerify: first word of the last 64-byte block
    always_ff @(posedge clk) begin
        if (st == STORE && !phase2) mem[i] <= {x1, x0};
        vq <= mem[j];
    end
    scrypt_double_round dround (.x(s), .y(z));
    assign s_in = half ? add_r ^ x1 : x1 ^ x0;    // second Salsa input: Y0 xor B1
    for (genvar w = 0; w < 16; w++) begin : fin
        assign s_next[32*w +: 32] = s[32*w +: 32] + add_r[32*w +: 32];
    end
    assign busy = (st != IDLE);
    assign sout = x0[31:0];
    always_ff @(posedge clk) begin
        if (rst) st <= IDLE;
        else case (st)
            IDLE: begin
                if (shift) {x1, x0} <= {sin, x1, x0[511:32]};
                i <= '0; phase2 <= 1'b0; half <= 1'b0;
                if (start) st <= STORE;
            end
            STORE: begin                    // phase 1: write V[i]; phase 2: address V[j]
                if (phase2) st <= RDATA; else st <= SALSA;
                if (!phase2) begin s <= s_in; add_r <= s_in; dr <= '0; end
            end
            RDATA: begin                    // vq valid: X ^= V[j]
                {x1, x0} <= {x1, x0} ^ vq;
                st <= XORV;
            end
            XORV: begin s <= s_in; add_r <= s_in; dr <= '0; st <= SALSA; end
            SALSA: begin
                s <= z; dr <= dr + 1'b1;
                if (&dr) st <= FEED;
            end
            FEED: begin
                if (!half) begin            // Y0 done; feed Y0 xor B1 into the second Salsa
                    x0 <= s_next; half <= 1'b1;
                    s <= s_next ^ x1; add_r <= s_next ^ x1; dr <= '0; st <= SALSA;
                end else begin
                    x1 <= s_next; half <= 1'b0; i <= i + 1'b1;
                    st <= STORE;
                    if (&i) begin if (phase2) st <= IDLE; else phase2 <= 1'b1; end
                end
            end
            default: st <= IDLE;
        endcase
    end
endmodule

module scrypt_core #(parameter LANES = 6, parameter LN = 10) (
    input  logic                     clk,
    input  logic                     rst,
    input  logic [$clog2(LANES)-1:0] lane,
    input  logic                     in_valid,     // word of B for `lane`, 32 words, word 0 first
    input  logic [31:0]              in_word,
    input  logic                     start,        // start `lane`
    input  logic                     out_shift,    // advance the result of `lane` by one word
    output logic [31:0]              out_word,     // current result word of `lane`
    output logic [LANES-1:0]         busy
);
    logic [LANES*32-1:0] so;
    for (genvar l = 0; l < LANES; l++) begin : ln
        wire sel = (lane == l);
        scrypt_lane #(.LN(LN)) u (.clk(clk), .rst(rst), .shift(sel & (in_valid | out_shift)), .sin(in_word),
                                  .sout(so[32*l +: 32]), .start(sel & start), .busy(busy[l]));
    end
    always_comb begin
        out_word = '0;
        for (int l = 0; l < LANES; l++) if (lane == l) out_word = so[32*l +: 32];
    end
endmodule
