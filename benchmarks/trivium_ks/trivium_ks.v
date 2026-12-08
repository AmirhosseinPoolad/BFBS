// Trivium stream cipher (De Canniere & Preneel, eSTREAM hardware portfolio), bit-serial:
// 288-bit state in three shift registers (93 + 84 + 111), one keystream bit per clock, free running.
// Initialization is done through the register inputs (no parallel load muxes): on `init` the
// three registers shift in their initial contents over 111 clocks -- (K1..K80, 0..0),
// (IV1..IV80, 0, 0, 0, 0), (0..0, 1, 1, 1) -- then the cipher runs 4 x 288 = 1152 blank rounds,
// after which ks_valid rises and ks is the keystream z1, z2, ...
// Bit numbering follows the specification: s1 is the input end of register A, s288 the last.
module trivium_ks (
    input  wire        clk,
    input  wire        rst,
    input  wire        init,
    input  wire [79:0] key,     // key[0] = K1
    input  wire [79:0] iv,      // iv[0]  = IV1
    output reg         ks,
    output reg         ks_valid
);
    reg [1:93]    a;            // s1   .. s93
    reg [1:84]    b;            // s94  .. s177
    reg [1:111]   c;            // s178 .. s288
    reg [6:0]     lcnt;         // load position counter (111 - t)
    reg [10:0]    wcnt;         // warm-up counter
    reg           loading, warm, run;
    reg [79:0]    key_r, iv_r;

    // spec taps (s_i): A s66 s69 s91 s92 s93 ; B s162 s171 s175 s176 s177 ; C s243 s264 s286 s287 s288
    wire t1 = a[66] ^ a[93];
    wire t2 = b[162-93] ^ b[177-93];
    wire t3 = c[243-177] ^ c[288-177];
    wire z  = t1 ^ t2 ^ t3;
    wire n1 = t1 ^ (a[91] & a[92]) ^ b[171-93];
    wire n2 = t2 ^ (b[175-93] & b[176-93]) ^ c[264-177];
    wire n3 = t3 ^ (c[286-177] & c[287-177]) ^ a[69];

    // load inputs: the bit shifted in at load step t lands at position p = 111 - t
    wire       la = (lcnt <= 7'd80) ? key_r[lcnt - 7'd1] : 1'b0;
    wire       lb = (lcnt <= 7'd80) ? iv_r[lcnt - 7'd1]  : 1'b0;
    wire       lc = (lcnt >= 7'd109);

    always @(posedge clk) begin
        a <= {loading ? la : n3, a[1:92]};
        b <= {loading ? lb : n1, b[1:83]};
        c <= {loading ? lc : n2, c[1:110]};
        ks <= z;
    end

    always @(posedge clk) begin
        ks_valid <= run && !init;
        if (rst) begin loading <= 1'b0; warm <= 1'b0; run <= 1'b0; lcnt <= 7'd0; wcnt <= 11'd0; end
        else if (init) begin
            loading <= 1'b1; warm <= 1'b0; run <= 1'b0; lcnt <= 7'd111; key_r <= key; iv_r <= iv;
        end else if (loading) begin
            lcnt <= lcnt - 7'd1;
            if (lcnt == 7'd1) begin loading <= 1'b0; warm <= 1'b1; wcnt <= 11'd0; end
        end else if (warm) begin
            wcnt <= wcnt + 11'd1;
            if (wcnt == 11'd1151) begin warm <= 1'b0; run <= 1'b1; end
        end
    end
endmodule
