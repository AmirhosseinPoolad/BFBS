// Polynomial multiplier for NTRU (NTRU-HPS 4096-821 parameters by default): c = a * b in
// Z_q[x]/(x^N - 1), a with coefficients mod q = 2^QW, b ternary. All N accumulators work in
// parallel: every accepted coefficient a_i is broadcast and added to, subtracted from or ignored
// by each accumulator according to b rotated by i, so a product takes N clocks. Used for both key
// generation / encapsulation (h * r) and decapsulation (c * f). Coefficients stream in order.
module ntru_polymul #(parameter N = 821, parameter QW = 12) (
    input  logic          clk,
    input  logic          rst,
    input  logic          b_valid,         // load ternary b, coefficient 0 first
    input  logic [1:0]    b_coef,          // 00: 0, 01: +1, 11: -1
    input  logic          a_valid,         // a, coefficient 0 first, after b has been loaded
    input  logic [QW-1:0] a_coef,
    input  logic          mac,             // keep the previous result: c += a * b (sampled at a_0)
    output logic          a_ready,
    output logic          c_valid,         // product, coefficient 0 first
    output logic [QW-1:0] c_coef
);
    localparam int CW = $clog2(N + 1);
    logic [N-1:0] bz, bs;                  // nonzero and sign planes; bit j belongs to c_j
    logic [CW-1:0] ai, oc;
    logic run, clr, lastq, out;
    logic [QW-1:0] aq;
    assign a_ready = ~lastq & ~out;
    wire take = a_valid & a_ready;

    always_ff @(posedge clk) begin
        run <= take & ~rst;
        aq  <= a_coef;
        clr <= take & (ai == 0) & ~mac;
        lastq <= take & (ai == N - 1) & ~rst;
        if (rst) ai <= '0; else if (take) ai <= (ai == N - 1) ? '0 : ai + 1'b1;
        if (rst) begin out <= 1'b0; oc <= '0; end
        else if (lastq) begin out <= 1'b1; oc <= '0; end
        else if (out) begin oc <= oc + 1'b1; if (oc == N - 1) out <= 1'b0; end
        // loading shifts towards index 0 (coefficient 0 ends at bit 0); running rotates by x
        if (b_valid) begin bz <= {b_coef[0], bz[N-1:1]}; bs <= {b_coef[1], bs[N-1:1]}; end
        else if (run) begin bz <= {bz[N-2:0], bz[N-1]}; bs <= {bs[N-2:0], bs[N-1]}; end
    end

    logic [N*QW-1:0] c;
    for (genvar j = 0; j < N; j++) begin : acc
        logic [QW-1:0] r;
        wire [QW-1:0] base = clr ? '0 : r;
        wire [QW-1:0] t    = aq & {QW{bz[j]}};
        wire [QW-1:0] nxt  = base + (t ^ {QW{bs[j]}}) + {{(QW-1){1'b0}}, bs[j]};
        always_ff @(posedge clk)
            if (run) r <= nxt;
            else if (out) r <= c[((j+1) % N)*QW +: QW];     // rotate out, contents preserved
        assign c[j*QW +: QW] = r;
    end
    assign c_valid = out;
    assign c_coef = c[QW-1:0];
endmodule
