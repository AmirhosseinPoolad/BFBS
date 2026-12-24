// Pipelined 512x512 -> 1024-bit integer multiplier for bignum arithmetic (public-key crypto,
// arbitrary-precision libraries). Schoolbook array of 16x16 multipliers: every limb b_j forms the
// row a * b_j from even and odd products, and a registered binary tree adds the shifted rows. The
// datapath accepts a new operand pair every clock; operands and results move over 64-bit ports, so
// a small serial-in / serial-out wrapper double-buffers them.
module bigint_rows_tree #(parameter N = 32, parameter W = 528, parameter S = 16) (
    // adds N unsigned W-bit rows, row j weighted by 2^(S*j); latency clog2(N)
    input  logic                      clk,
    input  logic [N*W-1:0]            d,
    output logic [W+S*(N-1)-1:0]      q
);
    generate if (N == 1) begin : leaf
        assign q = d;
    end else begin : lvl
        localparam int NW = W + S;
        logic [N/2*NW-1:0] r;
        for (genvar i = 0; i < N/2; i++) begin : add
            // the low S bits of the even row pass through, so the adder is only W bits wide
            wire [W-1:0] lo = d[2*i*W +: W];
            wire [W-1:0] hi = d[(2*i+1)*W +: W];
            always_ff @(posedge clk) begin
                r[i*NW +: S]      <= lo[S-1:0];
                r[i*NW+S +: W]    <= hi + {{S{1'b0}}, lo[W-1:S]};
            end
        end
        logic [NW+2*S*(N/2-1)-1:0] t;
        bigint_rows_tree #(.N(N/2), .W(NW), .S(2*S)) next (.clk(clk), .d(r), .q(t));
        assign q = t;
    end endgenerate
endmodule

module bigint_mul #(parameter W = 512, parameter IO = 64, parameter TAG = 8) (
    input  logic           clk,
    input  logic           rst,
    input  logic           in_valid,        // W/IO beats, least significant word first
    input  logic [IO-1:0]  a_word,
    input  logic [IO-1:0]  b_word,
    input  logic [TAG-1:0] in_tag,          // sampled with the last beat
    output logic           out_valid,       // 2W/IO beats, least significant word first
    output logic [IO-1:0]  p_word,
    output logic [TAG-1:0] out_tag
);
    localparam int L  = W / 16;             // limbs
    localparam int NB = W / IO;             // beats per operand
    localparam int LAT = 3 + $clog2(L);

    logic [W-1:0] a, b, a_q, b_q;
    logic [$clog2(NB)-1:0] ic;
    logic fire;
    logic [TAG-1:0] tag0;
    always_ff @(posedge clk) begin
        if (in_valid) begin a <= {a_word, a[W-1:IO]}; b <= {b_word, b[W-1:IO]}; end
        fire <= 1'b0;
        if (rst) ic <= '0;
        else if (in_valid) begin
            ic <= ic + 1'b1;
            fire <= &ic;
            tag0 <= in_tag;
        end
        a_q <= a; b_q <= b;
    end

    localparam int RW = W + 16;
    logic [L*RW-1:0] rows;
    for (genvar j = 0; j < L; j++) begin : row
        logic [W-1:0] pe, po;                  // even / odd limb products, each 32 bits wide
        for (genvar i = 0; i < L; i += 2) begin : pp
            always_ff @(posedge clk) begin
                pe[16*i +: 32] <= a_q[16*i +: 16]      * b_q[16*j +: 16];
                po[16*i +: 32] <= a_q[16*(i+1) +: 16]  * b_q[16*j +: 16];
            end
        end
        always_ff @(posedge clk) begin
            rows[j*RW +: 16]     <= pe[15:0];
            rows[j*RW+16 +: W]   <= po + {16'd0, pe[W-1:16]};
        end
    end

    logic [RW+16*(L-1)-1:0] sum;               // = 2W bits
    bigint_rows_tree #(.N(L), .W(RW), .S(16)) tree (.clk(clk), .d(rows), .q(sum));

    logic [LAT-1:0] vp;
    logic [LAT*TAG-1:0] tp;
    logic [2*W-1:0] sr;
    logic [$clog2(2*NB):0] oc;
    always_ff @(posedge clk) begin
        vp <= rst ? '0 : {vp[LAT-2:0], fire};
        tp <= {tp[(LAT-1)*TAG-1:0], tag0};
        if (vp[LAT-1]) begin sr <= sum; out_tag <= tp[(LAT-1)*TAG +: TAG]; end
        else sr <= {{IO{1'b0}}, sr[2*W-1:IO]};
        if (rst) oc <= '0;
        else if (vp[LAT-1]) oc <= 2 * NB;
        else if (oc != 0) oc <= oc - 1'b1;
    end
    assign out_valid = (oc != 0);
    assign p_word = sr[IO-1:0];
endmodule
