// 128x128 -> 256-bit unsigned multiplier built from first principles: radix-4 Booth recoding
// (65 partial products + one row of negation carries), a Wallace tree of 3:2 carry-save
// compressors down to two rows, and one carry-propagate adder. Operands are loaded over a 128-bit
// bus; the product is registered and read as two halves.
module wallace_csa_tree #(parameter N = 66, parameter W = 256) (
    input  logic [N*W-1:0] rows,
    output logic [W-1:0]   s,
    output logic [W-1:0]   c
);
    generate
        if (N == 2) begin : leaf
            assign s = rows[0 +: W];
            assign c = rows[W +: W];
        end else begin : lvl
            localparam int G  = N / 3;             // full 3:2 groups in this level
            localparam int L  = N - 3 * G;         // rows passed through
            localparam int NN = 2 * G + L;
            logic [NN*W-1:0] nx;
            for (genvar g = 0; g < G; g++) begin : fa
                wire [W-1:0] x = rows[(3*g)*W   +: W];
                wire [W-1:0] y = rows[(3*g+1)*W +: W];
                wire [W-1:0] z = rows[(3*g+2)*W +: W];
                wire [W-1:0] m = (x & y) | (x & z) | (y & z);
                assign nx[(2*g)*W   +: W] = x ^ y ^ z;
                assign nx[(2*g+1)*W +: W] = {m[W-2:0], 1'b0};
            end
            for (genvar l = 0; l < L; l++) begin : pass
                assign nx[(2*G+l)*W +: W] = rows[(3*G+l)*W +: W];
            end
            wallace_csa_tree #(.N(NN), .W(W)) next (.rows(nx), .s(s), .c(c));
        end
    endgenerate
endmodule

module wallace_mul128 #(parameter W = 128) (
    input  logic         clk,
    input  logic         rst,
    input  logic         load_a,
    input  logic         load_b,       // loading b starts the multiplication
    input  logic [W-1:0] din,
    input  logic         hi_sel,       // selects the half of the product on dout
    output logic [W-1:0] dout,
    output logic         done
);
    localparam int R = W / 2 + 1;          // Booth digits of an unsigned W-bit multiplier
    logic [W-1:0] a, b;
    logic         go, go2;
    logic [2*W-1:0] p, s, c, s_r, c_r;

    wire [W+2:0] bx = {2'b00, b, 1'b0};
    logic [(R+1)*2*W-1:0] rows;
    logic [2*W-1:0]       neg_row;
    for (genvar i = 0; i < R; i++) begin : booth
        wire [2:0] d    = bx[2*i +: 3];
        wire       one  = d[1] ^ d[0];
        wire       two  = (d == 3'b011) | (d == 3'b100);
        wire       neg  = d[2] & ~(d[1] & d[0]);
        wire [W:0] mag  = ({1'b0, a} & {(W+1){one}}) | ({a, 1'b0} & {(W+1){two}});
        wire [W:0] sel  = mag ^ {(W+1){neg}};
        // sign-extended to the full width (the CPA works modulo 2^(2W))
        wire [2*W-1:0] ext = {{(W-1){neg}}, sel};
        assign rows[i*2*W +: 2*W] = ext << (2 * i);
        assign neg_row[2*i]   = neg;
        assign neg_row[2*i+1] = 1'b0;
    end
    assign neg_row[2*W-1:2*R] = '0;
    assign rows[R*2*W +: 2*W] = neg_row;

    wallace_csa_tree #(.N(R + 1), .W(2 * W)) tree (.rows(rows), .s(s), .c(c));

    always_ff @(posedge clk) begin
        if (load_a) a <= din;
        if (load_b) b <= din;
        go  <= load_b & ~rst;
        go2 <= go & ~rst;
        s_r <= s; c_r <= c;
        if (go2) p <= s_r + c_r;
        done <= go2 & ~rst;
    end
    assign dout = hi_sel ? p[2*W-1:W] : p[W-1:0];
endmodule
