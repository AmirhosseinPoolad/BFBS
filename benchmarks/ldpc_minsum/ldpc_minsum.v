// ldpc_minsum: fully parallel QC-LDPC decoder, offset min-sum, one iteration per clock.
//
// Code: regular (3,6) quasi-cyclic LDPC, base matrix 3 x 6 of Z x Z circulant permutations
// (shifts from gen_shifts.py, no 4-cycles), n = 6Z bits, rate >= 1/2 (default Z = 1024,
// n = 6144). Every variable-to-check message has its own register; each clock all 3Z check
// nodes (min1/min2/argmin/sign over 6 inputs, offset 1) and all 6Z variable nodes
// (channel LLR + 3 check messages, extrinsic outputs with saturation) are evaluated, together
// with the hard decisions and the full syndrome for early termination.
// LLRs: 6-bit signed (-31..31); messages 6-bit; variable-node sums 8-bit.
// Host: llr_we/llr_addr/llr_data load 8 LLRs per beat; start; done, ok (syndrome zero),
// iters; rd_addr -> rd_data (32 decoded bits) one clock later.

module ldpc_minsum #(
    parameter Z    = 1024,
    parameter IMAX = 20,
    parameter AW   = 10,              // llr beat address width (6Z/8 beats)
    parameter RW   = 8                // readout address width (6Z/32 words)
) (
    input              clk,
    input              rst,
    input              llr_we,
    input      [AW-1:0] llr_addr,
    input      [47:0]  llr_data,
    input              start,
    output reg         done,
    output reg         ok,
    output reg [4:0]   iters,
    input      [RW-1:0] rd_addr,
    output reg [31:0]  rd_data
);
`include "ldpc_shifts.vh"
    localparam NV = 6 * Z, NE = 18 * Z;

    reg  [6*NV-1:0] llr;
    reg  [6*NE-1:0] q;                // v2c, edge e = (i*6 + j)*Z + k  (check (i,k), column j)
    wire [6*NE-1:0] r;                // c2v
    wire [6*NE-1:0] qn;
    wire [NV-1:0]   hard;
    wire [3*Z-1:0]  syn;
    genvar i, j, k;

    // ---------------- check nodes ----------------
    generate for (i = 0; i < 3; i = i + 1) begin : g_ci
        for (k = 0; k < Z; k = k + 1) begin : g_ck
            wire [5:0] in0 = q[6*((i*6+0)*Z+k) +: 6], in1 = q[6*((i*6+1)*Z+k) +: 6], in2 = q[6*((i*6+2)*Z+k) +: 6];
            wire [5:0] in3 = q[6*((i*6+3)*Z+k) +: 6], in4 = q[6*((i*6+4)*Z+k) +: 6], in5 = q[6*((i*6+5)*Z+k) +: 6];
            wire [29:0] mg;
            wire [5:0]  sg = {in5[5], in4[5], in3[5], in2[5], in1[5], in0[5]};
            assign mg[4:0]   = in0[5] ? -in0[4:0] : in0[4:0];
            assign mg[9:5]   = in1[5] ? -in1[4:0] : in1[4:0];
            assign mg[14:10] = in2[5] ? -in2[4:0] : in2[4:0];
            assign mg[19:15] = in3[5] ? -in3[4:0] : in3[4:0];
            assign mg[24:20] = in4[5] ? -in4[4:0] : in4[4:0];
            assign mg[29:25] = in5[5] ? -in5[4:0] : in5[4:0];
            // min1 / min2 / index of min1 over 6 magnitudes (pairwise tree)
            reg [4:0] m1, m2; reg [2:0] ix;
            integer t;
            always @* begin
                m1 = 5'd31; m2 = 5'd31; ix = 3'd0;
                for (t = 0; t < 6; t = t + 1) begin
                    if (mg[5*t +: 5] < m1) begin m2 = m1; m1 = mg[5*t +: 5]; ix = t; end
                    else if (mg[5*t +: 5] < m2) m2 = mg[5*t +: 5];
                end
            end
            wire       ps = ^sg;
            wire [4:0] o1 = (m1 == 0) ? 5'd0 : m1 - 1'b1;      // offset min-sum
            wire [4:0] o2 = (m2 == 0) ? 5'd0 : m2 - 1'b1;
            for (j = 0; j < 6; j = j + 1) begin : g_out
                wire [4:0] mm = (ix == j) ? o2 : o1;
                wire       s  = ps ^ sg[j];
                assign r[6*((i*6+j)*Z+k) +: 6] = s ? -{1'b0, mm} : {1'b0, mm};
            end
            // syndrome of this check from the hard decisions
            assign syn[i*Z + k] = hard[(0*Z) + (k + shift(i,0)) % Z] ^ hard[(1*Z) + (k + shift(i,1)) % Z] ^
                                  hard[(2*Z) + (k + shift(i,2)) % Z] ^ hard[(3*Z) + (k + shift(i,3)) % Z] ^
                                  hard[(4*Z) + (k + shift(i,4)) % Z] ^ hard[(5*Z) + (k + shift(i,5)) % Z];
        end
    end endgenerate

    // ---------------- variable nodes ----------------
    // variable (j, v) meets check (i, k) with k = (v - shift(i,j)) mod Z
    generate for (j = 0; j < 6; j = j + 1) begin : g_vj
        for (k = 0; k < Z; k = k + 1) begin : g_vk
            localparam integer E0 = (0*6 + j)*Z + (k + Z - shift(0,j) % Z) % Z;
            localparam integer E1 = (1*6 + j)*Z + (k + Z - shift(1,j) % Z) % Z;
            localparam integer E2 = (2*6 + j)*Z + (k + Z - shift(2,j) % Z) % Z;
            wire signed [5:0] l  = llr[6*(j*Z+k) +: 6];
            wire signed [5:0] c0 = r[6*E0 +: 6], c1 = r[6*E1 +: 6], c2 = r[6*E2 +: 6];
            wire signed [7:0] tot = l + c0 + c1 + c2;
            wire signed [7:0] x0 = tot - c0, x1 = tot - c1, x2 = tot - c2;
            assign qn[6*E0 +: 6] = (x0 > 31) ? 6'd31 : (x0 < -31) ? -6'sd31 : x0[5:0];
            assign qn[6*E1 +: 6] = (x1 > 31) ? 6'd31 : (x1 < -31) ? -6'sd31 : x1[5:0];
            assign qn[6*E2 +: 6] = (x2 > 31) ? 6'd31 : (x2 < -31) ? -6'sd31 : x2[5:0];
            assign hard[j*Z + k] = tot[7];
        end
    end endgenerate

    // initial messages: each edge gets its variable's channel LLR
    wire [6*NE-1:0] q0;
    generate for (j = 0; j < 6; j = j + 1) begin : g_ij
        for (k = 0; k < Z; k = k + 1) begin : g_ik
            for (i = 0; i < 3; i = i + 1) begin : g_ii
                assign q0[6*((i*6 + j)*Z + (k + Z - shift(i,j) % Z) % Z) +: 6] = llr[6*(j*Z+k) +: 6];
            end
        end
    end endgenerate

    // ---------------- control ----------------
    reg [NV-1:0] xb;
    reg          run;
    reg [4:0]    it;
    wire         synok = ~|syn;
    integer b;
    always @(posedge clk) begin
        if (rst) begin
            run <= 1'b0; done <= 1'b0; ok <= 1'b0;
        end else begin
            if (llr_we)
                for (b = 0; b < NV/8; b = b + 1) if (llr_addr == b) llr[48*b +: 48] <= llr_data;
            if (start && !run) begin
                run <= 1'b1; done <= 1'b0; ok <= 1'b0; it <= 5'd0; q <= q0;
            end else if (run) begin
                q <= qn;
                if (synok || it == IMAX - 1) begin
                    run <= 1'b0; done <= 1'b1; ok <= synok; iters <= it + 1'b1; xb <= hard;
                end
                it <= it + 1'b1;
            end
        end
    end
    always @(posedge clk) begin
        rd_data <= 32'd0;
        for (b = 0; b < NV/32; b = b + 1) if (rd_addr == b) rd_data <= xb[32*b +: 32];
    end
endmodule
