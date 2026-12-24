// Gabor filter bank for texture analysis: a raster-scan 8-bit image is correlated with NF
// programmable K x K kernels (one per orientation) at one pixel per clock. Line buffers are block
// RAMs; each kernel has K*K multipliers and a pipelined adder tree; the output stage takes response
// magnitudes and reports the strongest orientation (the usual "dominant orientation" texture map).
module gabor_tree #(parameter N = 81, parameter W = 17, parameter OW = 24) (
    // pipelined signed adder tree, latency clog2(N)
    input  logic           clk,
    input  logic [N*W-1:0] d,
    output logic [OW-1:0]  q
);
    generate if (N == 1) begin : leaf
        assign q = {{(OW-W){d[W-1]}}, d};
    end else begin : lvl
        localparam int M = (N + 1) / 2;
        logic [M*(W+1)-1:0] r;
        for (genvar i = 0; i < N/2; i++) begin : add
            always_ff @(posedge clk)
                r[i*(W+1) +: W+1] <= {d[2*i*W+W-1], d[2*i*W +: W]} + {d[(2*i+1)*W+W-1], d[(2*i+1)*W +: W]};
        end
        if (N % 2) begin : odd
            always_ff @(posedge clk) r[(M-1)*(W+1) +: W+1] <= {d[N*W-1], d[(N-1)*W +: W]};
        end
        gabor_tree #(.N(M), .W(W+1), .OW(OW)) next (.clk(clk), .d(r), .q(q));
    end endgenerate
endmodule

module gabor_bank #(
    parameter K = 9, parameter NF = 4, parameter LINE_W = 11, parameter CW = 8
) (
    input  logic                    clk,
    input  logic                    rst,
    input  logic [LINE_W-1:0]       width_m1,       // image width - 1
    input  logic                    coef_we,        // shifts one coefficient into the selected kernel
    input  logic [$clog2(NF)-1:0]   coef_sel,
    input  logic signed [CW-1:0]    coef,
    input  logic                    in_valid,
    input  logic                    in_sof,         // first pixel of a frame
    input  logic [7:0]              in_pix,
    output logic                    out_valid,      // window fully inside the image
    output logic [$clog2(NF)-1:0]   out_orient,
    output logic [15:0]             out_mag,        // strongest |response| >> SHIFT, saturated
    output logic [15:0]             out_energy      // sum of all |responses| >> SHIFT+2, saturated
);
    localparam int SHIFT = 4;
    localparam int KK = K * K;
    localparam int TL = $clog2(KK);
    localparam int PW = CW + 9;
    localparam int RW = PW + TL;

    // ---- line buffers: a (K-1)-row wide RAM, column addressed, shifted by one row per write
    logic [8*(K-1)-1:0] lb [0:(1<<LINE_W)-1];
    logic [8*(K-1)-1:0] lb_q;
    logic [LINE_W-1:0]  col, col1, ccol;
    logic [LINE_W-1:0]  row, crow, row1;
    logic               v1;
    logic [7:0]         pix1;
    assign ccol = in_sof ? '0 : col;
    assign crow = in_sof ? '0 : row;
    always_ff @(posedge clk) begin
        lb_q <= lb[ccol];
        if (v1) lb[col1] <= {lb_q[8*(K-2)-1:0], pix1};
        v1 <= in_valid & ~rst;
        pix1 <= in_pix; col1 <= ccol; row1 <= crow;
        if (rst) begin col <= '0; row <= '0; end
        else if (in_valid) begin
            if (ccol == width_m1) begin col <= '0; row <= (&crow) ? crow : crow + 1'b1; end
            else begin col <= ccol + 1'b1; row <= crow; end
        end
    end

    // ---- K x K window; win[r*K+c], r = 0 oldest row, c = 0 oldest column
    logic [KK*8-1:0] win;
    logic            v2, ok2;
    for (genvar r = 0; r < K; r++) begin : wr
        wire [7:0] newest = (r == K-1) ? pix1 : lb_q[8*((K-2-r) % (K-1)) +: 8];
        always_ff @(posedge clk) if (v1) win[r*K*8 +: K*8] <= {newest, win[r*K*8+8 +: (K-1)*8]};
    end
    always_ff @(posedge clk) begin
        v2  <= v1 & ~rst;
        ok2 <= v1 & ~rst & (row1 >= K-1) & (col1 >= K-1);
    end

    // ---- filters
    logic [NF*RW-1:0] mag;
    for (genvar f = 0; f < NF; f++) begin : flt
        logic [KK*CW-1:0] cf;
        logic [KK*PW-1:0] pr;
        logic [RW-1:0]    resp;
        always_ff @(posedge clk) if (coef_we && coef_sel == f) cf <= {coef, cf[KK*CW-1:CW]};
        for (genvar i = 0; i < KK; i++) begin : m
            wire signed [8:0]    p = {1'b0, win[8*i +: 8]};
            wire signed [CW-1:0] c = cf[CW*i +: CW];
            always_ff @(posedge clk) pr[PW*i +: PW] <= p * c;
        end
        gabor_tree #(.N(KK), .W(PW), .OW(RW)) tree (.clk(clk), .d(pr), .q(resp));
        always_ff @(posedge clk) mag[f*RW +: RW] <= resp[RW-1] ? -resp : resp;
    end

    // ---- dominant orientation: compare the magnitudes in a two-stage pipeline (NF = 4)
    logic [RW-1:0] m01, m23, mbest;
    logic          s01, s23;
    logic [RW:0]   e01, e23;
    logic [RW+1:0] esum;
    logic [1:0]    obest;
    always_ff @(posedge clk) begin
        s01 <= mag[RW +: RW] > mag[0 +: RW];
        m01 <= (mag[RW +: RW] > mag[0 +: RW]) ? mag[RW +: RW] : mag[0 +: RW];
        s23 <= mag[3*RW +: RW] > mag[2*RW +: RW];
        m23 <= (mag[3*RW +: RW] > mag[2*RW +: RW]) ? mag[3*RW +: RW] : mag[2*RW +: RW];
        e01 <= mag[0 +: RW] + {1'b0, mag[RW +: RW]};
        e23 <= mag[2*RW +: RW] + {1'b0, mag[3*RW +: RW]};
        mbest <= (m23 > m01) ? m23 : m01;
        obest <= (m23 > m01) ? {1'b1, s23} : {1'b0, s01};
        esum  <= e01 + {1'b0, e23};
        out_orient <= obest;
        out_mag    <= (|mbest[RW-1:16+SHIFT]) ? 16'hffff : mbest[SHIFT +: 16];
        out_energy <= (|esum[RW+1:18+SHIFT])  ? 16'hffff : esum[SHIFT+2 +: 16];
    end
    logic [TL+4:0] vp;
    always_ff @(posedge clk) vp <= rst ? '0 : {vp[TL+3:0], ok2};
    assign out_valid = vp[TL+4];
endmodule
