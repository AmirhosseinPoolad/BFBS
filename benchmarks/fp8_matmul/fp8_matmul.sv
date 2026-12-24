// FP8 (OCP 8-bit floating point, E4M3) matrix-vector engine for low-precision neural networks.
// ROWS dot-product units of LANES multipliers each consume one LANES-element slice of the input
// vector per clock together with the matching weight slice from on-chip weight memory. Products are
// exact: they are aligned to a common fixed-point grid (LSB 2^-18), summed in a pipelined adder tree
// and accumulated without rounding, so the result is independent of summation order. On `last` the
// accumulators are rounded once (nearest-even) to IEEE binary32 and streamed out row by row.
module fp8_tree #(parameter N = 32, parameter W = 38, parameter OW = 43) (
    input  logic           clk,
    input  logic [N*W-1:0] d,
    output logic [OW-1:0]  q
);
    generate if (N == 1) begin : leaf
        assign q = d;
    end else begin : lvl
        logic [N/2*(W+1)-1:0] r;
        for (genvar i = 0; i < N/2; i++) begin : add
            always_ff @(posedge clk)
                r[i*(W+1) +: W+1] <= {d[2*i*W+W-1], d[2*i*W +: W]} + {d[(2*i+1)*W+W-1], d[(2*i+1)*W +: W]};
        end
        fp8_tree #(.N(N/2), .W(W+1), .OW(OW)) next (.clk(clk), .d(r), .q(q));
    end endgenerate
endmodule

module fp8_matmul #(
    parameter ROWS = 16, parameter LANES = 32, parameter DEPTH_W = 10, parameter GUARD = 10
) (
    input  logic                          clk,
    input  logic                          rst,
    // weight load: four FP8 weights per write, address {slice, row, word}
    input  logic                          w_we,
    input  logic [DEPTH_W-1:0]            w_slice,
    input  logic [$clog2(ROWS)-1:0]       w_row,
    input  logic [$clog2(LANES/4)-1:0]    w_word,
    input  logic [31:0]                   w_data,
    // input vector slices; `first` selects the start slice of the weight tile
    input  logic                          x_valid,
    input  logic                          x_first,
    input  logic                          x_last,
    input  logic [DEPTH_W-1:0]            x_base,
    input  logic [8*LANES-1:0]            x,
    output logic                          x_ready,
    // results
    output logic                          y_valid,
    output logic [$clog2(ROWS)-1:0]       y_row,
    output logic [31:0]                   y             // binary32, quiet NaN if any input was NaN
);
    localparam int LG = $clog2(LANES);
    localparam int PW = 38;                              // signed aligned product
    localparam int TW = PW + LG;
    localparam int AW = TW + GUARD;

    // ---- control
    logic [DEPTH_W-1:0] sl, sl_cur;
    logic busy;                                          // results still waiting to be streamed
    assign x_ready = ~busy;
    wire take = x_valid & x_ready;
    assign sl_cur = x_first ? x_base : sl;
    always_ff @(posedge clk) if (take) sl <= sl_cur + 1'b1;
    localparam int LAT = LG + 3;                         // memory, product, align, tree
    logic [LAT-1:0] pv, pf, pl;
    always_ff @(posedge clk) begin
        pv <= rst ? '0 : {pv[LAT-2:0], take};
        pf <= {pf[LAT-2:0], x_first};
        pl <= {pl[LAT-2:0], x_last};
    end
    logic [8*LANES-1:0] x_q;
    always_ff @(posedge clk) x_q <= x;

    logic [ROWS*AW-1:0] acc_bus;
    logic [ROWS-1:0]    nan_bus;
    for (genvar r = 0; r < ROWS; r++) begin : row
        logic [8*LANES-1:0]  wq;
        logic [LANES*PW-1:0] al;
        logic [LANES-1:0]    nn;
        for (genvar k = 0; k < LANES/4; k++) begin : bank
            logic [31:0] mem [0:(1<<DEPTH_W)-1];
            always_ff @(posedge clk) begin
                if (w_we && w_row == r && w_word == k) mem[w_slice] <= w_data;
                wq[32*k +: 32] <= mem[sl_cur];
            end
        end
        for (genvar i = 0; i < LANES; i++) begin : mul
            wire [7:0] a = x_q[8*i +: 8];
            wire [7:0] b = wq[8*i +: 8];
            wire [3:0] ma = {|a[6:3], a[2:0]};
            wire [3:0] mb = {|b[6:3], b[2:0]};
            wire [3:0] ea = (a[6:3] == 0) ? 4'd0 : a[6:3] - 4'd1;
            wire [3:0] eb = (b[6:3] == 0) ? 4'd0 : b[6:3] - 4'd1;
            logic [7:0] p; logic [4:0] sh; logic sg, na;
            wire [PW-1:0] mag = {{(PW-8){1'b0}}, p} << sh;
            always_ff @(posedge clk) begin
                p  <= ma * mb;
                sh <= {1'b0, ea} + {1'b0, eb};
                sg <= a[7] ^ b[7];
                na <= (&a[6:0]) | (&b[6:0]);
                al[i*PW +: PW] <= sg ? -mag : mag;
                nn[i] <= na;
            end
        end
        logic [TW-1:0] ts;
        fp8_tree #(.N(LANES), .W(PW), .OW(TW)) tree (.clk(clk), .d(al), .q(ts));
        logic [LG-1:0] nd;
        always_ff @(posedge clk) nd <= {nd[LG-2:0], |nn};
        logic [AW-1:0] acc; logic nan;
        always_ff @(posedge clk) if (pv[LAT-1]) begin
            acc <= (pf[LAT-1] ? '0 : acc) + {{GUARD{ts[TW-1]}}, ts};
            nan <= (~pf[LAT-1] & nan) | nd[LG-1];
        end
        assign acc_bus[r*AW +: AW] = acc;
        assign nan_bus[r] = nan;
    end

    // ---- result streaming: snapshot, then one shared fixed-to-binary32 converter
    logic [ROWS*AW-1:0] snap; logic [ROWS-1:0] snan;
    logic               done1;
    logic [$clog2(ROWS):0] left;
    logic [$clog2(ROWS)-1:0] idx;
    always_ff @(posedge clk) begin
        done1 <= pv[LAT-1] & pl[LAT-1] & ~rst;
        if (rst) begin busy <= 1'b0; left <= '0; end
        else begin
            if (take & x_last) busy <= 1'b1;
            if (done1) begin left <= ROWS; idx <= '0; end
            else if (left != 0) begin left <= left - 1'b1; idx <= idx + 1'b1; if (left == 1) busy <= 1'b0; end
        end
        if (done1) begin snap <= acc_bus; snan <= nan_bus; end
        else begin snap <= snap >> AW; snan <= snan >> 1; end
    end

    // stage 1: magnitude; stage 2: normalize; stage 3: round and pack
    logic v1, v2, s1, s2, n1, n2, z2;
    logic [$clog2(ROWS)-1:0] i1, i2;
    logic [AW-1:0] m1, m2;
    logic [5:0]    lz, lz2;
    always_comb begin
        lz = '0;
        for (int i = 0; i < AW; i++) if (m1[i]) lz = AW - 1 - i;
    end
    wire [22:0] frac = m2[AW-2 -: 23];
    wire        rup  = m2[AW-25] & (m2[AW-24] | (|m2[AW-26:0]));
    wire [30:0] pack = {8'(127 + AW - 1 - 18) - {2'b00, lz2}, frac} + {30'd0, rup};
    always_ff @(posedge clk) begin
        v1 <= (left != 0) & ~rst; i1 <= idx; n1 <= snan[0];
        s1 <= snap[AW-1]; m1 <= snap[AW-1] ? -snap[AW-1:0] : snap[AW-1:0];
        v2 <= v1 & ~rst; i2 <= i1; s2 <= s1; n2 <= n1; z2 <= (m1 == '0); lz2 <= lz; m2 <= m1 << lz;
        y_valid <= v2 & ~rst; y_row <= i2;
        y <= n2 ? 32'h7fc00000 : z2 ? 32'd0 : {s2, pack};
    end
endmodule
