// seismic_fdtd: 2D acoustic wave propagation (finite-difference time domain) for seismic
// modelling / reverse-time migration, with temporal blocking.
//
//   p(t+1) = 2 p(t) - p(t-1) + v2 * lap(p(t)),
//   lap    = cc*p + sum_{k=1..4} c_k * (p[x-k] + p[x+k] + p[y-k] + p[y+k])   (8th order)
// with zero (Dirichlet) boundaries. Fixed point: p 18-bit signed, coefficients Q3.14
// (cc = 2*c0), lap scaled back by 2^-14, v2 = (v*dt/dx)^2 in Q0.17 per grid point, result
// saturated to 18 bits.
//
// NCH independent chains (shots) each hold a W x H wavefield in an on-chip RAM, words
// {v2, p(t-1), p(t)} (54 bit). One pass streams the wavefield in raster order through a
// cascade of T time-step engines (each: 8 line buffers + 4-sample column delays forming a
// 9x9 cross window, a (4W+4)-sample delay for p(t-1)/v2, 6 multipliers) and writes the
// result back in place, so one pass advances every shot by T time steps. The stream is the
// W*H grid followed by flush samples covering the cascade latency.
// Host: ld_we/ld_ch/ld_addr/ld_data write wavefield words; cfg_we/cfg_sel/cfg_data set
// cc, c1..c4 (sel 0..4) and the pass count (sel 5); start runs the passes (busy);
// rd_ch/rd_addr -> rd_data two clocks later (when idle).

module fd_delay #(parameter DW = 18, D = 16) (  // delay by D enabled samples, D >= 2
    input               clk,
    input               en,
    input      [DW-1:0] din,
    output reg [DW-1:0] q
);
    localparam AW = (D - 1 <= 2) ? 1 : $clog2(D - 1);
    reg [DW-1:0] mem [0:D-2];
    reg [AW-1:0] a = 0;
    always @(posedge clk) if (en) begin
        q <= mem[a];
        mem[a] <= din;
        a <= (a == D - 2) ? {AW{1'b0}} : a + 1'b1;
    end
endmodule

module fd_engine #(parameter W = 256, H = 256, XW = 9, YW = 9) (
    input              clk,
    input              en,            // one stream sample per enabled clock
    input              sof,           // first sample of the frame
    input      [53:0]  din,           // {v2, p(t-1), p(t)}
    input      [17:0]  cc, c1, c2, c3, c4,
    output reg         osof,
    output reg [53:0]  dout           // {v2, p(t), p(t+1)}
);
    // window centre for input sample n is c = n - 4W - 5; 4 arithmetic stages follow
    localparam LAG = 4 * W + 9;

    // vertical taps: L[k] = p(n - kW), k = 0..8
    wire [18*9-1:0] L;
    assign L[17:0] = din[17:0];
    genvar k;
    generate for (k = 1; k <= 8; k = k + 1) begin : g_line
        fd_delay #(.DW(18), .D(W)) u_l(.clk(clk), .en(en), .din(L[18*(k-1) +: 18]), .q(L[18*k +: 18]));
    end endgenerate
    wire [35:0] ctr;                  // {v2, p(t-1)} of the window centre
    fd_delay #(.DW(36), .D(4*W+5)) u_c(.clk(clk), .en(en), .din(din[53:18]), .q(ctr));

    // shift registers: cd[k] index i holds L[k] of sample n-1-i (i = 0..4).
    // Row k = 4 is the centre row (p(c + 4 - i)); other rows give column taps p(c + (4-k)W) at i = 4.
    reg [18*5*9-1:0] cd;
    generate for (k = 0; k <= 8; k = k + 1) begin : g_cd
        always @(posedge clk) if (en)
            cd[90*k +: 90] <= {cd[90*k +: 72], L[18*k +: 18]};
    end endgenerate
    // centre row needs 9 taps: extend row 4 with 4 more registers
    reg [18*4-1:0] hx;
    always @(posedge clk) if (en) hx <= {hx[53:0], cd[90*4 + 72 +: 18]};
    wire [18*9-1:0] hr = {hx, cd[90*4 +: 90]};       // hr index i: p(n-4W-1-i) = p(c + 4 - i)
    wire signed [17:0] pc = hr[18*4 +: 18];

    // centre coordinates (cy wide enough for the flush region)
    reg  signed [XW+1:0] cx;
    reg  signed [YW+3:0] cy;
    wire signed [XW+1:0] cxn = sof ? W - 5 : cx;
    wire signed [YW+3:0] cyn = sof ? -5 : cy;
    reg  [XW+YW+3:0] n;
    wire [XW+YW+3:0] nn = sof ? 0 : n;
    always @(posedge clk) if (en) begin
        n  <= nn + 1'b1;
        cx <= (cxn == W - 1) ? 0 : cxn + 1'b1;
        cy <= (cxn == W - 1) ? cyn + 1'b1 : cyn;
    end

    // stage A: masked sums of the 4 neighbours at distance d
    function signed [17:0] nb(input [17:0] v, input ok);
        nb = ok ? $signed(v) : 18'sd0;
    endfunction
    wire signed [19:0] sum1 = nb(hr[18*3 +: 18], cxn + 1 < W) + nb(hr[18*5 +: 18], cxn >= 1) +
                              nb(cd[90*3 + 72 +: 18], cyn + 1 < H) + nb(cd[90*5 + 72 +: 18], cyn >= 1);
    wire signed [19:0] sum2 = nb(hr[18*2 +: 18], cxn + 2 < W) + nb(hr[18*6 +: 18], cxn >= 2) +
                              nb(cd[90*2 + 72 +: 18], cyn + 2 < H) + nb(cd[90*6 + 72 +: 18], cyn >= 2);
    wire signed [19:0] sum3 = nb(hr[18*1 +: 18], cxn + 3 < W) + nb(hr[18*7 +: 18], cxn >= 3) +
                              nb(cd[90*1 + 72 +: 18], cyn + 3 < H) + nb(cd[90*7 + 72 +: 18], cyn >= 3);
    wire signed [19:0] sum4 = nb(hr[18*0 +: 18], cxn + 4 < W) + nb(hr[18*8 +: 18], cxn >= 4) +
                              nb(cd[90*0 + 72 +: 18], cyn + 4 < H) + nb(cd[90*8 + 72 +: 18], cyn >= 4);
    wire real_c = (cyn >= 0) && (cyn < H);
    reg signed [19:0] s1, s2, s3, s4;
    reg signed [17:0] pa, pma;
    reg        [17:0] va;
    reg               ra;
    always @(posedge clk) if (en) begin
        s1 <= sum1; s2 <= sum2; s3 <= sum3; s4 <= sum4;
        pa <= pc; pma <= ctr[17:0]; va <= ctr[35:18]; ra <= real_c;
    end

    // stage B: products
    reg signed [35:0] mb0;
    reg signed [37:0] mb1, mb2, mb3, mb4;
    reg signed [17:0] pb, pmb;
    reg        [17:0] vb;
    reg               rb;
    always @(posedge clk) if (en) begin
        mb0 <= $signed(cc) * pa;
        mb1 <= $signed(c1) * s1; mb2 <= $signed(c2) * s2; mb3 <= $signed(c3) * s3; mb4 <= $signed(c4) * s4;
        pb <= pa; pmb <= pma; vb <= va; rb <= ra;
    end

    // stage C: Laplacian, scaled by 2^-14
    wire signed [40:0] lap = mb0 + mb1 + mb2 + mb3 + mb4;
    reg  signed [25:0] lq;
    reg  signed [17:0] pcc, pmc;
    reg         [17:0] vc;
    reg                rc;
    always @(posedge clk) if (en) begin
        lq <= lap >>> 14; pcc <= pb; pmc <= pmb; vc <= vb; rc <= rb;
    end

    // stage D: leapfrog update and saturation
    wire signed [44:0] up = $signed({1'b0, vc}) * lq;
    wire signed [28:0] pn = 2 * pcc - pmc + (up >>> 17);
    wire        [17:0] pns = (pn > 29'sd131071) ? 18'h1ffff : (pn < -29'sd131072) ? 18'h20000 : pn[17:0];
    always @(posedge clk) if (en) begin
        dout <= rc ? {vc, pcc, pns} : 54'd0;
        osof <= (nn == LAG - 1);
    end
endmodule

module seismic_fdtd #(
    parameter NCH = 64,               // independent shots
    parameter T   = 16,               // time steps per pass (cascaded engines)
    parameter W   = 256,
    parameter H   = 256,
    parameter XW  = 8,                // log2(W)
    parameter YW  = 8,                // log2(H)
    parameter CW  = 6                 // chain index width
) (
    input              clk,
    input              rst,
    input              ld_we,
    input      [CW-1:0] ld_ch,
    input      [XW+YW-1:0] ld_addr,
    input      [53:0]  ld_data,
    input              cfg_we,
    input      [2:0]   cfg_sel,
    input      [17:0]  cfg_data,
    input              start,
    output             busy,
    input      [CW-1:0] rd_ch,
    input      [XW+YW-1:0] rd_addr,
    output reg [53:0]  rd_data
);
    localparam NPIX = W * H;
    localparam LAG  = 4 * W + 9;
    localparam LEN  = NPIX + T * LAG;             // stream length per pass
    localparam NW   = $clog2(LEN + 1);
    localparam AW   = XW + YW;

    reg [17:0] cc, c1, c2, c3, c4, npass;
    always @(posedge clk) if (cfg_we) case (cfg_sel)
        3'd0: cc <= cfg_data; 3'd1: c1 <= cfg_data; 3'd2: c2 <= cfg_data;
        3'd3: c3 <= cfg_data; 3'd4: c4 <= cfg_data; default: npass <= cfg_data;
    endcase

    // pass sequencer: read pointer rn (0..LEN-1), write-back pointer from the cascade's sof
    reg          run, rv, rsof;
    reg [NW-1:0] rn;
    reg [17:0]   pass;
    always @(posedge clk) begin
        if (rst) begin
            run <= 1'b0; rv <= 1'b0;
        end else begin
            rv <= run; rsof <= run && rn == 0;
            if (start && !run) begin run <= 1'b1; rn <= 0; pass <= 0; end
            else if (run) begin
                if (rn == LEN - 1) begin
                    rn <= 0;
                    if (pass + 1'b1 == npass) run <= 1'b0;
                    pass <= pass + 1'b1;
                end else rn <= rn + 1'b1;
            end
        end
    end
    // flush region reads zero
    reg rzero;
    always @(posedge clk) rzero <= rn >= NPIX;
    assign busy = run || rv;

    wire [AW-1:0] raddr = run ? rn[AW-1:0] : rd_addr;
    reg  [CW-1:0] rch_q;
    wire [54*NCH-1:0] rq;
    genvar c, t;
    generate for (c = 0; c < NCH; c = c + 1) begin : g_ch
        reg  [53:0] field [0:NPIX-1];
        reg  [53:0] fq;
        reg  [AW-1:0] wa;
        wire [54*(T+1)-1:0] s;
        wire [T:0]          sf;
        assign s[53:0] = rzero ? 54'd0 : fq;
        assign sf[0]   = rsof;
        for (t = 0; t < T; t = t + 1) begin : g_t
            fd_engine #(.W(W), .H(H), .XW(XW), .YW(YW)) u_e(.clk(clk), .en(rv), .sof(sf[t]), .din(s[54*t +: 54]),
                .cc(cc), .c1(c1), .c2(c2), .c3(c3), .c4(c4), .osof(sf[t+1]), .dout(s[54*(t+1) +: 54]));
        end
        // write-back: the cascade output index counts from its sof
        reg wact;
        always @(posedge clk) begin
            if (rst) wact <= 1'b0;
            else if (rv && sf[T]) begin wact <= 1'b1; wa <= 1; end
            else if (rv && wact) begin
                if (wa == NPIX - 1) wact <= 1'b0;
                wa <= wa + 1'b1;
            end
        end
        wire [AW-1:0] wad = sf[T] ? {AW{1'b0}} : wa;
        always @(posedge clk) begin
            if (rv && (sf[T] || wact)) field[wad] <= s[54*T +: 54];
            else if (ld_we && ld_ch == c) field[ld_addr] <= ld_data;
            fq <= field[raddr];
        end
        assign rq[54*c +: 54] = fq;
    end endgenerate

    integer k;
    always @(posedge clk) begin
        rch_q <= rd_ch;
        rd_data <= 54'd0;
        for (k = 0; k < NCH; k = k + 1) if (rch_q == k) rd_data <= rq[54*k +: 54];
    end
endmodule
