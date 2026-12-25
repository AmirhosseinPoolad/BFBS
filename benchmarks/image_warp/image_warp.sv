// image_warp: lens-distortion and affine image warp, RGB 8:8:8, one output pixel per clock.
//
//   s_* -> writer -> two frame buffers of 4 banks -> bilinear filter -> FIFO -> m_*
//                          ^ address
//   raster (u,v) -> affine map -> lens model -> source position
//
// Every output pixel is fetched from the place in the source picture that the inverse mapping gives. Rotation by any
// angle and mirroring need any source line at any time, so whole frames are kept on chip.
//
// Function for output pixel u = 0..OUT_W-1, v = 0..OUT_H-1 (R = round half up, S = saturate):
//   x  = S(R(A02 + u*A00 + v*A01))       y  = S(R(A12 + u*A10 + v*A11))       normalised coordinates, 22 fraction bits, 25 bits
//   xx = R(x*x), yy = R(y*y), xy = R(x*y)    r2 = xx + yy                     19 fraction bits
//   h2 = S(R(r2*K3) + K2)  h1 = S(R(r2*h2) + K1)  f = S(R(r2*h1) + 1)         20 fraction bits, 27 bits
//   xd = S(R(x*f + 2*P1*xy + P2*(r2 + 2*xx)))                                 21 fraction bits, 27 bits
//   yd = S(R(y*f + P1*(r2 + 2*yy) + 2*P2*xy))
//   px = R(FX*xd + CX)                   py = R(FY*yd + CY)                   source position in pixels, 8 fraction bits
//   out = bilinear interpolation of the four pixels around (px, py), exact products, rounded once at the end
// This is the Brown-Conrady model with three radial and two tangential terms; with K1..P2 = 0 it is a plain affine map.
// A pixel outside of the source picture has the border colour (edges blend into it), or with clamp = 1 the colour of the
// nearest edge pixel.
//
// Streams: AXI4-Stream video, transfer on valid && ready. user marks the first pixel of a frame, last the final pixel of
// each line. Each good input frame gives exactly one output frame, in order.
// An input frame is dropped as a whole, and STATUS[0] set, if last comes too early or is missing at the end of a line, or if
// user comes inside the frame (that pixel then starts a new frame). Pixels between frames are dropped and set STATUS[1].
//
// Registers: written when cfg_we && cfg_ready; cfg_rdata returns register cfg_addr one clock later. Signed fields are two's
// complement in the low bits; the upper bits of a write are ignored and read as 0.
//   0  OUT_SIZE {height-1 [27:16], width-1 [11:0]}, up to 4096 x 4096
//   1  EDGE     {clamp [24], border colour [23:0]}
//   2..4  A00 A01 A02    5..7  A10 A11 A12      signed 32 bits, 28 fraction bits
//   8..12 K1 K2 K3 P1 P2                        signed 24 bits, 20 fraction bits
//   13 FX  14 FY  unsigned 24 bits, 12 fraction bits    15 CX  16 CY  signed 25 bits, 12 fraction bits
//   17 COMMIT   write only, any data: registers 0..16 take effect together, for all output frames that start later
//   18 IN_SIZE  {height-1 [27:16], width-1 [11:0]}; larger values than MAX_H-1, MAX_W-1 are stored as these. Used by the
//               input frames that start after the write; after reset the maximum size
//   19 STATUS   [0], [1] see above, sticky, write 1 to clear; [15:8] dropped frames, [31:16] good input frames (both wrap)
// A commit is taken over between two output frames; until then cfg_ready is low. No output frame starts before the first
// commit after a reset. Registers 0..16 are not changed by a reset and have no defined power-up value.
//
// busy is high from the clock after the first pixel of a frame is accepted until its output frame has been transferred
// completely or it has been dropped.
//
// Timing: an output frame takes OUT_W*OUT_H + 37 clocks if the sink does not stall; its first pixel is valid 40 clocks after the
// last input pixel is accepted, if the output is idle. Input is taken while a buffer is free, also during output.
//
// Limits: |x|, |y| < 4 (saturated beyond, so far points do not fold back into the picture through overflow). A polynomial
// that is not monotonic over the picture folds the image; that is a property of the coefficients. Bilinear filtering does not
// band-limit, so reductions beyond about 2:1 alias.
// MAX_W is a power of two, 4..4096; MAX_H is even, 2..4096.
module image_warp #(
    parameter int MAX_W = 1024,
    parameter int MAX_H = 768
) (
    input  logic        clk,
    input  logic        rst,            // synchronous

    input  logic        cfg_we,
    output logic        cfg_ready,
    input  logic [4:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        busy,

    input  logic        s_valid,
    output logic        s_ready,
    input  logic [23:0] s_data,
    input  logic        s_user,
    input  logic        s_last,

    output logic        m_valid,
    input  logic        m_ready,
    output logic [23:0] m_data,
    output logic        m_user,
    output logic        m_last
);
    localparam int XW = $clog2(MAX_W);
    localparam int YW = $clog2(MAX_H);
    localparam int BD = (MAX_W/2) * (MAX_H/2);      // words per bank
    localparam int BA = (XW - 1) + ((YW > 1) ? YW - 1 : 1);

    // ------------------------------------------------------------------------------------------------ registers
    typedef struct packed {
        logic [11:0]        oh, ow;
        logic               clamp;
        logic [23:0]        border;
        logic signed [31:0] a00, a01, a02, a10, a11, a12;
        logic signed [23:0] k1, k2, k3, p1, p2;
        logic [23:0]        fx, fy;
        logic signed [24:0] cx, cy;
    } set_t;

    set_t        st, act;               // staged and active set
    logic        commit, loaded, take;  // commit waiting, a set has been taken over since reset
    logic [11:0] in_wm, in_hm;          // size of the next input frame, minus 1
    logic [1:0]  flags;
    logic [7:0]  n_drop;
    logic [15:0] n_good;
    logic        ev_cut, ev_bad, ev_stray, ev_good, wr;

    assign cfg_ready = !commit;
    assign wr        = cfg_we && cfg_ready;

    always_ff @(posedge clk) begin
        if (wr) case (cfg_addr)
            5'd0:  {st.oh, st.ow}        <= {cfg_wdata[27:16], cfg_wdata[11:0]};
            5'd1:  {st.clamp, st.border} <= cfg_wdata[24:0];
            5'd2:  st.a00 <= cfg_wdata;
            5'd3:  st.a01 <= cfg_wdata;
            5'd4:  st.a02 <= cfg_wdata;
            5'd5:  st.a10 <= cfg_wdata;
            5'd6:  st.a11 <= cfg_wdata;
            5'd7:  st.a12 <= cfg_wdata;
            5'd8:  st.k1  <= cfg_wdata[23:0];
            5'd9:  st.k2  <= cfg_wdata[23:0];
            5'd10: st.k3  <= cfg_wdata[23:0];
            5'd11: st.p1  <= cfg_wdata[23:0];
            5'd12: st.p2  <= cfg_wdata[23:0];
            5'd13: st.fx  <= cfg_wdata[23:0];
            5'd14: st.fy  <= cfg_wdata[23:0];
            5'd15: st.cx  <= cfg_wdata[24:0];
            5'd16: st.cy  <= cfg_wdata[24:0];
            default: ;
        endcase
        if (take) act <= st;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            commit <= 1'b0;
            loaded <= 1'b0;
            in_wm  <= 12'(MAX_W - 1);
            in_hm  <= 12'(MAX_H - 1);
            flags  <= '0;
            n_drop <= '0;
            n_good <= '0;
        end else begin
            commit <= (wr && cfg_addr == 5'd17) || (commit && !take);
            loaded <= loaded || take;
            if (wr && cfg_addr == 5'd18) begin
                in_wm <= (cfg_wdata[11:0]  > 12'(MAX_W - 1)) ? 12'(MAX_W - 1) : cfg_wdata[11:0];
                in_hm <= (cfg_wdata[27:16] > 12'(MAX_H - 1)) ? 12'(MAX_H - 1) : cfg_wdata[27:16];
            end
            flags  <= (flags & ~((wr && cfg_addr == 5'd19) ? cfg_wdata[1:0] : 2'b00)) | {ev_stray, ev_cut || ev_bad};
            n_drop <= n_drop + 8'(ev_cut) + 8'(ev_bad);
            n_good <= n_good + 16'(ev_good);
        end
    end

    always_ff @(posedge clk) case (cfg_addr)
        5'd0:    cfg_rdata <= {4'd0, st.oh, 4'd0, st.ow};
        5'd1:    cfg_rdata <= {7'd0, st.clamp, st.border};
        5'd2:    cfg_rdata <= st.a00;
        5'd3:    cfg_rdata <= st.a01;
        5'd4:    cfg_rdata <= st.a02;
        5'd5:    cfg_rdata <= st.a10;
        5'd6:    cfg_rdata <= st.a11;
        5'd7:    cfg_rdata <= st.a12;
        5'd8:    cfg_rdata <= {8'd0, st.k1};
        5'd9:    cfg_rdata <= {8'd0, st.k2};
        5'd10:   cfg_rdata <= {8'd0, st.k3};
        5'd11:   cfg_rdata <= {8'd0, st.p1};
        5'd12:   cfg_rdata <= {8'd0, st.p2};
        5'd13:   cfg_rdata <= {8'd0, st.fx};
        5'd14:   cfg_rdata <= {8'd0, st.fy};
        5'd15:   cfg_rdata <= {7'd0, st.cx};
        5'd16:   cfg_rdata <= {7'd0, st.cy};
        5'd18:   cfg_rdata <= {4'd0, in_hm, 4'd0, in_wm};
        5'd19:   cfg_rdata <= {n_good, n_drop, 6'd0, flags};
        default: cfg_rdata <= '0;
    endcase

    // ------------------------------------------------------------------------------------------------ writer
    logic [1:0]       full;             // buffer holds a complete frame
    logic             wbuf, rbuf;
    logic             in_frame;
    logic [11:0]      wx, wy;           // position of the next pixel
    logic [11:0]      f_wm, f_hm;       // size of the frame being written
    logic [1:0][11:0] b_wm, b_hm;       // size of the frame in each buffer
    logic             acc, first, eol, good_px, frame_end, done_rd;
    logic [11:0]      px_x, px_y, px_wm, px_hm;

    assign s_ready = in_frame || !full[wbuf];
    assign acc     = s_valid && s_ready;
    assign first   = acc && s_user;
    assign px_x    = s_user ? 12'd0 : wx;
    assign px_y    = s_user ? 12'd0 : wy;
    assign px_wm   = s_user ? in_wm : f_wm;
    assign px_hm   = s_user ? in_hm : f_hm;
    assign eol     = px_x == px_wm;
    assign good_px = acc && (s_user || in_frame) && s_last == eol;
    assign frame_end = good_px && eol && px_y == px_hm;
    assign ev_good  = frame_end;
    assign ev_cut   = first && in_frame;                                // the old frame is lost
    assign ev_bad   = acc && (s_user || in_frame) && s_last != eol;     // the frame of this pixel is lost
    assign ev_stray = acc && !s_user && !in_frame;

    logic             we;
    logic             we_b;
    logic [1:0]       we_p;             // bank {y[0], x[0]}
    logic [BA-1:0]    wa;
    logic [23:0]      wd;

    always_ff @(posedge clk) begin
        if (rst) begin
            in_frame <= 1'b0;
            full     <= '0;
            wbuf     <= 1'b0;
            we       <= 1'b0;
        end else begin
            we <= good_px;
            if (acc) in_frame <= good_px && !frame_end;
            if (frame_end) wbuf <= !wbuf;
            for (int b = 0; b < 2; b++)
                full[b] <= (full[b] && !(done_rd && rbuf == 1'(b))) || (frame_end && wbuf == 1'(b));
        end
        if (acc) begin
            wx   <= eol ? 12'd0 : px_x + 12'd1;
            wy   <= eol ? px_y + 12'd1 : px_y;
            f_wm <= px_wm;
            f_hm <= px_hm;
        end
        if (frame_end) begin
            b_wm[wbuf] <= px_wm;
            b_hm[wbuf] <= px_hm;
        end
        we_b <= wbuf;
        we_p <= {px_y[0], px_x[0]};
        wa   <= BA'({px_y[11:1], px_x[XW-1:1]});
        wd   <= s_data;
    end

    // ------------------------------------------------------------------------------------------------ raster and affine map
    localparam int LAT  = 36;           // clocks from the issue of a pixel to its write into the output FIFO
    localparam int FAW  = 6;            // the FIFO holds more than LAT pixels: no gaps while the sink is ready
    localparam int AW   = 45;           // two products of 32 bits and up to 4095, plus the offset

    typedef enum logic [1:0] {IDLE, RUN, DRAIN} state_t;
    state_t               state;
    logic [11:0]          u, v;
    logic signed [AW-1:0] ax, ay, rx, ry;       // position of the pixel and of the first pixel of its line
    logic [LAT:1]         vld;
    logic [FAW:0]         used;                 // pixels issued and not yet transferred
    logic                 issue, u_end, v_end, pop;

    assign u_end   = u == act.ow;
    assign v_end   = v == act.oh;
    assign issue   = state == RUN && !used[FAW];
    assign take    = state == IDLE && commit;
    assign done_rd = state == DRAIN && vld == '0;

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            rbuf  <= 1'b0;
            used  <= '0;
            vld   <= '0;
        end else begin
            used <= used + (FAW+1)'(issue) - (FAW+1)'(pop);
            vld  <= {vld[LAT-1:1], issue};
            case (state)
                IDLE:    if (!commit && loaded && full[rbuf]) state <= RUN;
                RUN:     if (issue && u_end && v_end) state <= DRAIN;
                default: if (done_rd) begin
                    state <= IDLE;
                    rbuf  <= !rbuf;
                end
            endcase
        end
        if (state == IDLE) begin
            u  <= '0;
            v  <= '0;
            ax <= AW'(act.a02);
            ay <= AW'(act.a12);
            rx <= AW'(act.a02);
            ry <= AW'(act.a12);
        end else if (issue) begin
            if (u_end) begin
                u  <= '0;
                v  <= v + 12'd1;
                ax <= rx + AW'(act.a01);
                ay <= ry + AW'(act.a11);
                rx <= rx + AW'(act.a01);
                ry <= ry + AW'(act.a11);
            end else begin
                u  <= u + 12'd1;
                ax <= ax + AW'(act.a00);
                ay <= ay + AW'(act.a10);
            end
        end
    end

    // The pipeline below never stops. A number in a name is the clock after the issue in which the value is valid.
    // ------------------------------------------------------------------------------------------------ lens model
    logic signed [AW-6:0] ax1, ay1;
    logic signed [24:0]   x2, y2, x14, y14;             // .22
    logic signed [49:0]   mxx3, myy3, mxy3;             // .44
    logic signed [24:0]   xx4, yy4, xy4, xx5, yy5, xy14;// .19
    logic signed [25:0]   r5, r8, r11;                  // .19
    logic signed [26:0]   tx6, ty6, tx14, ty14;         // .19
    logic signed [26:0]   h8, h11, f14;                 // .20
    logic signed [52:0]   mh6, mh9, mh12;               // .39
    logic signed [34:0]   ah7, ah10, ah13;              // .20
    logic signed [51:0]   mxf15, myf15, mxf16, myf16;   // .42
    logic signed [50:0]   mp1xy15, mp2xy15, mp1ty15, mp2tx15;   // .39
    logic signed [52:0]   tx16, ty16;                   // .39
    logic signed [56:0]   sx17, sy17;                   // .42
    logic signed [36:0]   sx18, sy18;                   // .21
    logic signed [26:0]   xd19, yd19;                   // .21
    logic signed [51:0]   mx20, my20;                   // .33
    logic signed [53:0]   px21, py21;                   // .33

    function automatic logic signed [24:0] sat25(input logic signed [AW-6:0] a);
        sat25 = (a[AW-6:24] == '0 || a[AW-6:24] == '1) ? a[24:0] : {a[AW-6], {24{!a[AW-6]}}};
    endfunction
    function automatic logic signed [26:0] sat27(input logic signed [36:0] a);
        sat27 = (a[36:26] == '0 || a[36:26] == '1) ? a[26:0] : {a[36], {26{!a[36]}}};
    endfunction

    always_ff @(posedge clk) begin
        ax1 <= (AW-5)'((ax + AW'(32)) >>> 6);
        ay1 <= (AW-5)'((ay + AW'(32)) >>> 6);
        x2  <= sat25(ax1);
        y2  <= sat25(ay1);

        mxx3 <= x2 * x2;
        myy3 <= y2 * y2;
        mxy3 <= x2 * y2;
        xx4  <= 25'((mxx3 + 50'sd16777216) >>> 25);
        yy4  <= 25'((myy3 + 50'sd16777216) >>> 25);
        xy4  <= 25'((mxy3 + 50'sd16777216) >>> 25);
        r5   <= 26'(xx4) + 26'(yy4);
        xx5  <= xx4;
        yy5  <= yy4;
        tx6  <= 27'(r5) + (27'(xx5) <<< 1);
        ty6  <= 27'(r5) + (27'(yy5) <<< 1);

        mh6  <= r5 * act.k3;
        ah7  <= 35'((mh6 + 53'sd262144) >>> 19);
        h8   <= sat27(37'(ah7) + 37'(act.k2));
        mh9  <= r8 * h8;
        ah10 <= 35'((mh9 + 53'sd262144) >>> 19);
        h11  <= sat27(37'(ah10) + 37'(act.k1));
        mh12 <= r11 * h11;
        ah13 <= 35'((mh12 + 53'sd262144) >>> 19);
        f14  <= sat27(37'(ah13) + 37'sd1048576);

        mxf15   <= x14 * f14;
        myf15   <= y14 * f14;
        mp1xy15 <= act.p1 * xy14;
        mp2xy15 <= act.p2 * xy14;
        mp1ty15 <= act.p1 * ty14;
        mp2tx15 <= act.p2 * tx14;
        mxf16   <= mxf15;
        myf16   <= myf15;
        tx16    <= (53'(mp1xy15) <<< 1) + 53'(mp2tx15);
        ty16    <= (53'(mp2xy15) <<< 1) + 53'(mp1ty15);
        sx17    <= 57'(mxf16) + (57'(tx16) <<< 3);
        sy17    <= 57'(myf16) + (57'(ty16) <<< 3);
        sx18    <= 37'((sx17 + 57'sd1048576) >>> 21);
        sy18    <= 37'((sy17 + 57'sd1048576) >>> 21);
        xd19    <= sat27(sx18);
        yd19    <= sat27(sy18);

        mx20 <= $signed({1'b0, act.fx}) * xd19;
        my20 <= $signed({1'b0, act.fy}) * yd19;
        px21 <= 54'(mx20) + (54'(act.cx) <<< 21) + 54'sd16777216;       // half of the last place kept
        py21 <= 54'(my20) + (54'(act.cy) <<< 21) + 54'sd16777216;
    end

    iw_delay #(.W(50), .N(12)) d_xy (.clk, .d({x2, y2}),   .q({x14, y14}));
    iw_delay #(.W(26), .N(3))  d_r8 (.clk, .d(r5),         .q(r8));
    iw_delay #(.W(26), .N(3))  d_r11(.clk, .d(r8),         .q(r11));
    iw_delay #(.W(54), .N(8))  d_t  (.clk, .d({tx6, ty6}), .q({tx14, ty14}));
    iw_delay #(.W(25), .N(10)) d_p  (.clk, .d(xy4),        .q(xy14));

    // ------------------------------------------------------------------------------------------------ source pixels
    logic signed [20:0] xa22, xb22, ya22, yb22, xa23, xb23, ya23, yb23;     // left, right column; upper, lower row
    logic [7:0]         wx22, wy22, wx30, wy33;
    logic [3:0]         neg23, big23;                   // {lower, upper, right, left} outside of the picture
    logic [11:0]        xa24, xb24, ya24, yb24;
    logic [3:0]         in24;
    logic [1:0][XW-2:0] col25;                          // per parity of the column
    logic [1:0][BA-XW:0] row25;                         // per parity of the row
    logic [3:0]         in25, par25, in28, par28;       // the latter belong to q28
    logic [11:0]        wm, hm;
    logic [7:0][23:0]   q27;                            // {buffer, bank}
    logic [3:0][23:0]   q28;
    logic [3:0][23:0]   t29;                            // {lower right, lower left, upper right, upper left}

    assign wm = b_wm[rbuf];
    assign hm = b_hm[rbuf];

    function automatic logic [11:0] clamp12(input logic signed [20:0] a, input logic neg, input logic big, input logic [11:0] m);
        clamp12 = neg ? 12'd0 : big ? m : a[11:0];
    endfunction

    always_ff @(posedge clk) begin
        xa22 <= 21'(px21 >>> 33);
        ya22 <= 21'(py21 >>> 33);
        xb22 <= 21'(px21 >>> 33) + 21'sd1;
        yb22 <= 21'(py21 >>> 33) + 21'sd1;
        wx22 <= px21[32:25];
        wy22 <= py21[32:25];

        xa23  <= xa22;
        xb23  <= xb22;
        ya23  <= ya22;
        yb23  <= yb22;
        neg23 <= {yb22[20], ya22[20], xb22[20], xa22[20]};
        big23 <= {yb22 > $signed({9'd0, hm}), ya22 > $signed({9'd0, hm}), xb22 > $signed({9'd0, wm}), xa22 > $signed({9'd0, wm})};

        xa24 <= clamp12(xa23, neg23[0], big23[0], wm);
        xb24 <= clamp12(xb23, neg23[1], big23[1], wm);
        ya24 <= clamp12(ya23, neg23[2], big23[2], hm);
        yb24 <= clamp12(yb23, neg23[3], big23[3], hm);
        in24 <= ~(neg23 | big23) | {4{act.clamp}};

        // Two columns side by side have different parity; clamped to the same column, both tap positions read one bank.
        for (int p = 0; p < 2; p++) begin
            col25[p] <= (xa24[0] == 1'(p)) ? xa24[XW-1:1] : xb24[XW-1:1];
            row25[p] <= (ya24[0] == 1'(p)) ? (BA-XW+1)'(ya24[11:1]) : (BA-XW+1)'(yb24[11:1]);
        end
        in25  <= in24;
        par25 <= {yb24[0], ya24[0], xb24[0], xa24[0]};

        for (int b = 0; b < 4; b++) q28[b] <= q27[{rbuf, 2'(b)}];
        for (int t = 0; t < 4; t++)
            t29[t] <= (in28[t[0]] && in28[2 + t[1]]) ? q28[{par28[2 + t[1]], par28[t[0]]}] : act.border;
    end

    iw_delay #(.W(8), .N(3)) d_f (.clk, .d({in25, par25}), .q({in28, par28}));

    genvar b, p;
    generate for (b = 0; b < 2; b = b + 1) begin : g_buf
        for (p = 0; p < 4; p = p + 1) begin : g_bank
            logic [23:0] mem [0:BD-1];
            logic [23:0] q26;
            always_ff @(posedge clk) begin
                if (we && we_b == 1'(b) && we_p == 2'(p)) mem[wa] <= wd;
                q26 <= mem[{row25[p/2], col25[p%2]}];
                q27[4*b + p] <= q26;
            end
        end
    end endgenerate

    // ------------------------------------------------------------------------------------------------ bilinear filter
    logic [2:0][7:0] o36;
    iw_delay #(.W(8), .N(8))  d_wx (.clk, .d(wx22), .q(wx30));
    iw_delay #(.W(8), .N(11)) d_wy (.clk, .d(wy22), .q(wy33));
    genvar c;
    generate for (c = 0; c < 3; c = c + 1) begin : g_col
        iw_lerp u (.clk, .wx(wx30), .wy(wy33), .ul(t29[0][8*c +: 8]), .ur(t29[1][8*c +: 8]),
                   .ll(t29[2][8*c +: 8]), .lr(t29[3][8*c +: 8]), .q(o36[c]));
    end endgenerate

    // ------------------------------------------------------------------------------------------------ output FIFO
    logic [25:0]    fifo [0:(1<<FAW)-1];
    logic [25:0]    fq;
    logic [FAW-1:0] fwp, frp;
    logic [FAW:0]   occ;
    logic           t_user, t_last;

    iw_delay #(.W(2), .N(LAT)) d_tag (.clk, .d({u == '0 && v == '0, u_end}), .q({t_user, t_last}));

    assign pop    = m_valid && m_ready;
    assign m_data = fq[23:0];
    assign m_user = fq[25];
    assign m_last = fq[24];
    assign busy   = in_frame || (full != '0) || (used != '0);

    always_ff @(posedge clk) begin
        if (vld[LAT]) fifo[fwp] <= {t_user, t_last, o36};
        fq <= fifo[frp + FAW'(pop)];
        if (rst) begin
            fwp     <= '0;
            frp     <= '0;
            occ     <= '0;
            m_valid <= 1'b0;
        end else begin
            fwp     <= fwp + FAW'(vld[LAT]);
            frp     <= frp + FAW'(pop);
            occ     <= occ + (FAW+1)'(vld[LAT]) - (FAW+1)'(pop);
            m_valid <= occ > (FAW+1)'(pop);
        end
    end
endmodule

// N >= 2 clocks of delay
module iw_delay #(
    parameter int W = 8,
    parameter int N = 2
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N*W-1:0] s;
    always_ff @(posedge clk) s <= {s[(N-1)*W-1:0], d};
    assign q = s[N*W-1 -: W];
endmodule

// Bilinear interpolation of one colour, 7 clocks from the pixels to q. wx arrives one clock after its pixels, wy four clocks.
module iw_lerp (
    input  logic       clk,
    input  logic [7:0] wx, wy,
    input  logic [7:0] ul, ur, ll, lr,
    output logic [7:0] q
);
    logic signed [8:0]  du1, dl1;               // horizontal differences
    logic [7:0]         u1, l1, u2, l2;
    logic signed [17:0] mu2, ml2;
    logic [15:0]        u3, l3, u4, u5;         // rows, 8 fraction bits
    logic signed [16:0] d4;
    logic signed [25:0] m5;
    logic [23:0]        s6;                     // 16 fraction bits, rounding included
    always_ff @(posedge clk) begin
        du1 <= $signed({1'b0, ur}) - $signed({1'b0, ul});
        dl1 <= $signed({1'b0, lr}) - $signed({1'b0, ll});
        u1  <= ul;
        l1  <= ll;
        mu2 <= du1 * $signed({1'b0, wx});
        ml2 <= dl1 * $signed({1'b0, wx});
        u2  <= u1;
        l2  <= l1;
        u3  <= 16'($signed({2'b00, u2, 8'd0}) + mu2);
        l3  <= 16'($signed({2'b00, l2, 8'd0}) + ml2);
        d4  <= $signed({1'b0, l3}) - $signed({1'b0, u3});
        u4  <= u3;
        m5  <= d4 * $signed({1'b0, wy});
        u5  <= u4;
        s6  <= 24'($signed({2'b00, u5, 8'd0}) + m5 + 26'sd32768);
        q   <= s6[23:16];
    end
endmodule
