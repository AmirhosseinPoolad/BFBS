// cgh_hologram: computer-generated hologram of a cloud of light points, for a phase or amplitude
// modulator. A systolic array of COLS x ROWS pixels sums the light of one point per clock.
//
// Function
//   Every point j (position xj, yj in units of the pixel pitch p, distance zj, amplitude Aj, own phase
//   fj) lights the hologram plane with a spherical wave in Fresnel approximation. In turns (1 = 2 pi):
//       phase_j(x,y) = rho_j * ((x - xj)^2 + (y - yj)^2) + fj,   rho_j = p^2 / (2 * wavelength * zj)
//       U(x,y) = sum over j of Aj * exp(i * 2 pi * phase_j(x,y))
//   Output per pixel, 8 bits:  mode 0  arg U, 256 steps per turn (kinoform); 0 for U = 0. The angle is
//                                      within 0.0005 step of atan2(Im U, Re U) for the nonzero quantized
//                                      complex sum, measured before rounding the angle to a byte
//                              mode 1  128 + (Re U >> shift), clipped to 0..255 (amplitude hologram)
//   The frame is computed block by block (COLS x ROWS pixels), each block over all points.
//
// Number formats
//   x, y   signed, 4 fraction bits (17 bits); |pixel - x| and |pixel - y| have to stay below 4096
//   rho    unsigned 26 bits, unit 2^-36 turns per squared pixel (8 um pitch, 532 nm, 0.1 m: 6.0e-4)
//   A      unsigned 16 bits;  f  16 bits, unit 2^-16 turn
//   Column and row terms: a = floor(rho * d * 2^-16) (unit 2^-24), t = floor(a * d * 2^-12) modulo 1 turn
//   (unit 2^-16), d with 4 fraction bits. Their sum with f is rounded to 1/2048 turn and addresses a
//   table of round(32767 * cos), round(32767 * sin). The sums of products are exact: 32 + log2(POINTS)
//   bits hold POINTS points of full amplitude in phase.
//
// Configuration (cfg_valid for one clock, always accepted)
//   cfg_addr = {0, j, w}: word w of point j: 0 x, 1 y, 2 rho, 3 {A, f}. Points are written to the bank that
//              the next frame will use, also during a frame.
//   cfg_addr = {1, 0.., r}: r = 0 number of points (1..POINTS), 1 blocks per line (1..2048/COLS),
//              2 lines of blocks (1..2048/ROWS), 3 {mode, shift[5:0]}, 4 start: takes over the registers and
//              switches the banks; ignored while busy
//   The two banks alternate, so every frame needs its points written again. A reset also selects the first
//   bank again: points written before it have to be written again.
// Output (out_valid & out_ready): LANES pixels per beat, leftmost in bits 7:0. Blocks in raster order,
//   pixels of a block in raster order. out_last marks the final beat of the frame.
// Number rising edges after synchronous reset release starting at 1. At edges 1 through 2077,
//   busy is sampled high and start is ignored. Edge 2078 can accept start and writes the final
//   entry into each local table. After an accepted start, busy stays high through the last beat.
// Speed without stalls: one block every max(points, COLS*ROWS/LANES + COLS + ROWS + 14) clocks. Blocks
//   overlap: the sums are shifted out while the next block is computed.
// COLS, ROWS, LANES and POINTS are powers of two. LANES < COLS, COLS and ROWS <= 1024.
// POINTS must be at least 2 so the configuration register selector has three bits.

// t = rho*d*d + add with d = o + OFFSET pixels. Two multipliers, 5 clocks.
module cgh_axis #(
    parameter int OFFSET = 0
) (
    input  logic               clk,
    input  logic signed [16:0] o,
    input  logic [25:0]        rho,
    input  logic [15:0]        add,           // 4 clocks after o and rho
    output logic [15:0]        t
);
    logic signed [16:0] d1, d2, d3;
    logic signed [26:0] r1, a3;
    logic signed [43:0] m2, m4;
    always_ff @(posedge clk) begin
        d1 <= o + 17'(OFFSET * 16);
        r1 <= {1'b0, rho};
        m2 <= r1 * d1;
        d2 <= d1;
        a3 <= m2[42:16];
        d3 <= d2;
        m4 <= a3 * d3;
        t  <= m4[27:12] + add;
    end
endmodule

// One pixel: phase to cos/sin table to two multiply-accumulators, shadow register for the read-out.
module cgh_pixel #(
    parameter int ACC = 44
) (
    input  logic                    clk,
    input  logic                    rst,
    // table write
    input  logic                    tw_en,
    input  logic [10:0]             tw_addr,
    input  logic [31:0]             tw_data,
    // from the neighbours above and to the left, and on to the next ones
    input  logic [15:0]             i_col, i_row, i_amp,
    input  logic                    i_valid, i_last,
    output logic [15:0]             o_col, o_row, o_amp,
    output logic                    o_valid, o_last,
    // read-out chain
    output logic                    loaded,       // the sums of a block are being copied
    input  logic                    step,
    input  logic [2*ACC-1:0]        i_sum,
    output logic [2*ACC-1:0]        o_sum
);
    logic [31:0]           tab [0:2047];          // {sin, cos}
    logic [31:0]           q2;
    logic signed [15:0]    c3, s3;
    logic [10:0]           idx1;
    logic [15:0]           a1, a2, a3;
    logic                  v1, v2, v3, v4, l1, l2, l3, l4, fresh;
    logic signed [32:0]    pc4, ps4;
    logic signed [ACC-1:0] re, im;
    always_ff @(posedge clk) begin
        if (tw_en) tab[tw_addr] <= tw_data;
        o_col <= i_col;
        o_row <= i_row;
        o_amp <= i_amp;
        o_last <= i_last;
        idx1 <= 11'((o_col + o_row) >> 5);
        q2   <= tab[idx1];
        {s3, c3} <= q2;
        a1   <= o_amp;  a2 <= a1;  a3 <= a2;
        l1   <= o_last; l2 <= l1;  l3 <= l2; l4 <= l3;
        pc4  <= $signed({1'b0, a3}) * c3;
        ps4  <= $signed({1'b0, a3}) * s3;
        if (v4) begin
            re <= (fresh ? ACC'(0) : re) + ACC'(pc4);
            im <= (fresh ? ACC'(0) : im) + ACC'(ps4);
        end
        if (loaded)    o_sum <= {im, re};
        else if (step) o_sum <= i_sum;
        if (rst) begin
            o_valid <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0;
            loaded  <= 1'b0; fresh <= 1'b1;
        end else begin
            o_valid <= i_valid;
            v1 <= o_valid; v2 <= v1; v3 <= v2; v4 <= v3;
            loaded <= v4 && l4;
            if (v4) fresh <= l4;                  // the next product starts a new sum
        end
    end
endmodule

// Table contents: {round(32767*sin), round(32767*cos)} of k/2048 turn. CORDIC rotation in the first
// quadrant, one entry per clock. With 16 guard bits all entries round correctly.
module cgh_sincos (
    input  logic        clk,
    input  logic        rst,
    input  logic        i_valid,
    input  logic [10:0] i_k,
    output logic        o_valid,
    output logic [10:0] o_k,
    output logic [31:0] o_sc
);
    localparam int IT = 26;
    localparam logic [32*IT-1:0] ATAN = {        // atan(2^-i) in 2^-32 turns, i = 25 .. 0
        32'd20, 32'd41, 32'd81, 32'd163, 32'd326, 32'd652, 32'd1304, 32'd2608, 32'd5215, 32'd10430,
        32'd20861, 32'd41722, 32'd83443, 32'd166886, 32'd333772, 32'd667544, 32'd1335087, 32'd2670163,
        32'd5340245, 32'd10679838, 32'd21354465, 32'd42667331, 32'd85004756, 32'd167458907,
        32'd316933406, 32'd536870912};
    localparam logic signed [33:0] X0 = 34'sd1304025951;   // 32767 * 2^16 / CORDIC gain
    logic [IT:0][33:0]  x, y;
    logic [IT:0][32:0]  z;
    logic [IT:0][10:0]  k;
    logic [IT:0]        v;
    always_ff @(posedge clk) begin
        x[0] <= X0;
        y[0] <= '0;
        z[0] <= 33'({i_k[8:0], 21'd0});
        k[0] <= i_k;
        v    <= rst ? '0 : {v[IT-1:0], i_valid};
    end
    for (genvar i = 0; i < IT; i++) begin : g_it
        localparam logic signed [32:0] A = {1'b0, ATAN[32*i +: 32]};
        wire signed [33:0] xi = x[i], yi = y[i];
        wire signed [32:0] zi = z[i];
        always_ff @(posedge clk) begin
            k[i+1] <= k[i];
            if (zi >= 0) begin
                x[i+1] <= xi - (yi >>> i);
                y[i+1] <= yi + (xi >>> i);
                z[i+1] <= zi - A;
            end else begin
                x[i+1] <= xi + (yi >>> i);
                y[i+1] <= yi - (xi >>> i);
                z[i+1] <= zi + A;
            end
        end
    end
    logic signed [15:0] c, s;
    logic [10:0]        kr;
    logic               vr;
    always_ff @(posedge clk) begin
        c  <= 16'(($signed(x[IT]) + 34'sd32768) >>> 16);
        s  <= 16'(($signed(y[IT]) + 34'sd32768) >>> 16);
        kr <= k[IT];
        vr <= v[IT] && !rst;
        o_valid <= vr && !rst;
        o_k     <= kr;
        case (kr[10:9])
            2'd0:    o_sc <= {s, c};
            2'd1:    o_sc <= {c, 16'(-s)};
            2'd2:    o_sc <= {16'(-s), 16'(-c)};
            default: o_sc <= {16'(-c), s};
        endcase
    end
endmodule

// Complex sum to 8-bit output, one per clock, 26 clocks: block normalisation to 23 bits and CORDIC
// vectoring for arg U, shift and clip for Re U.
module cgh_lane #(
    parameter int ACC = 44
) (
    input  logic                  clk,
    input  logic signed [ACC-1:0] re, im,
    input  logic                  mode,
    input  logic [5:0]            shift,
    output logic [7:0]            pix
);
    localparam int IT = 18;
    localparam logic [24*IT-1:0] ATAN = {        // atan(2^-i) in 2^-24 turns, i = 17 .. 0
        24'd20, 24'd41, 24'd81, 24'd163, 24'd326, 24'd652, 24'd1304, 24'd2608, 24'd5215, 24'd10430,
        24'd20860, 24'd41718, 24'd83416, 24'd166669, 24'd332050, 24'd654136, 24'd1238021, 24'd2097152};

    // 1 to 5: common shift that brings the larger component to full scale
    logic signed [ACC-1:0] re1, im1, re2, im2, re3, im3, re4, im4, re5, im5;
    logic [ACC-2:0]        mag2;
    logic [5:0]            lz, lz3;
    logic [2:0]            lz4;
    always_comb begin
        lz = 6'(ACC-1);
        for (int i = 0; i < ACC-1; i++) if (mag2[i]) lz = 6'(ACC-2-i);
    end
    always_ff @(posedge clk) begin
        re1  <= re;
        im1  <= im;
        mag2 <= (re1[ACC-2:0] ^ {(ACC-1){re1[ACC-1]}}) | (im1[ACC-2:0] ^ {(ACC-1){im1[ACC-1]}});
        re2  <= re1; im2 <= im1;
        lz3  <= lz;
        re3  <= re2; im3 <= im2;
        re4  <= re3 <<< {lz3[5:3], 3'd0};
        im4  <= im3 <<< {lz3[5:3], 3'd0};
        lz4  <= lz3[2:0];
        re5  <= re4 <<< lz4;
        im5  <= im4 <<< lz4;
    end

    // 6: into the right half plane; 7 to 24: vectoring; 25: rounding
    logic [IT:0][24:0]  x, y;
    logic [IT:0][23:0]  z;
    wire  signed [24:0] xh = {{2{re5[ACC-1]}}, re5[ACC-1 -: 23]};
    wire  signed [24:0] yh = {{2{im5[ACC-1]}}, im5[ACC-1 -: 23]};
    logic [19:0]        nil;                       // U = 0, stages 5 to 24
    logic [7:0]         ang25;
    always_ff @(posedge clk) begin
        nil  <= {nil[18:0], re4 == 0 && im4 == 0};
        x[0] <= xh[24] ? -xh : xh;
        y[0] <= xh[24] ? -yh : yh;
        z[0] <= {xh[24], 23'd0};
        ang25 <= nil[19] ? 8'd0 : 8'((z[IT] + 24'h8000) >> 16);
    end
    for (genvar i = 0; i < IT; i++) begin : g_it
        localparam logic [23:0] A = ATAN[24*i +: 24];
        wire signed [24:0] xi = x[i], yi = y[i];
        always_ff @(posedge clk) begin
            if (yi >= 0) begin
                x[i+1] <= xi + (yi >>> i);
                y[i+1] <= yi - (xi >>> i);
                z[i+1] <= z[i] + A;
            end else begin
                x[i+1] <= xi - (yi >>> i);
                y[i+1] <= yi + (xi >>> i);
                z[i+1] <= z[i] - A;
            end
        end
    end

    // Real part: shift in two steps, clip, delay to the same stage
    logic signed [ACC-1:0] r2, r3;
    logic [21:0][7:0]      rd;                     // stages 4 to 25
    always_ff @(posedge clk) begin
        r2 <= re1 >>> {shift[5:3], 3'd0};
        r3 <= r2 >>> shift[2:0];
        rd <= {rd[20:0], (r3 > 127) ? 8'd255 : (r3 < -128) ? 8'd0 : {~r3[7], r3[6:0]}};
        pix <= mode ? rd[21] : ang25;
    end
endmodule

module cgh_hologram #(
    parameter int  COLS   = 64,
    parameter int  ROWS   = 32,
    parameter int  LANES  = 8,
    parameter int  POINTS = 4096,
    localparam int PW     = $clog2(POINTS),
    localparam int ACC    = 32 + PW,
    localparam int XW     = $clog2(2048/COLS),     // block column
    localparam int YW     = $clog2(2048/ROWS)
) (
    input  logic               clk,
    input  logic               rst,
    input  logic               cfg_valid,
    input  logic [PW+2:0]      cfg_addr,
    input  logic [31:0]        cfg_data,
    output logic               busy,
    output logic               out_valid,
    input  logic               out_ready,
    output logic [8*LANES-1:0] out_data,
    output logic               out_last
);
    localparam int STEPS = COLS * ROWS / LANES;
    localparam int SW    = $clog2(STEPS);
    localparam int CW    = $clog2(COLS);
    localparam int LAT   = 26;                     // cgh_lane
    localparam int LGF   = 6;

    // ---------------------------------------------------------------- registers and point banks
    logic [PW:0]  r_n, n;
    logic [XW:0]  r_bx, nbx;
    logic [YW:0]  r_by, nby;
    logic [6:0]   r_fmt, fmt;
    logic         wbank, ready;                    // bank written by the host, table complete
    logic         frame;
    wire          cfg_reg = cfg_valid && cfg_addr[PW+2];
    wire          start   = cfg_reg && cfg_addr[2:0] == 3'd4 && !busy;
    wire [PW:0]   pt_wa   = {wbank, cfg_addr[PW+1:2]};
    assign busy = !ready || frame;

    logic [16:0]  ptx [0:2*POINTS-1], pty [0:2*POINTS-1];
    logic [25:0]  ptr [0:2*POINTS-1];
    logic [31:0]  ptf [0:2*POINTS-1];              // {amplitude, phase}
    logic [PW-1:0] j;
    logic [16:0]  px1, py1, px2, py2;
    logic [25:0]  pr1, pr2;
    logic [31:0]  pf1, pf2;
    always_ff @(posedge clk) begin
        if (cfg_valid && !cfg_addr[PW+2]) begin
            if (cfg_addr[1:0] == 2'd0) ptx[pt_wa] <= cfg_data[16:0];
            if (cfg_addr[1:0] == 2'd1) pty[pt_wa] <= cfg_data[16:0];
            if (cfg_addr[1:0] == 2'd2) ptr[pt_wa] <= cfg_data[25:0];
            if (cfg_addr[1:0] == 2'd3) ptf[pt_wa] <= cfg_data;
        end
        px1 <= ptx[{!wbank, j}]; py1 <= pty[{!wbank, j}];
        pr1 <= ptr[{!wbank, j}]; pf1 <= ptf[{!wbank, j}];
        px2 <= px1; py2 <= py1; pr2 <= pr1; pf2 <= pf1;
        if (cfg_reg) begin
            if (cfg_addr[2:0] == 3'd0) r_n   <= cfg_data[PW:0];
            if (cfg_addr[2:0] == 3'd1) r_bx  <= cfg_data[XW:0];
            if (cfg_addr[2:0] == 3'd2) r_by  <= cfg_data[YW:0];
            if (cfg_addr[2:0] == 3'd3) r_fmt <= cfg_data[6:0];
        end
        if (start) begin
            n <= r_n; nbx <= r_bx; nby <= r_by; fmt <= r_fmt;
        end
    end

    // ---------------------------------------------------------------- point sequencer
    logic          feed;                           // points of the frame still to be sent
    logic          vacant;                         // the shadow registers can take the next block
    logic          tail;                           // the block in the shadow registers ends the frame
    logic [XW-1:0] bx, bx1, bx2;
    logic [YW-1:0] by, by1, by2;
    logic          done_shift, frame_end;
    logic          v1, v2, v3, l1, l2, l3;
    wire           j_end  = ({1'b0, j} + 1'b1 == n);
    wire           bx_end = ({1'b0, bx} + 1'b1 == nbx);
    wire           by_end = ({1'b0, by} + 1'b1 == nby);
    wire           send   = feed && (!j_end || vacant);   // the last point waits for the shadow registers
    logic signed [16:0] ox3, oy3;
    logic [25:0]   rho3;
    logic [31:0]   af3;
    always_ff @(posedge clk) begin
        bx1 <= bx; bx2 <= bx1;
        by1 <= by; by2 <= by1;
        l1  <= j_end; l2 <= l1; l3 <= l2;
        ox3 <= 17'({bx2, {(CW+4){1'b0}}}) - px2;
        oy3 <= 17'({by2, {($clog2(ROWS)+4){1'b0}}}) - py2;
        rho3 <= pr2;
        af3  <= pf2;
        if (rst) begin
            wbank <= 1'b0; frame <= 1'b0; feed <= 1'b0; vacant <= 1'b1; tail <= 1'b0;
            j <= '0; bx <= '0; by <= '0;
            v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0;
        end else begin
            v1 <= send; v2 <= v1; v3 <= v2;
            if (start) begin
                wbank <= !wbank;
                frame <= 1'b1;
                feed  <= 1'b1;
            end else if (frame_end) frame <= 1'b0;
            if (done_shift) vacant <= 1'b1;
            if (send) begin
                j <= j_end ? '0 : j + 1'b1;
                if (j_end) begin
                    vacant <= 1'b0;
                    tail   <= bx_end && by_end;
                    bx     <= bx_end ? '0 : bx + 1'b1;
                    if (bx_end) by <= by_end ? '0 : by + 1'b1;
                    if (bx_end && by_end) feed <= 1'b0;
                end
            end
        end
    end

    // ---------------------------------------------------------------- table set-up
    logic        tk_run, tw_en;
    logic [10:0] tk, tw_addr;
    logic [31:0] tw_data;
    always_ff @(posedge clk) begin
        if (rst) begin
            tk_run <= 1'b1; tk <= '0; ready <= 1'b0;
        end else begin
            if (tk_run) tk <= tk + 1'b1;
            if (&tk) tk_run <= 1'b0;
            if (tw_en && (&tw_addr)) ready <= 1'b1;
        end
    end
    cgh_sincos u_tab (.clk(clk), .rst(rst), .i_valid(tk_run), .i_k(tk),
                      .o_valid(tw_en), .o_k(tw_addr), .o_sc(tw_data));

    // ---------------------------------------------------------------- pixel array
    // Point data runs along the top edge (column units) and down the left edge (row units), one unit per
    // clock. Column terms move down and row terms move right at the same pace, so both meet in pixel
    // (r, c) r + c clocks after pixel (0, 0).
    logic [COLS-1:0][16:0] ox;
    logic [COLS-1:0][25:0] cr;
    logic [ROWS-1:0][16:0] oy;
    logic [ROWS-1:0][25:0] rr;
    logic [ROWS-1:0][31:0] ra;
    logic [ROWS-1:0]    rv, rl;
    wire  [15:0]        dn  [0:(ROWS+1)*COLS-1];   // column term entering row r, column c
    wire  [15:0]        rt  [0:ROWS*(COLS+1)-1];   // row term, amplitude, flags entering column c
    wire  [15:0]        am  [0:ROWS*(COLS+1)-1];
    wire                va  [0:ROWS*(COLS+1)-1];
    wire                la  [0:ROWS*(COLS+1)-1];
    wire  [2*ACC-1:0]   sum [0:ROWS*COLS+LANES-1]; // shadow registers in output order
    wire                ld  [0:ROWS*COLS-1];
    logic               step_r;

    for (genvar c = 0; c < COLS; c++) begin : g_col
        always_ff @(posedge clk) begin
            ox[c] <= (c == 0) ? ox3  : ox[(c == 0) ? 0 : c-1];
            cr[c] <= (c == 0) ? rho3 : cr[(c == 0) ? 0 : c-1];
        end
        cgh_axis #(.OFFSET(c)) u_ax (.clk(clk), .o(ox[c]), .rho(cr[c]), .add(16'd0), .t(dn[c]));
    end

    for (genvar r = 0; r < ROWS; r++) begin : g_row
        logic [15:0] f1, f2, f3, f4, a1, a2, a3, a4, a5;
        logic [4:0]  vd, ld5;
        logic        w_en;
        logic [10:0] w_addr;
        logic [31:0] w_data;
        always_ff @(posedge clk) begin
            oy[r] <= (r == 0) ? oy3  : oy[(r == 0) ? 0 : r-1];
            rr[r] <= (r == 0) ? rho3 : rr[(r == 0) ? 0 : r-1];
            ra[r] <= (r == 0) ? af3  : ra[(r == 0) ? 0 : r-1];
            rv[r] <= !rst && ((r == 0) ? v3 : rv[(r == 0) ? 0 : r-1]);
            rl[r] <= (r == 0) ? l3 : rl[(r == 0) ? 0 : r-1];
            f1 <= ra[r][15:0] + 16'd16;            // half a table step: rounding
            f2 <= f1; f3 <= f2; f4 <= f3;
            a1 <= ra[r][31:16];
            a2 <= a1; a3 <= a2; a4 <= a3; a5 <= a4;
            vd <= rst ? '0 : {vd[3:0], rv[r]};
            ld5 <= {ld5[3:0], rl[r]};
            w_en   <= tw_en && !rst;
            w_addr <= tw_addr;
            w_data <= tw_data;
        end
        cgh_axis #(.OFFSET(r)) u_ax (.clk(clk), .o(oy[r]), .rho(rr[r]), .add(f4), .t(rt[r*(COLS+1)]));
        assign am[r*(COLS+1)] = a5;
        assign va[r*(COLS+1)] = vd[4];
        assign la[r*(COLS+1)] = ld5[4];
        for (genvar c = 0; c < COLS; c++) begin : g_pix
            cgh_pixel #(.ACC(ACC)) u_pix (
                .clk(clk), .rst(rst), .tw_en(w_en), .tw_addr(w_addr), .tw_data(w_data),
                .i_col(dn[r*COLS+c]), .o_col(dn[(r+1)*COLS+c]),
                .i_row(rt[r*(COLS+1)+c]), .o_row(rt[r*(COLS+1)+c+1]),
                .i_amp(am[r*(COLS+1)+c]), .o_amp(am[r*(COLS+1)+c+1]),
                .i_valid(va[r*(COLS+1)+c]), .o_valid(va[r*(COLS+1)+c+1]),
                .i_last(la[r*(COLS+1)+c]), .o_last(la[r*(COLS+1)+c+1]),
                .loaded(ld[r*COLS+c]), .step(step_r),
                .i_sum(sum[r*COLS+c+LANES]), .o_sum(sum[r*COLS+c])
            );
        end
    end
    for (genvar i = 0; i < LANES; i++) begin : g_end
        assign sum[ROWS*COLS+i] = '0;
    end

    // ---------------------------------------------------------------- read-out
    // The far corner pixel is loaded last; then the shadow registers are shifted LANES pixels at a time.
    logic [SW:0]        left;                      // shifts to do
    logic [LGF:0]       held;                      // beats in the lanes, the FIFO and the output register
    logic               tail_r;
    logic [LAT-1:0]     ov, ol;
    logic [8*LANES-1:0] pix;
    wire                step = (left != 0) && !held[LGF];
    assign done_shift = step && (left == (SW+1)'(1));
    for (genvar i = 0; i < LANES; i++) begin : g_lane
        cgh_lane #(.ACC(ACC)) u_lane (
            .clk(clk), .re(sum[i][ACC-1:0]), .im(sum[i][2*ACC-1:ACC]),
            .mode(fmt[6]), .shift(fmt[5:0]), .pix(pix[8*i +: 8])
        );
    end

    logic [8*LANES:0] fifo [0:(1<<LGF)-1];
    logic [LGF:0]     wp, rp;
    wire              pop = (wp != rp) && (!out_valid || out_ready);
    assign frame_end = out_valid && out_ready && out_last;
    always_ff @(posedge clk) begin
        tail_r <= tail && done_shift;
        ol     <= {ol[LAT-2:0], tail_r};
        if (ov[LAT-1]) fifo[wp[LGF-1:0]] <= {ol[LAT-1], pix};
        if (pop) {out_last, out_data} <= fifo[rp[LGF-1:0]];
        if (rst) begin
            left <= '0; held <= '0; step_r <= 1'b0; ov <= '0;
            wp <= '0; rp <= '0; out_valid <= 1'b0;
        end else begin
            if (ld[ROWS*COLS-1]) left <= (SW+1)'(STEPS);
            else if (step)       left <= left - 1'b1;
            step_r <= step;
            held   <= held + (LGF+1)'(step) - (LGF+1)'(out_valid && out_ready);
            ov     <= {ov[LAT-2:0], step_r};
            wp     <= wp + (LGF+1)'(ov[LAT-1]);
            rp     <= rp + (LGF+1)'(pop);
            if (pop)            out_valid <= 1'b1;
            else if (out_ready) out_valid <= 1'b0;
        end
    end
endmodule
