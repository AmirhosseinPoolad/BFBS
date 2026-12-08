// nbody_grav: GRAPE-style direct-summation N-body gravity accelerator (astrophysics).
//
// NI force pipelines, one i-particle each, all fed by the same j-particle stream (one
// j-particle per clock from an on-chip j-memory, broadcast to every pipeline). Each pipeline
// accumulates   a_i += m_j * (r_j - r_i) / (|r_j - r_i|^2 + eps^2)^(3/2)
// with a mixed fixed/floating-point datapath like the GRAPE chips:
//   positions: 32-bit signed fixed point; differences exact (33 bit)
//   dx,dy,dz -> floating point (24-bit mantissa, leading-zero normalize)
//   r^2 = dx^2 + dy^2 + dz^2 + eps^2 (three squarers, 4-term aligned add)
//   (r^2)^(-3/2): mantissa/exponent split (even exponent), 1024-entry piecewise-linear
//   table (BRAM ROM per pipeline, 18x14 interpolation multiply), exponent -3E/2
//   m_j * r^-3, then * dx, dy, dz (four 24x24 multiplies), each converted to 64-bit fixed
//   point by a barrel shifter (LSB weight 2^ash, host-set) and accumulated.
// Float format: value = mant * 2^exp, mant 24-bit with bit 23 set (or a zero flag).
// Host interface:
//   j-memory: j_we, j_addr, j_word (0..2: x/y/z staged, 3: mass word commits the particle),
//             j_data. Mass and eps^2 words: {exp[7:0] signed, mant[23:0]} (value = mant*2^exp).
//   i-particles: i_we, i_idx, i_axis (0..2), i_data
//   cfg_we: cfg_sel 0 eps^2 word, 1 ash (signed 10 bit), 2 nj (number of j-particles)
//   start -> busy .. done; rd_idx/rd_axis -> rd_data (64-bit force accumulator), 2 clocks.

module nbody_pipe #(parameter LAT = 0) (
    input              clk,
    input              clr,
    input              i_we,
    input      [1:0]   i_axis,
    input      [31:0]  i_data,
    input              jv,
    input      [31:0]  xj, yj, zj,
    input      [31:0]  mj,            // {exp8, mant24}
    input      [31:0]  eps2,          // {exp8, mant24}
    input      [9:0]   ash,
    output reg [63:0]  ax, ay, az
);
    reg signed [31:0] xi, yi, zi;
    always @(posedge clk) if (i_we) case (i_axis)
        2'd0: xi <= i_data; 2'd1: yi <= i_data; default: zi <= i_data;
    endcase

    // ---------------- S1: differences ----------------
    reg               v1;
    reg signed [32:0] d1x, d1y, d1z;
    reg [31:0]        m1;
    always @(posedge clk) begin
        v1 <= jv;
        d1x <= $signed({xj[31], xj}) - $signed({xi[31], xi});
        d1y <= $signed({yj[31], yj}) - $signed({yi[31], yi});
        d1z <= $signed({zj[31], zj}) - $signed({zi[31], zi});
        m1 <= mj;
    end

    // ---------------- S2: to floating point ----------------
    function [35:0] tofloat;           // {zero, sign, exp[9:0], mant[23:0]}
        input [32:0] d;
        reg   [32:0] mag, sh;
        integer k, lz;
        begin
            mag = d[32] ? -d : d;
            lz = 33;
            for (k = 0; k < 33; k = k + 1) if (mag[k]) lz = 32 - k;
            sh = mag << lz;
            tofloat = {mag == 33'd0, d[32], 10'd9 - lz[9:0], sh[32:9]};
        end
    endfunction
    reg        v2;
    reg [35:0] f2x, f2y, f2z;
    reg [31:0] m2;
    always @(posedge clk) begin
        v2 <= v1; m2 <= m1;
        f2x <= tofloat(d1x); f2y <= tofloat(d1y); f2z <= tofloat(d1z);
    end

    // ---------------- S3: squares ----------------
    function [34:0] square;            // {zero, exp[9:0], mant[23:0]}
        input [35:0] f;
        reg   [47:0] p;
        begin
            p = f[23:0] * f[23:0];
            if (p[47]) square = {f[35], f[33:24] + f[33:24] + 10'd24, p[47:24]};
            else       square = {f[35], f[33:24] + f[33:24] + 10'd23, p[46:23]};
        end
    endfunction
    reg        v3;
    reg [34:0] s3x, s3y, s3z;
    reg [35:0] f3x, f3y, f3z;
    reg [31:0] m3;
    always @(posedge clk) begin
        v3 <= v2; m3 <= m2; f3x <= f2x; f3y <= f2y; f3z <= f2z;
        s3x <= square(f2x); s3y <= square(f2y); s3z <= square(f2z);
    end

    // ---------------- S4: maximum exponent of the 4 terms ----------------
    wire [34:0] se = {1'b0, {{2{eps2[31]}}, eps2[31:24]}, eps2[23:0]};
    function [9:0] ex;                 // exponent, very small for zero terms
        input [34:0] s;
        ex = s[34] ? 10'h200 : s[33:24];
    endfunction
    function smax;                     // signed a >= b
        input [9:0] a, b;
        smax = $signed(a) >= $signed(b);
    endfunction
    wire [9:0] exx = ex(s3x), exy = ex(s3y), exz = ex(s3z), exe = ex(se);
    wire [9:0] mxy = smax(exx, exy) ? exx : exy;
    wire [9:0] mze = smax(exz, exe) ? exz : exe;
    wire [9:0] emx = smax(mxy, mze) ? mxy : mze;
    reg        v4;
    reg [9:0]  e4;
    reg [34:0] s4x, s4y, s4z, s4e;
    reg [35:0] f4x, f4y, f4z;
    reg [31:0] m4;
    always @(posedge clk) begin
        v4 <= v3; m4 <= m3; f4x <= f3x; f4y <= f3y; f4z <= f3z;
        e4 <= emx; s4x <= s3x; s4y <= s3y; s4z <= s3z; s4e <= se;
    end

    // ---------------- S5: aligned sum, normalize, table address ----------------
    function [25:0] align;
        input [34:0] s;
        input [9:0]  emax;
        reg   [9:0]  dd;
        begin
            dd = emax - s[33:24];
            align = (s[34] || dd > 10'd25) ? 26'd0 : ({2'b00, s[23:0]} >> dd);
        end
    endfunction
    wire [25:0] sum = align(s4x, e4) + align(s4y, e4) + align(s4z, e4) + align(s4e, e4);
    wire [23:0] r2m = sum[25] ? sum[25:2] : (sum[24] ? sum[24:1] : sum[23:0]);
    wire [9:0]  r2e = e4 + (sum[25] ? 10'd2 : (sum[24] ? 10'd1 : 10'd0));
    wire [9:0]  bigE = r2e + 10'd23;                  // r^2 = (r2m/2^23) * 2^bigE
    reg        v5;
    reg [9:0]  h5;                                     // E'/2 (E' = bigE rounded down to even)
    reg [13:0] fr5;
    reg [43:0] rom [0:1023];
    reg [43:0] t5;
    reg [35:0] f5x, f5y, f5z;
    reg [31:0] m5;
    initial begin
`include "rinv3_rom.vh"
    end
    always @(posedge clk) begin
        v5 <= v4; m5 <= m4; f5x <= f4x; f5y <= f4y; f5z <= f4z;
        h5 <= {bigE[9], bigE[9:1]};
        fr5 <= r2m[13:0];
        t5 <= rom[{bigE[0], r2m[22:14]}];
    end

    // ---------------- S6: interpolate (r^2)^(-3/2) ----------------
    wire [31:0] ip = t5[17:0] * fr5;
    wire [25:0] gg = t5[43:18] - ip[31:14];
    wire [23:0] gm = gg[25] ? gg[25:2] : gg[24] ? gg[24:1] : gg[23] ? gg[23:0] : {gg[22:0], 1'b0};
    wire [9:0]  gx = gg[25] ? 10'd2 : gg[24] ? 10'd1 : gg[23] ? 10'd0 : 10'h3ff;
    reg        v6;
    reg [33:0] r6;                                     // {exp, mant} of r^-3
    reg [35:0] f6x, f6y, f6z;
    reg [31:0] m6;
    always @(posedge clk) begin
        v6 <= v5; m6 <= m5; f6x <= f5x; f6y <= f5y; f6z <= f5z;
        r6 <= {gx - 10'd25 - (h5 + h5 + h5), gm};
    end

    // ---------------- S7: m_j * r^-3 ----------------
    wire [47:0] pm = m6[23:0] * r6[23:0];
    wire [9:0]  em = {{2{m6[31]}}, m6[31:24]} + r6[33:24];
    reg        v7;
    reg [33:0] q7;
    reg [35:0] f7x, f7y, f7z;
    always @(posedge clk) begin
        v7 <= v6; f7x <= f6x; f7y <= f6y; f7z <= f6z;
        q7 <= pm[47] ? {em + 10'd24, pm[47:24]} : {em + 10'd23, pm[46:23]};
    end

    // ---------------- S8: force components ----------------
    function [35:0] fmul;               // {zero, sign, exp, mant} = q * f
        input [33:0] q;
        input [35:0] f;
        reg   [47:0] p;
        reg   [9:0]  e;
        begin
            p = q[23:0] * f[23:0];
            e = q[33:24] + f[33:24];
            fmul = p[47] ? {f[35:34], e + 10'd24, p[47:24]} : {f[35:34], e + 10'd23, p[46:23]};
        end
    endfunction
    reg        v8;
    reg [35:0] g8x, g8y, g8z;
    always @(posedge clk) begin
        v8 <= v7;
        g8x <= fmul(q7, f7x); g8y <= fmul(q7, f7y); g8z <= fmul(q7, f7z);
    end

    // ---------------- S9: to 64-bit fixed point (LSB = 2^ash) ----------------
    function [64:0] tofixed;            // {sign, magnitude}
        input [35:0] g;
        input [9:0]  a;
        reg   [9:0]  k;                 // right shift of {mant, 40'b0}
        begin
            k = 10'd40 + a - g[33:24];
            if (g[35] || ($signed(k) > 63)) tofixed = 65'd0;
            else if ($signed(k) < 0)        tofixed = {g[34], {64{1'b1}}};   // overflow: saturate
            else                            tofixed = {g[34], {g[23:0], 40'd0} >> k[5:0]};
        end
    endfunction
    reg        v9;
    reg [64:0] t9x, t9y, t9z;
    always @(posedge clk) begin
        v9 <= v8;
        t9x <= tofixed(g8x, ash); t9y <= tofixed(g8y, ash); t9z <= tofixed(g8z, ash);
    end

    // ---------------- S10: accumulate ----------------
    always @(posedge clk) begin
        if (clr) begin
            ax <= 64'd0; ay <= 64'd0; az <= 64'd0;
        end else if (v9) begin
            ax <= t9x[64] ? ax - t9x[63:0] : ax + t9x[63:0];
            ay <= t9y[64] ? ay - t9y[63:0] : ay + t9y[63:0];
            az <= t9z[64] ? az - t9z[63:0] : az + t9z[63:0];
        end
    end
endmodule

module nbody_grav #(
    parameter NI  = 1800,             // force pipelines (i-particles)
    parameter IW  = 11,
    parameter JAW = 12                // j-memory address width (4096 particles)
) (
    input              clk,
    input              rst,
    input              j_we,
    input      [JAW-1:0] j_addr,
    input      [1:0]   j_word,
    input      [31:0]  j_data,
    input              i_we,
    input      [IW-1:0] i_idx,
    input      [1:0]   i_axis,
    input      [31:0]  i_data,
    input              cfg_we,
    input      [1:0]   cfg_sel,
    input      [31:0]  cfg_data,
    input              start,
    output             busy,
    input      [IW-1:0] rd_idx,
    input      [1:0]   rd_axis,
    output reg [63:0]  rd_data
);
    localparam DRAIN = 12;

    // registered host write bus
    reg            rj_we, ri_we, rc_we;
    reg [JAW-1:0]  rj_addr;
    reg [1:0]      rj_word, ri_axis, rc_sel;
    reg [IW-1:0]   ri_idx;
    reg [31:0]     r_jd, r_id, r_cd;
    always @(posedge clk) begin
        rj_we <= j_we && !rst; ri_we <= i_we && !rst; rc_we <= cfg_we && !rst;
        rj_addr <= j_addr; rj_word <= j_word; ri_idx <= i_idx; ri_axis <= i_axis; rc_sel <= cfg_sel;
        r_jd <= j_data; r_id <= i_data; r_cd <= cfg_data;
    end

    reg [31:0]  eps2;
    reg [9:0]   ash;
    reg [JAW:0] nj;
    always @(posedge clk) if (rc_we) case (rc_sel)
        2'd0: eps2 <= r_cd; 2'd1: ash <= r_cd[9:0]; default: nj <= r_cd[JAW:0];
    endcase

    // j-memory: {mass, z, y, x}
    reg [95:0]  jstage;
    reg [127:0] jmem [0:(1<<JAW)-1];
    reg [127:0] jq;
    reg [JAW:0] jc;
    always @(posedge clk) begin
        if (rj_we) case (rj_word)
            2'd0: jstage[31:0] <= r_jd; 2'd1: jstage[63:32] <= r_jd; 2'd2: jstage[95:64] <= r_jd;
            default: jmem[rj_addr] <= {r_jd, jstage};
        endcase
        jq <= jmem[jc[JAW-1:0]];
    end

    // sequencer: clear, stream nj particles, drain the pipelines
    reg        run, clr, rd_v;
    reg [4:0]  drain;
    always @(posedge clk) begin
        if (rst) begin
            run <= 1'b0; clr <= 1'b0; rd_v <= 1'b0; drain <= 5'd0;
        end else begin
            clr  <= start && !busy;
            rd_v <= run && jc < nj;
            if (clr) begin run <= 1'b1; jc <= 0; drain <= DRAIN; end
            else if (run) begin
                if (jc < nj) jc <= jc + 1'b1;
                else if (drain != 0) drain <= drain - 1'b1;
                else run <= 1'b0;
            end
        end
    end
    assign busy = run || clr;

    wire [64*NI-1:0] ax, ay, az;
    genvar p;
    generate for (p = 0; p < NI; p = p + 1) begin : g_pipe
        nbody_pipe u_pipe(.clk(clk), .clr(clr), .i_we(ri_we && ri_idx == p), .i_axis(ri_axis), .i_data(r_id),
            .jv(rd_v), .xj(jq[31:0]), .yj(jq[63:32]), .zj(jq[95:64]), .mj(jq[127:96]), .eps2(eps2), .ash(ash),
            .ax(ax[64*p +: 64]), .ay(ay[64*p +: 64]), .az(az[64*p +: 64]));
    end endgenerate

    // readout mux, two stages
    reg [IW-1:0] ri_q;
    reg [1:0]    ra_q;
    reg [191:0]  sel;
    integer k;
    always @(posedge clk) begin
        sel <= 192'd0;
        for (k = 0; k < NI; k = k + 1)
            if (rd_idx == k) sel <= {az[64*k +: 64], ay[64*k +: 64], ax[64*k +: 64]};
        ra_q <= rd_axis;
        rd_data <= ra_q == 2'd0 ? sel[63:0] : ra_q == 2'd1 ? sel[127:64] : sel[191:128];
    end
endmodule
