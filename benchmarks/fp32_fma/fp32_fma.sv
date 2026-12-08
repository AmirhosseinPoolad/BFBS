// IEEE 754-2008 binary32 fused multiply-add: r = round(a * b + c) with a single rounding.
// Full special-case support: subnormal inputs/outputs, signed zeros, infinities, quiet and
// signaling NaNs (canonical NaN 0x7FC00000 result). Rounding modes: 0 RNE, 1 RTZ, 2 RDN, 3 RUP.
// Flags {invalid, overflow, underflow, inexact} (underflow: tininess detected before rounding).
// Datapath: 24x24 significand product, addend aligned in a 78-bit exact frame (3 guard bits,
// far-out operand folded into a sticky bit), add/subtract with magnitude select, leading-one
// detection, normalize/denormalize shift, rounding on the packed {exponent, fraction}.
// One combinational stage between input and output registers (latency 2).
module fp32_fma (
    input  logic        clk,
    input  logic        in_valid,
    input  logic [31:0] a, b, c,
    input  logic [1:0]  rm,
    output logic        out_valid,
    output logic [31:0] r,
    output logic [3:0]  flags          // {NV, OF, UF, NX}
);
    localparam int FW = 78;

    logic [31:0] ra, rb, rc; logic [1:0] rrm; logic rv;
    always_ff @(posedge clk) begin
        ra <= a; rb <= b; rc <= c; rrm <= rm; rv <= in_valid;
    end

    logic [31:0] res; logic [3:0] fl;
    always_comb begin
        logic        sa, sb, sc, sp;
        logic [7:0]  xa, xb, xc;
        logic [22:0] fa, fb, fc;
        logic        a_nan, b_nan, c_nan, a_inf, b_inf, c_inf, a_zero, b_zero, c_zero, snan;
        logic [23:0] ma, mb, mc;
        logic [47:0] prod;
        logic signed [11:0] ea, eb, ec, ep, t, er, rsh;
        logic [FW-1:0] pf, cf, sum, nrm;
        logic        p_nz, sub, sres, sticky, rbit, inc, tiny, inexact, ovf, rdn;
        logic [6:0]  lead;
        logic [4:0]  lza, lzb;
        logic [FW-1:0] shmask;
        logic [31:0] packed_r;
        logic [8:0]  ebits;

        {sa, xa, fa} = ra; {sb, xb, fb} = rb; {sc, xc, fc} = rc;
        sp = sa ^ sb;
        a_nan = xa == 8'hFF && fa != 0; b_nan = xb == 8'hFF && fb != 0; c_nan = xc == 8'hFF && fc != 0;
        a_inf = xa == 8'hFF && fa == 0; b_inf = xb == 8'hFF && fb == 0; c_inf = xc == 8'hFF && fc == 0;
        a_zero = xa == 0 && fa == 0;    b_zero = xb == 0 && fb == 0;    c_zero = xc == 0 && fc == 0;
        snan = (a_nan && !fa[22]) || (b_nan && !fb[22]) || (c_nan && !fc[22]);
        rdn = rrm == 2'd2;

        // significands and effective biased exponents (subnormal: exponent 1, no hidden bit)
        ma = {xa != 0, fa}; mb = {xb != 0, fb}; mc = {xc != 0, fc};
        ea = (xa == 0) ? 12'sd1 : $signed({4'b0, xa});
        eb = (xb == 0) ? 12'sd1 : $signed({4'b0, xb});
        // normalize subnormal multiplicands so a nonzero product always has its MSB at bit 46/47
        lza = '0; for (int i = 0; i < 24; i++) if (ma[i]) lza = 5'(23 - i);
        lzb = '0; for (int i = 0; i < 24; i++) if (mb[i]) lzb = 5'(23 - i);
        if (xa == 0) begin ma = ma << lza; ea = 12'sd1 - $signed({7'b0, lza}); end
        if (xb == 0) begin mb = mb << lzb; eb = 12'sd1 - $signed({7'b0, lzb}); end
        ec = (xc == 0) ? 12'sd1 : $signed({4'b0, xc});
        prod = ma * mb;
        ep = ea + eb - 12'sd127;               // biased exponent of product bit 46
        p_nz = prod != 0;

        // exact frame: LSB weight 2^(ep-127-49); product at <<3, addend at <<t
        t = ec - ep + 12'sd26;
        if (t > 12'sd54 || !p_nz) begin
            pf = {{(FW-1){1'b0}}, p_nz};       // product far below: sticky only
            cf = {mc, 54'b0};
        end else begin
            pf = {27'b0, prod, 3'b0};
            if (t >= 0) cf = {54'b0, mc} << t;
            else begin
                // addend below the frame: shift right, keep a sticky bit
                logic [FW-1:0] full; logic [5:0] rs;
                full = {54'b0, mc};
                rs = (t < -12'sd30) ? 6'd30 : 6'(-t);
                cf = full >> rs;
                if ((full & ((78'b1 << rs) - 78'b1)) != 0) cf[0] = 1'b1;
            end
        end
        if (t > 12'sd54 || !p_nz) ep = ec + 12'sd26 - 12'sd54;   // re-anchor the frame on the addend

        // add / subtract magnitudes
        sub = sp ^ sc;
        if (!sub) begin sum = pf + cf; sres = sp; end
        else if (pf >= cf) begin sum = pf - cf; sres = sp; end
        else begin sum = cf - pf; sres = sc; end

        // leading one
        lead = '0;
        for (int i = 0; i < FW; i++) if (sum[i]) lead = 7'(i);

        // result exponent of the leading bit, and the right-shift that leaves 24 significand bits
        er  = $signed({5'b0, lead}) + ep - 12'sd49;
        rsh = $signed({5'b0, lead}) - 12'sd23;
        tiny = er < 12'sd1;
        if (tiny) rsh = 12'sd27 - ep;          // fixed subnormal position
        if (rsh >= 0) begin
            logic [6:0] s7; s7 = (rsh > 12'sd77) ? 7'd77 : 7'(rsh);
            nrm = sum >> s7;
            shmask = (78'b1 << s7) - 78'b1;
            rbit = (s7 == 0) ? 1'b0 : sum[s7 - 7'd1];
            sticky = (s7 <= 1) ? 1'b0 : ((sum & (shmask >> 1)) != 0);
            if (rsh > 12'sd77) begin nrm = '0; rbit = 1'b0; sticky = sum != 0; end
        end else begin
            nrm = sum << 7'(-rsh); rbit = 1'b0; sticky = 1'b0;
        end
        inexact = rbit || sticky;
        case (rrm)
            2'd0: inc = rbit && (sticky || nrm[0]);
            2'd1: inc = 1'b0;
            2'd2: inc = inexact && sres;
            default: inc = inexact && !sres;
        endcase
        ebits = tiny ? 9'd0 : 9'(er);
        ovf = !tiny && er >= 12'sd255;
        packed_r = {ebits[7:0], nrm[22:0]} + {30'b0, inc};      // 31-bit {exp, frac}
        if (!ovf && packed_r[30:23] == 8'hFF) ovf = 1'b1;       // rounded up to infinity

        fl = 4'b0;
        if (a_nan || b_nan || c_nan || ((a_inf || b_inf) && (a_zero || b_zero)) ||
            ((a_inf || b_inf) && c_inf && sp != sc)) begin
            res = 32'h7FC0_0000;
            fl[3] = snan || ((a_inf || b_inf) && (a_zero || b_zero)) ||
                    (!(a_nan || b_nan || c_nan) && (a_inf || b_inf) && c_inf && sp != sc);
        end else if (a_inf || b_inf) res = {sp, 8'hFF, 23'b0};
        else if (c_inf) res = {sc, 8'hFF, 23'b0};
        else if (sum == 0) begin
            // exact zero
            if ((!p_nz) && c_zero) res = {(sp == sc) ? sp : rdn, 31'b0};
            else res = {rdn, 31'b0};
        end else if (ovf) begin
            fl[2] = 1'b1; fl[0] = 1'b1;
            if (rrm == 2'd1 || (rrm == 2'd2 && !sres) || (rrm == 2'd3 && sres)) res = {sres, 8'hFE, 23'h7FFFFF};
            else res = {sres, 8'hFF, 23'b0};
        end else begin
            res = {sres, packed_r[30:0]};
            fl[0] = inexact;
            fl[1] = tiny && inexact;
        end
    end

    always_ff @(posedge clk) begin
        r <= res; flags <= fl; out_valid <= rv;
    end
endmodule
