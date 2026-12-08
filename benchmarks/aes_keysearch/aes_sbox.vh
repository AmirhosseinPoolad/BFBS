    // AES S-box (FIPS-197) as logic: multiplicative inverse in GF(2^8) mod x^8+x^4+x^3+x+1
    // by the addition chain x^254 = x^240 * x^12 * x^2 (4 multiplications, squarings are
    // linear), followed by the affine transformation.
    function [7:0] gmul(input [7:0] a, input [7:0] b);
        reg [14:0] p;
        integer i;
        begin
            p = 15'd0;
            for (i = 0; i < 8; i = i + 1) if (b[i]) p = p ^ ({7'd0, a} << i);
            for (i = 14; i >= 8; i = i - 1) if (p[i]) p = p ^ (15'h11b << (i - 8));
            gmul = p[7:0];
        end
    endfunction
    function [7:0] gsq(input [7:0] a);
        gsq = gmul(a, a);
    endfunction
    function [7:0] sbox(input [7:0] x);
        reg [7:0] x2, x3, x12, x15, x240, v;
        begin
            x2   = gsq(x);
            x3   = gmul(x2, x);
            x12  = gsq(gsq(x3));
            x15  = gmul(x12, x3);
            x240 = gsq(gsq(gsq(gsq(x15))));
            v    = gmul(gmul(x240, x12), x2);                         // x^254 = x^-1 (0 -> 0)
            sbox = v ^ {v[6:0], v[7]} ^ {v[5:0], v[7:6]} ^ {v[4:0], v[7:5]} ^ {v[3:0], v[7:4]} ^ 8'h63;
        end
    endfunction
