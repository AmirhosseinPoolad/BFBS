// Ensemble integrator for the Lorenz-63 system (the classic testbed for chaotic dynamics and
// ensemble weather prediction) in IEEE binary32. Every member has its own complete floating-point
// datapath and advances one explicit-Euler step per clock:
//   x += dt*(s*(y-x));  y += dt*(x*(r-z)-y);  z += dt*(x*y-b*z)
// The operators are combinational (rounding to nearest even; subnormals flushed to zero; overflow
// saturates to infinity, NaNs are not generated because trajectories are bounded). A pipelined
// tree reports the ensemble's largest |x - x_0|, the divergence from control member 0.
module lz_mul (input logic [31:0] a, b, output logic [31:0] y);
    wire [47:0] p = {1'b1, a[22:0]} * {1'b1, b[22:0]};
    wire        s = a[31] ^ b[31];
    wire        z = (a[30:23] == 0) | (b[30:23] == 0);
    wire [23:0] m = p[47] ? {1'b0, p[46:24]} : {1'b0, p[45:23]};
    wire        g = p[47] ? p[23] : p[22];
    wire        t = p[47] ? (|p[22:0]) : (|p[21:0]);
    wire signed [9:0] e = $signed({2'b0, a[30:23]}) + $signed({2'b0, b[30:23]}) - (p[47] ? 10'sd126 : 10'sd127);
    wire [23:0] r = m + {23'd0, g & (t | m[0])};
    wire signed [9:0] er = e + $signed({9'd0, r[23]});
    assign y = (z || er <= 0) ? {s, 31'd0} : (er >= 255) ? {s, 8'hff, 23'd0} : {s, er[7:0], r[22:0]};
endmodule

module lz_add (input logic [31:0] a, b, input logic sub, output logic [31:0] y);
    wire [31:0] bb = {b[31] ^ sub, b[30:0]};
    wire        sw = bb[30:0] > a[30:0];
    wire [31:0] l = sw ? bb : a, k = sw ? a : bb;
    wire [26:0] ml = {l[30:23] != 0, l[22:0], 3'd0} & {27{l[30:23] != 0}};
    wire [26:0] mk = {k[30:23] != 0, k[22:0], 3'd0} & {27{k[30:23] != 0}};
    wire [7:0]  d = l[30:23] - k[30:23];
    wire [53:0] sh = {mk, 27'd0} >> d[4:0];
    wire [26:0] al = (d > 8'd26) ? {26'd0, |mk} : {sh[53:28], sh[27] | (|sh[26:0])};
    wire        es = l[31] ^ k[31];
    wire [27:0] su = es ? {1'b0, ml} - {1'b0, al} : {1'b0, ml} + {1'b0, al};
    logic [4:0] lz;
    always_comb begin lz = 5'd27; for (int i = 0; i < 27; i++) if (su[i]) lz = 5'(26 - i); end
    wire [26:0] n  = su[27] ? {su[27:2], su[1] | su[0]} : su[26:0] << lz;
    wire signed [9:0] e = $signed({2'b0, l[30:23]}) + (su[27] ? 10'sd1 : -$signed({5'd0, lz}));
    wire [24:0] r  = {1'b0, n[26:3]} + {24'd0, n[2] & (n[1] | n[0] | n[3])};
    wire signed [9:0] er = e + $signed({9'd0, r[24]});
    assign y = (su == 0) ? {l[31] & ~es, 31'd0} : (er <= 0) ? {l[31], 31'd0}
             : (er >= 255) ? {l[31], 8'hff, 23'd0} : {l[31], er[7:0], r[22:0]};
endmodule

module lz_max #(parameter N = 64) (input logic clk, input logic [N*31-1:0] d, output logic [30:0] q);
    generate if (N == 1) begin : leaf assign q = d; end
    else begin : lvl
        logic [N/2*31-1:0] r;
        for (genvar i = 0; i < N/2; i++) begin : m
            wire [30:0] a = d[2*i*31 +: 31], b = d[(2*i+1)*31 +: 31];
            always_ff @(posedge clk) r[i*31 +: 31] <= (a > b) ? a : b;
        end
        lz_max #(.N(N/2)) next (.clk(clk), .d(r), .q(q));
    end endgenerate
endmodule

module lorenz_ensemble #(parameter M = 64) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 par_we,        // sel: 0 sigma, 1 rho, 2 beta, 3 dt
    input  logic                 st_we,         // sel: 0 x, 1 y, 2 z of `member`
    input  logic [1:0]           sel,
    input  logic [$clog2(M)-1:0] member,
    input  logic [31:0]          din,
    input  logic                 step,          // advance the whole ensemble by one dt
    output logic [31:0]          dout,          // registered read of state `sel` of `member`
    output logic [31:0]          t_step,
    output logic [31:0]          spread         // max over members of |x_m - x_0|, binary32
);
    logic [31:0] sigma, rho, beta, dt;
    always_ff @(posedge clk) begin
        if (par_we) case (sel) 2'd0: sigma <= din; 2'd1: rho <= din; 2'd2: beta <= din; default: dt <= din; endcase
        if (rst) t_step <= '0; else if (step) t_step <= t_step + 1'b1;
    end
    logic [M*96-1:0] st;
    logic [M*31-1:0] ad;
    for (genvar m = 0; m < M; m++) begin : mem
        logic [31:0] x, y, z;
        wire  [31:0] yx, syx, ix, nx, rz, xrz, dy, iy, ny, xy, bz, dz, iz, nz, df;
        lz_add a0 (.a(y), .b(x), .sub(1'b1), .y(yx));
        lz_mul m0 (.a(sigma), .b(yx), .y(syx));
        lz_mul m1 (.a(dt), .b(syx), .y(ix));
        lz_add a1 (.a(x), .b(ix), .sub(1'b0), .y(nx));
        lz_add a2 (.a(rho), .b(z), .sub(1'b1), .y(rz));
        lz_mul m2 (.a(x), .b(rz), .y(xrz));
        lz_add a3 (.a(xrz), .b(y), .sub(1'b1), .y(dy));
        lz_mul m3 (.a(dt), .b(dy), .y(iy));
        lz_add a4 (.a(y), .b(iy), .sub(1'b0), .y(ny));
        lz_mul m4 (.a(x), .b(y), .y(xy));
        lz_mul m5 (.a(beta), .b(z), .y(bz));
        lz_add a5 (.a(xy), .b(bz), .sub(1'b1), .y(dz));
        lz_mul m6 (.a(dt), .b(dz), .y(iz));
        lz_add a6 (.a(z), .b(iz), .sub(1'b0), .y(nz));
        wire sel_m = st_we && member == m;
        always_ff @(posedge clk) begin
            if (sel_m && sel == 0) x <= din; else if (step) x <= nx;
            if (sel_m && sel == 1) y <= din; else if (step) y <= ny;
            if (sel_m && sel == 2) z <= din; else if (step) z <= nz;
        end
        assign st[96*m +: 96] = {z, y, x};
        lz_add ds (.a(x), .b(st[31:0]), .sub(1'b1), .y(df));
        logic [30:0] dr;
        always_ff @(posedge clk) dr <= df[30:0];
        assign ad[31*m +: 31] = dr;
    end
    logic [30:0] mx;
    lz_max #(.N(M)) tree (.clk(clk), .d(ad), .q(mx));
    assign spread = {1'b0, mx};
    wire [95:0] rd = st[96*member +: 96];
    always_ff @(posedge clk) dout <= (sel == 0) ? rd[31:0] : (sel == 1) ? rd[63:32] : rd[95:64];
endmodule
