// 3D improved Perlin noise (Perlin, SIGGRAPH 2002) with fractal octaves (fBm) for procedural
// textures and terrain. One sample per clock: OCT octave units run in parallel at coordinates
// scaled by 2^o and are summed with weights 2^-o. Every unit hashes the 8 cube corners through
// 7 dual-port copies of the loadable permutation table, evaluates fade curves 6t^5-15t^4+10t^3,
// corner gradients and the trilinear blend in fixed point (coordinates 8.16, result s1.16).
module perlin_ptab (                          // permutation table, two registered read ports
    input  logic       clk, we,
    input  logic [7:0] wa, wd, a, b,
    output logic [7:0] qa, qb
);
    logic [7:0] mem [0:255];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        qa <= mem[a]; qb <= mem[b];
    end
endmodule

module perlin_dly #(parameter W = 8, parameter N = 1) (input logic clk, input logic [W-1:0] d, output logic [W-1:0] q);
    logic [N*W-1:0] r;
    generate if (N == 1) begin : one always_ff @(posedge clk) r <= d; end
    else begin : many always_ff @(posedge clk) r <= {r[(N-1)*W-1:0], d}; end endgenerate
    assign q = r[(N-1)*W +: W];
endmodule

module perlin_fade (                          // latency 4
    input  logic        clk,
    input  logic [15:0] t,
    output logic [16:0] w                     // 0 .. 65536
);
    logic [15:0] t1, sq, cu;
    wire signed [20:0] in6 = $signed({3'b0, t1, 2'b0}) + $signed({4'b0, t1, 1'b0}) - 21'sd983040;   // 6t - 15
    logic signed [37:0] p; logic signed [21:0] u; logic [16:0] w3;
    assign u = $signed(p[37:16]) + 22'sd655360;                                                       // t(6t-15) + 10
    wire signed [38:0] f = $signed({1'b0, cu}) * u;
    wire [31:0] tt = t * t, ct = sq * t1;
    always_ff @(posedge clk) begin
        t1 <= t;  sq <= tt[31:16];
        cu <= ct[31:16]; p <= $signed({1'b0, t1}) * in6;
        w  <= w3;
        w3 <= (f[38:16] > 23'd65536) ? 17'd65536 : f[32:16];
    end
endmodule

module perlin_octave (                        // latency 13
    input  logic               clk,
    input  logic               we,
    input  logic [7:0]         wa, wd,
    input  logic [23:0]        x, y, z,       // 8.16
    output logic signed [17:0] n              // s1.16
);
    // ---- hashing: three table levels, one clock address + one clock RAM
    logic [7:0] y1, z1, z2, z3;
    logic [7:0] ha, hb;
    logic [7:0] s [0:3], q [0:3];
    perlin_ptab p0 (.clk(clk), .we(we), .wa(wa), .wd(wd), .a(x[23:16]), .b(x[23:16] + 8'd1), .qa(ha), .qb(hb));
    always_ff @(posedge clk) begin
        y1 <= y[23:16]; z1 <= z[23:16]; z2 <= z1; z3 <= z2;
        s[0] <= ha + y1; s[1] <= ha + y1 + 8'd1; s[2] <= hb + y1; s[3] <= hb + y1 + 8'd1;     // t = 2
    end
    perlin_ptab p1 (.clk(clk), .we(we), .wa(wa), .wd(wd), .a(s[0]), .b(s[1]), .qa(q[0]), .qb(q[1]));  // AA AB, t = 3
    perlin_ptab p2 (.clk(clk), .we(we), .wa(wa), .wd(wd), .a(s[2]), .b(s[3]), .qa(q[2]), .qb(q[3]));  // BA BB
    logic [8*8-1:0] h;                        // corner hashes, index {z, y, x}; valid t = 5
    for (genvar i = 0; i < 4; i++) begin : lv3
        logic [7:0] e0, e1;
        always_ff @(posedge clk) begin e0 <= q[i] + z3; e1 <= q[i] + z3 + 8'd1; end                   // t = 4
        // q order AA, AB, BA, BB = (x,y) 00, 01, 10, 11
        localparam int C = (i >> 1) | ((i & 1) << 1);
        perlin_ptab p (.clk(clk), .we(we), .wa(wa), .wd(wd), .a(e0), .b(e1), .qa(h[8*C +: 8]), .qb(h[8*(C+4) +: 8]));
    end
    // ---- fractions aligned with the hashes, and fade weights
    logic [15:0] fx, fy, fz;
    perlin_dly #(48, 5) df (.clk(clk), .d({x[15:0], y[15:0], z[15:0]}), .q({fx, fy, fz}));
    logic [16:0] u0, v0, w0, u, v, w;
    perlin_fade ffx (.clk(clk), .t(x[15:0]), .w(u0));
    perlin_fade ffy (.clk(clk), .t(y[15:0]), .w(v0));
    perlin_fade ffz (.clk(clk), .t(z[15:0]), .w(w0));
    perlin_dly #(17, 3) du (.clk(clk), .d(u0), .q(u));      // t = 7
    perlin_dly #(17, 5) dv (.clk(clk), .d(v0), .q(v));      // t = 9
    perlin_dly #(17, 7) dw (.clk(clk), .d(w0), .q(w));      // t = 11
    // ---- gradients (t = 7)
    logic signed [18:0] g [0:7];
    for (genvar c = 0; c < 8; c++) begin : gr
        wire signed [17:0] dx = $signed({2'b00, fx}) - ((c & 1) ? 18'sd65536 : 18'sd0);
        wire signed [17:0] dy = $signed({2'b00, fy}) - ((c & 2) ? 18'sd65536 : 18'sd0);
        wire signed [17:0] dz = $signed({2'b00, fz}) - ((c & 4) ? 18'sd65536 : 18'sd0);
        wire [3:0] k = h[8*c +: 4];
        wire signed [17:0] a = (k < 8) ? dx : dy;
        wire signed [17:0] b = (k < 4) ? dy : (k == 12 || k == 14) ? dx : dz;
        logic signed [17:0] ar, br; logic na, nb;
        always_ff @(posedge clk) begin
            ar <= a; br <= b; na <= k[0]; nb <= k[1];
            g[c] <= (na ? -ar : ar) + (nb ? -br : br);
        end
    end
    // ---- trilinear blend, two clocks per level
    logic signed [19:0] l1 [0:3], l2 [0:1], l3;
    for (genvar i = 0; i < 4; i++) begin : bx
        wire signed [19:0] ga, gb;
        assign ga = g[2*i]; assign gb = g[2*i+1];
        perlin_lerp e (.clk(clk), .a(ga), .b(gb), .t(u), .q(l1[i]));
    end
    perlin_lerp e0 (.clk(clk), .a(l1[0]), .b(l1[1]), .t(v), .q(l2[0]));
    perlin_lerp e1 (.clk(clk), .a(l1[2]), .b(l1[3]), .t(v), .q(l2[1]));
    perlin_lerp e2 (.clk(clk), .a(l2[0]), .b(l2[1]), .t(w), .q(l3));
    assign n = l3[17:0];
endmodule

module perlin_lerp (                          // a + t (b - a), latency 2
    input  logic clk, input logic signed [19:0] a, b, input logic [16:0] t, output logic signed [19:0] q
);
    logic signed [38:0] p; logic signed [19:0] a1;
    wire signed [20:0] d = b - a;
    always_ff @(posedge clk) begin
        p <= d * $signed({1'b0, t}); a1 <= a;
        q <= a1 + $signed(p[35:16]);
    end
endmodule

module perlin_noise #(parameter OCT = 4) (
    input  logic               clk,
    input  logic               rst,
    input  logic               ptab_we,
    input  logic [7:0]         ptab_addr, ptab_data,
    input  logic               in_valid,
    input  logic [23:0]        x, y, z,        // unsigned 8.16, lattice period 256
    output logic               out_valid,
    output logic signed [18:0] noise           // sum of octave_o / 2^o, s2.16
);
    for (genvar oi = 0; oi < OCT; oi++) begin : oc
        wire [23:0] xs, ys, zs;
        assign xs = x << oi; assign ys = y << oi; assign zs = z << oi;
        wire signed [17:0] ok;
        perlin_octave u (.clk(clk), .we(ptab_we), .wa(ptab_addr), .wd(ptab_data), .x(xs), .y(ys), .z(zs), .n(ok));
    end
    // weighted sum, one octave per clock (each octave delayed to meet the running sum)
    logic [(OCT+1)*19-1:0] acc;
    assign acc[0 +: 19] = '0;
    for (genvar k = 0; k < OCT; k++) begin : su
        logic signed [17:0] v; logic signed [18:0] r;
        if (k == 0) begin : z0 assign v = oc[0].ok; end
        else begin : zd perlin_dly #(18, k) d (.clk(clk), .d(oc[k].ok), .q(v)); end
        always_ff @(posedge clk) r <= $signed(acc[19*k +: 19]) + (v >>> k);
        assign acc[19*(k+1) +: 19] = r;
    end
    logic [12+OCT:0] vp;
    always_ff @(posedge clk) vp <= rst ? '0 : {vp[11+OCT:0], in_valid};
    assign out_valid = vp[12+OCT];
    assign noise = acc[19*OCT +: 19];
endmodule
