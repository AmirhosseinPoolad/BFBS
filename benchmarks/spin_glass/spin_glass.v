// spin_glass: Monte Carlo engine for the 3D Edwards-Anderson spin glass (Janus-style).
//
// L x L x L periodic lattice, Ising spins, quenched +-1 couplings on the 3L^3 bonds (shared by
// R replicas, as needed for the overlap observable). Checkerboard Metropolis: every clock all
// sites of one parity in every replica are updated in parallel (a full sweep every 2 clocks).
// A site with n_sat satisfied bonds (of 6) flips if n_sat <= 3 (dE <= 0) and otherwise with
// probability exp(-beta dE), dE = 4 (n_sat - 3): a 32-bit random number is compared with the
// thresholds thr4, thr5, thr6 (host-set, = 2^32 exp(-4 beta k)). Random numbers: one xorshift32
// generator per replica and pair of neighbouring sites (one of each parity), stepped every clock.
// Spins are read back by the host (energy, overlap q between replicas, ...).
// Encoding: spin +1 -> 0, -1 -> 1; coupling J = +1 -> 0, -1 -> 1; bond (s_i, s_j, J) is
// satisfied when J s_i s_j = +1, i.e. !(J ^ s_i ^ s_j).
// Host: ld_we/ld_site/ld_data load {spin per replica (R bits), Jx, Jy, Jz} per site (bonds to
// the +x, +y, +z neighbour); cfg_we/cfg_sel (0..2 thr4..6, 3 seed, 4 sweeps)/cfg_data; start
// seeds the generators and runs nsweeps sweeps; busy; rd_site -> rd_spin (all replicas).

module spin_glass #(
    parameter L  = 14,
    parameter LW = 4,                 // log2(L)
    parameter R  = 2
) (
    input              clk,
    input              rst,
    input              ld_we,
    input      [3*LW-1:0] ld_site,     // z, y, x
    input      [R+2:0] ld_data,       // {spins[R-1:0], Jz, Jy, Jx}
    input              cfg_we,
    input      [2:0]   cfg_sel,
    input      [31:0]  cfg_data,
    input              start,
    output             busy,
    input      [3*LW-1:0] rd_site,
    output reg [R-1:0] rd_spin
);
    localparam NS = L * L * L, NP = NS / 2;

    reg [31:0] thr4, thr5, thr6, seed, nsw;
    always @(posedge clk) if (cfg_we) case (cfg_sel)
        3'd0: thr4 <= cfg_data; 3'd1: thr5 <= cfg_data; 3'd2: thr6 <= cfg_data;
        3'd3: seed <= cfg_data; default: nsw <= cfg_data;
    endcase

    reg  [NS-1:0]   jx, jy, jz;
    reg  [R*NS-1:0] s;                // replica r, site i at s[r*NS + i]
    reg             run, init, par;
    reg  [31:0]     cnt;

    // random generators: one per replica and site pair p = site index >> 1 (x = 2m, 2m+1)
    reg  [32*R*NP-1:0] rng;
    genvar i, r;
    generate for (i = 0; i < R*NP; i = i + 1) begin : g_rng
        wire [31:0] x0 = rng[32*i +: 32];
        wire [31:0] x1 = x0 ^ (x0 << 13);
        wire [31:0] x2 = x1 ^ (x1 >> 17);
        wire [31:0] x3 = x2 ^ (x2 << 5);
        localparam [31:0] MIX = (i + 1) * 32'h9E3779B9;
        always @(posedge clk)
            if (init) rng[32*i +: 32] <= (seed ^ MIX) | 32'd1;   // never zero
            else if (run) rng[32*i +: 32] <= x3;
    end endgenerate

    // site updates
    wire [R*NS-1:0] sn;
    generate for (r = 0; r < R; r = r + 1) begin : g_rep
        for (i = 0; i < NS; i = i + 1) begin : g_site
            localparam integer X = i % L, Y = (i / L) % L, Z = i / (L * L);
            localparam integer XP = Z*L*L + Y*L + (X + 1) % L,     XM = Z*L*L + Y*L + (X + L - 1) % L;
            localparam integer YP = Z*L*L + ((Y + 1) % L)*L + X,   YM = Z*L*L + ((Y + L - 1) % L)*L + X;
            localparam integer ZP = ((Z + 1) % L)*L*L + Y*L + X,   ZM = ((Z + L - 1) % L)*L*L + Y*L + X;
            localparam         PAR = (X + Y + Z) % 2;
            wire si = s[r*NS + i];
            wire [5:0] sat = ~({jx[i], jx[XM], jy[i], jy[YM], jz[i], jz[ZM]} ^ {6{si}} ^
                              {s[r*NS + XP], s[r*NS + XM], s[r*NS + YP], s[r*NS + YM], s[r*NS + ZP], s[r*NS + ZM]});
            wire [2:0] ns = sat[0] + sat[1] + sat[2] + sat[3] + sat[4] + sat[5];
            wire [31:0] rn = rng[32*(r*NP + i/2) +: 32];
            wire [31:0] th = ns[0] ? thr5 : ns[1] ? thr6 : thr4;      // ns = 4, 5, 6
            wire flip = (ns <= 3) || (rn < th);
            assign sn[r*NS + i] = (run && par == PAR && flip) ? !si : si;
        end
    end endgenerate

    integer k, kr;
    always @(posedge clk) begin
        if (rst) begin
            run <= 1'b0; init <= 1'b0;
        end else begin
            init <= start && !busy;
            if (init) begin run <= 1'b1; par <= 1'b0; cnt <= 0; end
            else if (run) begin
                par <= !par;
                if (par) begin
                    cnt <= cnt + 1'b1;
                    if (cnt + 1 == nsw) run <= 1'b0;
                end
            end
        end
        if (ld_we && !busy) begin
            for (k = 0; k < NS; k = k + 1)
                if (ld_site == k) begin
                    jx[k] <= ld_data[0]; jy[k] <= ld_data[1]; jz[k] <= ld_data[2];
                    for (kr = 0; kr < R; kr = kr + 1) s[kr*NS + k] <= ld_data[3 + kr];
                end
        end else s <= sn;
    end
    assign busy = run || init;

    integer m, mr;
    always @(posedge clk) begin
        rd_spin <= {R{1'b0}};
        for (m = 0; m < NS; m = m + 1)
            if (rd_site == m) for (mr = 0; mr < R; mr = mr + 1) rd_spin[mr] <= s[mr*NS + m];
    end
endmodule
