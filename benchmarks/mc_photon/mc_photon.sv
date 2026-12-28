// Monte Carlo simulation of light transport in layered, turbid media (the MCML problem).
//
// Photon packets enter a stack of up to 8 plane layers at the origin, straight down, and are
// followed through scattering, absorption, reflection and refraction until they leave the stack or
// die. The result is the absorbed energy per depth and radius, A[z][r], and the diffuse
// reflectance and transmittance per radius, Rd[r] and Tt[r].
//
// Method (hop, boundary, drop, spin, roulette of Wang and Jacques): E engines work on their own
// photons. An engine is one pipeline closed to a loop of 28 clocks. It holds 28 photons and
// computes one path segment in every clock: the flight to the next interaction or to the layer
// boundary, whichever comes first, and what happens there. A photon that ends is replaced by a new
// one at once.
//   Flight:     s = -ln(xi) mean free paths; if a boundary is nearer, the photon stops on it and
//               keeps the rest of s for the next segment.
//   Drop:       the fraction mua/(mua+mus) of the weight goes to A at the place of the interaction.
//   Spin:       Henyey-Greenstein polar angle for the anisotropy g, uniform azimuth.
//   Roulette:   a weight below 2^-13 survives with probability 1/8 and is then multiplied by 8.
//   Boundary:   Fresnel reflectance for unpolarised light; the packet is reflected or refracted as a
//               whole. Leaving the first layer upwards counts in Rd, the last one downwards in Tt.
// Reciprocal, square root, logarithm and sine come from tables with linear interpolation.
//
// Units: lengths are in units of one bin; the bins of A are 1 x 1 in depth and radius. The last
// bin of an axis also takes everything beyond it. Weights are in units of 2^-26.
//
// Configuration (cfg_we, cfg_addr = {field, index}, cfg_data; ignored while busy):
//   field 0   index 0..8      depth of boundary i, Q11.16; layer i lies between i and i+1, boundary
//                             0 is at depth 0, layers must be at least 1/256 thick
//   field 1   index = layer   mean free path 1/(mua+mus), Q11.14; bit 31: clear layer without interaction
//   field 2   index = layer   mua/(mua+mus), Q1.24
//   field 3   index = layer   1-g, Q2.26
//   field 4   index = layer   2g, signed Q2.23
//   field 5   index = layer   1-g^2, Q1.26
//   field 6   index = layer   1+g^2, Q2.26
//   field 7   index = layer   1/(2g) = m 2^e: m in bits 24..0, signed Q1.24, 1/2 <= |m| < 1; e in bits
//                             27..25; bit 31: isotropic (g = 0), fields 3..6 unused
//   field 8   index = {layer, down}   n of the layer / n behind its upper (down = 0) or lower boundary, Q3.22
//   field 9   index = {layer, down}   the square of field 8, Q4.21
//   field 10  index 0: number of the last layer   1: photons per engine (24 bits)
//             2: launch weight, Q1.26, for example 1 - specular reflectance   3, 4: seed, low and high word
//   Ranges: g = 0 or 1/64 <= |g| <= 0.99; field 8 between 0.4 and 2.5; mean free path 1/64
//   to 88 bins (lengths are rounded to 2^-16, a flight is cut at 2048 bins).
// Operation: start is taken when busy is low. With reseed the random generators are loaded from the seed
// first (12 E clocks; needed once after power-up, and after a reset for repeatable results), with
// clear the tallies are zeroed (4^NB clocks; needed once after power-up and after a reset during a
// run). Without clear, results add up over runs. A seeded run is repeatable bit by bit.
// Read-out: rd_en with rd_addr when busy is low, one per clock; rd_valid and the sum over all engines
// follow E + 2 clocks later. rd_addr[15:14] = 0: A, rd_addr[13:0] = z * 2^NB + r; 1: Rd, 2: Tt,
// rd_addr[13:0] = r; 3: weight won minus weight lost by roulette, signed. For every run exactly
//     photons * E * launch weight + roulette balance = sum A + sum Rd + sum Tt.
//
// Limits: a tally of an engine wraps at 2^52, the weight of 2^26 photons (the roulette balance at
// +-2^51), so clear before more than 2^26 photons per engine add up. A photon further than 2048 bins
// from the axis stops moving outwards. Directions are not
// renormalised (rounding errors of 2^-22 per scattering); a component is limited to -1..1.
// Reset is synchronous and drops a run and pending reads; configuration and random state survive, also
// configuration writes in the clocks before a reset and, if busy is low, in the reset clock itself.
// The tallies must be cleared after a dropped run. A write in the clock of start counts for that run,
// but a seed written then only for the next one. All signals between engines are passed from one engine to the next.
//
// The configuration fields are kept in one 16-word memory with clocked read per field and engine.

// Contents of the function tables: {value, difference to the next value}, see mc_table. The tables
// of 1024 words leave the upper half empty.
package mc_tables;
    typedef logic [2048*45-1:0] table_t;                // word i in bits 45 i + 44 .. 45 i

    // Function k at the h-th half step; h = 2048 belongs to m = 2.
    function automatic real fn(input int k, input int h);
        real x, m;
        x = h / 2048.0;
        m = (h > 2048) ? 2.0 * x : 1.0 + x;
        case (k)
            0: fn = $ln(m);
            1: fn = 1.0 / m;
            2: fn = $sqrt(m);
            3: fn = 1.0 / $sqrt(m);
            4: fn = $sin(x * 1.5707963267948966);
            default: fn = $cos(x * 1.5707963267948966);
        endcase
    endfunction

    function automatic table_t build(input int k, input int words);
        int  i;
        real a, d;
        build = '0;
        for (i = words - 1; i >= 0; i = i - 1) begin
            a = fn(k, 2 * i);
            d = fn(k, 2 * i + 2) - a;
            a = a + (fn(k, 2 * i + 1) - a - d / 2.0) / 2.0;     // half of the chord's error in the middle
            if (d < 0.0) d = -d;
            build = (build << 45) | table_t'({26'($rtoi(a * 33554432.0 + 0.5)), 19'($rtoi(d * 268435456.0 + 0.5))});
        end
    endfunction

    localparam table_t LN     = build(0, 1024);
    localparam table_t RCP    = build(1, 1024);
    localparam table_t ROOT   = build(2, 2048);
    localparam table_t RROOT  = build(3, 2048);
    localparam table_t SINE   = build(4, 1024);
    localparam table_t COSINE = build(5, 1024);
endpackage

module mc_photon #(
    parameter int E  = 100,                 // engines, 1..127
    parameter int NB = 7                    // 2^NB bins in depth and in radius, 3..7
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        cfg_we,
    input  logic [7:0]  cfg_addr,
    input  logic [31:0] cfg_data,

    input  logic        start,
    input  logic        reseed,
    input  logic        clear,
    output logic        busy,

    input  logic        rd_en,
    input  logic [15:0] rd_addr,
    output logic        rd_valid,
    output logic [63:0] rd_data
);
    // ---- run control ----
    typedef enum logic [2:0] {IDLE, SEEDING, CLEARING, RUN, WAITING, DRAIN} state_t;
    state_t      state;
    logic [13:0] cnt;
    logic        do_clear;
    logic [63:0] seed, gen, gen_a, gen_b, gen_nx;
    logic        any_active;

    localparam logic [13:0] CLR_LAST = 14'((1 << (2*NB)) - 1);
    localparam int NSEED = 12 * E;          // 32-bit words, 4 generators of 3 words per engine

    assign busy = state != IDLE;
    wire take = start && !busy;

    // xorshift64; the sum of both halves is sent to the engines
    always_comb begin
        gen_a  = gen ^ (gen << 13);
        gen_b  = gen_a ^ (gen_a >> 7);
        gen_nx = gen_b ^ (gen_b << 17);
    end

    always_ff @(posedge clk) begin
        cnt <= cnt + 14'd1;
        case (state)
            IDLE: begin
                cnt      <= '0;
                do_clear <= clear;
                gen      <= (seed == 64'd0) ? 64'h9E3779B97F4A7C15 : seed;
                if (start) state <= reseed ? SEEDING : clear ? CLEARING : RUN;
            end
            SEEDING: begin
                gen <= gen_nx;
                if (cnt == 14'(NSEED - 1)) begin
                    cnt   <= '0;
                    state <= do_clear ? CLEARING : RUN;
                end
            end
            CLEARING: if (cnt == CLR_LAST) state <= RUN;
            RUN: begin
                cnt   <= '0;
                state <= WAITING;
            end
            // the last engine starts E clocks after the first, its activity is seen E clocks later
            WAITING: begin
                if (cnt == 14'(2*E + 7)) cnt <= cnt;
                if (cnt == 14'(2*E + 7) && !any_active) begin
                    cnt   <= '0;
                    state <= DRAIN;
                end
            end
            // tallies still in the engines' write pipelines
            default: if (cnt == 14'd15) state <= IDLE;
        endcase
        if (cfg_we && !busy && cfg_addr == 8'hA3) seed[31:0]  <= cfg_data;
        if (cfg_we && !busy && cfg_addr == 8'hA4) seed[63:32] <= cfg_data;
        if (rst) state <= IDLE;
    end

    // ---- chain of engines ----
    // one array element per link: a packed vector over all links makes event-driven simulation very slow
    logic        c_cfg_we [E:0], c_seed_go [E:0], c_seed_v [E:0], c_clr [E:0], c_go [E:0], c_rd [E:0];
    logic [7:0]  c_cfg_a [E:0];
    logic [31:0] c_cfg_d [E:0], c_seed_d [E:0];
    logic [15:0] c_adr [E:0];                       // bin to be read or cleared
    logic        c_sum_v [E:0];
    logic [63:0] c_sum [E:0];
    logic        c_act [E:0];                       // runs against the chain, towards the control

    logic        h_cfg_we, h_seed_go, h_seed_v, h_clr, h_go, h_rd;     // first link
    logic [7:0]  h_cfg_a;
    logic [31:0] h_cfg_d, h_seed_d;
    logic [15:0] h_adr;
    always_ff @(posedge clk) begin
        h_cfg_we  <= cfg_we && !busy;
        h_cfg_a   <= cfg_addr;
        h_cfg_d   <= cfg_data;
        h_seed_go <= take && reseed;
        h_seed_v  <= state == SEEDING;
        h_seed_d  <= gen[63:32] + gen[31:0];
        h_clr     <= state == CLEARING;
        h_go      <= state == RUN;
        h_rd      <= rd_en && !busy;
        h_adr     <= (state == CLEARING) ? {2'b00, cnt} : rd_addr;
        if (rst) begin
            h_seed_go <= 1'b0;
            h_seed_v  <= 1'b0;
            h_clr     <= 1'b0;
            h_go      <= 1'b0;
            h_rd      <= 1'b0;
        end
    end
    assign c_cfg_we[0]  = h_cfg_we;
    assign c_cfg_a[0]   = h_cfg_a;
    assign c_cfg_d[0]   = h_cfg_d;
    assign c_seed_go[0] = h_seed_go;
    assign c_seed_v[0]  = h_seed_v;
    assign c_seed_d[0]  = h_seed_d;
    assign c_clr[0]     = h_clr;
    assign c_go[0]      = h_go;
    assign c_rd[0]      = h_rd;
    assign c_adr[0]     = h_adr;
    assign c_sum_v[0] = 1'b0;
    assign c_sum[0]   = '0;
    assign c_act[E]   = 1'b0;
    assign any_active = c_act[0];
    assign rd_valid   = c_sum_v[E];
    assign rd_data    = c_sum[E];

    for (genvar i = 0; i < E; i++) begin : g_eng
        mc_engine #(.NB(NB)) eng (
            .clk, .rst,
            .cfg_we_i(c_cfg_we[i]),   .cfg_a_i(c_cfg_a[i]),   .cfg_d_i(c_cfg_d[i]),
            .cfg_we_o(c_cfg_we[i+1]), .cfg_a_o(c_cfg_a[i+1]), .cfg_d_o(c_cfg_d[i+1]),
            .seed_go_i(c_seed_go[i]),   .seed_v_i(c_seed_v[i]),   .seed_d_i(c_seed_d[i]),
            .seed_go_o(c_seed_go[i+1]), .seed_v_o(c_seed_v[i+1]), .seed_d_o(c_seed_d[i+1]),
            .clr_i(c_clr[i]), .clr_o(c_clr[i+1]), .go_i(c_go[i]), .go_o(c_go[i+1]),
            .rd_i(c_rd[i]), .rd_o(c_rd[i+1]), .adr_i(c_adr[i]), .adr_o(c_adr[i+1]),
            .sum_v_i(c_sum_v[i]), .sum_i(c_sum[i]), .sum_v_o(c_sum_v[i+1]), .sum_o(c_sum[i+1]),
            .act_i(c_act[i+1]), .act_o(c_act[i])
        );
    end
endmodule

// One engine: photon loop, random numbers, configuration copy and tallies.
//
// Names end in the stage number: x5 is valid 5 clocks after the photon was in stage 0. Stage 27 feeds
// stage 0. The four parts of the loop (flight, drop, spin, boundary) run side by side on the same
// photon; stage 27 selects.
module mc_engine #(
    parameter int NB = 7
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cfg_we_i,
    input  logic [7:0]  cfg_a_i,
    input  logic [31:0] cfg_d_i,
    output logic        cfg_we_o,
    output logic [7:0]  cfg_a_o,
    output logic [31:0] cfg_d_o,
    input  logic        seed_go_i, seed_v_i,
    input  logic [31:0] seed_d_i,
    output logic        seed_go_o, seed_v_o,
    output logic [31:0] seed_d_o,
    input  logic        clr_i, go_i, rd_i,
    output logic        clr_o, go_o, rd_o,
    input  logic [15:0] adr_i,
    output logic [15:0] adr_o,
    input  logic        sum_v_i,
    input  logic [63:0] sum_i,
    output logic        sum_v_o,
    output logic [63:0] sum_o,
    input  logic        act_i,
    output logic        act_o
);
    localparam int L = 28;                              // stages of the loop
    localparam logic [24:0] ONE_U = 25'h0800000;        // 1.0 in Q2.23
    localparam logic [26:0] FAR   = '1;                 // longest flight, just below 2048 bins

    // ---- links to the next engine ----
    logic [3:0] seeds;                                  // seed words taken, 12 = complete
    wire        seed_mine = seed_v_i && seeds != 4'd12;
    always_ff @(posedge clk) begin
        cfg_we_o  <= cfg_we_i;
        cfg_a_o   <= cfg_a_i;
        cfg_d_o   <= cfg_d_i;
        seed_go_o <= seed_go_i;
        seed_v_o  <= seed_v_i && !seed_mine;            // the first 12 words stay here
        seed_d_o  <= seed_d_i;
        clr_o     <= clr_i;
        go_o      <= go_i;
        rd_o      <= rd_i;
        adr_o     <= adr_i;
        if (seed_go_i)      seeds <= 4'd0;
        else if (seed_mine) seeds <= seeds + 4'd1;
        if (rst) begin
            seed_go_o <= 1'b0;
            seed_v_o  <= 1'b0;
            clr_o     <= 1'b0;
            go_o      <= 1'b0;
            rd_o      <= 1'b0;
        end
    end

    // ---- configuration ----
    logic [2:0]  last_layer;
    logic [23:0] photons;
    logic [26:0] w_launch;
    always_ff @(posedge clk)
        if (cfg_we_i && cfg_a_i[7:4] == 4'd10)
            case (cfg_a_i[3:0])
                4'd0: last_layer <= cfg_d_i[2:0];
                4'd1: photons    <= cfg_d_i[23:0];
                4'd2: w_launch   <= cfg_d_i[26:0];
                default: ;
            endcase

    // ---- photon in the loop: valid, layer and upward flag of every stage ----
    logic [L-1:0]      v;
    logic [L-1:0][2:0] ly;
    logic [L-1:0]      up;
    logic [23:0]       left;                            // photons still to be launched
    logic              running;

    logic signed [27:0] x0, y0;                         // Q12.16
    logic [26:0]        z0;                             // Q11.16
    logic signed [24:0] ux0, uy0, uz0;                  // Q2.23
    logic [26:0]        w0;                             // Q1.26
    logic [24:0]        s0;                             // rest of the flight in mean free paths, Q5.20

    logic               v27_nx;
    logic [2:0]         ly27_nx;
    logic signed [27:0] x27, y27;
    logic [26:0]        z27, w27;
    logic signed [24:0] ux27, uy27, uz27;
    logic [24:0]        s27;
    wire                launch = !v[27] && left != 24'd0;

    always_ff @(posedge clk) begin
        v  <= {v[L-2:0], v[27] || launch};
        ly <= {ly[L-2:0], v[27] ? ly[27] : 3'd0};
        up <= {up[L-2:0], v[27] && uz27[24]};
        v[27]  <= v27_nx;
        ly[27] <= ly27_nx;
        x0  <= v[27] ? x27  : '0;
        y0  <= v[27] ? y27  : '0;
        z0  <= v[27] ? z27  : '0;
        ux0 <= v[27] ? ux27 : '0;
        uy0 <= v[27] ? uy27 : '0;
        uz0 <= v[27] ? uz27 : signed'(ONE_U);
        w0  <= v[27] ? w27  : w_launch;
        s0  <= v[27] ? s27  : '0;
        if (go_i)        left <= photons;
        else if (launch) left <= left - 24'd1;
        if (go_i) running <= 1'b1;
        else if (!act_o) running <= 1'b0;
        act_o <= act_i || go_i || left != 24'd0 || v != '0;
        if (rst) begin
            v       <= '0;
            left    <= '0;
            running <= 1'b0;
            act_o   <= 1'b0;
        end
    end

    // ---- random numbers: four Tausworthe generators (taus88), one word each per clock ----
    logic [3:0][31:0] rn;
    logic [4:0][31:0] sd;                               // seed words shift through all twelve registers
    assign sd[0] = seed_d_i | 32'd16;                   // smallest legal seeds: 2, 8, 16
    for (genvar i = 0; i < 4; i++) begin : g_rng
        mc_taus rng (.clk, .load(seed_mine), .d(sd[i]), .run(running), .q(sd[i+1]), .r(rn[i]));
    end

    // =============================== flight ===============================
    // s = -ln(xi), xi = (2 rn + 1) / 2^33 = m 2^-(k+1) with 1 <= m < 2
    logic [32:0]       n2;
    logic [5:0]        k2, k4;
    logic [25:0]       lnm5;                            // Q1.25
    logic [32:0][29:0] kln2;                            // (k + 1) ln 2, Q5.25
    logic [29:0]       kl5;
    logic [24:0]       s5, s6;
    logic              clear6, clear7;
    logic [24:0]       mfp6;
    mc_norm  #(.W(33)) n_ln (.clk, .a({rn[0], 1'b1}), .n(n2), .cnt(k2));
    mc_table #(.KIND("LN")) t_ln (.clk, .odd(1'b0), .f(n2[31:8]), .y(lnm5));
    mc_dly #(.W(6), .N(2)) d_k (.clk, .d(k2), .q(k4));
    for (genvar i = 0; i < 33; i++) assign kln2[i] = 30'(longint'((i + 1) * 64'd23258160));  // ln 2 = 23258160 / 2^25
    mc_dly #(.W(25), .N(5)) d_s5 (.clk, .d(s0), .q(s5));
    wire [29:0] sdraw = kl5 - {4'd0, lnm5} + 30'd16;
    always_ff @(posedge clk) begin
        kl5 <= kln2[k4];
        s6  <= (s5 == '0) ? sdraw[29:5] : s5;
    end
    mc_field #(.W(26), .F(1)) f_mfp (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd({cfg_d_i[31], cfg_d_i[24:0]}), .ra({1'b0, ly[5]}),
                                     .q({clear6, mfp6}));

    logic [49:0] lp7;                                   // .34
    logic [26:0] l8;                                    // Q11.16
    logic [50:0] p9;                                    // depth of the flight, .39
    logic [26:0] z8, zb8, zb10, z10, d9;
    logic [23:0] auz0, auz8;
    logic        up8;
    assign up8  = up[8];
    assign auz0 = uz0[24] ? 24'(-uz0) : 24'(uz0);
    wire [31:0] lp7r = lp7[49:18] + 32'(lp7[17]);
    mc_dly #(.W(24), .N(8)) d_auz (.clk, .d(auz0), .q(auz8));
    mc_dly #(.W(27), .N(8)) d_z8  (.clk, .d(z0), .q(z8));
    mc_field #(.W(27), .F(0)) f_zb (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[26:0]),
                                    .ra({1'b0, ly[7]} + 4'(!up[7])), .q(zb8));
    always_ff @(posedge clk) begin
        clear7 <= clear6;
        lp7    <= s6 * mfp6;
        l8     <= (clear7 || lp7r[31:27] != '0) ? FAR : lp7r[26:0];
        p9     <= l8 * auz8;
        d9     <= up8 ? z8 - zb8 : zb8 - z8;            // distance to the boundary ahead, 0 on a boundary
    end

    // Part of the flight up to the boundary, d / p; the whole flight if the boundary is not reached
    logic        hit10, hit15;
    logic [50:0] p10, pn11;
    logic [5:0]  pz11, pz15;
    logic [26:0] d14, z11;
    logic [25:0] rc14;
    logic [52:0] q15;
    logic [24:0] fr16;                                  // Q1.24
    logic [26:0] l16;
    logic [24:0] s16, s17;
    logic [51:0] lb17;
    logic [49:0] sl17;
    logic [26:0] l18;
    logic [24:0] s18;
    logic        hit17, clear17;
    mc_norm  #(.W(51)) n_p (.clk, .a(p9), .n(pn11), .cnt(pz11));
    mc_table #(.KIND("RCP")) t_p (.clk, .odd(1'b0), .f(pn11[49:26]), .y(rc14));
    mc_dly #(.W(6),  .N(4)) d_pz (.clk, .d(pz11), .q(pz15));
    mc_dly #(.W(27), .N(5)) d_d  (.clk, .d(d9), .q(d14));
    mc_dly #(.W(1),  .N(5)) d_h15 (.clk, .d(hit10), .q(hit15));
    mc_dly #(.W(1),  .N(2)) d_h17 (.clk, .d(hit15), .q(hit17));
    mc_dly #(.W(1),  .N(10)) d_c17 (.clk, .d(clear7), .q(clear17));
    mc_dly #(.W(27), .N(8)) d_l  (.clk, .d(l8), .q(l16));
    mc_dly #(.W(25), .N(10)) d_s16 (.clk, .d(s6), .q(s16));
    mc_dly #(.W(27), .N(2)) d_zb (.clk, .d(zb8), .q(zb10));
    mc_dly #(.W(27), .N(2)) d_z10 (.clk, .d(z8), .q(z10));
    wire [52:0] q15s = q15 >> (6'd28 - pz15);
    always_ff @(posedge clk) begin
        hit10 <= p9 >= {1'b0, d9, 23'd0};
        p10   <= p9;
        z11   <= hit10 ? zb10 : up[10] ? z10 - p10[49:23] : z10 + p10[49:23];
        q15   <= d14 * rc14;
        fr16  <= (!hit15 || q15s[52:24] != '0) ? 25'h1000000 : q15s[24:0];
        lb17  <= l16 * fr16;
        sl17  <= s16 * fr16;
        s17   <= s16;
        l18   <= lb17[50:24];
        s18   <= clear17 ? s17 : hit17 ? s17 - sl17[48:24] : '0;
    end

    logic signed [27:0] x19, y19, x20, y20, x26, y26;
    logic signed [24:0] ux18, uy18;
    logic signed [52:0] dx19, dy19;                     // .39
    function automatic logic signed [27:0] move(input logic signed [27:0] a, input logic signed [52:0] d);
        logic signed [30:0] t;
        t = 31'(a) + 31'((d + 53'sd4194304) >>> 23);
        if (t > 31'sd134217727)       move = 28'sd134217727;
        else if (t < -31'sd134217727) move = -28'sd134217727;
        else                          move = t[27:0];
    endfunction
    mc_dly #(.W(56), .N(19)) d_xy (.clk, .d({x0, y0}), .q({x19, y19}));
    mc_dly #(.W(50), .N(18)) d_u18 (.clk, .d({ux0, uy0}), .q({ux18, uy18}));
    mc_dly #(.W(56), .N(6)) d_xy26 (.clk, .d({x20, y20}), .q({x26, y26}));
    always_ff @(posedge clk) begin
        dx19 <= signed'({1'b0, l18}) * ux18;
        dy19 <= signed'({1'b0, l18}) * uy18;
        x20  <= move(x19, dx19);
        y20  <= move(y19, dy19);
    end

    // radial bin: integer square root of x^2 + y^2, at most 127
    logic [53:0] xx21, yy21;                            // .32
    logic [54:0] rr21;
    logic [13:0] rr22;
    logic [6:0]  ir26;
    wire [26:0] ax20 = x20[27] ? 27'(-x20) : x20[26:0];
    wire [26:0] ay20 = y20[27] ? 27'(-y20) : y20[26:0];
    assign rr21 = {1'b0, xx21} + {1'b0, yy21};
    always_ff @(posedge clk) begin
        xx21 <= ax20 * ax20;
        yy21 <= ay20 * ay20;
        rr22 <= (rr21[54:46] != '0) ? '1 : rr21[45:32];
    end
    mc_isqrt isq (.clk, .a(rr22), .r(ir26));

    // =============================== drop and roulette ===============================
    logic               inter11, inter12, inter13;
    logic               clear10;
    logic [26:0]        w11, w12, w13, w14, w26, dw12, dw26;
    logic [24:0]        alb11;
    logic [51:0]        dwp12;
    logic               died14, died26;
    logic signed [16:0] rou14, rou26;
    mc_field #(.W(25), .F(2)) f_alb (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[24:0]), .ra({1'b0, ly[10]}), .q(alb11));
    mc_dly #(.W(1),  .N(3)) d_c10 (.clk, .d(clear7), .q(clear10));
    mc_dly #(.W(27), .N(11)) d_w11 (.clk, .d(w0), .q(w11));
    assign dw12 = inter12 ? dwp12[50:24] : '0;
    wire low13   = inter13 && w13 < 27'd8192;
    wire lucky13 = rn[3][2:0] == 3'd0;
    always_ff @(posedge clk) begin
        inter11 <= v[10] && !hit10 && !clear10;
        inter12 <= inter11;
        inter13 <= inter12;
        dwp12   <= w11 * alb11;
        w12     <= w11;
        w13     <= w12 - dw12;
        w14     <= !low13 ? w13 : lucky13 ? w13 << 3 : '0;
        died14  <= low13 && (!lucky13 || w13 == '0);
        rou14   <= !low13 ? '0 : lucky13 ? signed'({1'b0, w13[12:0], 3'd0} - {4'd0, w13[12:0]})
                                         : -signed'({4'd0, w13[12:0]});
    end
    mc_dly #(.W(27), .N(12)) d_w26 (.clk, .d(w14), .q(w26));
    mc_dly #(.W(27), .N(14)) d_dw (.clk, .d(dw12), .q(dw26));
    mc_dly #(.W(18), .N(12)) d_rou (.clk, .d({died14, rou14}), .q({died26, rou26}));

    // =============================== spin ===============================
    // Horizontal part of the direction: rho^2 = ux^2 + uy^2 = m 4^-e, 1 <= m < 4
    logic [49:0]        uxx1, uyy1;                     // .46
    logic [47:0]        rho2, rn4;
    logic [5:0]         re4, re7, re8;
    logic [25:0]        rs7;
    logic [24:0]        m7;
    logic signed [24:0] ux7, uy7, a9, b9, a24, b24;
    logic signed [51:0] pa8, pb8;                       // .48
    logic [50:0]        pr8;                            // .48
    logic [23:0]        rho9, rho23;                    // Q1.23
    always_ff @(posedge clk) begin
        uxx1 <= 50'(ux0 * ux0);
        uyy1 <= 50'(uy0 * uy0);
        rho2 <= uxx1[47:0] + uyy1[47:0];
    end
    mc_norm  #(.W(48), .PAIRS(1)) n_rho (.clk, .a(rho2), .n(rn4), .cnt(re4));
    mc_table #(.KIND("RSQRT")) t_rho (.clk, .odd(rn4[47]), .f(rn4[47] ? rn4[46:23] : rn4[45:22]), .y(rs7));
    mc_dly #(.W(6), .N(3)) d_re (.clk, .d(re4), .q(re7));
    mc_dly #(.W(25), .N(3)) d_m7 (.clk, .d(rn4[47:23]), .q(m7));
    mc_dly #(.W(50), .N(7)) d_u7 (.clk, .d({ux0, uy0}), .q({ux7, uy7}));
    // to Q2.23, limited to -1..1
    function automatic logic signed [24:0] unit(input logic signed [52:0] a);
        if (a > 53'sd8388608)       unit = 25'sd8388608;
        else if (a < -53'sd8388608) unit = -25'sd8388608;
        else                        unit = a[24:0];
    endfunction
    wire vert8 = re8 > 6'd46;                           // rho = 0: any horizontal axis will do
    always_ff @(posedge clk) begin
        re8  <= re7;
        pa8  <= 52'(ux7 * signed'({1'b0, rs7}));
        pb8  <= 52'(uy7 * signed'({1'b0, rs7}));
        pr8  <= m7 * rs7;
        a9   <= vert8 ? 25'sd8388608 : unit(53'(pa8) >>> (6'd25 - (re8 >> 1)));
        b9   <= vert8 ? '0           : unit(53'(pb8) >>> (6'd25 - (re8 >> 1)));
        rho9 <= vert8 ? '0           : 24'(pr8 >> (6'd25 + (re8 >> 1)));
    end

    // Polar angle: q = (1 - g^2) / (1 - g + 2 g xi), cos = (1 + g^2 - q^2) / (2 g)
    logic [24:0]        xi1, xi2, xi13;                 // Q0.25
    logic signed [24:0] g2_1;
    logic [27:0]        omg2, opgg11;                   // Q2.26
    logic [26:0]        omgg8;                          // Q1.26
    logic signed [50:0] gx2;                            // .48
    logic [27:0]        dg3, dgn5;                      // Q2.26
    logic [5:0]         dz5, dz9;
    logic [25:0]        rc8;
    logic [52:0]        q9;                             // .51
    logic [26:0]        q10;                            // Q2.25
    logic [53:0]        qq11;                           // .50
    logic signed [26:0] t12;                            // Q3.24
    logic signed [24:0] ig12;                           // Q1.24
    logic [2:0]         ie12, ie13;
    logic               iso12, iso13;
    logic signed [51:0] c13;                            // .48
    logic signed [24:0] cos14, cos24;
    assign xi1 = {rn[1][31:8], 1'b1};
    mc_field #(.W(25), .F(4)) f_2g   (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[24:0]), .ra({1'b0, ly[0]}), .q(g2_1));
    mc_field #(.W(28), .F(3)) f_1mg  (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[27:0]), .ra({1'b0, ly[1]}), .q(omg2));
    mc_field #(.W(27), .F(5)) f_1mgg (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[26:0]), .ra({1'b0, ly[7]}), .q(omgg8));
    mc_field #(.W(28), .F(6)) f_1pgg (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[27:0]), .ra({1'b0, ly[10]}), .q(opgg11));
    mc_field #(.W(29), .F(7)) f_i2g  (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd({cfg_d_i[31], cfg_d_i[27:0]}), .ra({1'b0, ly[11]}),
                                      .q({iso12, ie12, ig12}));
    mc_norm  #(.W(28)) n_dg (.clk, .a(dg3), .n(dgn5), .cnt(dz5));
    mc_table #(.KIND("RCP")) t_dg (.clk, .odd(1'b0), .f(dgn5[26:3]), .y(rc8));
    mc_dly #(.W(6), .N(4)) d_dz (.clk, .d(dz5), .q(dz9));
    mc_dly #(.W(25), .N(11)) d_xi (.clk, .d(xi2), .q(xi13));
    wire [52:0] q9s  = q9 >> (6'd27 - dz9);
    wire signed [54:0] t12f = signed'({3'd0, opgg11, 24'd0}) - signed'({1'b0, qq11});   // .50
    always_ff @(posedge clk) begin
        xi2   <= xi1;
        gx2   <= 51'(g2_1 * signed'({1'b0, xi1}));
        dg3   <= omg2 + 28'(gx2 >>> 22);
        q9    <= omgg8 * rc8;
        q10   <= (q9s[52:27] != '0) ? '1 : q9s[26:0];
        qq11  <= q10 * q10;
        t12   <= 27'((t12f + 55'sd33554432) >>> 26);
        iso13 <= iso12;
        ie13  <= ie12;
        c13   <= 52'(t12 * ig12);
        cos14 <= iso13 ? signed'({1'b0, xi13[24:1]}) - 25'sd8388608
                       : unit(53'(c13) >>> (5'd25 - {2'd0, ie13}));
    end
    mc_dly #(.W(25), .N(10)) d_cos (.clk, .d(cos14), .q(cos24));

    // sin = sqrt(1 - cos^2)
    logic [47:0] cc15, sq16, sqn18;                     // .46
    logic [5:0]  se18, se21;
    logic [25:0] sr21;
    logic [23:0] sin22;                                 // Q1.23
    mc_norm  #(.W(48), .PAIRS(1)) n_sin (.clk, .a(sq16), .n(sqn18), .cnt(se18));
    mc_table #(.KIND("SQRT")) t_sin (.clk, .odd(sqn18[47]), .f(sqn18[47] ? sqn18[46:23] : sqn18[45:22]), .y(sr21));
    mc_dly #(.W(6), .N(3)) d_se (.clk, .d(se18), .q(se21));
    always_ff @(posedge clk) begin
        cc15  <= 48'(cos14 * cos14);
        sq16  <= 48'h400000000000 - cc15;
        sin22 <= 24'(sr21 >> (6'd2 + (se21 >> 1)));
    end

    // azimuth: quadrant and quarter-wave tables
    logic [25:0]        sp21, cp21;
    logic [1:0]         quad21;
    logic signed [24:0] sinp22, cosp22;
    wire signed [24:0]  sps = signed'({1'b0, sp21[25:2]}), cps = signed'({1'b0, cp21[25:2]});
    mc_table #(.KIND("SIN")) t_sp (.clk, .odd(1'b0), .f(rn[2][29:6]), .y(sp21));
    mc_table #(.KIND("COS")) t_cp (.clk, .odd(1'b0), .f(rn[2][29:6]), .y(cp21));
    mc_dly #(.W(2), .N(3)) d_quad (.clk, .d(rn[2][31:30]), .q(quad21));
    always_ff @(posedge clk)
        case (quad21)
            2'd0: {cosp22, sinp22} <= {cps, sps};
            2'd1: {cosp22, sinp22} <= {-sps, cps};
            2'd2: {cosp22, sinp22} <= {-cps, -sps};
            2'd3: {cosp22, sinp22} <= {sps, -cps};
        endcase

    // rotation of the direction by the polar and azimuth angles
    logic signed [24:0] uz23, ux24, uy24, uz24, ux26s, uy26s, uz26s;
    logic signed [49:0] sc23, ss23, g24, h24, h25;      // .46
    logic signed [24:0] ss24;
    logic signed [49:0] ag25, bs25, bg25, as25, xc25, yc25, zc25;
    wire signed [24:0]  sc23t = sc23[47:23], g24t = g24[47:23];
    mc_dly #(.W(25), .N(23)) d_uz23 (.clk, .d(uz0), .q(uz23));
    mc_dly #(.W(50), .N(6)) d_u24 (.clk, .d({ux18, uy18}), .q({ux24, uy24}));
    mc_dly #(.W(50), .N(15)) d_ab (.clk, .d({a9, b9}), .q({a24, b24}));
    mc_dly #(.W(24), .N(14)) d_rho (.clk, .d(rho9), .q(rho23));
    function automatic logic signed [24:0] rnd(input logic signed [52:0] a);   // .46 to Q2.23
        rnd = unit((a + 53'sd4194304) >>> 23);
    endfunction
    always_ff @(posedge clk) begin
        sc23  <= signed'({1'b0, sin22}) * cosp22;
        ss23  <= signed'({1'b0, sin22}) * sinp22;
        uz24  <= uz23;
        g24   <= sc23t * uz23;
        h24   <= sc23t * signed'({1'b0, rho23});
        ss24  <= ss23[47:23];
        h25   <= h24;
        ag25  <= a24 * g24t;
        bs25  <= b24 * ss24;
        bg25  <= b24 * g24t;
        as25  <= a24 * ss24;
        xc25  <= ux24 * cos24;
        yc25  <= uy24 * cos24;
        zc25  <= uz24 * cos24;
        ux26s <= rnd(53'(ag25) - 53'(bs25) + 53'(xc25));
        uy26s <= rnd(53'(bg25) + 53'(as25) + 53'(yc25));
        uz26s <= rnd(53'(zc25) - 53'(h25));
    end

    // =============================== boundary ===============================
    // cosine behind the boundary: ca2^2 = 1 - eta^2 rho^2
    logic [24:0] ee2;                                   // Q4.21
    logic [49:0] sa3;                                   // .45
    logic [47:0] c4, cn6;                               // .46
    logic [5:0]  ce6, ce9;
    logic        tir4, tir21;
    logic [25:0] cr9;
    logic [23:0] ca10, ca11, ca26, auz10, auz11;        // Q1.23
    logic [24:0] eta10, eta24;                          // Q3.22
    logic [48:0] p1_11, p2_11;                          // .45
    logic [27:0] ds12, dp12, ds14, dp14;                // Q5.23
    logic [25:0] ns12, np12, ns17, np17;                // Q3.23
    logic [5:0]  zs14, zp14, zs18, zp18;
    logic [25:0] rcs17, rcp17;
    logic [51:0] qs18, qp18;
    logic [24:0] rs19, rp19;                            // Q1.24
    logic [49:0] rs20, rp20;                            // .48
    logic [50:0] rr21f;
    logic        refl22, refl26, hit26, clear26;
    logic signed [49:0] tx25, ty25;                     // .45
    logic signed [24:0] tx26, ty26, ux26, uy26, uz26;
    mc_field #(.W(25), .F(9)) f_ee (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[24:0]), .ra({ly[1], !up[1]}), .q(ee2));
    mc_field #(.W(25), .F(8)) f_eta (.clk, .we(cfg_we_i), .wa(cfg_a_i), .wd(cfg_d_i[24:0]), .ra({ly[9], !up[9]}), .q(eta10));
    mc_norm  #(.W(48), .PAIRS(1)) n_ca (.clk, .a(c4), .n(cn6), .cnt(ce6));
    mc_table #(.KIND("SQRT")) t_ca (.clk, .odd(cn6[47]), .f(cn6[47] ? cn6[46:23] : cn6[45:22]), .y(cr9));
    mc_dly #(.W(6), .N(3)) d_ce (.clk, .d(ce6), .q(ce9));
    mc_dly #(.W(1), .N(17)) d_tir (.clk, .d(tir4), .q(tir21));
    mc_dly #(.W(24), .N(2)) d_auz10 (.clk, .d(auz8), .q(auz10));
    mc_dly #(.W(24), .N(15)) d_ca (.clk, .d(ca11), .q(ca26));
    mc_dly #(.W(25), .N(14)) d_eta (.clk, .d(eta10), .q(eta24));
    // rs = (eta ca1 - ca2) / (eta ca1 + ca2), rp = (eta ca2 - ca1) / (eta ca2 + ca1), absolute values
    wire [26:0] p1t = p1_11[48:22], p2t = p2_11[48:22];
    mc_norm  #(.W(28)) n_s (.clk, .a(ds12), .n(ds14), .cnt(zs14));
    mc_norm  #(.W(28)) n_q (.clk, .a(dp12), .n(dp14), .cnt(zp14));
    mc_table #(.KIND("RCP")) t_s (.clk, .odd(1'b0), .f(ds14[26:3]), .y(rcs17));
    mc_table #(.KIND("RCP")) t_q (.clk, .odd(1'b0), .f(dp14[26:3]), .y(rcp17));
    mc_dly #(.W(52), .N(5)) d_num (.clk, .d({ns12, np12}), .q({ns17, np17}));
    mc_dly #(.W(12), .N(4)) d_zsp (.clk, .d({zs14, zp14}), .q({zs18, zp18}));
    wire [51:0] qs18s = qs18 >> (6'd28 - zs18), qp18s = qp18 >> (6'd28 - zp18);
    always_ff @(posedge clk) begin
        sa3   <= ee2 * rho2[46:22];
        tir4  <= sa3 >= 50'h200000000000;
        c4    <= {2'b0, 46'h200000000000 - sa3[45:0]} << 1;
        ca10  <= 24'(cr9 >> (6'd2 + (ce9 >> 1)));
        ca11  <= ca10;
        auz11 <= auz10;
        p1_11 <= eta10 * auz10;
        p2_11 <= eta10 * ca10;
        ds12  <= {1'b0, p1t} + {4'd0, ca11};
        dp12  <= {1'b0, p2t} + {4'd0, auz11};
        ns12  <= 26'(p1t >= {3'd0, ca11}  ? p1t - {3'd0, ca11}  : {3'd0, ca11} - p1t);
        np12  <= 26'(p2t >= {3'd0, auz11} ? p2t - {3'd0, auz11} : {3'd0, auz11} - p2t);
        qs18  <= ns17 * rcs17;
        qp18  <= np17 * rcp17;
        rs19  <= (qs18s[51:24] != '0) ? 25'h1000000 : qs18s[24:0];
        rp19  <= (qp18s[51:24] != '0) ? 25'h1000000 : qp18s[24:0];
        rs20  <= rs19 * rs19;
        rp20  <= rp19 * rp19;
        rr21f <= {1'b0, rs20} + {1'b0, rp20};           // twice the reflectance
        refl22 <= tir21 || {2'b0, rn[3], 1'b1, 16'd0} < rr21f;
        tx25  <= 50'(ux24 * signed'({1'b0, eta24}));
        ty25  <= 50'(uy24 * signed'({1'b0, eta24}));
        tx26  <= unit(53'((tx25 + 50'sd2097152) >>> 22));
        ty26  <= unit(53'((ty25 + 50'sd2097152) >>> 22));
    end

    // =============================== end of the segment ===============================
    logic [26:0] z26;
    logic [24:0] s26;
    mc_dly #(.W(1),  .N(4))  d_refl (.clk, .d(refl22), .q(refl26));
    mc_dly #(.W(2),  .N(9))  d_hc26 (.clk, .d({hit17, clear17}), .q({hit26, clear26}));
    mc_dly #(.W(27), .N(15)) d_z26 (.clk, .d(z11), .q(z26));
    mc_dly #(.W(25), .N(8))  d_s26 (.clk, .d(s18), .q(s26));
    mc_dly #(.W(50), .N(2))  d_uxy26 (.clk, .d({ux24, uy24}), .q({ux26, uy26}));
    mc_dly #(.W(25), .N(2))  d_uz26 (.clk, .d(uz24), .q(uz26));

    wire cross26 = v[26] && hit26 && !refl26;
    wire exit26  = cross26 && (up[26] ? ly[26] == 3'd0 : ly[26] == last_layer);
    assign v27_nx  = v[26] && !exit26 && !died26;
    assign ly27_nx = !cross26 ? ly[26] : up[26] ? ly[26] - 3'd1 : ly[26] + 3'd1;

    logic        dep27, exit27, exup27;
    logic [NB-1:0] iz27, ir27;
    logic [26:0] val27, wex27;
    logic signed [16:0] rou27;
    always_ff @(posedge clk) begin
        x27 <= x26;
        y27 <= y26;
        z27 <= z26;
        w27 <= w26;
        s27 <= s26;
        if (hit26) begin
            ux27 <= refl26 ? ux26 : tx26;
            uy27 <= refl26 ? uy26 : ty26;
            uz27 <= refl26 ? -uz26 : up[26] ? -signed'({1'b0, ca26}) : signed'({1'b0, ca26});
        end else if (clear26) begin
            ux27 <= ux26;
            uy27 <= uy26;
            uz27 <= uz26;
        end else begin
            ux27 <= ux26s;
            uy27 <= uy26s;
            uz27 <= uz26s;
        end
        dep27  <= v[26] && !hit26 && !clear26;
        exit27 <= exit26;
        exup27 <= up[26];
        iz27   <= (z26[26:16+NB] != '0) ? '1 : z26[16 +: NB];
        ir27   <= (ir26 >= 7'((1 << NB) - 1)) ? '1 : ir26[NB-1:0];
        val27  <= dw26;
        wex27  <= w26;
        rou27  <= v[26] ? rou26 : '0;
        if (rst) begin
            dep27  <= 1'b0;
            exit27 <= 1'b0;
        end
    end

    // ---- tallies ----
    logic [51:0] a_q, e_q;
    logic signed [51:0] rou, rou_q;
    logic [1:0]  sel_q;
    logic        rd_q;
    mc_tally #(.AW(2*NB)) tal_a (.clk, .rst, .we(dep27), .wa({iz27, ir27}), .val(val27),
                               .clr(clr_i), .host(rd_i), .ha(adr_i[2*NB-1:0]), .q(a_q));
    mc_tally #(.AW(NB+1)) tal_e (.clk, .rst, .we(exit27), .wa({!exup27, ir27}), .val(wex27),
                               .clr(clr_i), .host(rd_i), .ha({clr_i ? adr_i[NB] : adr_i[15], adr_i[NB-1:0]}), .q(e_q));
    always_ff @(posedge clk) begin
        if (clr_i)              rou <= '0;
        else if (dep27)         rou <= rou + 52'(rou27);
        rou_q   <= rou;
        rd_q    <= rd_i;
        sel_q   <= adr_i[15:14];
        sum_v_o <= rd_q;
        sum_o   <= (sum_v_i || rd_q) ? sum_i + (sel_q == 2'd0 ? 64'(a_q) : sel_q == 2'd3 ? 64'(rou_q) : 64'(e_q)) : '0;
        if (rst) begin
            rd_q    <= 1'b0;
            sum_v_o <= 1'b0;
        end
    end
endmodule

// Accumulator memory: adds val to word wa in every clock. Clearing and host reads use the same
// ports and come only while no photon is on its way.
module mc_tally #(
    parameter int AW = 8
) (
    input  logic          clk,
    input  logic          rst,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [26:0]   val,
    input  logic          clr,
    input  logic          host,
    input  logic [AW-1:0] ha,
    output logic [51:0]   q
);
    logic [51:0]   mem [2**AW];
    logic          v1, v2, v3;
    logic [AW-1:0] a1, a2, a3;
    logic [26:0]   val1;
    logic [51:0]   sum2, sum3;
    // the two sums that the read of a1 came too early for
    wire [51:0] old = (v2 && a2 == a1) ? sum2 : (v3 && a3 == a1) ? sum3 : q;
    wire          mwe = v2 || clr;
    wire [AW-1:0] mwa = clr ? ha : a2;
    wire [51:0]   mwd = clr ? '0 : sum2;
    always_ff @(posedge clk) begin
        q <= mem[host ? ha : wa];
        if (mwe) mem[mwa] <= mwd;
        v1   <= we;
        a1   <= wa;
        val1 <= val;
        v2   <= v1;
        a2   <= a1;
        sum2 <= old + 52'(val1);
        v3   <= v2;
        a3   <= a2;
        sum3 <= sum2;
        if (rst) begin
            v1 <= 1'b0;
            v2 <= 1'b0;
            v3 <= 1'b0;
        end
    end
endmodule

// Copy of one configuration field: 16 words, written at field number F.
module mc_field #(
    parameter int W = 25,
    parameter int F = 0
) (
    input  logic         clk,
    input  logic         we,
    input  logic [7:0]   wa,
    input  logic [W-1:0] wd,
    input  logic [3:0]   ra,
    output logic [W-1:0] q
);
    logic [W-1:0] mem [16];
    always_ff @(posedge clk) begin
        q <= mem[ra];
        if (we && wa[7:4] == 4'(F)) mem[wa[3:0]] <= wd;
    end
endmodule

// Shift left until the top bit is 1 (PAIRS: until one of the top two bits is 1, by even amounts);
// cnt is the shift. Two clocks.
module mc_norm #(
    parameter int W = 32,
    parameter int PAIRS = 0
) (
    input  logic         clk,
    input  logic [W-1:0] a,
    output logic [W-1:0] n,
    output logic [5:0]   cnt
);
    logic [63:0] t1, t1_nx, t2_nx;
    logic [5:0]  c1, c1_nx, c2_nx;
    always_comb begin
        t1_nx = {a, {(64-W){1'b0}}};
        c1_nx = '0;
        for (int i = 5; i >= 3; i--)
            if ((t1_nx >> (64 - (1 << i))) == '0) begin
                t1_nx    = t1_nx << (1 << i);
                c1_nx[i] = 1'b1;
            end
        t2_nx = t1;
        c2_nx = c1;
        for (int i = 2; i >= PAIRS; i--)
            if ((t2_nx >> (64 - (1 << i))) == '0) begin
                t2_nx    = t2_nx << (1 << i);
                c2_nx[i] = 1'b1;
            end
    end
    always_ff @(posedge clk) begin
        t1  <= t1_nx;
        c1  <= c1_nx;
        n   <= t2_nx[63 -: W];
        cnt <= c2_nx;
    end
endmodule

// Function table with linear interpolation, three clocks. With m = 1 + f / 2^24 (twice that for the
// roots if odd is set) and x = f / 2^24:
//   LN ln(m)   RCP 1/m   SQRT sqrt(m)   RSQRT 1/sqrt(m)   SIN sin(pi/2 x)   COS cos(pi/2 x),   Q1.25
module mc_table #(
    parameter KIND = "RCP"
) (
    input  logic        clk,
    input  logic        odd,
    input  logic [23:0] f,
    output logic [25:0] y
);
    localparam bit ROOT = KIND == "SQRT" || KIND == "RSQRT";
    localparam bit FALL = KIND == "RCP" || KIND == "RSQRT" || KIND == "COS";
    localparam int AW = ROOT ? 11 : 10;
    logic [44:0] rom [2**AW];                   // value Q1.25, difference to the next value Q-9.28
    logic [44:0] e1;
    logic [13:0] f1;
    logic [25:0] y2;
    logic [32:0] p2;

    localparam mc_tables::table_t INIT =
        KIND == "LN"   ? mc_tables::LN   : KIND == "RCP"   ? mc_tables::RCP   : KIND == "SIN" ? mc_tables::SINE :
        KIND == "SQRT" ? mc_tables::ROOT : KIND == "RSQRT" ? mc_tables::RROOT : mc_tables::COSINE;
    for (genvar r = 0; r < 2**AW / 32; r++) begin : g_row      // in rows, which simulates much faster
        localparam logic [32*45-1:0] ROW = INIT[32*45*r +: 32*45];
        initial for (int i = 0; i < 32; i++) rom[32*r + i] = ROW[45*i +: 45];
    end

    wire [10:0] idx = {odd, f[23:14]};
    always_ff @(posedge clk) begin
        e1 <= rom[idx[AW-1:0]];
        f1 <= f[13:0];
        y2 <= e1[44:19];
        p2 <= e1[18:0] * f1;
        y  <= FALL ? y2 - 26'(p2 >> 17) : y2 + 26'(p2 >> 17);
    end
endmodule

// Tausworthe generator taus88 (L'Ecuyer 1996), one 32-bit number per clock.
module mc_taus (
    input  logic        clk,
    input  logic        load,               // shift a seed word in
    input  logic [31:0] d,
    input  logic        run,
    output logic [31:0] q,
    output logic [31:0] r
);
    logic [31:0] s1, s2, s3;
    wire [31:0] b1 = (s1 << 13) ^ s1, b2 = (s2 << 2) ^ s2, b3 = (s3 << 3) ^ s3;
    assign r = s1 ^ s2 ^ s3;
    assign q = s3;
    always_ff @(posedge clk)
        if (load) begin
            s1 <= d;
            s2 <= s1;
            s3 <= s2;
        end else if (run) begin
            s1 <= ((s1 & 32'hfffffffe) << 12) ^ (b1 >> 19);
            s2 <= ((s2 & 32'hfffffff8) << 4)  ^ (b2 >> 25);
            s3 <= ((s3 & 32'hfffffff0) << 17) ^ (b3 >> 11);
        end
endmodule

// Integer square root of a 14-bit number, two result bits per clock, four clocks.
module mc_isqrt (
    input  logic        clk,
    input  logic [13:0] a,
    output logic [6:0]  r
);
    logic [13:0] m1, m2, m3, m4;                // rest of the number
    logic [7:0]  q1, q2, q3, q4;                // root so far
    mc_isqrt_step #(.B(6)) s1 (.clk, .m(a),  .q(8'd0), .mo(m1), .qo(q1));
    mc_isqrt_step #(.B(4)) s2 (.clk, .m(m1), .q(q1),   .mo(m2), .qo(q2));
    mc_isqrt_step #(.B(2)) s3 (.clk, .m(m2), .q(q2),   .mo(m3), .qo(q3));
    mc_isqrt_step #(.B(0)) s4 (.clk, .m(m3), .q(q3),   .mo(m4), .qo(q4));
    assign r = q4[6:0];
endmodule

// Root bits B + 1 and B: bit b belongs to the root if 2 q 2^b + 4^b still fits into the rest.
module mc_isqrt_step #(
    parameter int B = 0
) (
    input  logic        clk,
    input  logic [13:0] m,
    input  logic [7:0]  q,
    output logic [13:0] mo,
    output logic [7:0]  qo
);
    wire [16:0] t1  = ((17'(q) << 1) | (17'd1 << (B + 1))) << (B + 1);
    wire        b1  = {3'd0, m} >= t1;
    wire [13:0] m1  = b1 ? m - t1[13:0] : m;
    wire [7:0]  q1  = b1 ? q | 8'(2 << B) : q;
    wire [16:0] t0  = ((17'(q1) << 1) | (17'd1 << B)) << B;
    wire        b0  = {3'd0, m1} >= t0;
    always_ff @(posedge clk) begin
        mo <= b0 ? m1 - t0[13:0] : m1;
        qo <= b0 ? q1 | 8'(1 << B) : q1;
    end
endmodule

// Delay by N clocks.
module mc_dly #(
    parameter int W = 1,
    parameter int N = 1
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [N-1:0][W-1:0] r;
    always_ff @(posedge clk) r <= (N*W)'({r, d});
    assign q = r[N-1];
endmodule
