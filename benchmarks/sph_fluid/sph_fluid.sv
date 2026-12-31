// Smoothed-particle hydrodynamics: a weakly compressible fluid of up to 2^NB particles in a box of
// 2^GB cells per axis, with cell lists, G groups of P pair pipelines, and time integration.
//
// Units: the length unit is the support radius of the kernel, which is also the edge of a cell; the time unit is
// the time step. Mass, rest density and kernel constant are contained in kr, the other constants in b and nu.
//
// Equations, with r = |x_i - x_j| < 1 and the Wendland C2 kernel:
//   density      rho_i = kr * sum_j (1 - r)^4 (1 + 4 r), in units of the rest density, j = i included
//   pressure     q_i   = b * (rho_i^5 - rho_i^-2), that is P / rho^2 of the Tait equation P = b (rho^7 - 1)
//   acceleration a_i   = sum_j (q_i + q_j) (1 - r)^3 (x_i - x_j)
//                        - nu * sum_j (1 - r)^3 (v_i - v_j) / (rho_i rho_j)  + g
//   motion       v += a, then x += v (symplectic Euler)
// The gradient of the kernel is -20 (1 - r)^3 (x_i - x_j) times the kernel constant. For a real fluid
// with the kernel constant 21 / (2 pi), particle mass m, rest density rho0, sound speed c and viscosity mu, all in
// the units above: kr = 21 m / (2 pi rho0), b = 20 kr c^2 / 7, nu = 40 kr mu / rho0.
// Each axis is periodic, or closed by walls: a particle that would leave the box is put on the wall and the
// component v becomes -e v. Walls exert no pressure; the density near them lacks the outer half.
//
// One time step:
//   sort     counting sort by cell: clear the counters, count, sum up, place. The sorted particles
//            are written to a copy in every group, so that the particles of a cell, and of cells that are
//            neighbours in x, are consecutive. About 2 n + 2 * 8^GB clocks.
//   density  every group takes one home cell after the other. Up to P particles i of it are loaded into
//            the P pipelines, then all particles j of the 27 cells around pass by, one per clock.
//   force    the same with the sums of the acceleration; the result goes to the integrator.
// Results leave the groups through a tree of merging registers for one unit that computes q and 1/rho after the
// first pass and integrates after the second, one particle per clock. After a step the particles are in the
// order of the cells they were in before it; the number of each one (id) goes with it.
//
// Number formats: x unsigned Q GB.24 (one axis has GB+24 bits); v, a, g signed with 30 fractional bits, |v| < 1/2;
// q signed Q1.24; 1/rho Q2.22; sums 50 bits. Products are rounded to nearest, halves away from zero, so the terms
// of a pair are exactly opposite and the sums over all particles vanish exactly.
// Limits: rho is held between 1/4 and 8, the pressure is that of rho = 2.25 above 2.25, q is held in +-2, the
// sum of the kernels counts to 256, and an acceleration by pressure to +-2, a sum of the viscosity to +-32.
//
// Host port: h_we writes h_wdata to h_addr, h_re reads; h_rvalid and h_rdata follow 2 clocks later.
//   h_addr = {0, particle, field}: fields 0..2 x, y, z; 3..5 their velocities; 6 id (read only). The
//     fields are collected in one register and stored by the write of field 5, with id = particle.
//   h_addr = {1, zeros, register}:
//     0  write: bit 0 starts a run of `steps` steps; read: busy       6..8  g for x, y, z
//     1  n, number of particles, 1..2^NB                              9     bits 2..0: walls on z, y, x;
//     2  steps, 1..2^32-1                                                   bit 3: no negative pressure;
//     3  kr, Q0.25                                                          bits 15..8: e, Q0.8
//     4  b, Q0.25                                                     10    steps done in this run (read only)
//     5  nu, Q0.25                                                    11    largest rho, Q3.24, of the last step
//                                                                     12    largest |v| component of the last
//                                                                           step, before reflections
//                                                                     13    bit 0: a velocity was limited in this run
//   While busy, writes are ignored and only registers can be read. A start with n = 0 or steps = 0 is ignored.
// Reset is synchronous and ends a run; an access in a reset clock is ignored. The registers 1..9 keep their
// values; particles have to be loaded again if a step was interrupted, otherwise they are kept as well.
//
// Parameters: GB 2..5, NB 4..16, G a power of two, P 2..16.

// Tables of 1024 words {value Q1.26, difference to the next value Q-9.27}.
package sph_tables;
    typedef logic [1024*45-1:0] table_t;

    // square root of m = h / 2048 for m >= 1/4, reciprocal of m = 1 + h / 2048
    function automatic real fn(input int k, input int h);
        fn = (k == 0) ? $sqrt(h / 2048.0) : 1.0 / (1.0 + h / 2048.0);
    endfunction

    function automatic table_t build(input int k);
        int  i;
        real a, d;
        build = '0;
        for (i = 1023; i >= 0; i = i - 1) begin
            a = fn(k, 2 * i);
            d = fn(k, 2 * i + 2) - a;
            a = a + (fn(k, 2 * i + 1) - a - d / 2.0) / 2.0;     // half of the chord's error in the middle
            if (d < 0.0) d = -d;
            if (k == 0 && i < 256) begin                        // only used for m = 0
                a = 0.0;
                d = 0.0;
            end
            build = (build << 45) | table_t'({27'($rtoi(a * 67108864.0 + 0.5)), 18'($rtoi(d * 134217728.0 + 0.5))});
        end
    endfunction

    localparam table_t ROOT = build(0);
    localparam table_t RCP  = build(1);
endpackage

// Function table with linear interpolation, 3 clocks.
module sph_table #(
    parameter bit RECIPROCAL = 0
) (
    input  logic        clk,
    input  logic [23:0] f,
    output logic [26:0] y
);
    logic [44:0] rom [1024];
    localparam sph_tables::table_t INIT = RECIPROCAL ? sph_tables::RCP : sph_tables::ROOT;
    for (genvar r = 0; r < 32; r++) begin : g_row
        localparam logic [32*45-1:0] ROW = INIT[32*45*r +: 32*45];
        initial for (int i = 0; i < 32; i++) rom[32*r + i] = ROW[45*i +: 45];
    end

    logic [44:0] e1;
    logic [13:0] f1;
    logic [26:0] y2;
    logic [31:0] p2;
    always_ff @(posedge clk) begin
        e1 <= rom[f[23:14]];
        f1 <= f[13:0];
        y2 <= e1[44:18];
        p2 <= e1[17:0] * f1;
        y  <= RECIPROCAL ? y2 - 27'(p2 >> 15) : y2 + 27'(p2 >> 15);
    end
endmodule

// Signed product, shifted right by S and rounded (halves away from zero), 2 clocks. The result must fit.
module sph_mul #(
    parameter int AW = 27, parameter int BW = 27, parameter int S = 24, parameter int OW = 27
) (
    input  logic                 clk,
    input  logic signed [AW-1:0] a,
    input  logic signed [BW-1:0] b,
    output logic signed [OW-1:0] y
);
    localparam int PW = AW + BW;
    logic signed [PW-1:0] p;
    always_ff @(posedge clk) begin
        p <= a * b;
        y <= OW'((p + $signed({1'b0, {(S-1){1'b1}}}) + $signed({1'b0, !p[PW-1]})) >>> S);
    end
endmodule

module sph_delay #(
    parameter int W = 8, parameter int D = 2
) (
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    logic [D*W-1:0] r;
    always_ff @(posedge clk) r <= (D*W)'({r, d});
    assign q = r[D*W-1 -: W];
endmodule

// One pair pipeline: particle i stands at the inputs, one particle j comes per clock. The number at the
// end of a name is the clock in which the value is valid, counted from j at the input. 15 multipliers.
module sph_pair #(
    parameter int GB = 4
) (
    input  logic                    clk,
    input  logic                    rst,
    input  logic                    clear,
    input  logic                    force_on,       // 0: density
    input  logic [2:0][GB+23:0]     xi,
    input  logic [2:0][29:0]        vi,
    input  logic [23:0]             voli,
    input  logic signed [25:0]      qi,
    input  logic                    j_valid,
    input  logic [2:0][GB+23:0]     xj,
    input  logic [2:0][29:0]        vj,
    input  logic [23:0]             volj,
    input  logic signed [25:0]      qj,
    output logic [5:0][49:0]        sum             // 0..2: pressure terms (0: density), 3..5: viscosity
);
    // ---- distance ----
    logic [2:0][24:0]    d2, d17;
    logic [2:0][26:0]    dv2, dv17;
    logic [2:0]          near2;
    logic [2:0][47:0]    sq3;
    logic                near3, near4;
    logic [49:0]         rr4;
    for (genvar k = 0; k < 3; k++) begin : g_dist
        logic        [GB+23:0] dx1;
        logic signed [30:0]    dv1;
        logic signed [24:0]    d;
        always_ff @(posedge clk) begin
            dx1      <= xi[k] - xj[k];              // modulo the box
            dv1      <= 31'($signed(vi[k])) - 31'($signed(vj[k]));
            near2[k] <= dx1[GB+23:24] == '0 || (dx1[GB+23:24] == '1 && dx1[23:0] != '0);
            d        <= dx1[24:0];
            dv2[k]   <= 27'((32'(dv1) + 32'sd15 + $signed({31'd0, !dv1[30]})) >>> 5);
            sq3[k]   <= 48'(d * d);
        end
        assign d2[k] = d;
    end
    always_ff @(posedge clk) begin
        near3 <= &near2;
        near4 <= near3;
        rr4   <= 50'(sq3[0]) + 50'(sq3[1]) + 50'(sq3[2]);
    end

    // ---- square root ----
    // r^2 is shifted left by 2 e, until one of its two upper bits is set
    logic        in5;
    logic [47:0] n4a, n4b, n4c, rr5, n5;
    logic [2:0]  e4;
    logic [1:0]  e5l;
    logic [2:0]  e5h;
    logic [4:0]  e6, e7, e8, e9;
    logic [23:0] m6;
    logic [26:0] y9;
    logic [24:0] r10;
    assign e4[2]  = rr4[47:16] == '0;
    assign n4a    = e4[2] ? {rr4[15:0], 32'd0} : rr4[47:0];
    assign e4[1]  = n4a[47:32] == '0;
    assign n4b    = e4[1] ? {n4a[31:0], 16'd0} : n4a;
    assign e4[0]  = n4b[47:40] == '0;
    assign n4c    = e4[0] ? {n4b[39:0], 8'd0} : n4b;
    assign e5l[1] = rr5[47:44] == '0;
    assign n5     = e5l[1] ? {rr5[43:0], 4'd0} : rr5;
    assign e5l[0] = n5[47:46] == '0;
    always_ff @(posedge clk) begin
        in5 <= near4 && rr4[49:48] == 2'd0;
        rr5 <= n4c;
        e5h <= e4;
        m6  <= e5l[0] ? n5[45:22] : n5[47:24];
        e6  <= {e5h, e5l};
        e7  <= e6;
        e8  <= e7;
        e9  <= e8;
        r10 <= 25'(((28'(y9) >> e9) + 28'd2) >> 2);
    end
    sph_table #(.RECIPROCAL(0)) t_root (.clk, .f(m6), .y(y9));

    // ---- kernel ----
    logic [24:0]        w11, w13, ws13, w15;        // 1 - r; its square; its cube or fourth power
    logic [25:0]        k11, k15;                   // 1 + 4 r, Q3.23
    logic signed [26:0] qs1, qs15, c15, t17, t19;
    logic [23:0]        volj1;
    logic signed [26:0] vv3, vv15, f17;
    always_ff @(posedge clk) begin
        w11   <= 25'h1000000 - r10;
        k11   <= 26'h0800000 + {r10, 1'b0};
        qs1   <= 27'(qi) + 27'(qj);
        volj1 <= volj;
    end
    sph_mul #(.AW(26), .BW(26), .S(24), .OW(25)) m_ws (.clk, .a({1'b0, w11}), .b({1'b0, w11}), .y(ws13));
    sph_delay #(.W(25), .D(2)) l_w (.clk, .d(w11), .q(w13));
    sph_mul #(.AW(26), .BW(26), .S(24), .OW(25)) m_w (.clk, .a({1'b0, ws13}), .b({1'b0, force_on ? w13 : ws13}), .y(w15));
    sph_delay #(.W(26), .D(4)) l_k (.clk, .d(k11), .q(k15));
    sph_delay #(.W(27), .D(14)) l_q (.clk, .d(qs1), .q(qs15));
    assign c15 = force_on ? qs15 : {1'b0, k15};
    sph_mul #(.AW(26), .BW(27), .S(24), .OW(27)) m_t (.clk, .a({1'b0, w15}), .b(c15), .y(t17));
    sph_mul #(.AW(25), .BW(25), .S(22), .OW(27)) m_vv (.clk, .a({1'b0, voli}), .b({1'b0, volj1}), .y(vv3));
    sph_delay #(.W(27), .D(12)) l_vv (.clk, .d(vv3), .q(vv15));
    sph_mul #(.AW(26), .BW(27), .S(24), .OW(27)) m_f (.clk, .a({1'b0, w15}), .b(vv15), .y(f17));

    // ---- terms and sums ----
    logic              in19;
    logic [18:0]       v;
    logic [2:0][34:0]  pt19, vt19;
    sph_delay #(.W(75), .D(15)) l_d (.clk, .d(d2), .q(d17));
    sph_delay #(.W(81), .D(15)) l_dv (.clk, .d(dv2), .q(dv17));
    for (genvar k = 0; k < 3; k++) begin : g_axis
        sph_mul #(.AW(27), .BW(25), .S(18), .OW(35)) m_p (.clk, .a(t17), .b(d17[k]), .y(pt19[k]));
        sph_mul #(.AW(27), .BW(27), .S(17), .OW(35)) m_v (.clk, .a(f17), .b(dv17[k]), .y(vt19[k]));
    end
    sph_delay #(.W(27), .D(2)) l_t (.clk, .d(t17), .q(t19));
    sph_delay #(.W(1), .D(14)) l_in (.clk, .d(in5), .q(in19));

    always_ff @(posedge clk) begin
        v <= rst ? '0 : {v[17:0], j_valid};
        if (clear) sum <= '0;
        else if (v[18] && in19) begin
            for (int k = 0; k < 3; k++) begin
                sum[k]     <= sum[k] + ((force_on) ? 50'($signed(pt19[k])) : (k == 0) ? 50'(t19) : 50'd0);
                sum[k + 3] <= sum[k + 3] + (force_on ? 50'($signed(vt19[k])) : 50'd0);
            end
        end
    end
endmodule

// A group: its copy of the particles and of the cell table, the walk through the neighbour cells, P pipelines.
module sph_group #(
    parameter int GB = 4, parameter int NB = 15, parameter int P = 8
) (
    input  logic                  clk,
    input  logic                  rst,
    // copies, written by the sort and by the density unit
    input  logic                  tab_we,
    input  logic [3*GB-1:0]       tab_addr,
    input  logic [NB:0]           tab_data,
    input  logic                  par_we,
    input  logic [NB-1:0]         par_addr,
    input  logic [2:0][GB+23:0]   par_x,
    input  logic [2:0][29:0]      par_v,
    input  logic                  den_we,
    input  logic [NB-1:0]         den_addr,
    input  logic [23:0]           den_vol,
    input  logic [25:0]           den_q,
    // work
    input  logic                  force_on,
    input  logic [NB:0]           n,
    input  logic [2:0]            walls,
    input  logic                  run,
    output logic                  cell_req,
    input  logic                  cell_gnt,
    input  logic [3*GB-1:0]       cell_no,
    // results
    output logic                  o_valid,
    input  logic                  o_ready,
    output logic [NB-1:0]         o_idx,
    output logic [5:0][49:0]      o_sum
);
    localparam int KB  = (P <= 2) ? 1 : (P <= 4) ? 2 : (P <= 8) ? 3 : 4;
    localparam int LAT = 24;                        // from a read address to the end of its additions
    localparam logic [GB-1:0] LAST = '1;

    // ---- memories, inputs registered ----
    logic                 tw, pw, dw;
    logic [3*GB-1:0]      ta;
    logic [NB:0]          td;
    logic [NB-1:0]        pa, da;
    logic [3*(GB+54)-1:0] pd;
    logic [49:0]          dd;
    always_ff @(posedge clk) begin
        tw <= tab_we;
        ta <= tab_addr;
        td <= tab_data;
        pw <= par_we;
        pa <= par_addr;
        pd <= {par_v, par_x};
        dw <= den_we;
        da <= den_addr;
        dd <= {den_vol, den_q};
    end

    logic [NB:0]          tab [2**(3*GB)];          // first particle of each cell
    logic [3*(GB+54)-1:0] par [2**NB];              // {v, x}
    logic [49:0]          den [2**NB];              // {1/rho, q}
    logic [3*GB:0]        tr;                       // read address; one behind the last cell: n
    logic [NB:0]          tq, tm;
    logic                 tend;
    logic [NB-1:0]        ra;
    logic [3*(GB+54)-1:0] pq, pq0;
    logic [49:0]          dq, dq0;
    always_ff @(posedge clk) begin
        if (tw) tab[ta] <= td;
        tm   <= tab[tr[3*GB-1:0]];
        tend <= tr[3*GB];
        if (pw) par[pa] <= pd;
        pq   <= par[ra];
        pq0  <= pq;
        if (dw) den[da] <= dd;
        dq   <= den[ra];
        dq0  <= dq;
    end
    assign tq = tend ? n : tm;

    // ---- control ----
    typedef enum logic [2:0] {IDLE, HEAD, LOAD, WALK, DRAIN, PUSH} state_t;
    state_t           state;
    logic [GB-1:0]    cx, cy, cz;
    logic [NB:0]      ib, ie;                       // first particle of the batch, end of the cell
    logic [4:0]       cnt;
    logic [KB:0]      ni;                           // particles in the batch
    wire  [NB:0]      left = ie - ib;
    assign ni       = (left > (NB+1)'(P)) ? (KB+1)'(P) : (KB+1)'(left);
    assign cell_req = run && state == IDLE;
    wire last_i = cnt == 5'(ni) - 5'd1;

    // ---- walk: rows of cells in x around the home cell; a row that crosses a periodic border has two parts ----
    logic [1:0]    sy, sz;
    logic          part, second, walked;
    logic [2:0]    credit;                          // rows asked for or waiting, up to 4
    wire           x0    = cx == '0;
    wire           x1    = cx == LAST;
    wire  [GB-1:0] ny    = cy + GB'(sy) - 1'b1;
    wire  [GB-1:0] nz    = cz + GB'(sz) - 1'b1;
    wire           out_y = walls[1] && ((cy == '0 && sy == 2'd0) || (cy == LAST && sy == 2'd2));
    wire           out_z = walls[2] && ((cz == '0 && sz == 2'd0) || (cz == LAST && sz == 2'd2));
    wire           valid_part = !out_y && !out_z && (!part || (!walls[0] && (x0 || x1)));
    wire  [GB-1:0] lo    = part ? (x0 ? LAST : '0) : x0 ? '0 : cx - 1'b1;
    wire  [GB-1:0] hi    = part ? lo : x1 ? LAST : cx + 1'b1;
    wire           ask   = state == WALK && !walked && valid_part && (second || !credit[2]);
    wire           step  = state == WALK && !walked && (!valid_part || (ask && second));

    assign tr = (state == WALK) ? {1'b0, nz, ny, second ? hi : lo} + (3*GB+1)'(second)
                                : {1'b0, cz, cy, cx} + (3*GB+1)'(cnt[0]);

    logic             ask1, second1;
    logic [NB:0]      first;
    logic [3:0][2*NB+1:0] rows;                     // {first, end}
    logic [1:0]       rw, rr;
    wire  [2*NB+1:0]  row = rows[rr];
    logic [2:0]       rfill;
    logic             act;
    logic [NB:0]      js, je;
    wire              last_j = js + 1'b1 == je;
    wire              pop    = rfill != '0 && (!act || last_j);
    wire              rpush  = ask1 && second1;

    // ---- read port ----
    logic [2:0]          i_tag, j_tag;              // at the address, at the memory output, at the pipelines
    logic [2:0][KB-1:0]  slot;
    always_ff @(posedge clk) begin
        ra    <= (state == LOAD) ? NB'(ib) + NB'(cnt) : NB'(js);
        slot  <= {slot[1:0], cnt[KB-1:0]};
        i_tag <= {i_tag[1:0], state == LOAD};
        j_tag <= {j_tag[1:0], state == WALK && act};

        ask1    <= ask;
        second1 <= second;
        if (ask1 && !second1) first <= tq;
        if (rpush) rows[rw] <= {first, tq};
        rw     <= rw + 2'(rpush);
        rr     <= rr + 2'(pop);
        rfill  <= rfill + 3'(rpush) - 3'(pop);
        credit <= credit + 3'(ask && !second) - 3'(pop);
        if (pop) begin
            {js, je} <= row;
            act      <= row[2*NB+1:NB+1] != row[NB:0];           // not an empty row
        end else if (act) begin
            js  <= js + 1'b1;
            act <= !last_j;
        end

        if (ask) second <= !second;
        if (step) begin
            part <= !part;
            if (part) begin
                sy <= (sy == 2'd2) ? 2'd0 : sy + 2'd1;
                if (sy == 2'd2) begin
                    sz     <= sz + 2'd1;
                    walked <= sz == 2'd2;
                end
            end
        end
        if (state == LOAD) begin
            {part, second, walked, sy, sz} <= '0;
        end
        if (rst) begin
            i_tag  <= '0;
            j_tag  <= '0;
            ask1   <= 1'b0;
            rw     <= '0;
            rr     <= '0;
            rfill  <= '0;
            credit <= '0;
            act    <= 1'b0;
        end
    end

    logic       ff_ready;                           // room for one more result
    wire        push = state == PUSH && ff_ready;
    always_ff @(posedge clk) begin
        cnt <= cnt + 5'd1;
        case (state)
            IDLE: begin
                cnt <= '0;
                if (cell_gnt) begin
                    {cz, cy, cx} <= cell_no;
                    state        <= HEAD;
                end
            end
            HEAD: begin
                if (cnt == 5'd1) ib <= tq;
                if (cnt == 5'd2) begin
                    ie    <= tq;
                    cnt   <= '0;
                    state <= (tq == ib) ? IDLE : LOAD;
                end
            end
            LOAD: if (last_i) state <= WALK;
            WALK: begin
                cnt <= '0;
                if (walked && credit == '0 && !act) state <= DRAIN;
            end
            DRAIN: if (cnt == 5'(LAT)) begin
                cnt   <= '0;
                state <= PUSH;
            end
            default: begin
                if (!push) cnt <= cnt;
                else if (last_i) begin
                    cnt   <= '0;
                    ib    <= ib + (NB+1)'(ni);
                    state <= (left > (NB+1)'(P)) ? LOAD : IDLE;
                end
            end
        endcase
        if (rst) state <= IDLE;
    end

    // ---- pipelines ----
    logic [2:0][GB+23:0]    xj;
    logic [2:0][29:0]       vj;
    logic [P-1:0][5:0][49:0] sums;
    assign {vj, xj} = pq0;
    for (genvar i = 0; i < P; i++) begin : g_pipe
        logic [2:0][GB+23:0] xi;
        logic [2:0][29:0]    vi;
        logic [49:0]         di;
        always_ff @(posedge clk)
            if (i_tag[2] && slot[2] == KB'(i)) begin
                {vi, xi} <= pq0;
                di       <= dq0;
            end
        sph_pair #(.GB(GB)) pipe (
            .clk, .rst, .clear(state == LOAD), .force_on, .xi, .vi, .voli(di[49:26]), .qi(di[25:0]),
            .j_valid(j_tag[2]), .xj, .vj, .volj(dq0[49:26]), .qj(dq0[25:0]), .sum(sums[i])
        );
    end

    // ---- result FIFO, 16 entries, clocked read ----
    logic [NB+299:0] fifo [16];
    logic [3:0]      wp, rp;
    logic [4:0]      fill;
    logic            p_valid;
    logic [NB+299:0] p_data;
    wire             take = fill != '0 && (!o_valid || o_ready);
    assign ff_ready = fill < 5'd14;                 // one push is under way in p_data
    always_ff @(posedge clk) begin
        p_valid <= push;
        p_data  <= {NB'(ib) + NB'(cnt), sums[cnt[KB-1:0]]};
        if (p_valid) fifo[wp] <= p_data;
        if (take) {o_idx, o_sum} <= fifo[rp];
        wp   <= wp + 4'(p_valid);
        rp   <= rp + 4'(take);
        fill <= fill + 5'(p_valid) - 5'(take);
        o_valid <= take || (o_valid && !o_ready);
        if (rst) begin
            p_valid <= 1'b0;
            wp      <= '0;
            rp      <= '0;
            fill    <= '0;
            o_valid <= 1'b0;
        end
    end
endmodule

// Merges two result streams into one register; the inputs take turns when both have data.
module sph_merge #(
    parameter int W = 8
) (
    input  logic                clk,
    input  logic                rst,
    input  logic [1:0]          i_valid,
    output logic [1:0]          i_ready,
    input  logic [1:0][W-1:0]   i_data,
    output logic                o_valid,
    input  logic                o_ready,
    output logic [W-1:0]        o_data
);
    logic turn;
    wire  free = !o_valid || o_ready;
    wire  sel  = i_valid[turn] ? turn : !turn;
    assign i_ready = {free && sel, free && !sel};
    always_ff @(posedge clk) begin
        if (free) begin
            o_valid <= |i_valid;
            o_data  <= i_data[sel];
            turn    <= !sel;
        end
        if (rst) begin
            o_valid <= 1'b0;
            turn    <= 1'b0;
        end
    end
endmodule

module sph_fluid #(
    parameter int GB = 4,
    parameter int NB = 15,
    parameter int G  = 32,
    parameter int P  = 8
) (
    input  logic            clk,
    input  logic            rst,
    input  logic            h_we,
    input  logic            h_re,
    input  logic [NB+3:0]   h_addr,
    input  logic [31:0]     h_wdata,
    output logic            h_rvalid,
    output logic [31:0]     h_rdata,
    output logic            busy
);
    localparam int CB = 3 * GB;
    localparam int XB = GB + 24;
    localparam int LG = $clog2(G);

    // ---- registers ----
    logic [NB:0]      n;
    logic [31:0]      steps, done;
    logic [24:0]      kr, b, nu;
    logic [2:0][29:0] g;
    logic [2:0]       walls;
    logic             no_tension;
    logic [7:0]       e;
    logic [26:0]      rho_max;
    logic [29:0]      v_max;
    logic             limited;

    typedef enum logic [2:0] {IDLE, CLEAR, COUNT, PREFIX, PLACE, DENSITY, FORCES} state_t;
    state_t state;
    assign busy = state != IDLE;
    wire host_reg = h_addr[NB+3];
    wire host_we  = h_we && !busy && !rst;
    wire start    = host_we && host_reg && h_addr[4:0] == 5'd0 && h_wdata[0] && n != '0 && steps != '0;

    always_ff @(posedge clk)
        if (host_we && host_reg)
            case (h_addr[4:0])
                5'd1:    n     <= h_wdata[NB:0];
                5'd2:    steps <= h_wdata;
                5'd3:    kr    <= h_wdata[24:0];
                5'd4:    b     <= h_wdata[24:0];
                5'd5:    nu    <= h_wdata[24:0];
                5'd6:    g[0]  <= h_wdata[29:0];
                5'd7:    g[1]  <= h_wdata[29:0];
                5'd8:    g[2]  <= h_wdata[29:0];
                5'd9:    {e, no_tension, walls} <= {h_wdata[15:8], h_wdata[3:0]};
                default: ;
            endcase

    // ---- particles: {id, v, x} in the order of the last sort; written by the host or the integrator ----
    localparam int AW = NB + 3 * 30 + 3 * XB;
    logic [AW-1:0]       all [2**NB];
    logic [AW-1:0]       aq, i_data;
    logic                a_we, i_we;
    logic [NB-1:0]       a_wa, i_idx, k;
    logic [AW-1:0]       a_wd;
    logic [2:0][XB-1:0]  hx;
    logic [2:0][29:0]    hv;
    always_ff @(posedge clk) begin
        if (host_we && !host_reg)
            case (h_addr[2:0])
                3'd0, 3'd1, 3'd2: hx[h_addr[1:0]] <= h_wdata[XB-1:0];
                3'd3:             hv[0] <= h_wdata[29:0];
                3'd4:             hv[1] <= h_wdata[29:0];
                default:          ;
            endcase
        a_we <= (host_we && !host_reg && h_addr[2:0] == 3'd5) || i_we;
        a_wa <= busy ? i_idx : h_addr[NB+2:3];
        a_wd <= busy ? i_data : {h_addr[NB+2:3], h_wdata[29:0], hv[1:0], hx};
        if (rst) a_we <= 1'b0;
    end
    always_ff @(posedge clk) begin
        if (a_we) all[a_wa] <= a_wd;
        aq <= all[busy ? k : h_addr[NB+2:3]];
    end

    // ---- host reads ----
    logic       re1;
    logic       reg1;
    logic [4:0] f1;
    always_ff @(posedge clk) begin
        re1      <= h_re;
        reg1     <= host_reg;
        f1       <= h_addr[4:0];
        h_rvalid <= re1;
        if (reg1)
            case (f1)
                5'd0:    h_rdata <= {31'd0, busy};
                5'd1:    h_rdata <= 32'(n);
                5'd2:    h_rdata <= steps;
                5'd3:    h_rdata <= 32'(kr);
                5'd4:    h_rdata <= 32'(b);
                5'd5:    h_rdata <= 32'(nu);
                5'd6:    h_rdata <= 32'($signed(g[0]));
                5'd7:    h_rdata <= 32'($signed(g[1]));
                5'd8:    h_rdata <= 32'($signed(g[2]));
                5'd9:    h_rdata <= {16'd0, e, 4'd0, no_tension, walls};
                5'd10:   h_rdata <= done;
                5'd11:   h_rdata <= 32'(rho_max);
                5'd12:   h_rdata <= 32'(v_max);
                5'd13:   h_rdata <= {31'd0, limited};
                default: h_rdata <= '0;
            endcase
        else
            case (f1[2:0])
                3'd0:    h_rdata <= 32'(aq[0 +: XB]);
                3'd1:    h_rdata <= 32'(aq[XB +: XB]);
                3'd2:    h_rdata <= 32'(aq[2*XB +: XB]);
                3'd3:    h_rdata <= 32'($signed(aq[3*XB +: 30]));
                3'd4:    h_rdata <= 32'($signed(aq[3*XB+30 +: 30]));
                3'd5:    h_rdata <= 32'($signed(aq[3*XB+60 +: 30]));
                default: h_rdata <= 32'(aq[3*XB+90 +: NB]);
            endcase
        if (rst) begin
            re1      <= 1'b0;
            h_rvalid <= 1'b0;
        end
    end

    // ---- sort: counters of the cells, later the place of the next particle of each cell ----
    logic [NB:0]     hist [2**CB];
    logic [NB:0]     hq, hd, old, next, sum;
    logic            hwe;
    logic [CB-1:0]   hwa, c, c1, cb, clast;
    logic            va, vb, vlast, vp;         // a: particle at aq; b: its counter at hq
    logic [AW-1:0]   pb;
    logic [NB:0]     next_last;
    logic [NB:0]     walk_cnt;
    logic [3:0]      wait_cnt;
    logic            issue;
    wire [CB-1:0]    ca = {aq[3*XB-1 -: GB], aq[2*XB-1 -: GB], aq[XB-1 -: GB]};
    assign old   = (vlast && clast == cb) ? next_last : hq;    // the counter written in the clock before
    assign next  = old + 1'b1;
    assign issue = (state == COUNT || state == PLACE) && walk_cnt != n;
    assign k     = NB'(walk_cnt);
    always_comb begin
        hwe = 1'b0;
        hwa = c;
        hd  = '0;
        case (state)
            CLEAR:   hwe = 1'b1;
            PREFIX:  begin
                hwe = vp;
                hwa = c1;
                hd  = sum;
            end
            default: begin
                hwe = vb;
                hwa = cb;
                hd  = next;
            end
        endcase
    end
    always_ff @(posedge clk) begin
        if (hwe) hist[hwa] <= hd;
        hq <= hist[(state == PREFIX) ? c : ca];
        va <= issue;
        vb <= va;
        cb <= ca;
        pb <= aq;
        vlast     <= vb;
        clast     <= cb;
        next_last <= next;
        c1        <= c;
        if (rst) begin
            va    <= 1'b0;
            vb    <= 1'b0;
        end
    end

    // to the groups
    logic                tab_we, par_we, den_we;
    logic [CB-1:0]       tab_addr;
    logic [NB:0]         tab_data;
    logic [NB-1:0]       par_addr, den_addr;
    logic [AW-1:0]       par_data;
    logic [23:0]         den_vol;
    logic [25:0]         den_q;
    always_ff @(posedge clk) begin
        tab_we   <= vp;
        tab_addr <= c1;
        tab_data <= sum;
        par_we   <= vb && state == PLACE;
        par_addr <= NB'(old);
        par_data <= pb;
    end

    // ---- sequence of a step ----
    logic            run, force_on;
    logic [CB:0]     cells;                     // next home cell to hand out
    logic [NB:0]     results;                   // particles finished in this pass
    logic            result;
    always_ff @(posedge clk) begin
        vp       <= 1'b0;
        wait_cnt <= '0;
        case (state)
            IDLE: if (start) begin
                state   <= CLEAR;
                c       <= '0;
                done    <= '0;
            end
            CLEAR: begin
                c        <= c + 1'b1;
                walk_cnt <= '0;
                if (&c) state <= COUNT;
            end
            COUNT, PLACE: begin
                if (issue) walk_cnt <= walk_cnt + 1'b1;
                else begin                      // the last particles pass, also those on the way to the groups
                    wait_cnt <= wait_cnt + 1'b1;
                    if (&wait_cnt) state <= (state == COUNT) ? PREFIX : DENSITY;
                end
                sum     <= '0;
                c       <= '0;
                results <= '0;
            end
            PREFIX: begin
                vp <= !(vp && (&c1));
                if (!(&c)) c <= c + 1'b1;
                if (vp) sum <= sum + hq;
                walk_cnt <= '0;
                if (vp && (&c1)) state <= PLACE;
            end
            default: begin                      // DENSITY, FORCES
                if (result) results <= results + 1'b1;
                if (results == n) begin
                    wait_cnt <= wait_cnt + 1'b1;
                    if (&wait_cnt) begin
                        results <= '0;
                        if (state == DENSITY) state <= FORCES;
                        else begin
                            done  <= done + 1'b1;
                            state <= (done + 1'b1 == steps) ? IDLE : CLEAR;
                        end
                    end
                end
            end
        endcase
        if (rst) begin
            state <= IDLE;
            vp    <= 1'b0;
        end
    end
    assign run      = (state == DENSITY || state == FORCES) && results != n;
    assign force_on = state == FORCES;

    // ---- home cells to the groups that ask, the lowest number first ----
    logic [G-1:0]  req, gnt, pick;
    logic [CB-1:0] cell_no;
    wire  [G-1:0]  asking = req & ~gnt;
    assign pick = asking & (~asking + 1'b1);
    always_ff @(posedge clk) begin
        gnt     <= (run && !cells[CB]) ? pick : '0;
        cell_no <= cells[CB-1:0];
        if (!run) cells <= '0;
        else if (asking != '0 && !cells[CB]) cells <= cells + 1'b1;
        if (rst) gnt <= '0;
    end

    // ---- groups and merging tree: node 1 is the root, node i has the inputs 2 i and 2 i + 1 ----
    localparam int RW = NB + 300;
    logic [2*G-1:0]         t_valid, t_ready;
    logic [2*G-1:0][RW-1:0] t_data;
    for (genvar i = 0; i < G; i++) begin : g_group
        sph_group #(.GB(GB), .NB(NB), .P(P)) grp (
            .clk, .rst, .tab_we, .tab_addr, .tab_data, .par_we, .par_addr, .par_x(par_data[3*XB-1:0]),
            .par_v(par_data[3*XB +: 90]), .den_we, .den_addr, .den_vol, .den_q, .force_on, .n, .walls, .run,
            .cell_req(req[i]), .cell_gnt(gnt[i]), .cell_no, .o_valid(t_valid[G+i]), .o_ready(t_ready[G+i]),
            .o_idx(t_data[G+i][RW-1 -: NB]), .o_sum(t_data[G+i][299:0])
        );
    end
    for (genvar i = 1; i < G; i++) begin : g_merge
        sph_merge #(.W(RW)) node (
            .clk, .rst, .i_valid(t_valid[2*i +: 2]), .i_ready(t_ready[2*i +: 2]), .i_data(t_data[2*i +: 2]),
            .o_valid(t_valid[i]), .o_ready(t_ready[i]), .o_data(t_data[i])
        );
    end
    assign t_ready[1] = 1'b1;
    wire                  r_valid = t_valid[1];
    wire [NB-1:0]         r_idx   = t_data[1][RW-1 -: NB];
    wire [5:0][49:0]      r_sum   = t_data[1][299:0];

    // ---- density unit; the number is the clock after the root of the tree ----
    logic signed [27:0] s1;                     // sum of the kernels, Q8.19
    logic [33:0]        x3;
    logic [26:0]        x4;                     // rho, Q3.24
    logic [2:0]         sh4, sh5, sh6, sh7, sh8;
    logic [23:0]        fr5;
    logic [26:0]        y8;
    logic [24:0]        vol9;
    logic [23:0]        vol10;
    logic signed [26:0] xe5, xe9, xe11, xs7, xq9, xq10, xq11, x13, vs12, vs13, df14;
    logic signed [31:0] q16;
    logic signed [25:0] q17;
    logic [16:0]        dv;
    always_ff @(posedge clk) begin
        s1 <= (r_sum[0][49:31] != '0 || r_sum[0][30:3] == '1) ? 28'h7FFFFFF : 28'((r_sum[0][30:0] + 31'd8) >> 4);
        x4 <= (x3[33:27] != '0) ? '1 : (x3[26:22] == '0) ? 27'h0400000 : x3[26:0];
        // reciprocal: x4 = 2^(2 - sh) (1 + fr)
        fr5  <= (x4 << sh4) >> 2;
        sh5  <= sh4;
        sh6  <= sh5;
        sh7  <= sh6;
        sh8  <= sh7;
        vol9  <= 25'(((28'(y8) >> (3'd4 - sh8)) + 28'd2) >> 2);
        vol10 <= vol9[24] ? '1 : vol9[23:0];
        // rho^5 - rho^-2, Q6.20
        xe5  <= (x4 > 27'h2400000) ? 27'h2400000 : x4;
        xq10 <= xq9;
        xq11 <= xq10;
        vs13 <= vs12;
        df14 <= x13 - vs13;
        q17  <= (q16 > 32'sh1FFFFFF) ? 26'sh1FFFFFF : (q16 < -32'sh1FFFFFF) ? -26'sh1FFFFFF :
                (no_tension && q16 < 0) ? '0 : 26'(q16);
        dv   <= rst ? '0 : {dv[15:0], r_valid && !force_on};
        den_we <= dv[16];
        den_q  <= q17;
    end
    always_comb begin
        sh4 = 3'd4;
        for (int i = 1; i < 5; i++) if (x4[22 + i]) sh4 = 3'(4 - i);
    end
    sph_mul #(.AW(28), .BW(26), .S(20), .OW(34)) m_x (.clk, .a(s1), .b({1'b0, kr}), .y(x3));
    sph_table #(.RECIPROCAL(1)) t_rcp (.clk, .f(fr5), .y(y8));
    sph_mul #(.AW(27), .BW(27), .S(25), .OW(27)) m_x2 (.clk, .a(xe5), .b(xe5), .y(xs7));        // Q3.23
    sph_mul #(.AW(27), .BW(27), .S(25), .OW(27)) m_x4 (.clk, .a(xs7), .b(xs7), .y(xq9));        // Q5.21
    sph_delay #(.W(27), .D(6)) l_x (.clk, .d(xe5), .q(xe11));
    sph_mul #(.AW(27), .BW(27), .S(25), .OW(27)) m_x5 (.clk, .a(xq11), .b(xe11), .y(x13));      // Q6.20
    sph_mul #(.AW(25), .BW(25), .S(24), .OW(27)) m_v2 (.clk, .a({1'b0, vol10}), .b({1'b0, vol10}), .y(vs12));
    sph_mul #(.AW(27), .BW(26), .S(21), .OW(32)) m_q (.clk, .a(df14), .b({1'b0, b}), .y(q16));
    sph_delay #(.W(NB), .D(18)) l_idx (.clk, .d(r_idx), .q(den_addr));
    sph_delay #(.W(24), .D(8)) l_vol (.clk, .d(vol10), .q(den_vol));
    always_ff @(posedge clk)
        if (state == CLEAR) rho_max <= '0;
        else if (dv[3] && x4 > rho_max) rho_max <= x4;

    // ---- integrator, with its own copy of the sorted particles ----
    logic [AW-1:0] sorted [2**NB];
    logic [AW-1:0] sq1, sq5;
    logic [9:0]    fv;
    logic [2:0]    lim7;
    logic [2:0][29:0] mag8;
    always_ff @(posedge clk) begin
        if (par_we) sorted[par_addr] <= par_data;
        sq1 <= sorted[r_idx];
        fv  <= rst ? '0 : {fv[8:0], r_valid && force_on};
    end
    sph_delay #(.W(AW), .D(4)) l_part (.clk, .d(sq1), .q(sq5));
    sph_delay #(.W(NB), .D(5)) l_id (.clk, .d(sq5[AW-1 -: NB]), .q(i_data[AW-1 -: NB]));
    sph_delay #(.W(NB), .D(10)) l_fidx (.clk, .d(r_idx), .q(i_idx));
    assign i_we   = fv[9];
    assign result = den_we || i_we;

    for (genvar i = 0; i < 3; i++) begin : g_int
        localparam logic signed [38:0] VM = 39'sh1FFFFFFF;          // largest velocity
        wire  signed [49:0]   sp = r_sum[i];
        wire  signed [49:0]   sv = r_sum[i + 3];
        wire  signed [38:0]   v5 = 39'($signed(sq5[3*XB + 30*i +: 30]));
        logic signed [31:0]   sp1, sp4;
        logic signed [35:0]   sv1;
        logic signed [43:0]   ph2, pl2;
        logic signed [61:0]   ps3;
        logic signed [36:0]   vis4;
        logic signed [38:0]   a5, u6;
        logic signed [29:0]   u7, u8, u9, back9, u10;
        logic [XB-1:0]        x7, x9, x10;
        logic signed [XB+1:0] x8;
        logic                 hit9;
        always_ff @(posedge clk) begin
            sp1  <= (sp > 50'sh7FFFFFFF) ? 32'sh7FFFFFFF : (sp < -50'sh7FFFFFFF) ? -32'sh7FFFFFFF : 32'(sp);
            sv1  <= (sv > 50'sh7FFFFFFFF) ? 36'sh7FFFFFFFF : (sv < -50'sh7FFFFFFFF) ? -36'sh7FFFFFFFF : 36'(sv);
            ph2  <= $signed(sv1[35:18]) * $signed({1'b0, nu});      // in two parts of 18 bits
            pl2  <= $signed({1'b0, sv1[17:0]}) * $signed({1'b0, nu});
            ps3  <= (62'(ph2) <<< 18) + 62'(pl2);
            vis4 <= 37'((ps3 + 62'sh0FFFFFF + $signed({61'd0, !ps3[61]})) >>> 25);
            a5   <= 39'(sp4) - 39'(vis4) + 39'($signed(g[i]));
            u6   <= v5 + a5;
            lim7[i] <= u6 > VM || u6 < -VM;
            u7   <= (u6 > VM) ? 30'(VM) : (u6 < -VM) ? -30'(VM) : 30'(u6);
            u8   <= u7;
            u9   <= u8;
            mag8[i] <= u7[29] ? -u7 : u7;
            x8   <= $signed({2'b00, x7}) + (XB+2)'((32'(u7) + 32'sd31 + $signed({31'd0, !u7[29]})) >>> 6);
            hit9 <= walls[i] && x8[XB+1:XB] != 2'b00;               // below 0 or beyond the end
            x9   <= (walls[i] && x8[XB+1]) ? '0 : (walls[i] && x8[XB]) ? '1 : x8[XB-1:0];
            x10  <= x9;
            u10  <= hit9 ? -back9 : u9;
        end
        sph_delay #(.W(32), .D(3)) l_sp (.clk, .d(sp1), .q(sp4));
        sph_delay #(.W(XB), .D(2)) l_x (.clk, .d(sq5[XB*i +: XB]), .q(x7));
        sph_mul #(.AW(30), .BW(9), .S(8), .OW(30)) m_e (.clk, .a(u7), .b({1'b0, e}), .y(back9));
        assign i_data[XB*i +: XB]        = x10;
        assign i_data[3*XB + 30*i +: 30] = u10;
    end

    logic [29:0] mag9;
    always_ff @(posedge clk) begin
        mag9 <= (mag8[0] > mag8[1]) ? ((mag8[0] > mag8[2]) ? mag8[0] : mag8[2]) : ((mag8[1] > mag8[2]) ? mag8[1] : mag8[2]);
        if (state == CLEAR)                v_max <= '0;
        else if (fv[8] && mag9 > v_max)    v_max <= mag9;
        if (start)                         limited <= 1'b0;
        else if (fv[6] && lim7 != '0)      limited <= 1'b1;
    end
endmodule
