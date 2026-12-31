// Array of Hodgkin-Huxley neurons with exponential synapses and a programmable spike network.
// LANES = 2^LOGL pipelines each update M = 2^LOGM neurons in turn, one neuron per lane and clock. Neuron id =
// {lane, slot}. Defaults: 128 lanes x 256 slots = 32768 neurons, 24 multipliers per lane.
//
// Model, per neuron and time step dt (all right-hand sides use the values at the start of the step):
//     ge, gi   = min(g + arrived weights, 64)                    synaptic conductances used in this step
//     I        = Iext - gNa m^3 h (V-ENa) - gK n^4 (V-EK) - gL (V-EL) - ge (V-Ee) - gi (V-Ei)
//     V'       = V + (dt/C) I                                    forward Euler
//     x'       = x + (xinf(V) - x) rx(V)     for x = m, h, n     exact for constant V if rx = 1 - exp(-dt/taux(V))
//     ge', gi' = g - ceil(g k)                                   k = 1 - exp(-dt/tau), decays down to 0
//   A neuron spikes in the step in which V rises from below VT to VT or above. There is no reset of V.
//   xinf and rx are tables over V loaded by the host, so other channel kinetics of the same form (and any dt or
//   temperature) can be used. 1024 intervals of 0.25 mV cover -128..128 mV with linear interpolation; V outside
//   is looked up at the nearest end.
//
// Network: every neuron has K = 2^LOGK synapse entries in every lane, {target slot, inhibitory, weight}, so up to
//   K * LANES targets. Weight 0 means no synapse. A spike of step t arrives in step t + D, with one delay D
//   = 2..1023 for the whole network. Weights that arrive at a neuron in one step are summed up to 2^18-1 LSB.
//   The entries are read in step t + D - 1: a synapse rewritten between two runs does not affect the spikes that
//   arrive in the first step of the second run.
//
// Number formats (LSB): V 27 bit signed 2^-17 mV; m, h, n 24 bit unsigned 2^-24; ge, gi 26 bit unsigned 2^-20 mS/cm2;
//   Iext 18 bit signed 2^-10 uA/cm2; ENa, EK, EL, Ee, Ei 18 bit signed 2^-8 mV; gNa, gK 18 bit unsigned 2^-10 mS/cm2;
//   gL 18 bit unsigned 2^-16 mS/cm2; dt/C, ke, ki 18 bit unsigned 2^-20; weight 9 bit unsigned 2^-10 mS/cm2.
//   V - E is truncated to 2^-16 mV, products are rounded to nearest (half up): powers of the gating variables to
//   2^-24, gNa m^3 h and gK n^4 to 2^-16, currents to 2^-12, the change of V to 2^-17. The sum of the currents
//   saturates at +-2^14 uA/cm2 and V at +-512 mV.
//
// Host port (c_*, valid/ready, accepted only between runs). c_we = 1 writes c_data to c_space:
//   0 register c_addr[3:0]: 0 gNa, 1 gK, 2 gL, 3 ENa, 4 EK, 5 EL, 6 Ee, 7 Ei, 8 dt/C, 9 ke, 10 ki, 11 VT (format of V),
//       12 id of the probed neuron, 13 delay D (values below 2 act as 2; also forgets all spikes and weights
//       under way), 14 run c_data[31:0] steps (0: nothing happens).
//       Reset values: squid axon at rest -65 mV, dt = 0.01 ms, tau 5 ms and 10 ms, VT = 0, D = 2.
//   1 table word, all lanes. c_addr = {table[2:0], interval[9:0]}, tables 0..5 = minf, hinf, ninf, rm, rh, rn;
//       c_data = {value at the left end[23:0], signed increment to the right end[19:0]}, both 2^-24.
//       The interpolated value is limited to 0..1-2^-24.
//   2 state word. c_addr = {id, field[2:0]}, fields 0..6 = V, m, h, n, ge, gi, Iext (7: nothing, reads 0)
//   3 state word of the same slot in all lanes. c_addr = {slot, field}
//   4 synapse entry. c_addr = {source id, entry}, c_data = {lane, target slot, inhibitory, weight[8:0]}
//   5..7 nothing.
//   c_we = 0 reads the state word at c_addr (as in space 2). It is returned sign- or zero-extended on r_data with
//   r_valid until r_ready; c_ready stays low meanwhile.
//   After reset all memories are cleared, which takes max(1024, M*LANES*K) clocks with c_ready low. State words
//   and the Iext of each neuron must then be written, and tables loaded, before a run makes sense. A command offered in a clock
//   with rst high is dropped, even if c_ready is high.
//
// Output (s_*, valid/ready): in each step one beat per spike with the id, slot by slot and by rising lane within a
//   slot, then one beat with s_end = 1, s_id = number of spikes in the step and s_vm = V of the probed neuron after
//   the step (s_vm is 0 in spike beats). Waiting for s_ready delays the steps and changes nothing else.
// Spikes under way are kept in a FIFO of M*LANES ids. A spike that finds it full is still output but not
//   delivered, and `overflow` is set until reset or a write of D. A step frees its deliveries at its end.
// Timing: a step takes about max(M, K * delivered spikes) + 30 clocks; writing out more than about M spikes in a step
//   takes at least one clock per spike. At the defaults, a quiet step takes about 286 clocks, or about 29 MHz
//   for real time at dt = 0.01 ms. Spike bursts, delayed deliveries and output stalls can extend a step.
// Control signals of all lanes are the same registers; they are not repeated per lane.
// Limits: LOGL >= 4, LOGM >= 1, LOGK >= 1.

// Simple dual-port memory, synchronous read, old data on a simultaneous write to the same address.
module hh_neurons_ram #(
    parameter int AW = 8,
    parameter int DW = 8
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] q
);
    logic [DW-1:0] mem [2**AW];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        q <= mem[ra];
    end
endmodule

// Interpolating table: ix, fx -> y takes 4 clocks.
module hh_neurons_table (
    input  logic        clk,
    input  logic        we,
    input  logic [9:0]  wa,
    input  logic [43:0] wd,
    input  logic [9:0]  ix,
    input  logic [14:0] fx,
    output logic [23:0] y
);
    logic [43:0]        q;
    logic [14:0]        f1, f2;
    logic [23:0]        b2, b3;
    logic signed [19:0] s2;
    logic signed [35:0] p3;
    logic signed [25:0] sum;
    hh_neurons_ram #(.AW(10), .DW(44)) u_mem (.clk, .we, .wa, .wd, .ra(ix), .q);
    assign sum = $signed({2'b00, b3}) + 26'((p3 + 36'sd16384) >>> 15);
    always_ff @(posedge clk) begin
        f1 <= fx;
        f2 <= f1; b2 <= q[43:20]; s2 <= q[19:0];
        b3 <= b2; p3 <= s2 * $signed({1'b0, f2});
        y  <= sum[25] ? '0 : sum[24] ? '1 : sum[23:0];
    end
endmodule

// Weights that arrive during one step, summed per target slot; two buffers that change roles every step. The buffer
// `use_b` is read by the update (u_*, value on u_q one clock after u_ra) and cleared behind it, the other one collects.
module hh_neurons_arrivals #(
    parameter int LOGM = 8
) (
    input  logic            clk,
    input  logic            use_b,
    input  logic            clr,            // clear both buffers at clr_a
    input  logic [LOGM-1:0] clr_a,
    input  logic [LOGM-1:0] u_ra,
    input  logic            u_we,           // clear the word read by the update
    input  logic [LOGM-1:0] u_wa,
    output logic [17:0]     u_q,
    input  logic            v2,             // entry valid
    input  logic [LOGM-1:0] t2,             // target
    input  logic [8:0]      w2              // weight
);
    logic            v3, v4, v5;
    logic [LOGM-1:0] t3, t4, t5;
    logic [8:0]      w3;
    logic [17:0]     s4, s5, base;
    logic [18:0]     sum;
    logic [1:0][17:0] q;
    for (genvar b = 0; b < 2; b++) begin : g_buf
        logic mine;
        assign mine = use_b == 1'(b);
        hh_neurons_ram #(.AW(LOGM), .DW(18)) u_mem (.clk,
            .we(clr | (mine ? u_we : v4)), .wa(clr ? clr_a : mine ? u_wa : t4), .wd(clr | mine ? 18'd0 : s4),
            .ra(mine ? u_ra : t2), .q(q[b]));
    end
    assign u_q  = q[use_b];
    // the two latest sums may not have reached the memory when it was read
    assign base = v4 && t4 == t3 ? s4 : v5 && t5 == t3 ? s5 : q[!use_b];
    assign sum  = 19'(base) + 19'(w3);
    always_ff @(posedge clk) begin
        v3 <= v2; t3 <= t2; w3 <= w2;
        v4 <= v3; t4 <= t3; s4 <= sum[18] ? '1 : sum[17:0];
        v5 <= v4; t5 <= t4; s5 <= s4;
    end
endmodule

// One lane. The numbers in the signal names count clocks from the read address of V.
module hh_neurons_lane #(
    parameter int LOGM = 8,
    parameter int SAW  = 16                 // synapse address width
) (
    input  logic                   clk,
    // parameters
    input  logic [17:0]            gna, gk, gl, kc, ke, ki,
    input  logic signed [17:0]     ena, ek, el, ee, ei,
    input  logic signed [26:0]     vt,
    // update control: slot and valid of every stage
    input  logic [22:0]            uv,
    input  logic [22:0][LOGM-1:0]  us,
    input  logic                   use_b,
    // synapse broadcast
    input  logic [SAW-1:0]         syn_ra,
    input  logic                   syn_v2,
    // host writes, clearing
    input  logic                   ld_sel,         // state and synapse writes are for this lane
    input  logic [6:0]             ld_st,          // state field write enables
    input  logic [5:0]             ld_tb,          // table write enables
    input  logic                   ld_sy, ld_ac,
    input  logic [15:0]            ld_a,           // table address, slot
    input  logic [SAW-1:0]         ld_sa,          // synapse address
    input  logic [43:0]            ld_d,
    // read-back and probe
    input  logic                   rb_en, rb_cap,
    input  logic [2:0]             rb_f,
    input  logic [LOGM-1:0]        rb_s,
    input  logic                   pr_cap,         // slot of the probed neuron is in stage 21
    output logic [26:0]            rb_d,
    output logic                   spk             // stage 22
);
    // ---- state memories
    logic [6:0]              we;
    logic [6:0][LOGM-1:0]    wa, ra;
    logic signed [26:0]      v_q, v21;
    logic [2:0][23:0]        x_q, x10;             // m, h, n
    logic [1:0][25:0]        g_q, g15;             // ge, gi
    logic signed [17:0]      i_q;
    logic [LOGM-1:0]         ld_s;
    logic                    idle_wr;
    assign ld_s = ld_a[LOGM-1:0];
    assign idle_wr = |ld_st;
    assign we = idle_wr ? (ld_sel ? ld_st : 7'd0) : {1'b0, {2{uv[15]}}, {3{uv[10]}}, uv[21]};
    assign wa = idle_wr ? {7{ld_s}} : {us[0], us[15], us[15], us[10], us[10], us[10], us[21]};
    assign ra = rb_en ? {7{rb_s}} : {us[13], us[10], us[10], us[5], us[5], us[5], us[0]};
    hh_neurons_ram #(.AW(LOGM), .DW(27)) u_v (.clk, .we(we[0]), .wa(wa[0]), .wd(idle_wr ? ld_d[26:0] : v21), .ra(ra[0]), .q(v_q));
    for (genvar i = 0; i < 3; i++) begin : g_x
        hh_neurons_ram #(.AW(LOGM), .DW(24)) u_x (.clk, .we(we[1+i]), .wa(wa[1+i]), .wd(idle_wr ? ld_d[23:0] : x10[i]),
            .ra(ra[1+i]), .q(x_q[i]));
    end
    for (genvar i = 0; i < 2; i++) begin : g_g
        hh_neurons_ram #(.AW(LOGM), .DW(26)) u_g (.clk, .we(we[4+i]), .wa(wa[4+i]), .wd(idle_wr ? ld_d[25:0] : g15[i]),
            .ra(ra[4+i]), .q(g_q[i]));
    end
    hh_neurons_ram #(.AW(LOGM), .DW(18)) u_i (.clk, .we(we[6]), .wa(wa[6]), .wd(ld_d[17:0]), .ra(ra[6]), .q(i_q));

    // ---- synapses
    logic [LOGM+9:0]  sy_q, sy2;                   // {target slot, inhibitory, weight}
    logic [1:0][17:0] ac_q, ac12;
    hh_neurons_ram #(.AW(SAW), .DW(LOGM+10)) u_syn (.clk, .we(ld_sy && ld_sel), .wa(ld_sa), .wd(ld_d[LOGM+9:0]),
        .ra(syn_ra), .q(sy_q));
    always_ff @(posedge clk) sy2 <= sy_q;
    for (genvar i = 0; i < 2; i++) begin : g_ac
        hh_neurons_arrivals #(.LOGM(LOGM)) u_ac (.clk, .use_b, .clr(ld_ac), .clr_a(ld_s),
            .u_ra(us[10]), .u_we(uv[11]), .u_wa(us[11]), .u_q(ac_q[i]),
            .v2(syn_v2 && sy2[9] == 1'(i) && sy2[8:0] != '0), .t2(sy2[LOGM+9:10]), .w2(sy2[8:0]));
    end

    // ---- V along the pipeline
    logic [20:2][26:0] vp;
    always_ff @(posedge clk) vp <= {vp[19:2], v_q};

    // ---- gating variables: tables 3..7, difference 8, product 9, new value 10
    logic [9:0]       ix3;
    logic [14:0]      fx3;
    logic [5:0][23:0] tb7;
    logic [2:0][23:0] x7, x8, x9;
    logic [26:0]      vofs;
    assign vofs = vp[2] + 27'd16777216;            // V + 128 mV
    always_ff @(posedge clk)
        if (vp[2][26] && vofs[26])            {ix3, fx3} <= '0;
        else if (!vp[2][26] && |vofs[26:25])  {ix3, fx3} <= '1;
        else                                  {ix3, fx3} <= vofs[24:0];
    for (genvar i = 0; i < 6; i++) begin : g_tb
        hh_neurons_table u_tb (.clk, .we(ld_tb[i]), .wa(ld_a[9:0]), .wd(ld_d), .ix(ix3), .fx(fx3), .y(tb7[i]));
    end
    for (genvar i = 0; i < 3; i++) begin : g_gate
        logic signed [24:0] d8, r8;
        logic signed [49:0] p9;
        always_ff @(posedge clk) begin
            x7[i] <= x_q[i];
            x8[i] <= x7[i];
            d8 <= $signed({1'b0, tb7[i]}) - $signed({1'b0, x7[i]});
            r8 <= $signed({1'b0, tb7[3+i]});
            x9[i] <= x8[i];
            p9 <= d8 * r8;
            x10[i] <= x9[i] + 24'((p9 + 50'sd8388608) >>> 24);
        end
    end

    // ---- conductances of the sodium and potassium channels
    logic [47:0]        mm8, mh8, nn8, m3h10, n410;
    logic [23:0]        mm9, mh9, nn9, m3h11, n411, gna13, gk13;
    logic [41:0]        gna12, gk12;
    always_ff @(posedge clk) begin
        mm8 <= x7[0] * x7[0];   mh8 <= x7[0] * x7[1];   nn8 <= x7[2] * x7[2];
        mm9 <= 24'((mm8 + 48'd8388608) >> 24);
        mh9 <= 24'((mh8 + 48'd8388608) >> 24);
        nn9 <= 24'((nn8 + 48'd8388608) >> 24);
        m3h10 <= mm9 * mh9;     n410 <= nn9 * nn9;
        m3h11 <= 24'((m3h10 + 48'd8388608) >> 24);
        n411  <= 24'((n410 + 48'd8388608) >> 24);
        gna12 <= gna * m3h11;   gk12 <= gk * n411;
        gna13 <= 24'((gna12 + 42'd131072) >> 18);
        gk13  <= 24'((gk12 + 42'd131072) >> 18);
    end

    // ---- synaptic conductances: 13 with arrivals, 14 product, 15 decayed
    logic [1:0][25:0]   g12, g13, g14;
    logic [1:0][17:0]   kg;
    assign kg = {ki, ke};
    for (genvar i = 0; i < 2; i++) begin : g_syn
        logic [28:0] sum;
        logic [43:0] p14;
        assign sum = 29'(g12[i]) + {1'b0, ac12[i], 10'd0};
        always_ff @(posedge clk) begin
            g12[i] <= g_q[i]; ac12[i] <= ac_q[i];
            g13[i] <= |sum[28:26] ? '1 : sum[25:0];
            g14[i] <= g13[i];
            p14 <= g13[i] * kg[i];
            g15[i] <= g14[i] - 26'((p14 + 44'd1048575) >> 20);
        end
    end

    // ---- currents: driving forces 13, products 14, rounded 15, sums 16..18, change of V 19..20
    function automatic logic signed [26:0] drive(input logic [26:0] v, input logic signed [17:0] e);
        logic signed [27:0] d;
        d = $signed({v[26], v}) - $signed({e[17], e, 9'd0});
        return d[27:1];
    endfunction
    logic signed [26:0] dna, dk, dl, de, di;
    logic signed [51:0] pna, pk;
    logic signed [45:0] pl;
    logic signed [53:0] pe, pi;
    logic signed [30:0] ina, ik;
    logic signed [24:0] il;
    logic signed [28:0] ie, ii;
    logic signed [17:0] ix15;
    logic signed [31:0] sa;
    logic signed [29:0] sb, sc;
    logic signed [33:0] st17;
    logic signed [26:0] it18;
    logic signed [30:0] dv20;
    logic signed [45:0] pv19;
    logic signed [31:0] vsum;
    assign vsum = 32'($signed(vp[20])) + 32'(dv20);
    always_ff @(posedge clk) begin
        dna <= drive(vp[12], ena); dk <= drive(vp[12], ek); dl <= drive(vp[12], el);
        de  <= drive(vp[12], ee);  di <= drive(vp[12], ei);
        pna <= $signed({1'b0, gna13}) * dna;
        pk  <= $signed({1'b0, gk13}) * dk;
        pl  <= $signed({1'b0, gl}) * dl;
        pe  <= $signed({1'b0, g13[0]}) * de;
        pi  <= $signed({1'b0, g13[1]}) * di;
        ina <= 31'((pna + 52'sd524288) >>> 20);
        ik  <= 31'((pk + 52'sd524288) >>> 20);
        il  <= 25'((pl + 46'sd524288) >>> 20);
        ie  <= 29'((pe + 54'sd8388608) >>> 24);
        ii  <= 29'((pi + 54'sd8388608) >>> 24);
        ix15 <= i_q;
        sa  <= 32'(ina) + 32'(ik);
        sb  <= 30'(il) + 30'(ie);
        sc  <= 30'(ii) - 30'($signed({ix15, 2'b00}));
        st17 <= -(34'(sa) + 34'(sb) + 34'(sc));
        it18 <= (st17[33:26] == '0 || st17[33:26] == '1) ? st17[26:0] : {st17[33], {26{!st17[33]}}};
        pv19 <= it18 * $signed({1'b0, kc});
        dv20 <= 31'((pv19 + 46'sd16384) >>> 15);
        v21  <= (vsum[31:26] == '0 || vsum[31:26] == '1) ? vsum[26:0] : {vsum[31], {26{!vsum[31]}}};
    end

    // ---- spike, probe, read-back
    logic below21;
    logic [7:0][26:0] rb_m;
    assign rb_m = {27'd0, 27'(i_q), 27'(g_q[1]), 27'(g_q[0]), 27'(x_q[2]), 27'(x_q[1]), 27'(x_q[0]), v_q};
    always_ff @(posedge clk) begin
        below21 <= $signed(vp[20]) < vt;
        spk <= uv[21] && below21 && v21 >= vt;
        if (rb_cap) rb_d <= rb_m[rb_f]; else if (pr_cap) rb_d <= v21;
    end
endmodule

module hh_neurons #(
    parameter int LOGL = 7,                 // lanes
    parameter int LOGM = 8,                 // neurons per lane
    parameter int LOGK = 1                  // synapse entries per source neuron and lane
) (
    input  logic                 clk,
    input  logic                 rst,       // synchronous
    input  logic                 c_valid,
    output logic                 c_ready,
    input  logic                 c_we,
    input  logic [2:0]           c_space,
    input  logic [23:0]          c_addr,
    input  logic [43:0]          c_data,
    output logic                 r_valid,
    input  logic                 r_ready,
    output logic [26:0]          r_data,
    output logic                 s_valid,
    input  logic                 s_ready,
    output logic                 s_end,
    output logic [LOGL+LOGM:0]   s_id,
    output logic [26:0]          s_vm,
    output logic                 busy,      // clearing, running, or output waiting
    output logic                 overflow
);
    localparam int LANES = 1 << LOGL, NW = LOGL + LOGM, SAW = NW + LOGK, CW = SAW > 10 ? SAW : 10;
    localparam int GRP = LANES / 8;

    typedef enum logic [2:0] {S_CLEAR, S_IDLE, S_LOAD, S_READ, S_BEGIN, S_LOOK, S_RUN} state_t;
    state_t                  st;
    logic                    c_take, only_ac;
    logic [CW-1:0]           clr_a;
    logic [3:0]              rb_n;

    // ---- parameters
    logic [17:0]             gna, gk, gl, kc, ke, ki;
    logic signed [17:0]      ena, ek, el, ee, ei;
    logic signed [26:0]      vt;
    logic [NW-1:0]           probe;
    logic [9:0]              delay;
    logic [31:0]             steps;

    // ---- load bus
    logic                    ld_all, ld_sy, ld_ac;
    logic [LOGL-1:0]         ld_lane;
    logic [6:0]              ld_st;
    logic [5:0]              ld_tb;
    logic [15:0]             ld_a;
    logic [SAW-1:0]          ld_sa;
    logic [43:0]             ld_d;

    // ---- step control
    logic                    use_b, issue, upd_idle, dlv_idle, col_idle, step_end;
    logic [LOGM-1:0]         slot;
    logic [26:0]             uv;
    logic [22:0][LOGM-1:0]   us;
    logic [NW:0]             dl_n, dl_left, n_spk, n_acc, h_lvl;
    logic [NW-1:0]           h_wp, h_rp, h_q, h_q2;
    logic                    h_we, dl_go;
    logic [LOGK-1:0]         dl_k, k1, k2;
    logic [5:0]              dv;
    logic [SAW-1:0]          syn_ra;
    logic [9:0]              n_wp, n_rp, n_lvl;
    logic [NW:0]             n_q;

    // ---- collector
    logic [LANES-1:0]        spk, vec, f_vec, w_vec;
    logic [LOGM-1:0]         vec_s, f_s, w_s, g_s;
    logic                    vec_any, f_v, w_v, f_re, w_take, w_last, g_v, g_take, g_last, o_free, o_spk;
    logic [LOGM:0]           f_wp, f_rp;
    logic [GRP-1:0]          w_any, w_rest;
    logic [LOGL-4:0]         w_g, g_g;
    logic [7:0]              g_bits, g_rest;
    logic [2:0]              g_b;
    logic [NW-1:0]           s_id_nxt;               // id of the spike in the group register

    // ---- probe and read-back selection
    logic [LANES-1:0][26:0]  rb_d;
    logic [GRP-1:0][26:0]    rb_g;
    logic [26:0]             rb_o;
    logic                    rb_en, rb_cap, pr_cap;
    logic [2:0]              rb_f;
    logic [NW-1:0]           rb_id;

    assign c_ready = st == S_IDLE;
    assign c_take  = c_valid && c_ready;
    assign busy    = st != S_IDLE || s_valid;

    always_ff @(posedge clk) begin
        ld_st <= '0; ld_tb <= '0; ld_sy <= 1'b0; ld_ac <= 1'b0;
        if (st == S_CLEAR) begin
            ld_all <= 1'b1; ld_a <= 16'(clr_a); ld_sa <= clr_a[SAW-1:0]; ld_d <= '0;
            ld_ac <= 1'b1;
            if (!only_ac) begin ld_st <= '1; ld_tb <= '1; ld_sy <= 1'b1; end
        end else begin
            ld_d <= c_data; ld_sa <= c_addr[SAW-1:0];
            ld_all <= c_space == 3'd3;
            ld_a <= c_space == 3'd1 ? 16'(c_addr[9:0]) : 16'(c_addr[3 +: LOGM]);
            ld_lane <= c_space == 3'd4 ? c_data[LOGM+10 +: LOGL] : c_addr[3+LOGM +: LOGL];
            if (c_take && c_we) begin
                if (c_space == 3'd1 && c_addr[12:10] < 3'd6) ld_tb[c_addr[12:10]] <= 1'b1;
                if ((c_space == 3'd2 || c_space == 3'd3) && c_addr[2:0] != 3'd7) ld_st[c_addr[2:0]] <= 1'b1;
                ld_sy <= c_space == 3'd4;
            end
        end
    end

    always_ff @(posedge clk)
        if (rst) begin
            st <= S_CLEAR; only_ac <= 1'b0; clr_a <= '0; r_valid <= 1'b0; rb_n <= '0;
            gna <= 18'd122880; gk <= 18'd36864; gl <= 18'd19661;                    // 120, 36, 0.3 mS/cm2
            ena <= 18'sd12800; ek <= -18'sd19712; el <= -18'sd13923;                // 50, -77, -54.387 mV
            ee <= '0; ei <= -18'sd20480;                                            // 0, -80 mV
            kc <= 18'd10486; ke <= 18'd2095; ki <= 18'd1048;
            vt <= '0; probe <= '0; delay <= 10'd2; steps <= '0;
        end else begin
            case (st)
                S_CLEAR: begin
                    clr_a <= clr_a + 1'b1;
                    if (only_ac ? &clr_a[LOGM-1:0] : &clr_a) st <= S_LOAD;
                end
                S_IDLE: if (c_take) begin
                    if (!c_we) begin st <= S_READ; rb_n <= '0; end
                    else if (c_space == 3'd0) case (c_addr[3:0])
                        4'd0:  gna <= c_data[17:0];
                        4'd1:  gk <= c_data[17:0];
                        4'd2:  gl <= c_data[17:0];
                        4'd3:  ena <= c_data[17:0];
                        4'd4:  ek <= c_data[17:0];
                        4'd5:  el <= c_data[17:0];
                        4'd6:  ee <= c_data[17:0];
                        4'd7:  ei <= c_data[17:0];
                        4'd8:  kc <= c_data[17:0];
                        4'd9:  ke <= c_data[17:0];
                        4'd10: ki <= c_data[17:0];
                        4'd11: vt <= c_data[26:0];
                        4'd12: probe <= c_data[NW-1:0];
                        4'd13: begin
                            delay <= c_data[9:0] < 10'd2 ? 10'd2 : c_data[9:0];
                            st <= S_CLEAR; only_ac <= 1'b1; clr_a <= '0;
                        end
                        4'd14: begin
                            steps <= c_data[31:0];
                            if (c_data[31:0] != '0) st <= S_BEGIN;
                        end
                        default: ;
                    endcase
                end
                S_LOAD: st <= S_IDLE;                      // the last word is on the load bus
                S_READ: begin                              // address, memory, lane, group, lane selected
                    if (rb_n != 4'd7) rb_n <= rb_n + 1'b1;
                    if (rb_n == 4'd6) begin r_valid <= 1'b1; r_data <= rb_o; end
                    if (r_valid && r_ready) begin r_valid <= 1'b0; st <= S_IDLE; end
                end
                S_BEGIN: st <= S_LOOK;                     // the count of the last step reaches the memory output
                S_LOOK:  st <= S_RUN;
                S_RUN: if (step_end) begin
                    steps <= steps - 1'b1;
                    st <= steps == 32'd1 ? S_IDLE : S_BEGIN;
                end
                default: st <= S_CLEAR;
            endcase
        end

    // ---- neuron updates
    assign upd_idle = !issue && uv == '0;
    always_ff @(posedge clk) begin
        us <= {us[21:0], slot};
        if (rst) begin
            issue <= 1'b0; slot <= '0; uv <= '0;
        end else begin
            uv <= {uv[25:0], issue};
            if (st == S_LOOK) issue <= 1'b1;
            else if (issue) begin
                slot <= slot + 1'b1;
                if (&slot) issue <= 1'b0;
            end
        end
    end

    // ---- spikes of step t + 1 - D go to the buffer of step t + 1
    assign dlv_idle = dl_left == '0 && dv == '0;
    assign dl_go    = st == S_RUN && dl_left != '0;
    hh_neurons_ram #(.AW(NW), .DW(NW)) u_hist (.clk, .we(h_we), .wa(h_wp), .wd(s_id_nxt), .ra(h_rp), .q(h_q));
    hh_neurons_ram #(.AW(10), .DW(NW+1)) u_cnt (.clk, .we(step_end), .wa(n_wp), .wd(n_acc), .ra(n_rp), .q(n_q));
    always_ff @(posedge clk) begin
        k1 <= dl_k; k2 <= k1; h_q2 <= h_q;
        syn_ra <= {h_q2, k2};
        if (rst || (st == S_CLEAR && only_ac)) begin
            use_b <= 1'b0; dl_k <= '0; dl_left <= '0; dl_n <= '0; dv <= '0; h_rp <= '0; h_wp <= '0; h_lvl <= '0;
            n_wp <= '0; n_rp <= '0; n_lvl <= '0; n_acc <= '0; overflow <= 1'b0;
        end else begin
            dv <= {dv[4:0], dl_go};
            if (st == S_LOOK && n_lvl == delay - 1'b1) begin
                dl_left <= n_q; dl_n <= n_q; n_rp <= n_rp + 1'b1; n_lvl <= n_lvl - 1'b1;
            end else if (dl_go) begin
                dl_k <= dl_k + 1'b1;
                if (&dl_k) begin dl_left <= dl_left - 1'b1; h_rp <= h_rp + 1'b1; end
            end
            if (h_we) begin h_wp <= h_wp + 1'b1; h_lvl <= h_lvl + 1'b1; n_acc <= n_acc + 1'b1; end
            if (o_spk && h_lvl[NW]) overflow <= 1'b1;
            if (step_end) begin
                h_lvl <= h_lvl - dl_n; dl_n <= '0; n_acc <= '0;
                n_wp <= n_wp + 1'b1; n_lvl <= n_lvl + 1'b1; use_b <= !use_b;
            end
        end
    end

    // ---- spike collection: words of one bit per lane, then groups of 8 lanes, then single spikes
    hh_neurons_ram #(.AW(LOGM), .DW(LANES+LOGM)) u_words (.clk, .we(vec_any), .wa(f_wp[LOGM-1:0]), .wd({vec, vec_s}),
        .ra(f_re ? f_rp[LOGM-1:0] : LOGM'(f_rp - 1'b1)), .q({f_vec, f_s}));
    always_comb begin
        w_g = '0; g_b = '0;
        for (int i = 0; i < GRP; i++) w_any[i] = |w_vec[8*i +: 8];
        for (int i = GRP - 1; i >= 0; i--) if (w_any[i]) w_g = (LOGL-3)'(i);
        for (int i = 7; i >= 0; i--) if (g_bits[i]) g_b = 3'(i);
        w_rest = w_any & (w_any - 1'b1);
        g_rest = g_bits & (g_bits - 1'b1);
    end
    assign o_free   = !s_valid || s_ready;
    assign g_last   = g_rest == '0;
    assign o_spk    = g_v && o_free;
    assign g_take   = !g_v || (o_free && g_last);          // group register is free
    assign w_last   = w_rest == '0;
    assign w_take   = !w_v || (g_take && w_last);
    assign f_re     = f_wp != f_rp && (!f_v || w_take);
    assign col_idle = f_wp == f_rp && !vec_any && !f_v && !w_v && !g_v;
    assign step_end = st == S_RUN && upd_idle && dlv_idle && col_idle && o_free;
    assign s_id_nxt = {g_g, g_b, g_s};
    assign h_we     = o_spk && !h_lvl[NW];
    always_ff @(posedge clk) begin
        vec <= spk; vec_s <= us[22];
        if (rst) begin
            vec_any <= 1'b0; f_wp <= '0; f_rp <= '0; f_v <= 1'b0; w_v <= 1'b0; g_v <= 1'b0; s_valid <= 1'b0; n_spk <= '0;
        end else begin
            vec_any <= uv[22] && |spk;
            if (vec_any) f_wp <= f_wp + 1'b1;
            if (f_re) f_rp <= f_rp + 1'b1;
            if (f_re) f_v <= 1'b1; else if (w_take) f_v <= 1'b0;
            if (w_take) w_v <= f_v;
            if (g_take) g_v <= w_v;
            if (o_free) s_valid <= o_spk || step_end;
            if (step_end) n_spk <= '0; else if (o_spk) n_spk <= n_spk + 1'b1;
        end
        if (w_take) begin w_vec <= f_vec; w_s <= f_s; end
        else if (g_take) w_vec[8*w_g +: 8] <= '0;
        if (g_take) begin g_bits <= w_vec[8*w_g +: 8]; g_g <= w_g; g_s <= w_s; end
        else if (o_free) g_bits <= g_rest;
        if (o_free) begin
            s_end <= step_end;
            s_id  <= step_end ? n_spk : {1'b0, s_id_nxt};
            s_vm  <= step_end ? rb_o : '0;
        end
    end

    // ---- probe and read-back
    assign rb_en  = st == S_READ;
    assign rb_cap = rb_en && rb_n == 4'd1;
    assign pr_cap = uv[21] && us[21] == probe[LOGM-1:0];
    always_ff @(posedge clk) begin
        if (c_take) {rb_id, rb_f} <= c_addr[NW+2:0];
        for (int i = 0; i < GRP; i++) rb_g[i] <= rb_d[8*i + 32'(rb_en ? rb_id[LOGM +: 3] : probe[LOGM +: 3])];
        rb_o <= rb_g[rb_en ? rb_id[NW-1 : LOGM+3] : probe[NW-1 : LOGM+3]];
    end

    for (genvar l = 0; l < LANES; l++) begin : g_lane
        hh_neurons_lane #(.LOGM(LOGM), .SAW(SAW)) u_lane (.clk, .gna, .gk, .gl, .kc, .ke, .ki, .ena, .ek, .el, .ee, .ei, .vt,
            .uv(uv[22:0]), .us, .use_b, .syn_ra, .syn_v2(dv[4]), .ld_sel(ld_all || ld_lane == LOGL'(l)), .ld_st, .ld_tb,
            .ld_sy, .ld_ac, .ld_a, .ld_sa, .ld_d, .rb_en, .rb_cap, .rb_f, .rb_s(rb_id[LOGM-1:0]), .pr_cap,
            .rb_d(rb_d[l]), .spk(spk[l]));
    end
endmodule
