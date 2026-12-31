// Adaptive equalizer for QAM: fractionally spaced feed-forward filter and decision feedback, both
// adapted by the LMS algorithm.
//
//   y(n) = sum_{k=0..15} w_k(n) x(2n+1-k)  +  sum_{j=1..8} b_j(n) d(n-j)
//   e(n) = d(n) - y(n)
//   w_k(n+1) = w_k(n) + 2^-mu_ffe e(n-2) conj(x(2(n-2)+1-k))
//   b_j(n+1) = b_j(n) + 2^-mu_dfe e(n-2) conj(d(n-2-j))
//
// x are complex samples at twice the symbol rate, d is the known symbol while training and the sliced y
// otherwise. The two symbols of delay in the update (delayed LMS) are part of the definition and do not
// depend on the input timing, so the results are the same with and without gaps between symbols. The
// decision feedback itself has no extra delay.
//
// Input (valid/ready), one symbol per transfer
//   in_x0_*, in_x1_*  the samples x(2n) and x(2n+1), signed Q0.13
//   in_mode           0 hold: decide, but use an error of zero for the update; 1 decision directed;
//                     2 training with in_ref; 3 like 0
//   in_ref            label of the transmitted symbol that this y(n) should give (training only)
//   A new symbol can start every 8 clocks. At that rate all 24 multipliers work in every clock.
// Output, 16 clocks after the transfer, no backpressure
//   out_sym    label of the sliced y(n) (also while training)
//   out_y_*    y(n), signed Q2.13, saturated
//   out_e_*    e(n), signed Q2.13, saturated; the real error in every mode
//
// Constellations: each axis has L = 2 (QPSK), 4 (16-QAM) or 8 (64-QAM) levels, the centres of L equal
// parts of [-1, 1): +-1/2; +-1/4, +-3/4; +-1/8 .. +-7/8. A label is {I[2:0], Q[2:0]}, each axis Gray
// coded from the most negative level upwards; unused upper bits are zero and ignored in in_ref.
//
// Configuration (cfg_valid/cfg_ready, accepted when no symbol is in progress)
//   cfg_qam     0 QPSK, 1 16-QAM, 2 and 3 64-QAM
//   cfg_mu_ffe, cfg_mu_dfe   step sizes 2^-m, m = 0 .. 15
//   cfg_init    1: clear the sample and decision history and set all taps to zero except
//               w[cfg_start] = 1.0; takes 16 clocks. 0: keep the taps and history.
//   After rst the settings are QPSK, m = 6 for both steps, and an initialisation with start tap 4 runs.
// Tap access (tap_valid/tap_ready, same condition): tap_addr 0..15 is w_k, 16 + j - 1 is b_j; 24..31 do
//   nothing and read as zero. tap_we writes tap_wdata {re, im}, otherwise tap_rvalid and tap_rdata follow
//   2 clocks later. If several ports are valid while no symbol is in progress, configuration goes first,
//   then tap access, then the new symbol. Under a steady stream of symbols both ports have to wait.
//
// Arithmetic: taps are signed Q1.22 and saturate; the filter uses their upper 18 bits. The filter sum is
// exact and rounded once (half up). Each tap update is rounded half up after the step size shift.
//
// Not included: carrier and symbol timing recovery, gain control, and blind start-up. The taps have to
// converge on training symbols first, with in_ref aligned to the output by the user.
//
// Structure: three lanes of 8 taps, each with 4 multipliers for the filter and 4 for the update, step
// through their taps in 8 phases, oldest data first. That order leaves just enough time for the
// decision d(n-1), which is needed in the last phase only.

// One lane: 8 taps with sample history. All data of phase p move together:
//   s0 read addresses | s1 memory outputs | s2 products | s3 complex sum | s4 shifted | s5 added | s6 write
module lms_lane #(
    parameter int XW = 14,                 // width of the data
    parameter int XF = 13                  // fraction bits of the data, at most 13
) (
    input  logic                 clk,
    // history write
    input  logic                 x_we,
    input  logic [3:0]           x_waddr,
    input  logic signed [XW-1:0] x_re, x_im,
    // s0
    input  logic [2:0]           tap,
    input  logic [3:0]           x_fir,    // history address for the filter
    input  logic [3:0]           x_upd,    // and for the update
    // s1
    input  logic signed [15:0]   e_re, e_im,
    // s3: product of this phase, 29 fraction bits
    output logic signed [32:0]   f_re, f_im,
    // s4
    input  logic [3:0]           mu,
    // s6: write back the adapted tap
    input  logic                 upd_we,
    input  logic [2:0]           upd_tap,
    // direct access, only while no symbol is in progress; read data belongs to s1
    input  logic                 set_we,
    input  logic [2:0]           set_tap,
    input  logic [47:0]          set_data,
    output logic [47:0]          get_data
);
    localparam int AL = 13 - XF;           // left shift that aligns the data to 13 fraction bits
    logic [2*XW-1:0] hist [0:15];
    logic [47:0]     taps [0:7];
    logic [2*XW-1:0] qf, qu;
    logic [47:0]     qt, wb;
    always_ff @(posedge clk) begin
        if (x_we) hist[x_waddr] <= {x_re, x_im};
        qf <= hist[x_fir];
        qu <= hist[x_upd];
    end
    always_ff @(posedge clk) begin
        if (set_we) taps[set_tap] <= set_data;
        else if (upd_we) taps[upd_tap] <= wb;
        qt <= taps[tap];
    end
    assign get_data = qt;

    // filter
    wire signed [17:0]   w_re = qt[47:30], w_im = qt[23:6];
    wire signed [XW-1:0] xf_re = qf[2*XW-1:XW], xf_im = qf[XW-1:0];
    logic signed [XW+17:0] p_rr, p_ii, p_ri, p_ir;
    logic signed [XW+18:0] c_re, c_im;
    always_ff @(posedge clk) begin
        p_rr <= w_re * xf_re; p_ii <= w_im * xf_im;
        p_ri <= w_re * xf_im; p_ir <= w_im * xf_re;
        c_re <= p_rr - p_ii;  c_im <= p_ri + p_ir;
    end
    assign f_re = 33'(c_re) <<< AL;
    assign f_im = 33'(c_im) <<< AL;

    // update: e * conj(x)
    wire signed [XW-1:0] xu_re = qu[2*XW-1:XW], xu_im = qu[XW-1:0];
    logic signed [XW+15:0] g_rr, g_ii, g_ri, g_ir;
    logic signed [XW+16:0] h_re, h_im;     // 13 + XF fraction bits
    logic signed [27:0]    s_re, s_im;     // 23 fraction bits, the last one only for rounding
    logic signed [27:0]    a_re, a_im;
    logic signed [23:0]    o2_re, o3_re, o4_re, o2_im, o3_im, o4_im;     // the tap travels along
    wire signed [30:0]     al_re = 31'(h_re) <<< AL, al_im = 31'(h_im) <<< AL;
    wire signed [30:0]     sh_re = al_re >>> mu, sh_im = al_im >>> mu;
    always_ff @(posedge clk) begin
        g_rr <= e_re * xu_re; g_ii <= e_im * xu_im;
        g_ir <= e_im * xu_re; g_ri <= e_re * xu_im;
        h_re <= g_rr + g_ii;  h_im <= g_ir - g_ri;
        s_re <= sh_re[30:3];  s_im <= sh_im[30:3];
        o2_re <= qt[47:24]; o3_re <= o2_re; o4_re <= o3_re;
        o2_im <= qt[23:0];  o3_im <= o2_im; o4_im <= o3_im;
        a_re <= o4_re + (s_re >>> 1) + $signed({1'b0, s_re[0]});
        a_im <= o4_im + (s_im >>> 1) + $signed({1'b0, s_im[0]});
        wb   <= {sat24(a_re), sat24(a_im)};
    end
    function automatic logic [23:0] sat24(input logic signed [27:0] v);
        sat24 = (v[27:23] == '0 || v[27:23] == '1) ? v[23:0] : {v[27], {23{~v[27]}}};
    endfunction
endmodule

module lms_dfe (
    input  logic               clk,
    input  logic               rst,        // synchronous, active high
    input  logic               cfg_valid,
    output logic               cfg_ready,
    input  logic [1:0]         cfg_qam,
    input  logic [3:0]         cfg_mu_ffe, cfg_mu_dfe,
    input  logic               cfg_init,
    input  logic [3:0]         cfg_start,
    input  logic               tap_valid,
    output logic               tap_ready,
    input  logic               tap_we,
    input  logic [4:0]         tap_addr,
    input  logic [47:0]        tap_wdata,
    output logic               tap_rvalid,
    output logic [47:0]        tap_rdata,
    input  logic               in_valid,
    output logic               in_ready,
    input  logic signed [13:0] in_x0_re, in_x0_im, in_x1_re, in_x1_im,
    input  logic [1:0]         in_mode,
    input  logic [5:0]         in_ref,
    output logic               out_valid,
    output logic [5:0]         out_sym,
    output logic signed [15:0] out_y_re, out_y_im, out_e_re, out_e_im
);
    // ------------------------------------------------------------------ constellation axis
    // level: position in units of 1/8; idx: level number from the most negative one
    function automatic logic signed [3:0] level(input logic [1:0] qam, input logic [2:0] idx);
        case (qam)
            2'd0:    level = {~idx[0], 3'b100};                 // -4, +4
            2'd1:    level = {~idx[1], idx[0], 2'b10};          // -6, -2, +2, +6
            default: level = {~idx[2], idx[1:0], 1'b1};         // -7, -5 .. +7
        endcase
    endfunction
    function automatic logic [2:0] ungray(input logic [1:0] qam, input logic [2:0] g);
        case (qam)
            2'd0:    ungray = {2'b00, g[0]};
            2'd1:    ungray = {1'b0, g[1], g[1] ^ g[0]};
            default: ungray = {g[2], g[2] ^ g[1], g[2] ^ g[1] ^ g[0]};
        endcase
    endfunction
    // the upper bits of y + 1, limited to 0 .. 2, number the cells
    function automatic logic [2:0] slice(input logic [1:0] qam, input logic signed [15:0] y);
        logic [2:0] c;
        c = y[15:13] == 3'b000 ? {1'b1, y[12:11]} : y[15:13] == 3'b111 ? {1'b0, y[12:11]} : {3{~y[15]}};
        case (qam)
            2'd0:    slice = {2'b00, c[2]};
            2'd1:    slice = {1'b0, c[2:1]};
            default: slice = c;
        endcase
    endfunction

    // ------------------------------------------------------------------ control
    logic       run;                       // a symbol is in its 8 phases (s0)
    logic [2:0] ph;
    logic [3:0] n;                         // number of the symbol in s0, modulo 16
    logic [14:1] act;                      // act[i]: some phase is i stages further
    logic       init_run;
    logic [3:0] init_cnt, start;
    logic [1:0] qam;
    logic [3:0] mu_ffe, mu_dfe;
    logic       quiet;
    assign quiet     = !run && act == '0 && !init_run;
    assign in_ready  = !init_run && (run ? ph == 3'd7 : !(quiet && (cfg_valid || tap_valid)));
    assign cfg_ready = quiet;
    assign tap_ready = quiet && !cfg_valid;
    wire accept = in_valid && in_ready;
    wire tap_go = tap_valid && tap_ready;
    always_ff @(posedge clk)
        if (rst) begin
            run <= 1'b0; ph <= '0; n <= '0; act <= '0;
            init_run <= 1'b1; init_cnt <= '0; start <= 4'd4;
            qam <= 2'd0; mu_ffe <= 4'd6; mu_dfe <= 4'd6;
        end else begin
            act <= {act[13:1], run};
            if (accept) begin
                run <= 1'b1; ph <= '0; n <= n + 1'b1;
            end else if (run) begin
                ph <= ph + 1'b1;
                if (ph == 3'd7) run <= 1'b0;
            end
            if (init_run) begin
                init_cnt <= init_cnt + 1'b1;
                if (init_cnt == 4'd15) init_run <= 1'b0;
            end
            if (cfg_valid && cfg_ready) begin
                qam <= cfg_qam; mu_ffe <= cfg_mu_ffe; mu_dfe <= cfg_mu_dfe;
                if (cfg_init) begin init_run <= 1'b1; start <= cfg_start; end
            end
        end

    // what belongs to the symbol: m0 during its phases, m1 while its result is formed
    logic [1:0] m0_mode, m1_mode;
    logic [5:0] m0_ref, m1_ref;
    logic [3:0] m1_n;
    always_ff @(posedge clk) begin
        if (accept) begin m0_mode <= in_mode; m0_ref <= in_ref; end
        if (run && ph == 3'd7) begin m1_mode <= m0_mode; m1_ref <= m0_ref; m1_n <= n; end
    end

    // phase p handles the taps with age 7 - p (feedback: 8 - p)
    logic [2:0] tap_s0;
    logic [6:1][2:0] tap_s;
    logic [6:1] upd_s;
    logic       par_s1;                    // selects e(n-2)
    assign tap_s0 = quiet ? tap_addr[2:0] : ~ph;
    always_ff @(posedge clk) begin
        tap_s  <= {tap_s[5:1], tap_s0};
        upd_s  <= {upd_s[5:1], run};
        if (rst) upd_s <= '0;
        par_s1 <= n[0];
    end
    wire [3:0] ffe_fir = n - {1'b0, ~ph};
    wire [3:0] dfe_fir = ffe_fir - 4'd1;

    // ------------------------------------------------------------------ lanes
    logic signed [15:0] eu_re, eu_im;      // error for the update
    logic [1:0][15:0]   err_re, err_im;    // by symbol number modulo 2
    assign eu_re = err_re[par_s1];
    assign eu_im = err_im[par_s1];
    logic signed [3:0]  d_re, d_im;        // decision or training symbol
    logic               d_we;
    logic signed [32:0] fa_re, fa_im, fb_re, fb_im, fd_re, fd_im;
    logic [47:0]        get_a, get_b, get_d;
    logic [2:0]         set_we;            // lanes a (even k), b (odd k), d (feedback)
    logic [2:0]         set_tap;
    always_comb begin
        set_we = '0; set_tap = init_cnt[2:0];
        if (init_run) set_we = '1;
        else if (tap_go && tap_we) begin
            set_tap = tap_addr[4] ? tap_addr[2:0] : tap_addr[3:1];
            set_we  = tap_addr[4] ? {~tap_addr[3], 2'b00} : {1'b0, tap_addr[0], ~tap_addr[0]};
        end
    end
    wire        at_start = init_run && init_cnt[2:0] == start[3:1];
    wire [47:0] one      = {24'h400000, 24'h000000};
    wire [2:0]  ffe_tap  = quiet ? tap_addr[3:1] : ~ph;
    lms_lane #(.XW(14), .XF(13)) u_a (.clk(clk),
        .x_we(accept || init_run), .x_waddr(init_run ? init_cnt : n + 4'd1),
        .x_re(init_run ? 14'sd0 : in_x1_re), .x_im(init_run ? 14'sd0 : in_x1_im),
        .tap(ffe_tap), .x_fir(ffe_fir), .x_upd(ffe_fir - 4'd2), .e_re(eu_re), .e_im(eu_im),
        .f_re(fa_re), .f_im(fa_im), .mu(mu_ffe), .upd_we(upd_s[6]), .upd_tap(tap_s[6]),
        .set_we(set_we[0]), .set_tap(set_tap), .set_data(init_run ? (at_start && !start[0] ? one : 48'd0) : tap_wdata),
        .get_data(get_a));
    lms_lane #(.XW(14), .XF(13)) u_b (.clk(clk),
        .x_we(accept || init_run), .x_waddr(init_run ? init_cnt : n + 4'd1),
        .x_re(init_run ? 14'sd0 : in_x0_re), .x_im(init_run ? 14'sd0 : in_x0_im),
        .tap(ffe_tap), .x_fir(ffe_fir), .x_upd(ffe_fir - 4'd2), .e_re(eu_re), .e_im(eu_im),
        .f_re(fb_re), .f_im(fb_im), .mu(mu_ffe), .upd_we(upd_s[6]), .upd_tap(tap_s[6]),
        .set_we(set_we[1]), .set_tap(set_tap), .set_data(init_run ? (at_start && start[0] ? one : 48'd0) : tap_wdata),
        .get_data(get_b));
    lms_lane #(.XW(4), .XF(3)) u_d (.clk(clk),
        .x_we(d_we || init_run), .x_waddr(init_run ? init_cnt : m1_n),
        .x_re(init_run ? 4'sd0 : d_re), .x_im(init_run ? 4'sd0 : d_im),
        .tap(tap_s0), .x_fir(dfe_fir), .x_upd(dfe_fir - 4'd2), .e_re(eu_re), .e_im(eu_im),
        .f_re(fd_re), .f_im(fd_im), .mu(mu_dfe), .upd_we(upd_s[6]), .upd_tap(tap_s[6]),
        .set_we(set_we[2]), .set_tap(set_tap), .set_data(init_run ? 48'd0 : tap_wdata),
        .get_data(get_d));

    // tap read
    logic       rd_s1;
    logic [4:0] rd_addr;
    always_ff @(posedge clk) begin
        rd_s1      <= tap_go && !tap_we && !rst;
        rd_addr    <= tap_addr;
        tap_rvalid <= rd_s1 && !rst;
        tap_rdata  <= !rd_addr[4] ? (rd_addr[0] ? get_b : get_a) : !rd_addr[3] ? get_d : 48'd0;
    end

    // ------------------------------------------------------------------ filter output
    // s4 sum of the lanes, s5 accumulator, then y, decision and error
    logic signed [34:0] t_re, t_im;
    logic signed [37:0] acc_re, acc_im;
    logic signed [15:0] y_re, y_im;
    logic               fst_s4, y_v;
    logic [4:1]         fst;
    logic [12:1]        lst;
    always_ff @(posedge clk) begin
        fst <= {fst[3:1], run && ph == 3'd0};
        lst <= {lst[11:1], run && ph == 3'd7};
        t_re <= fa_re + fb_re + fd_re;
        t_im <= fa_im + fb_im + fd_im;
        acc_re <= t_re + (fst_s4 ? 38'sd32768 : acc_re);        // starts from the rounding constant
        acc_im <= t_im + (fst_s4 ? 38'sd32768 : acc_im);
        if (lst[5]) begin
            y_re <= sat16(22'(acc_re >>> 16)); y_im <= sat16(22'(acc_im >>> 16));
        end
        if (rst) lst <= '0;
    end
    assign fst_s4 = fst[4];
    assign y_v    = lst[6];
    function automatic logic signed [15:0] sat16(input logic signed [21:0] v);
        sat16 = (v[21:15] == '0 || v[21:15] == '1) ? v[15:0] : {v[21], {15{~v[21]}}};
    endfunction

    logic [2:0]         s_re, s_im;        // sliced
    logic               o_v;
    logic [5:0]         o_sym;
    logic signed [15:0] o_y_re, o_y_im;
    assign s_re = slice(qam, y_re);
    assign s_im = slice(qam, y_im);
    always_ff @(posedge clk) begin
        d_we <= y_v && !rst;
        if (y_v) begin
            d_re  <= level(qam, m1_mode == 2'd2 ? ungray(qam, m1_ref[5:3]) : s_re);
            d_im  <= level(qam, m1_mode == 2'd2 ? ungray(qam, m1_ref[2:0]) : s_im);
            o_sym <= {s_re ^ (s_re >> 1), s_im ^ (s_im >> 1)};
            o_y_re <= y_re; o_y_im <= y_im;
        end
    end
    // d is a multiple of 1/8 below 1 and y lies in [-4, 4), so only 17 bits are needed before saturation
    wire signed [16:0] er = (17'(d_re) <<< 10) - 17'(o_y_re);
    wire signed [16:0] ei = (17'(d_im) <<< 10) - 17'(o_y_im);
    wire signed [15:0] er_s = er[16] == er[15] ? er[15:0] : {er[16], {15{~er[16]}}};
    wire signed [15:0] ei_s = ei[16] == ei[15] ? ei[15:0] : {ei[16], {15{~ei[16]}}};
    wire               learn = m1_mode == 2'd1 || m1_mode == 2'd2;
    always_ff @(posedge clk) begin
        if (init_run) begin
            err_re <= '0; err_im <= '0;
        end else if (d_we) begin
            err_re[m1_n[0]] <= learn ? er_s : '0;
            err_im[m1_n[0]] <= learn ? ei_s : '0;
        end
        out_valid <= d_we && !rst;
        if (d_we) begin
            out_sym <= o_sym; out_y_re <= o_y_re; out_y_im <= o_y_im; out_e_re <= er_s; out_e_im <= ei_s;
        end
    end
endmodule
