// Multi-query Smith-Waterman local alignment (Gotoh affine gaps) for DNA, systolic arrays.
//
// ARRAYS linear arrays of QLEN processing elements. Each array holds its own query (one
// 2-bit base per PE, loaded through a shift chain); a database stream of bases is broadcast
// to all arrays and flows through the PEs one per cycle (anti-diagonal wavefront). For each
// database sequence (first/last flags) every array reports its best local alignment score.
//
//   H(i,j) = max(0, E(i,j), F(i,j), H(i-1,j-1) + s(q_i, d_j))
//   E(i,j) = max(H(i,j-1) - GO, E(i,j-1) - GE)      (gap along the database)
//   F(i,j) = max(H(i-1,j) - GO, F(i-1,j) - GE)      (gap along the query)
// E and F are clamped at 0, which leaves H unchanged. Scoring is runtime-configurable
// (match bonus, mismatch penalty, gap open, gap extend). Bubbles in the stream are allowed.
module sw_align #(
    parameter int ARRAYS = 8,
    parameter int QLEN   = 512,
    parameter int SW     = 16
) (
    input  logic                      clk,
    input  logic                      rst,
    // scoring config: {match, mismatch, gap_open, gap_extend}, 8 bits each (unsigned)
    input  logic                      cfg_we,
    input  logic [31:0]               cfg_data,
    // query load: shifts one base into array q_sel (load the query last base first)
    input  logic                      q_we,
    input  logic [$clog2(ARRAYS)-1:0] q_sel,
    input  logic [1:0]                q_base,
    // database stream
    input  logic                      db_valid,
    input  logic [1:0]                db_base,
    input  logic                      db_first,
    input  logic                      db_last,
    // results: one score per array for each database sequence
    output logic                      res_valid,
    output logic [ARRAYS-1:0][SW-1:0] res_score
);
    localparam int AW = $clog2(ARRAYS);

    logic [7:0] c_ma, c_mi, c_go, c_ge;
    always_ff @(posedge clk) begin
        if (rst) begin
            c_ma <= 8'd2; c_mi <= 8'd3; c_go <= 8'd5; c_ge <= 8'd2;
        end else if (cfg_we) begin
            {c_ma, c_mi, c_go, c_ge} <= cfg_data;
        end
    end

    // input register for the broadcast stream
    logic       s_v, s_f, s_l;
    logic [1:0] s_d;
    always_ff @(posedge clk) begin
        s_v <= !rst && db_valid; s_d <= db_base; s_f <= db_first; s_l <= db_last;
    end

    logic [ARRAYS-1:0]         a_res_v;
    for (genvar a = 0; a < ARRAYS; a++) begin : g_arr
        // chains between PEs (index i = input of PE i, QLEN = array output)
        logic [QLEN:0]         c_v, c_f, c_l;
        logic [QLEN:0][1:0]    c_d;
        logic [QLEN:0][SW-1:0] c_h, c_fg, c_m;
        logic [QLEN:0][1:0]    c_q;

        assign c_v[0] = s_v; assign c_f[0] = s_f; assign c_l[0] = s_l; assign c_d[0] = s_d;
        assign c_h[0] = '0;  assign c_fg[0] = '0; assign c_m[0] = '0;
        assign c_q[0] = q_base;
        wire qwe = q_we && q_sel == AW'(a);

        for (genvar i = 0; i < QLEN; i++) begin : g_pe
            sw_pe #(.SW(SW)) u_pe (
                .clk(clk), .rst(rst),
                .ma(c_ma), .mi(c_mi), .go(c_go), .ge(c_ge),
                .q_we(qwe), .q_in(c_q[i]), .q_out(c_q[i+1]),
                .v_in(c_v[i]), .f_in(c_f[i]), .l_in(c_l[i]), .d_in(c_d[i]),
                .h_in(c_h[i]), .fg_in(c_fg[i]), .m_in(c_m[i]),
                .v_out(c_v[i+1]), .f_out(c_f[i+1]), .l_out(c_l[i+1]), .d_out(c_d[i+1]),
                .h_out(c_h[i+1]), .fg_out(c_fg[i+1]), .m_out(c_m[i+1]));
        end

        // column-max accumulator at the array output
        logic [SW-1:0] acc;
        wire  [SW-1:0] col = c_m[QLEN];
        wire  [SW-1:0] nacc = (c_f[QLEN] || col > acc) ? col : acc;
        always_ff @(posedge clk) begin
            a_res_v[a] <= 1'b0;
            if (rst) acc <= '0;
            else if (c_v[QLEN]) begin
                acc <= nacc;
                if (c_l[QLEN]) begin res_score[a] <= nacc; a_res_v[a] <= 1'b1; end
            end
        end
    end
    assign res_valid = a_res_v[0];   // all arrays run in lock-step
endmodule

module sw_pe #(
    parameter int SW = 16
) (
    input  logic          clk,
    input  logic          rst,
    input  logic [7:0]    ma, mi, go, ge,
    input  logic          q_we,
    input  logic [1:0]    q_in,
    output logic [1:0]    q_out,
    input  logic          v_in, f_in, l_in,
    input  logic [1:0]    d_in,
    input  logic [SW-1:0] h_in, fg_in, m_in,
    output logic          v_out, f_out, l_out,
    output logic [1:0]    d_out,
    output logic [SW-1:0] h_out, fg_out, m_out
);
    logic [1:0]    q;
    logic [SW-1:0] h_r, e_r, diag_r;
    assign q_out = q;

    // a - b clamped at 0
    function automatic logic [SW-1:0] subc(input logic [SW-1:0] a, input logic [7:0] b);
        subc = (a > SW'(b)) ? a - SW'(b) : '0;
    endfunction
    function automatic logic [SW-1:0] max2(input logic [SW-1:0] a, input logic [SW-1:0] b);
        max2 = (a > b) ? a : b;
    endfunction

    wire [SW-1:0] hl   = f_in ? '0 : h_r;
    wire [SW-1:0] el   = f_in ? '0 : e_r;
    wire [SW-1:0] dg   = f_in ? '0 : diag_r;
    wire [SW-1:0] e    = max2(subc(hl, go), subc(el, ge));
    wire [SW-1:0] f    = max2(subc(h_in, go), subc(fg_in, ge));
    wire [SW-1:0] hd   = (q == d_in) ? dg + SW'(ma) : subc(dg, mi);
    wire [SW-1:0] h    = max2(max2(hd, e), f);

    always_ff @(posedge clk) begin
        if (q_we) q <= q_in;
        if (rst) begin
            v_out <= 1'b0;
        end else begin
            v_out <= v_in;
            if (v_in) begin
                h_r <= h; e_r <= e; diag_r <= h_in;
                f_out <= f_in; l_out <= l_in; d_out <= d_in;
                h_out <= h; fg_out <= f; m_out <= max2(m_in, h);
            end
        end
    end
endmodule
