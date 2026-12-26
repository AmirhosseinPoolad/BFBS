// kalman_nav: Kalman filter that fuses accelerometer samples with position and velocity fixes, for three independent axes.
//
// Each axis has the state position p, velocity v and accelerometer bias b, and a full symmetric 3 x 3 covariance P.
//   Prediction with an acceleration a over the time step d, with h = d^2 / 2:
//     p += d v + h (a - b)    v += d (a - b)    P = F P F^T + diag(qp, qv, qb)    F = [1 d -h; 0 1 -d; 0 0 1]
//   Update with a position (k = 0) or velocity (k = 1) z of variance R:
//     y = z - x[k]    S = P[k][k] + R    K = P[.][k] / S    x += K y    P -= K P[k][.]
//   The accelerations must be in navigation axes with gravity removed. Attitude is not estimated, and the axes share no covariance.
//
// Input port (in_valid, in_ready): one command per word, in order. in_axis 0..2 names the axis; ops 3 to 7 ignore it. Other ops, and
//   axis 3 where an axis is needed, are taken and have no effect. A word offered while rst is high is lost.
//     op 0  predict          in_data[34:0]  acceleration, m/s^2, 27 fraction bits
//     op 1  position fix     in_data[47:0]  position, m, 27 fraction bits; in_var = R in the format of p00
//     op 2  velocity fix     in_data[34:0]  velocity, m/s, 24 fraction bits; in_var = R in the format of p11
//     op 3  time step d      in_data[25:0]  s, 28 fraction bits (below 0.25 s)
//     op 4, 5, 6  qp, qv, qb in_data[23:0]  in the formats of p00, p11, p22, added at every prediction, all axes
//     op 7  gate g           in_data[11:0]  4 fraction bits; a fix with y^2 > g S is rejected; 0 accepts all
//     op 8, 9, 10  set p, v or b of the axis to in_data and its variance to in_var; its two covariances become 0
//   in_var = 0 counts as one unit of the last place in ops 1 and 2.
// Output port (out_valid, out_ready): 9 words after every op 0, 1 or 2, out_word 0..8 = p, v, b, p00, p01, p02, p11, p12, p22, sign extended.
//   out_flags holds for all nine:
//     bit 0  fix rejected by the gate, nothing changed
//     bit 1  fix dropped because an element of K does not fit its format, nothing changed
//     bit 2  the predicted covariance does not fit its format; it was left as it was, the state was predicted
//
// Formats, two's complement, fraction bits in brackets: p 48 bits (27); v 35 (24); b 35 (34); p00 35 (20), p01 (22), p02 (27), p11 (24),
//   p12 (29), p22 (34). The limits 2^14 m^2, 2^10 (m/s)^2 and 1 (m/s^2)^2 of the variances make those of the covariances follow.
//   y has 35 bits (20 for a position, 24 for a velocity) and is limited at its ends, as are p, v, b and a - b.
//   K has 27 bits (position: 25, 18, 21; velocity: 20, 25, 19) and is truncated toward zero. Products are rounded to nearest, halves up;
//   a - b and y drop the bits behind their last place, and one of the two factors of y^2 its last 8 bits. Variances that rounding takes below 0 become 0.
// Rate: with the output never blocked a prediction takes 23 clocks from one in_ready to the next, a fix 80, op 3 7, other ops 2.
// Reset (rst): synchronous, active high, one clock is enough; clears the state, the covariances and all settings.
//
// Six multipliers of 36 x 27 bits, each made of two for DSP blocks, do all products; three serial dividers find K.

// ------------------------------------------------------------------------- product, rounded shift by one of several fixed amounts
// raw comes 3 clocks after a, b and r 4 clocks after a, b and sel
module kn_mul #(
    parameter int S0 = 30, S1 = S0, S2 = S0, S3 = S0, S4 = S0, S5 = S0
) (
    input  logic               clk,
    input  logic signed [35:0] a,
    input  logic signed [26:0] b,
    input  logic [2:0]         sel,
    output logic signed [62:0] raw,
    output logic signed [55:0] r
);
    logic signed [35:0] a_q;
    logic signed [26:0] b_q;
    logic signed [45:0] hi;
    logic signed [44:0] lo;
    logic [2:0][2:0]    sel_q;
    function automatic logic signed [55:0] scale(input logic signed [62:0] x, input int s);
        scale = 56'((x + (63'sd1 <<< (s - 1))) >>> s);
    endfunction
    always_ff @(posedge clk) begin
        a_q   <= a;
        b_q   <= b;
        hi    <= $signed(a_q[35:17]) * b_q;
        lo    <= $signed({1'b0, a_q[16:0]}) * b_q;
        raw   <= (63'(hi) <<< 17) + 63'(lo);
        sel_q <= {sel_q[1:0], sel};
        case (sel_q[2])
            3'd0:    r <= scale(raw, S0);
            3'd1:    r <= scale(raw, S1);
            3'd2:    r <= scale(raw, S2);
            3'd3:    r <= scale(raw, S3);
            3'd4:    r <= scale(raw, S4);
            default: r <= scale(raw, S5);
        endcase
    end
endmodule


// ------------------------------------------------------------------------- unsigned division, one quotient bit per clock
// q is ready 59 clocks after the clock with load
module kn_div (
    input  logic        clk,
    input  logic        load,
    input  logic [58:0] num,
    input  logic [34:0] den,                            // not 0, held during the division
    output logic [58:0] q
);
    logic [34:0] rem;
    logic [35:0] top;
    logic [36:0] diff;
    assign top  = {rem, q[58]};
    assign diff = {1'b0, top} - {2'b00, den};
    always_ff @(posedge clk) begin
        if (load) begin
            rem <= '0;
            q   <= num;
        end else begin
            rem <= diff[36] ? top[34:0] : diff[34:0];
            q   <= {q[57:0], !diff[36]};
        end
    end
endmodule


// ------------------------------------------------------------------------- top
module kalman_nav (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [3:0]  in_op,
    input  logic [1:0]  in_axis,
    input  logic [47:0] in_data,
    input  logic [33:0] in_var,
    output logic        out_valid,
    input  logic        out_ready,
    output logic [1:0]  out_axis,
    output logic [3:0]  out_word,
    output logic [47:0] out_data,
    output logic [2:0]  out_flags
);
    typedef struct packed {
        logic signed [35:0] p00, p01, p02, p11, p12, p22;
    } wide_cov_t;                                       // one bit more, to see what does not fit
    typedef struct packed {
        logic signed [47:0] p;
        logic signed [34:0] v, b, p00, p01, p02, p11, p12, p22;
    } axis_t;
    typedef enum logic [2:0] {IDLE, LOAD, SET, PREDICT, FIX, STORE, SEND} state_t;

    function automatic logic signed [34:0] limit35(input logic signed [55:0] x);
        if (x[55:34] == '0 || x[55:34] == '1) limit35 = x[34:0];
        else                                  limit35 = {x[55], {34{!x[55]}}};
    endfunction
    function automatic logic signed [47:0] limit48(input logic signed [55:0] x);
        if (x[55:47] == '0 || x[55:47] == '1) limit48 = x[47:0];
        else                                  limit48 = {x[55], {47{!x[55]}}};
    endfunction
    function automatic logic signed [55:0] wide(input logic [34:0] x);
        wide = {{21{x[34]}}, x};
    endfunction
    function automatic logic signed [35:0] ext(input logic [34:0] x);
        ext = {x[34], x};
    endfunction

    // ------------------------------------------------------------ settings and the state of the three axes
    logic [25:0]        dt, hh;                         // d (28 fraction bits) and d^2 / 2 (31)
    logic [23:0]        qp, qv, qb;
    logic [11:0]        gate;
    logic [2:0][$bits(axis_t)-1:0] axes;

    // ------------------------------------------------------------ the command and the axis in work
    state_t             state;
    logic [6:0]         t;                              // clocks in the state; word number in SEND
    logic [3:0]         op;
    logic [1:0]         ax;
    logic [47:0]        data;
    logic [33:0]        var_in;
    axis_t              x;                              // the state of the axis
    logic [2:0]         flags;
    logic               vel;                            // the fix is a velocity
    assign vel      = (op == 4'd2);
    assign in_ready = (state == IDLE);

    // ------------------------------------------------------------ products
    logic signed [35:0] ma [0:5];
    logic signed [26:0] mb [0:5];
    logic [2:0]         ms [0:5];
    logic signed [62:0] raw [0:5];
    logic signed [55:0] r [0:5];
    kn_mul #(.S0(30), .S1(25), .S2(22), .S3(18), .S4(17))          u_m0 (.clk(clk), .a(ma[0]), .b(mb[0]), .sel(ms[0]), .raw(raw[0]), .r(r[0]));
    kn_mul #(.S0(38), .S1(31), .S2(25), .S3(22), .S4(14))          u_m1 (.clk(clk), .a(ma[1]), .b(mb[1]), .sel(ms[1]), .raw(raw[1]), .r(r[1]));
    kn_mul #(.S0(30), .S1(33), .S2(25), .S3(22), .S4(7), .S5(9))   u_m2 (.clk(clk), .a(ma[2]), .b(mb[2]), .sel(ms[2]), .raw(raw[2]), .r(r[2]));
    kn_mul #(.S0(38), .S1(33), .S2(16), .S3(25))                   u_m3 (.clk(clk), .a(ma[3]), .b(mb[3]), .sel(ms[3]), .raw(raw[3]), .r(r[3]));
    kn_mul #(.S0(30), .S1(31), .S2(16), .S3(25))                   u_m4 (.clk(clk), .a(ma[4]), .b(mb[4]), .sel(ms[4]), .raw(raw[4]), .r(r[4]));
    kn_mul #(.S0(38), .S1(14), .S2(26))                            u_m5 (.clk(clk), .a(ma[5]), .b(mb[5]), .sel(ms[5]), .raw(raw[5]), .r(r[5]));

    logic signed [34:0]      acc;                       // a - b, 27 fraction bits
    logic signed [35:0]      m00, m01, m02, m11, m12;   // F P
    wide_cov_t               n;                         // the new covariance
    logic signed [55:0]      np, nv, nb;                // the new state
    logic signed [34:0]      y;
    logic [34:0]             s;
    logic [2:0][34:0]        ph;                        // P[k][.]
    logic [2:0][26:0]        gain;
    logic signed [26:0]      d, h;
    logic                    beyond;
    assign d = {1'b0, dt};
    assign h = {1'b0, hh};

    // clocks in which products start; their results are in r 4 clocks later
    localparam int A = 0, B = 1, D = 6;                 // prediction: F P, the state and the rest of F P, (F P) F^T
    localparam int G = 1, U = 62, X = 63;               // fix: gate, covariance, state
    always_comb begin
        for (int i = 0; i < 6; i++) begin
            ma[i] = '0;
            mb[i] = d;
            ms[i] = 3'd0;
        end
        if (state == SET) begin
            ma[5] = {10'd0, dt};
            ms[5] = 3'd2;
        end else if (state == PREDICT) begin
            if (t == 7'(A)) begin
                {ma[0], ma[1], ma[2], ma[3], ma[4], ma[5]} = {ext(x.p01), ext(x.p02), ext(x.p11), ext(x.p12), ext(x.p12), ext(x.p22)};
                {mb[1], mb[3], mb[5]} = {3{h}};
            end else if (t == 7'(B)) begin
                {ma[0], ma[1], ma[2], ma[3], ma[4]} = {ext(x.v), ext(acc), ext(x.p12), ext(x.p22), ext(acc)};
                mb[1] = h;
                for (int i = 0; i < 5; i++) ms[i] = 3'd1;
            end else begin
                {ma[0], ma[1], ma[2], ma[3]} = {m01, m02, m02, m12};
                mb[1] = h;
                ms[2] = 3'd1;
                ms[3] = 3'd1;
            end
        end else begin
            if (t == 7'(G)) begin
                ma[0] = ext(y);
                mb[0] = y[34:8];
                ma[1] = {1'b0, s};
                mb[1] = {15'd0, gate};
            end else if (t == 7'(U)) begin
                {ma[0], ma[1], ma[2]} = {ext(ph[0]), ext(ph[1]), ext(ph[2])};
                {ma[3], ma[4], ma[5]} = {ext(ph[1]), ext(ph[2]), ext(ph[2])};
                {mb[0], mb[1], mb[2]} = {3{gain[0]}};
                {mb[3], mb[4], mb[5]} = {gain[1], gain[1], gain[2]};
                ms[0] = vel ? 3'd2 : 3'd1;
                ms[1] = vel ? 3'd3 : 3'd2;
                ms[2] = vel ? 3'd3 : 3'd2;
                ms[3] = vel ? 3'd3 : 3'd2;
                ms[4] = vel ? 3'd3 : 3'd2;
                ms[5] = 3'd1;
            end else begin
                {ma[0], ma[1], ma[2]} = {3{ext(y)}};
                {mb[0], mb[1], mb[2]} = {gain[0], gain[1], gain[2]};
                ms[0] = vel ? 3'd4 : 3'd3;
                ms[1] = vel ? 3'd2 : 3'd4;
                ms[2] = vel ? 3'd5 : 3'd4;
            end
        end
    end

    // ------------------------------------------------------------ gain: |P[k][i]| * 2^shift / S
    logic [2:0][58:0] num, quo;
    logic [2:0][34:0] mag;                              // up to 2^34, the magnitude of the least covariance
    logic [2:0][26:0] ratio;
    logic [2:0]       excess;                           // quotient above 26 bits
    always_comb begin
        num[0] = vel ? {2'd0, mag[0], 22'd0} : {mag[0][33:0], 25'd0};
        num[1] = vel ? {mag[1][33:0], 25'd0} : {8'd0, mag[1], 16'd0};
        num[2] = {10'd0, mag[2], 14'd0};
    end
    for (genvar i = 0; i < 3; i++) begin : g_div
        assign mag[i]   = ph[i][34] ? 35'(-ph[i]) : ph[i];
        assign excess[i] = (quo[i][58:26] != '0);
        assign ratio[i] = ph[i][34] ? 27'(-{1'b0, quo[i][25:0]}) : {1'b0, quo[i][25:0]};
        kn_div u_div (.clk(clk), .load(state == FIX && t == 7'(G)), .num(num[i]), .den(s), .q(quo[i]));
    end

    // ------------------------------------------------------------ sequence
    axis_t preset, next;
    always_comb begin                                   // the axis after op 8, 9 or 10
        preset = axes[ax];
        case (op)
            4'd8: begin
                preset.p     = data;
                preset.p00 = {1'b0, var_in};
                preset.p01 = '0;
                preset.p02 = '0;
            end
            4'd9: begin
                preset.v     = data[34:0];
                preset.p11 = {1'b0, var_in};
                preset.p01 = '0;
                preset.p12 = '0;
            end
            default: begin
                preset.b     = data[34:0];
                preset.p22 = {1'b0, var_in};
                preset.p02 = '0;
                preset.p12 = '0;
            end
        endcase
    end
    function automatic logic over(input logic [35:0] w);        // needs more than 35 bits
        over = w[35] ^ w[34];
    endfunction
    function automatic logic [34:0] variance(input logic [35:0] w);
        variance = w[35] ? 35'd0 : w[34:0];
    endfunction
    // the limits of the variances keep the covariances in range but for a rounding error; they are looked at all the same
    always_comb begin                                   // the axis after a prediction or a fix
        beyond = over(n.p00) || over(n.p01) || over(n.p02) || over(n.p11) || over(n.p12) || over(n.p22);
        next.p = limit48(np);
        next.v = limit35(nv);
        next.b = limit35(nb);
        if (beyond) {next.p00, next.p01, next.p02, next.p11, next.p12, next.p22} = {x.p00, x.p01, x.p02, x.p11, x.p12, x.p22};
        else begin
            next.p00 = variance(n.p00);
            next.p01 = n.p01[34:0];
            next.p02 = n.p02[34:0];
            next.p11 = variance(n.p11);
            next.p12 = n.p12[34:0];
            next.p22 = variance(n.p22);
        end
    end
    always_ff @(posedge clk) begin
        t <= t + 1'b1;
        case (state)
            IDLE: begin
                t      <= '0;
                op     <= in_op;
                ax     <= in_axis;
                data   <= in_data;
                var_in <= in_var;
                flags  <= '0;
                if (in_valid) state <= LOAD;
            end
            LOAD: begin
                t     <= '0;
                x     <= axes[ax];
                state <= IDLE;
                case (op)
                    4'd0:       if (ax != 2'd3) state <= PREDICT;
                    4'd1, 4'd2: if (ax != 2'd3) state <= FIX;
                    4'd3: begin
                        dt    <= data[25:0];
                        state <= SET;
                    end
                    4'd4:       qp   <= data[23:0];
                    4'd5:       qv   <= data[23:0];
                    4'd6:       qb   <= data[23:0];
                    4'd7:       gate <= data[11:0];
                    4'd8, 4'd9, 4'd10: if (ax != 2'd3) axes[ax] <= preset;
                    default: ;
                endcase
            end
            SET: if (t == 7'd4) begin                   // d^2 / 2
                hh    <= r[5][25:0];
                state <= IDLE;
            end
            PREDICT: begin
                if (t == 7'd0) acc <= limit35(56'($signed(data[34:0])) - (wide(x.b) >>> 7));
                if (t == 7'(A + 4)) begin
                    m00 <= 36'(wide(x.p00) + r[0] - r[1]);
                    m01 <= 36'(wide(x.p01) + r[2] - r[3]);
                    m02 <= 36'(wide(x.p02) + r[4] - r[5]);
                end
                if (t == 7'(B + 4)) begin
                    m11 <= 36'(wide(x.p11) - r[2]);
                    m12 <= 36'(wide(x.p12) - r[3]);
                    np  <= 56'($signed(x.p)) + r[0] + r[1];
                    nv  <= wide(x.v) + r[4];
                    nb  <= wide(x.b);
                end
                if (t == 7'(D + 4)) begin
                    n.p00 <= 36'(56'(m00) + r[0] - r[1] + 56'(qp));
                    n.p01 <= 36'(56'(m01) - r[2]);
                    n.p02 <= m02;
                    n.p11 <= 36'(56'(m11) - r[3] + 56'(qv));
                    n.p12 <= m12;
                    n.p22 <= ext(x.p22) + 36'(qb);
                    state <= STORE;
                end
            end
            FIX: begin
                if (t == 7'd0) begin
                    y     <= vel ? limit35(56'($signed(data[34:0])) - wide(x.v)) : limit35((56'($signed(data)) - 56'($signed(x.p))) >>> 7);
                    s     <= {1'b0, vel ? x.p11[33:0] : x.p00[33:0]} + ((var_in == '0) ? 35'd1 : {1'b0, var_in});
                    ph    <= vel ? {x.p12, x.p11, x.p01} : {x.p02, x.p01, x.p00};
                end
                if (t == 7'(G + 3)) flags[0] <= (gate != '0) && (raw[0] > (vel ? raw[1] <<< 12 : raw[1] <<< 8));
                if (t == 7'(G + 60)) begin
                    gain     <= ratio;
                    flags[1] <= (excess != '0) && !flags[0];
                end
                if (t == 7'(U + 4)) begin
                    n.p00 <= 36'(wide(x.p00) - r[0]);
                    n.p01 <= 36'(wide(x.p01) - r[1]);
                    n.p02 <= 36'(wide(x.p02) - r[2]);
                    n.p11 <= 36'(wide(x.p11) - r[3]);
                    n.p12 <= 36'(wide(x.p12) - r[4]);
                    n.p22 <= 36'(wide(x.p22) - r[5]);
                end
                if (t == 7'(X + 4)) begin
                    np    <= 56'($signed(x.p)) + r[0];
                    nv    <= wide(x.v) + r[1];
                    nb    <= wide(x.b) + r[2];
                    state <= STORE;
                end
            end
            STORE: begin
                t <= '0;
                if (flags == '0) begin
                    x        <= next;
                    axes[ax] <= next;
                    flags[2] <= beyond;
                end
                state <= SEND;
            end
            default: begin                              // SEND
                t <= t;
                if (out_ready) begin
                    t <= t + 1'b1;
                    if (t == 7'd8) state <= IDLE;
                end
            end
        endcase
        if (rst) begin
            state <= IDLE;
            {dt, hh, qp, qv, qb, gate} <= '0;
            axes  <= '0;
        end
    end

    // ------------------------------------------------------------ output
    assign out_valid = (state == SEND);
    assign out_axis  = ax;
    assign out_word  = t[3:0];
    assign out_flags = flags;
    always_comb begin
        case (t[3:0])
            4'd0:    out_data = x.p;
            4'd1:    out_data = 48'(wide(x.v));
            4'd2:    out_data = 48'(wide(x.b));
            4'd3:    out_data = 48'(wide(x.p00));
            4'd4:    out_data = 48'(wide(x.p01));
            4'd5:    out_data = 48'(wide(x.p02));
            4'd6:    out_data = 48'(wide(x.p11));
            4'd7:    out_data = 48'(wide(x.p12));
            default: out_data = 48'(wide(x.p22));
        endcase
    end
endmodule
