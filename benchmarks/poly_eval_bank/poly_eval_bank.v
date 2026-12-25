// Parallel Horner-scheme polynomial evaluation bank (multi-channel sensor
// linearization / piecewise Chebyshev calibration).
//
// Each of N_CH channels independently evaluates a degree-DEG polynomial in
// signed Q1.11 fixed-point (W=12, range [-1.0, +0.9995117]) using Horner's
// method with round-to-nearest-even (convergent) rounding and saturation at
// every step:
//   P_i(x) = (((...((c_DEG * x + c_{DEG-1}) * x + ...) * x) + c_1) * x) + c_0
//
// Pipeline timing (3 cycles from in_valid to out_valid):
//   Cycle T   : present in_valid, x_in
//   Cycle T+1 : x_s0, v_s0 registered and broadcast to all N_CH channels
//   Cycle T+2 : y_reg[ch], sat_reg[ch] updated (when v_s0=1), v_s1 registered;
//               present rd_ch to select readout channel for Cycle T+3
//   Cycle T+3 : out_valid, y_out (for rd_ch), max_y, sat_any registered.
//               When in_valid=0, y_reg holds the most recent evaluation so the
//               host may sweep rd_ch across channels with 1-cycle latency.

module poly_horner_step #(
    parameter W = 12
) (
    input  wire signed [W-1:0] acc_in,
    input  wire signed [W-1:0] x_in,
    input  wire signed [W-1:0] coef_in,
    output wire signed [W-1:0] acc_out,
    output wire                sat_out
);
    localparam FRAC = W - 1;
    localparam signed [W-1:0] MAX_VAL = {1'b0, {(W-1){1'b1}}};
    localparam signed [W-1:0] MIN_VAL = {1'b1, {(W-1){1'b0}}};

    // Signed W x W -> 2W exact product (Q1.11 * Q1.11 = Q2.22)
    wire signed [2*W-1:0] prod = acc_in * x_in;

    // Upper scaled product and sign-extended coefficient in W+2 signed bits
    wire signed [W+1:0] prod_hi_ext = {prod[2*W-1], prod[2*W-1:FRAC]};
    wire signed [W+1:0] coef_ext    = {{2{coef_in[W-1]}}, coef_in};

    // Convergent rounding (round-to-nearest, ties-to-even)
    wire guard    = prod[FRAC-1];
    wire sticky   = |prod[FRAC-2:0];
    wire lsb      = prod[FRAC] ^ coef_in[0];
    wire round_up = guard & (sticky | lsb);

    wire signed [W+1:0] round_ext = {{(W+1){1'b0}}, round_up};
    wire signed [W+1:0] rounded   = prod_hi_ext + coef_ext + round_ext;

    // Saturation detection for W+2 -> W signed narrowing
    wire ovf_pos = (~rounded[W+1]) & (rounded[W] | rounded[W-1]);
    wire ovf_neg =   rounded[W+1]  & (~rounded[W] | ~rounded[W-1]);

    assign sat_out = ovf_pos | ovf_neg;
    assign acc_out = ovf_pos ? MAX_VAL : (ovf_neg ? MIN_VAL : rounded[W-1:0]);
endmodule


module poly_eval_bank #(
    parameter N_CH = 256,
    parameter DEG  = 8,
    parameter W    = 12
) (
    input  wire                clk,
    input  wire                rst,
    input  wire                coef_we,
    input  wire        [7:0]   coef_ch,
    input  wire        [3:0]   coef_deg,
    input  wire signed [W-1:0] coef_data,
    input  wire                in_valid,
    input  wire signed [W-1:0] x_in,
    input  wire        [7:0]   rd_ch,
    output reg                 out_valid,
    output reg  signed [W-1:0] y_out,
    output reg                 sat_any,
    output reg  signed [W-1:0] max_y
);
    // Stage 0: register input once and broadcast to all N_CH channels
    reg signed [W-1:0] x_s0;
    reg                v_s0;
    reg                v_s1;

    always @(posedge clk) begin
        if (rst) begin
            x_s0 <= {W{1'b0}};
            v_s0 <= 1'b0;
            v_s1 <= 1'b0;
        end else begin
            v_s0 <= in_valid;
            if (in_valid)
                x_s0 <= x_in;
            v_s1 <= v_s0;
        end
    end

    // Heap-indexed balanced binary reduction trees (valid for any N_CH >= 1)
    wire signed [W-1:0] max_tree [1:2*N_CH-1];
    wire                sat_tree [1:2*N_CH-1];
    wire        [W-1:0] rd_tree  [1:2*N_CH-1];

    genvar gi, gk, gs;
    generate
        for (gi = 0; gi < N_CH; gi = gi + 1) begin : gen_ch
            localparam [7:0] CH_ID = gi;

            wire signed [W-1:0] coef [0:DEG];

            for (gk = 0; gk <= DEG; gk = gk + 1) begin : gen_coef
                localparam [3:0] DEG_ID = gk;
                reg signed [W-1:0] c_reg;

                always @(posedge clk) begin
                    if (rst)
                        c_reg <= {W{1'b0}};
                    else if (coef_we && (coef_ch == CH_ID) && (coef_deg == DEG_ID))
                        c_reg <= coef_data;
                end

                assign coef[gk] = c_reg;
            end

            // Stage 1: DEG-step Horner evaluation chain
            wire signed [W-1:0] step_acc [0:DEG];
            wire                step_sat [0:DEG];

            assign step_acc[0] = coef[DEG];
            assign step_sat[0] = 1'b0;

            for (gs = 0; gs < DEG; gs = gs + 1) begin : gen_step
                wire s_sat;

                poly_horner_step #(
                    .W(W)
                ) u_step (
                    .acc_in  (step_acc[gs]),
                    .x_in    (x_s0),
                    .coef_in (coef[DEG - 1 - gs]),
                    .acc_out (step_acc[gs + 1]),
                    .sat_out (s_sat)
                );

                assign step_sat[gs + 1] = step_sat[gs] | s_sat;
            end

            reg signed [W-1:0] y_reg;
            reg                sat_reg;

            always @(posedge clk) begin
                if (rst) begin
                    y_reg   <= {W{1'b0}};
                    sat_reg <= 1'b0;
                end else if (v_s0) begin
                    y_reg   <= step_acc[DEG];
                    sat_reg <= step_sat[DEG];
                end
            end

            assign max_tree[N_CH + gi] = y_reg;
            assign sat_tree[N_CH + gi] = sat_reg;
            assign rd_tree[N_CH + gi]  = (rd_ch == CH_ID) ? y_reg : {W{1'b0}};
        end

        // Stage 2: balanced binary reduction trees for max_y, sat_any, and rd_ch mux
        for (gi = 1; gi < N_CH; gi = gi + 1) begin : gen_tree
            assign max_tree[gi] = (max_tree[2*gi] >= max_tree[2*gi + 1]) ?
                                  max_tree[2*gi] : max_tree[2*gi + 1];
            assign sat_tree[gi] = sat_tree[2*gi] | sat_tree[2*gi + 1];
            assign rd_tree[gi]  = rd_tree[2*gi]  | rd_tree[2*gi + 1];
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
            y_out     <= {W{1'b0}};
            sat_any   <= 1'b0;
            max_y     <= {W{1'b0}};
        end else begin
            out_valid <= v_s1;
            y_out     <= rd_tree[1];
            sat_any   <= sat_tree[1];
            max_y     <= max_tree[1];
        end
    end
endmodule
