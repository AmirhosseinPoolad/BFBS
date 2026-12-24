// Modal physical-modelling synthesizer: a vibrating body (bar, plate, bell, string) is a sum of
// decaying modes, each a two-pole resonator driven by the same excitation force:
//     y[n] = (b*x[n] + a1*y[n-1] - a2*y[n-2]) , a1 = 2 r cos(w), a2 = r^2
// All MODES resonators run in parallel, one audio sample per clock enable, so the engine renders
// a full body at rates up to the clock (many bodies by interleaving in time is left to the host).
// Mode coefficients are loaded through one long shift chain; outputs are mixed by an adder tree.
module modal_tree #(parameter N = 512, parameter W = 24, parameter OW = 33) (
    input  logic           clk,
    input  logic [N*W-1:0] d,
    output logic [OW-1:0]  q
);
    generate if (N == 1) begin : leaf
        assign q = d;
    end else begin : lvl
        logic [N/2*(W+1)-1:0] r;
        for (genvar i = 0; i < N/2; i++) begin : add
            always_ff @(posedge clk)
                r[i*(W+1) +: W+1] <= {d[2*i*W+W-1], d[2*i*W +: W]} + {d[(2*i+1)*W+W-1], d[(2*i+1)*W +: W]};
        end
        modal_tree #(.N(N/2), .W(W+1), .OW(OW)) next (.clk(clk), .d(r), .q(q));
    end endgenerate
endmodule

module modal_synth #(parameter MODES = 512, parameter W = 24, parameter CW = 18) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 coef_we,      // shift chain: b, a2, a1 of mode 0 first
    input  logic signed [CW-1:0] coef,         // Q2.16
    input  logic                 in_valid,
    input  logic signed [15:0]   force_in,
    output logic                 out_valid,
    output logic signed [W-1:0]  audio         // mix, saturated
);
    localparam int L  = $clog2(MODES);
    localparam int FR = CW - 2;
    localparam int MW = W + L;
    logic signed [15:0] x;
    logic               v;
    always_ff @(posedge clk) begin
        if (in_valid) x <= force_in;
        v <= in_valid & ~rst;
    end

    logic [(MODES+1)*CW-1:0] chain;
    logic [MODES*W-1:0]      ys;
    assign chain[MODES*CW +: CW] = coef;
    for (genvar m = 0; m < MODES; m++) begin : mode
        logic signed [CW-1:0] a1, a2, b;
        logic signed [W-1:0]  y1, y2;
        assign chain[m*CW +: CW] = b;
        always_ff @(posedge clk) if (coef_we) begin a1 <= chain[(m+1)*CW +: CW]; a2 <= a1; b <= a2; end
        wire signed [W+CW-1:0]  p1 = a1 * y1;
        wire signed [W+CW-1:0]  p2 = a2 * y2;
        wire signed [16+CW-1:0] p3 = b * x;
        wire signed [W+3:0] t1 = p1[W+CW-1:FR-2];           // two guard bits
        wire signed [W+3:0] t2 = p2[W+CW-1:FR-2];
        wire signed [W+3:0] d  = t1 - t2;
        wire signed [W+3:0] e  = $signed(p3[16+CW-1:FR-2]);
        wire signed [W+3:0] s  = d + e;
        always_ff @(posedge clk)
            if (rst) begin y1 <= '0; y2 <= '0; end
            else if (v) begin y1 <= s[W+1:2]; y2 <= y1; end
        assign ys[m*W +: W] = y1;
    end

    logic signed [MW-1:0] mix;
    modal_tree #(.N(MODES), .W(W), .OW(MW)) tree (.clk(clk), .d(ys), .q(mix));
    logic [L+1:0] vp;
    always_ff @(posedge clk) begin
        vp <= rst ? '0 : {vp[L:0], v};
        if (mix[MW-1:W-1] == '0 || mix[MW-1:W-1] == '1) audio <= mix[W-1:0];
        else audio <= mix[MW-1] ? {1'b1, {(W-1){1'b0}}} : {1'b0, {(W-1){1'b1}}};
    end
    assign out_valid = vp[L+1];
endmodule
