// Parameterized (default 32-tap) systolic FIR filter for 24-bit audio (DSP48-style systolic form).
//  y[n] = sat24( round( sum_k h[k] * x[n-k] >> SHIFT ) ), h in Q1.23, 54-bit accumulation.
//  Each tap: 2 input delay registers, 24x24 multiplier with output register, cascade adder.
//  Coefficients are written through coef_we/coef_addr/coef_data (tap index 0..TAPS-1).
//  in_valid acts as clock enable: one sample per valid cycle. For sample n, the output
//  appears on the valid cycle TAPS+3 samples later (y_valid marks updated outputs).
module fir_systolic #(
    parameter TAPS  = 32,
    parameter DW    = 24,
    parameter CW    = 24,
    parameter AW    = 54,
    parameter SHIFT = 23
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 coef_we,
    input  wire [5:0]           coef_addr,
    input  wire signed [CW-1:0] coef_data,
    input  wire                 in_valid,
    input  wire signed [DW-1:0] x_in,
    output reg                  y_valid,
    output reg  signed [DW-1:0] y_out
);
    reg signed [CW-1:0]   h  [0:TAPS-1];
    reg signed [DW-1:0]   a1 [0:TAPS-1];
    reg signed [DW-1:0]   a2 [0:TAPS-1];
    reg signed [DW+CW-1:0] m [0:TAPS-1];
    reg signed [AW-1:0]   p  [0:TAPS-1];

    genvar k;
    generate
        for (k = 0; k < TAPS; k = k + 1) begin : g_tap
            always @(posedge clk) begin
                if (coef_we && coef_addr == k) h[k] <= coef_data;
                if (rst) begin
                    a1[k] <= 0; a2[k] <= 0; m[k] <= 0; p[k] <= 0;
                end else if (in_valid) begin
                    a1[k] <= (k == 0) ? x_in : a2[(k == 0) ? 0 : k - 1];
                    a2[k] <= a1[k];
                    m[k]  <= h[k] * a2[k];
                    p[k]  <= ((k == 0) ? $signed({AW{1'b0}}) : p[(k == 0) ? 0 : k - 1]) + m[k];
                end
            end
        end
    endgenerate

    // rounding + saturation to DW bits
    localparam signed [AW-1:0] RND = {{(AW-1){1'b0}}, 1'b1} <<< (SHIFT - 1);
    wire signed [AW-1:0] pr = p[TAPS-1] + RND;
    wire signed [AW-SHIFT-1:0] ps = pr >>> SHIFT;
    wire ovf_hi = ~ps[AW-SHIFT-1] & (|ps[AW-SHIFT-2:DW-1]);
    wire ovf_lo =  ps[AW-SHIFT-1] & ~(&ps[AW-SHIFT-2:DW-1]);
    always @(posedge clk) begin
        if (rst) begin
            y_valid <= 1'b0; y_out <= 0;
        end else begin
            y_valid <= in_valid;
            if (in_valid)
                y_out <= ovf_hi ? {1'b0, {(DW-1){1'b1}}} :
                         ovf_lo ? {1'b1, {(DW-1){1'b0}}} : ps[DW-1:0];
        end
    end
endmodule
