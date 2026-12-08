// Motor-control PWM timer: NPH half-bridge phases, center-aligned (up/down counter) PWM with
// complementary high/low-side outputs and dead-time insertion, shadow (double-buffered) duty and
// period registers latched at counter zero, synchronous trip input forcing all outputs off.
// Per phase: high side on when cnt < duty - dt/2, low side on when cnt >= duty + dt/2 (both off in
// the dead band); duty 0 = high side always off, duty >= period = low side always off.
// Register writes: addr 0..NPH-1 duty[n], addr NPH period, addr NPH+1 dead time, addr NPH+2 bit0 = enable.
module pwm_deadtime #(
    parameter NPH = 6,
    parameter CW  = 16
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            wr_en,
    input  wire [3:0]      wr_addr,
    input  wire [CW-1:0]   wr_data,
    input  wire            trip,
    output reg  [NPH-1:0]  pwm_h,
    output reg  [NPH-1:0]  pwm_l,
    output reg             cnt_zero,
    output reg             tripped
);
    reg [CW-1:0] duty_sh [0:NPH-1];     // shadow (written by host)
    reg [CW-1:0] period_sh, dt_sh, period, dt;
    reg          enable;
    reg [CW-1:0] cnt;
    reg          down;
    reg [NPH*CW-1:0] duty;              // active duty registers
    integer i;

    always @(posedge clk) begin
        if (rst) begin
            period_sh <= 100; dt_sh <= 0; enable <= 1'b0;
            for (i = 0; i < NPH; i = i + 1) duty_sh[i] <= 0;
        end else if (wr_en) begin
            for (i = 0; i < NPH; i = i + 1) if (wr_addr == i) duty_sh[i] <= wr_data;
            if (wr_addr == NPH)     period_sh <= wr_data;
            if (wr_addr == NPH + 1) dt_sh <= wr_data;
            if (wr_addr == NPH + 2) enable <= wr_data[0];
        end
    end

    // up/down counter 0 -> period -> 0; shadow registers transfer at zero
    always @(posedge clk) begin
        cnt_zero <= 1'b0;
        if (rst || !enable) begin
            cnt <= 0; down <= 1'b0; period <= period_sh; dt <= dt_sh;
            for (i = 0; i < NPH; i = i + 1) duty[i*CW +: CW] <= duty_sh[i];
        end
        else begin
            if (!down) begin
                if (cnt + 1'b1 >= period) begin down <= 1'b1; cnt <= period; end
                else cnt <= cnt + 1'b1;
            end else begin
                if (cnt == 1) begin
                    down <= 1'b0; cnt <= 0; cnt_zero <= 1'b1;
                    period <= period_sh; dt <= dt_sh;
                    for (i = 0; i < NPH; i = i + 1) duty[i*CW +: CW] <= duty_sh[i];
                end else cnt <= cnt - 1'b1;
            end
        end
    end

    // trip latch (cleared by re-enable)
    always @(posedge clk) begin
        if (rst || (wr_en && wr_addr == NPH + 2)) tripped <= 1'b0;
        else if (trip) tripped <= 1'b1;
    end

    // comparators with dead band
    wire [CW-1:0] half = {1'b0, dt[CW-1:1]};
    genvar p;
    generate for (p = 0; p < NPH; p = p + 1) begin : ph
        wire [CW-1:0] d   = duty[p*CW +: CW];
        wire [CW:0]   hi_th = {1'b0, d} - {1'b0, half};            // may go negative -> off
        wire [CW:0]   lo_th = {1'b0, d} + {1'b0, dt - half};
        wire h_on = !hi_th[CW] && ({1'b0, cnt} < hi_th) && d != 0;
        wire l_on = ({1'b0, cnt} >= lo_th) && d < period;
        always @(posedge clk) begin
            if (rst || !enable || tripped || trip) begin pwm_h[p] <= 1'b0; pwm_l[p] <= 1'b0; end
            else begin pwm_h[p] <= h_on; pwm_l[p] <= l_on && !h_on; end
        end
    end endgenerate
endmodule
