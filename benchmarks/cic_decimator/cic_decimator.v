// Decimation filter for a 1-bit sigma-delta modulator: 4th-order CIC with a run-time rate, followed by a
// 31-tap FIR that flattens the CIC droop and decimates by two.
//
//   mod_data --> 4 integrators --> take 1 of R --> 4 combs --> round --> compensation FIR, /2 --> out
//                                                                `----------- bypass -----------^
// Input:  mod_data is the modulator bit (1 = +1, 0 = -1), taken when mod_valid is high. mod_valid may be
//         high in every clock. It is a sample enable in the clk domain; a modulator with its own clock
//         needs a synchroniser in front.
// Config: cfg_valid loads cfg_rate and cfg_bypass and restarts the filter. Reset takes priority over configuration.
//         A receiver still samples any already-valid output on the restart edge. Pending results are
//         discarded and retained history is ignored until the new stream has settled.
//         R = 8 << cfg_rate for cfg_rate 0..5, i.e. 8..256; 6 and 7 also select 256. After rst the
//         rate is 256 with the FIR in use. A sample presented together with cfg_valid or rst is ignored.
// Output: out_valid is high for one clock per result, there is no backpressure. out_data is an 18-bit
//         two's complement fraction, a constant input of +1/-1 gives +1.0/-1.0 at every rate, and +1.0
//         saturates to 2^17 - 1. One result per 2R input samples, or per R in bypass mode.
//         out_ovf marks a result that was clipped by the stage that drives the output. The CIC can only
//         clip when its rounded result reaches +1.0, by one LSB; the FIR overshoots on large steps.
//         Results that would still depend on the time before the restart are not produced. The first one
//         appears after 4R samples in bypass mode and after 34R with the FIR.
//
// Alignment: bypass result m (m = 0, 1, ..) covers input samples mR .. mR + 4R - 4 with the impulse
// response of four cascaded length-R boxcars. FIR result m covers CIC results 2m .. 2m + 30.
// Latency: a receiver sees the result 8 clock edges (bypass) or 29 (FIR) after the edge that takes the
// sample that completes it.
//
// Arithmetic: the integrators wrap modulo 2^34, which is harmless because the CIC output fits in 34 bits.
// The input is scaled by (256/R)^4 so that the gain does not depend on the rate and no output shifter is
// needed. Rounding is half up in both stages. The FIR uses one multiplier with a pre-adder and takes 16
// clocks per result, which is all the time available at R = 8 with a sample in every clock.
// Its coefficients come from gen_coef.py: passband 0 .. 0.2 of the CIC output rate within +-0.07 dB
// including the CIC, stopband from 0.3 below -56 dB (FIR alone).
module cic_decimator (
    input  wire               clk,
    input  wire               rst,          // synchronous, active high
    input  wire               cfg_valid,
    input  wire        [2:0]  cfg_rate,
    input  wire               cfg_bypass,
    input  wire               mod_valid,
    input  wire               mod_data,
    output reg                out_valid,
    output reg signed  [17:0] out_data,
    output reg                out_ovf
);
    localparam W = 34;                      // 4 * log2(256) + 2, holds -2^32 .. +2^32

    // ---------------------------------------------------------------- configuration
    reg  [2:0] rate;
    reg        bypass;
    wire       clear = rst | cfg_valid;
    always @(posedge clk)
        if (rst) begin
            rate <= 3'd5; bypass <= 1'b0;
        end else if (cfg_valid) begin
            rate <= cfg_rate > 3'd5 ? 3'd5 : cfg_rate; bypass <= cfg_bypass;
        end

    // ---------------------------------------------------------------- input scaling: +-(256/R)^4
    reg signed [W-1:0] x;
    reg                x_v;
    always @(posedge clk) begin
        x_v <= mod_valid & ~clear;
        case (rate)
            3'd0:    x <= mod_data ? 34'sd1048576 : -34'sd1048576;
            3'd1:    x <= mod_data ? 34'sd65536   : -34'sd65536;
            3'd2:    x <= mod_data ? 34'sd4096    : -34'sd4096;
            3'd3:    x <= mod_data ? 34'sd256     : -34'sd256;
            3'd4:    x <= mod_data ? 34'sd16      : -34'sd16;
            default: x <= mod_data ? 34'sd1       : -34'sd1;
        endcase
    end

    // ---------------------------------------------------------------- integrators, every input sample
    // Each integrator adds the registered output of the one before it, so int4 lags by three samples.
    reg signed [W-1:0] int1, int2, int3, int4;
    reg        [7:0]   cnt;                 // samples left in this output period, minus one
    reg                dec_v;               // int4 holds the value to decimate
    wire       [7:0]   cnt_top = 8'hFF >> (3'd5 - rate);
    always @(posedge clk)
        if (clear) begin
            int1 <= 0; int2 <= 0; int3 <= 0; int4 <= 0;
        end else if (x_v) begin
            int1 <= int1 + x; int2 <= int2 + int1; int3 <= int3 + int2; int4 <= int4 + int3;
        end
    always @(posedge clk)
        if (clear) begin
            cnt <= 8'd0; dec_v <= 1'b0;
        end else begin
            dec_v <= x_v & (cnt == cnt_top);
            if (x_v) cnt <= cnt == cnt_top ? 8'd0 : cnt + 1'b1;
        end

    // ---------------------------------------------------------------- combs, every R samples
    // Old contents of del2..del4 only reach the first three results after a restart, which are dropped.
    reg signed [W-1:0] del1, del2, del3, del4, comb1, comb2, comb3, comb4;
    reg        [4:1]   comb_v;
    always @(posedge clk)
        if (clear) begin
            comb_v <= 4'd0; del1 <= 0;
        end else begin
            comb_v <= {comb_v[3:1], dec_v};
            if (dec_v)     begin comb1 <= int4  - del1; del1 <= int4;  end
            if (comb_v[1]) begin comb2 <= comb1 - del2; del2 <= comb1; end
            if (comb_v[2]) begin comb3 <= comb2 - del3; del3 <= comb2; end
            if (comb_v[3]) begin comb4 <= comb3 - del4; del4 <= comb3; end
        end

    // ---------------------------------------------------------------- round to 18 bits, drop unsettled
    reg  signed [17:0] s_data;
    reg                s_v, s_ovf;
    reg         [1:0]  s_skip;              // results still to drop
    wire signed [18:0] s_rnd = $signed(comb4[W-1:15]) + $signed({1'b0, comb4[14]});
    wire               s_top = s_rnd[18:17] == 2'b01;        // only +2^17; -2^17 is representable
    always @(posedge clk) begin
        s_v <= comb_v[4] & (s_skip == 2'd0) & ~clear;
        if (clear) s_skip <= 2'd3;
        else if (comb_v[4] && s_skip != 2'd0) s_skip <= s_skip - 1'b1;
        s_data <= s_top ? 18'sh1FFFF : s_rnd[17:0];
        s_ovf  <= s_top;
    end

    // ---------------------------------------------------------------- compensation FIR
    // The last 31 samples are in a 32-word ring. A pass reads the samples in symmetric pairs from the
    // outside in, so the oldest one is used long before it is overwritten.
    reg signed [17:0] ring [0:31];
    reg        [4:0]  wr_ptr, fill, ra, rb;
    reg               go;                   // start a pass; the newest sample is at wr_ptr - 1
    reg               run;
    reg        [3:0]  k;
    wire              s_fir = s_v & ~bypass;
    always @(posedge clk) if (s_fir) ring[wr_ptr] <= s_data;
    always @(posedge clk)
        if (clear) begin
            wr_ptr <= 5'd0; fill <= 5'd0; go <= 1'b0; run <= 1'b0;
        end else begin
            go <= s_fir & (fill == 5'd30);
            if (s_fir) begin
                wr_ptr <= wr_ptr + 1'b1;
                fill   <= fill == 5'd30 ? 5'd29 : fill + 1'b1;   // then every second sample
            end
            if (go)               run <= 1'b1;
            else if (k == 4'd15)  run <= 1'b0;
        end
    always @(posedge clk)
        if (go) begin
            k <= 4'd0; ra <= wr_ptr - 5'd1; rb <= wr_ptr + 5'd1;
        end else begin
            k <= k + 1'b1; ra <= ra - 1'b1; rb <= rb + 1'b1;
        end

    reg signed [15:0] coef;
    always @(posedge clk)
        case (k)                            // gen_coef.py, outermost pair first, centre tap last
            4'd0:  coef <= -16'sd45;
            4'd1:  coef <=  16'sd73;
            4'd2:  coef <=  16'sd199;
            4'd3:  coef <= -16'sd88;
            4'd4:  coef <= -16'sd424;
            4'd5:  coef <=  16'sd114;
            4'd6:  coef <=  16'sd792;
            4'd7:  coef <= -16'sd140;
            4'd8:  coef <= -16'sd1414;
            4'd9:  coef <=  16'sd91;
            4'd10: coef <=  16'sd2447;
            4'd11: coef <=  16'sd117;
            4'd12: coef <= -16'sd4556;
            4'd13: coef <= -16'sd1239;
            4'd14: coef <=  16'sd11182;
            4'd15: coef <=  16'sd18550;
        endcase

    reg signed [17:0] qa, qb;               // ring outputs
    reg signed [18:0] pair;
    reg signed [15:0] coef2;
    reg signed [34:0] prod;
    reg signed [34:0] acc;                  // |acc| < 2^17 * sum|coef| = 2^17 * 64392 < 2^33
    reg        [4:1]  v, first, last;       // v: stage holds a term of the running pass
    always @(posedge clk) begin
        qa    <= ring[ra];
        qb    <= ring[rb];
        first <= {first[3:1], k == 4'd0};
        last  <= {last[3:1], k == 4'd15};
        coef2 <= coef;
        pair  <= qa + (last[1] ? 18'sd0 : qb);               // the centre tap has no partner
        prod  <= pair * coef2;
        acc   <= prod + (first[3] ? 35'sd16384 : acc);       // rounding constant first
        if (clear) v <= 4'd0;
        else       v <= {v[3:1], run};
    end
    wire signed [19:0] f_int = acc[34:15];
    wire               f_ovf = f_int[19:17] != 3'b000 && f_int[19:17] != 3'b111;

    // ---------------------------------------------------------------- output
    always @(posedge clk) begin
        out_valid <= ~clear & (bypass ? s_v : v[4] & last[4]);
        if (bypass) begin
            out_data <= s_data; out_ovf <= s_ovf;
        end else begin
            out_data <= f_ovf ? {f_int[19], {17{~f_int[19]}}} : f_int[17:0]; out_ovf <= f_ovf;
        end
    end
endmodule
