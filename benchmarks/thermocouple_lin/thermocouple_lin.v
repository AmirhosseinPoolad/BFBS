// 8-Channel Parallel NIST ITS-90 Thermocouple Cold-Junction-Compensated
// Piecewise Cubic Horner Linearizer and Over/Under-Temperature Alarm Engine.
//
// Shares a single runtime-programmable N_SEG-segment cubic polynomial
// coefficient bank (c0, c1, c2, c3) broadcast to all N_CH channels.
//
// Each channel extracts:
//   seg = adc_mv[SEG_W+W-1 : W]  (segment index, 0..N_SEG-1)
//   dx  = adc_mv[W-1 : 0]        (unsigned within-segment offset, 0..2^W-1)
// selects (c0, c1, c2, c3) via N_SEG:1 muxes, and evaluates the degree-3
// Horner polynomial in one combinational stage using 3 compact WxW signed/
// unsigned multipliers per channel (N_CH * 3 multipliers total):
//   p3   = (c3 * dx) >>> W                      (signed W-bit)
//   s2   = sat_W(c2 + p3)                       (signed W-bit)
//   p2   = (s2 * dx) >>> W                      (signed W-bit)
//   s1   = sat_W(c1 + p2)                       (signed W-bit)
//   p1   = (s1 * dx) >>> W                      (signed W-bit)
//   temp = sat_TEMP(c0 + p1 + cj_temp)          (signed TEMP_W-bit)
//   hi_alm = (temp > alarm_hi)
//   lo_alm = (temp < alarm_lo)
//
// Timing:
//   - Host writes (adc_we, coef_we, ctrl_we) take effect on the rising clock edge.
//   - Asserting sample_strobe registers all N_CH channel temperatures and alarm
//     flags on the rising clock edge and pulses out_valid high for one cycle.
//   - any_hi_alm and any_lo_alm reflect the registered channel alarm flags.
//   - rd_ch selects a channel for 1-cycle registered readout on rd_temp,
//     rd_hi_alm, and rd_lo_alm.

module thermocouple_lin #(
    parameter N_CH   = 8,
    parameter CH_W   = 3,
    parameter N_SEG  = 8,
    parameter SEG_W  = 3,
    parameter W      = 6,
    parameter C0_W   = 8,
    parameter CJ_W   = 8,
    parameter TEMP_W = 9
) (
    input  wire                        clk,
    input  wire                        rst,

    // Sensor sample load interface
    input  wire                        adc_we,
    input  wire [CH_W-1:0]             adc_ch,
    input  wire [SEG_W+W-1:0]          adc_mv,

    // Broadcast ITS-90 piecewise cubic coefficient bank write interface
    input  wire                        coef_we,
    input  wire [SEG_W-1:0]            coef_seg,
    input  wire signed [C0_W-1:0]      coef_c0,
    input  wire signed [W-1:0]         coef_c1,
    input  wire signed [W-1:0]         coef_c2,
    input  wire signed [W-1:0]         coef_c3,

    // Global cold-junction temperature and alarm limits
    input  wire                        ctrl_we,
    input  wire signed [CJ_W-1:0]      cj_temp,
    input  wire signed [TEMP_W-1:0]    alarm_hi,
    input  wire signed [TEMP_W-1:0]    alarm_lo,

    // Frame evaluation strobe
    input  wire                        sample_strobe,

    // Narrow registered channel readout and global alarm status
    input  wire [CH_W-1:0]             rd_ch,
    output reg  signed [TEMP_W-1:0]    rd_temp,
    output reg                         rd_hi_alm,
    output reg                         rd_lo_alm,
    output wire                        any_hi_alm,
    output wire                        any_lo_alm,
    output reg                         out_valid
);
    localparam ADC_W = SEG_W + W;
    localparam SUM_W = TEMP_W + 1;

    localparam signed [W-1:0]      W_MAX    = {1'b0, {(W-1){1'b1}}};
    localparam signed [W-1:0]      W_MIN    = {1'b1, {(W-1){1'b0}}};
    localparam signed [TEMP_W-1:0] TEMP_MAX = {1'b0, {(TEMP_W-1){1'b1}}};
    localparam signed [TEMP_W-1:0] TEMP_MIN = {1'b1, {(TEMP_W-1){1'b0}}};

    // Packed scalar-equivalent register banks (no unpacked arrays -> no BRAM inference)
    reg [N_CH*ADC_W-1:0]   adc_mv_bank;
    reg [N_SEG*C0_W-1:0]   coef_c0_bank;
    reg [N_SEG*W-1:0]      coef_c1_bank;
    reg [N_SEG*W-1:0]      coef_c2_bank;
    reg [N_SEG*W-1:0]      coef_c3_bank;

    reg signed [CJ_W-1:0]   cj_temp_r;
    reg signed [TEMP_W-1:0] alarm_hi_r;
    reg signed [TEMP_W-1:0] alarm_lo_r;

    // Registered per-channel linearization results and alarms (driven per channel)
    wire [N_CH*TEMP_W-1:0] ch_temp_bank;
    wire [N_CH-1:0]        ch_hi_alm;
    wire [N_CH-1:0]        ch_lo_alm;

    // Host write logic for ADC samples, broadcast coefficient bank, and global controls
    integer idx_c;
    integer idx_s;
    always @(posedge clk) begin
        if (rst) begin
            adc_mv_bank  <= {(N_CH*ADC_W){1'b0}};
            coef_c0_bank <= {(N_SEG*C0_W){1'b0}};
            coef_c1_bank <= {(N_SEG*W){1'b0}};
            coef_c2_bank <= {(N_SEG*W){1'b0}};
            coef_c3_bank <= {(N_SEG*W){1'b0}};
            cj_temp_r    <= {CJ_W{1'b0}};
            alarm_hi_r   <= TEMP_MAX;
            alarm_lo_r   <= TEMP_MIN;
        end else begin
            if (adc_we) begin
                for (idx_c = 0; idx_c < N_CH; idx_c = idx_c + 1) begin
                    if (adc_ch == idx_c[CH_W-1:0]) begin
                        adc_mv_bank[idx_c*ADC_W +: ADC_W] <= adc_mv;
                    end
                end
            end

            if (coef_we) begin
                for (idx_s = 0; idx_s < N_SEG; idx_s = idx_s + 1) begin
                    if (coef_seg == idx_s[SEG_W-1:0]) begin
                        coef_c0_bank[idx_s*C0_W +: C0_W] <= coef_c0;
                        coef_c1_bank[idx_s*W    +: W]    <= coef_c1;
                        coef_c2_bank[idx_s*W    +: W]    <= coef_c2;
                        coef_c3_bank[idx_s*W    +: W]    <= coef_c3;
                    end
                end
            end

            if (ctrl_we) begin
                cj_temp_r  <= cj_temp;
                alarm_hi_r <= alarm_hi;
                alarm_lo_r <= alarm_lo;
            end
        end
    end

    // Parallel N_CH-channel piecewise cubic Horner linearizer and alarm comparator
    genvar ch;
    generate
        for (ch = 0; ch < N_CH; ch = ch + 1) begin : g_ch
            wire [ADC_W-1:0] ch_adc = adc_mv_bank[ch*ADC_W +: ADC_W];
            wire [SEG_W-1:0] ch_seg = ch_adc[ADC_W-1:W];
            wire [W-1:0]     ch_dx  = ch_adc[W-1:0];

            // 8:1 broadcast coefficient muxes indexed by segment
            reg signed [C0_W-1:0] ch_c0;
            reg signed [W-1:0]    ch_c1;
            reg signed [W-1:0]    ch_c2;
            reg signed [W-1:0]    ch_c3;
            integer k;
            always @(*) begin
                ch_c0 = {C0_W{1'b0}};
                ch_c1 = {W{1'b0}};
                ch_c2 = {W{1'b0}};
                ch_c3 = {W{1'b0}};
                for (k = 0; k < N_SEG; k = k + 1) begin
                    if (ch_seg == k[SEG_W-1:0]) begin
                        ch_c0 = coef_c0_bank[k*C0_W +: C0_W];
                        ch_c1 = coef_c1_bank[k*W    +: W];
                        ch_c2 = coef_c2_bank[k*W    +: W];
                        ch_c3 = coef_c3_bank[k*W    +: W];
                    end
                end
            end

            // Signed non-negative representation of unsigned dx in [0, 2^W-1]
            wire signed [W:0] dx_s = {1'b0, ch_dx};

            // Horner stage 1: p3 = (c3 * dx) >>> W, s2 = sat_W(c2 + p3)
            wire signed [2*W:0] prod3  = ch_c3 * dx_s;
            wire signed [W-1:0] p3     = prod3[2*W-1:W];
            wire signed [W:0]   s2_ext = $signed({ch_c2[W-1], ch_c2}) +
                                         $signed({p3[W-1], p3});
            wire signed [W-1:0] s2     = (s2_ext[W:W-1] == 2'b01) ? W_MAX :
                                         (s2_ext[W:W-1] == 2'b10) ? W_MIN :
                                                                    $signed(s2_ext[W-1:0]);

            // Horner stage 2: p2 = (s2 * dx) >>> W, s1 = sat_W(c1 + p2)
            wire signed [2*W:0] prod2  = s2 * dx_s;
            wire signed [W-1:0] p2     = prod2[2*W-1:W];
            wire signed [W:0]   s1_ext = $signed({ch_c1[W-1], ch_c1}) +
                                         $signed({p2[W-1], p2});
            wire signed [W-1:0] s1     = (s1_ext[W:W-1] == 2'b01) ? W_MAX :
                                         (s1_ext[W:W-1] == 2'b10) ? W_MIN :
                                                                    $signed(s1_ext[W-1:0]);

            // Horner stage 3: p1 = (s1 * dx) >>> W, temp = sat_TEMP(c0 + p1 + cj_temp)
            wire signed [2*W:0]      prod1     = s1 * dx_s;
            wire signed [W-1:0]      p1        = prod1[2*W-1:W];
            wire signed [TEMP_W-1:0] c0_plus_p = $signed({{(TEMP_W-C0_W){ch_c0[C0_W-1]}}, ch_c0}) +
                                                 $signed({{(TEMP_W-W){p1[W-1]}}, p1});
            wire signed [SUM_W-1:0]  temp_ext  = $signed({c0_plus_p[TEMP_W-1], c0_plus_p}) +
                                                 $signed({{(SUM_W-CJ_W){cj_temp_r[CJ_W-1]}}, cj_temp_r});
            wire signed [TEMP_W-1:0] temp_clamped =
                (temp_ext[SUM_W-1:TEMP_W-1] == 2'b01) ? TEMP_MAX :
                (temp_ext[SUM_W-1:TEMP_W-1] == 2'b10) ? TEMP_MIN :
                                                        $signed(temp_ext[TEMP_W-1:0]);

            // Signed over/under-temperature alarm checks
            wire hi_alm_w = (temp_clamped > alarm_hi_r);
            wire lo_alm_w = (temp_clamped < alarm_lo_r);

            reg signed [TEMP_W-1:0] ch_temp_r;
            reg                     ch_hi_r;
            reg                     ch_lo_r;
            always @(posedge clk) begin
                if (rst) begin
                    ch_temp_r <= {TEMP_W{1'b0}};
                    ch_hi_r   <= 1'b0;
                    ch_lo_r   <= 1'b0;
                end else if (sample_strobe) begin
                    ch_temp_r <= temp_clamped;
                    ch_hi_r   <= hi_alm_w;
                    ch_lo_r   <= lo_alm_w;
                end
            end

            assign ch_temp_bank[ch*TEMP_W +: TEMP_W] = ch_temp_r;
            assign ch_hi_alm[ch]                     = ch_hi_r;
            assign ch_lo_alm[ch]                     = ch_lo_r;
        end
    endgenerate

    // Global valid pulse and aggregated alarm outputs
    always @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
        end else begin
            out_valid <= sample_strobe;
        end
    end

    assign any_hi_alm = |ch_hi_alm;
    assign any_lo_alm = |ch_lo_alm;

    // Narrow 1-cycle registered readout mux
    reg signed [TEMP_W-1:0] rd_temp_mux;
    reg                     rd_hi_mux;
    reg                     rd_lo_mux;
    integer idx_r;
    always @(*) begin
        rd_temp_mux = {TEMP_W{1'b0}};
        rd_hi_mux   = 1'b0;
        rd_lo_mux   = 1'b0;
        for (idx_r = 0; idx_r < N_CH; idx_r = idx_r + 1) begin
            if (rd_ch == idx_r[CH_W-1:0]) begin
                rd_temp_mux = ch_temp_bank[idx_r*TEMP_W +: TEMP_W];
                rd_hi_mux   = ch_hi_alm[idx_r];
                rd_lo_mux   = ch_lo_alm[idx_r];
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            rd_temp   <= {TEMP_W{1'b0}};
            rd_hi_alm <= 1'b0;
            rd_lo_alm <= 1'b0;
        end else begin
            rd_temp   <= rd_temp_mux;
            rd_hi_alm <= rd_hi_mux;
            rd_lo_alm <= rd_lo_mux;
        end
    end
endmodule
