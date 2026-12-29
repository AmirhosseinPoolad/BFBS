`timescale 1ns/1ps

// 12th-Order Speech Linear Predictive Coding (LPC) Analyzer & Lattice Residual Filter
// Implements a complete fixed-point speech analysis front-end (GSM/CELP/Speex/FLAC style):
//   1. Frame Buffer (256x16 BRAM), Pre-Emphasis Filter (x'[n] = x[n] - alpha*x[n-1]),
//      and Programmable Hamming Window BRAM ROM (initialized to exact Q1.15 Hamming)
//   2. 13-Lag Parallel Autocorrelation Engine (R[0]..R[12], 44-bit accumulators),
//      block-exponent normalization, white-noise lag-0 floor, and G.729 60 Hz Gaussian
//      lag-window bandwidth expansion
//   3. Fixed-Point Levinson-Durbin Recursion Engine (orders 1..12) with 11-multiplier
//      inner-product array + pipelined adder tree, iterative restoring signed divider
//      with stability/zero-energy guard, 11-multiplier parallel order-update bank,
//      and prediction error energy recursion E_m = E_{m-1} * (1 - k_m^2)
//   4. 12-Stage Pipelined Parallel Lattice Analysis (Inverse) Filter emitting the
//      whitened 16-bit speech excitation residual stream
module lpc_levinson #(
    parameter ORDER     = 12,
    parameter FRAME_LEN = 256,
    parameter ADDR_W    = 8,
    parameter DATA_W    = 16,
    parameter ACC_W     = 44
) (
    input  wire                     clk,
    input  wire                     rst,
    // Configuration / window ROM load port (writes in_sample):
    //   cfg_addr[8] == 0: window BRAM entry cfg_addr[7:0] (unsigned Q1.15, 0..32767)
    //   cfg_addr[8] == 1:
    //     cfg_addr[1:0] == 2'd0: preemph_alpha (Q1.15, default 30720 = 0.9375)
    //     cfg_addr[1:0] == 2'd1: noise_floor   (unsigned lag-0 floor, default 16)
    //     cfg_addr[1:0] == 2'd2: bw_exp_en     (bit 0: G.729 lag window enable, default 1)
    input  wire                     cfg_we,
    input  wire [8:0]               cfg_addr,
    // Streaming 16-bit signed PCM input
    input  wire signed [DATA_W-1:0] in_sample,
    input  wire                     in_valid,
    input  wire                     in_frame_start,
    output wire                     in_ready,
    // Extracted LPC coefficients (streams m = 1..ORDER after Levinson-Durbin completes)
    output reg                      coeff_valid,
    output reg  [3:0]               coeff_idx,
    output reg  signed [15:0]       coeff_k,    // Reflection coeff k_m (Q1.15)
    output reg  signed [15:0]       coeff_a,    // Direct-form LPC coeff a_m (Q3.12)
    // Final prediction error energy: E_12 = err_energy * 2^(err_exp)
    output reg  [23:0]              err_energy,
    output reg  signed [5:0]        err_exp,
    output reg                      unstable,
    output reg                      frame_done,
    // Lattice inverse filter residual excitation stream
    output reg  signed [DATA_W-1:0] res_sample,
    output reg                      res_valid
);

    // =========================================================================
    // Top-Level FSM States
    // =========================================================================
    localparam [4:0]
        ST_IDLE        = 5'd0,
        ST_ACQUIRE     = 5'd1,
        ST_NORM_CLZ1   = 5'd2,
        ST_NORM_CLZ2   = 5'd3,
        ST_NORM_CLZ3   = 5'd4,
        ST_NORM_SHIFT  = 5'd5,
        ST_BW_EXP1     = 5'd6,
        ST_BW_EXP2     = 5'd7,
        ST_LD_IP1      = 5'd8,
        ST_LD_IP2      = 5'd9,
        ST_LD_IP3      = 5'd10,
        ST_LD_IP4      = 5'd11,
        ST_LD_DIV_INIT = 5'd12,
        ST_LD_DIV_RUN  = 5'd13,
        ST_LD_DIV_DONE = 5'd14,
        ST_LD_UPD1     = 5'd15,
        ST_LD_UPD2     = 5'd16,
        ST_LD_UPD3     = 5'd17,
        ST_LD_UPD4     = 5'd18,
        ST_COEFF_OUT   = 5'd19,
        ST_LATTICE     = 5'd20;

    reg [4:0] state;

    // =========================================================================
    // Configuration Registers
    // =========================================================================
    reg [15:0] preemph_alpha;
    reg [15:0] noise_floor;
    reg        bw_exp_en;

    always @(posedge clk) begin
        if (rst) begin
            preemph_alpha <= 16'd30720; // 0.9375 in Q1.15
            noise_floor   <= 16'd16;    // small lag-0 floor
            bw_exp_en     <= 1'b1;      // G.729 60 Hz Gaussian lag window enabled
        end else if (cfg_we && cfg_addr[8]) begin
            case (cfg_addr[1:0])
                2'd0: preemph_alpha <= in_sample;
                2'd1: noise_floor   <= in_sample;
                2'd2: bw_exp_en     <= in_sample[0];
                default: ;
            endcase
        end
    end

    // =========================================================================
    // Subsystem 1: Frame Buffer BRAM, Programmable Hamming Window ROM,
    //              Pre-Emphasis Filter, and Window Multiplier
    // =========================================================================
    reg [15:0] win_mem [0:FRAME_LEN-1];
    reg signed [DATA_W-1:0] frame_mem [0:FRAME_LEN-1];

    // Exact 256-sample Q1.15 Hamming window: round(32767 * (0.54 - 0.46*cos(2*pi*n/255)))
    initial begin
        win_mem[  0] = 16'd 2621; win_mem[  1] = 16'd 2626; win_mem[  2] = 16'd 2640; win_mem[  3] = 16'd 2663; win_mem[  4] = 16'd 2695; win_mem[  5] = 16'd 2736; win_mem[  6] = 16'd 2786; win_mem[  7] = 16'd 2845;
        win_mem[  8] = 16'd 2913; win_mem[  9] = 16'd 2990; win_mem[ 10] = 16'd 3077; win_mem[ 11] = 16'd 3172; win_mem[ 12] = 16'd 3275; win_mem[ 13] = 16'd 3388; win_mem[ 14] = 16'd 3509; win_mem[ 15] = 16'd 3639;
        win_mem[ 16] = 16'd 3778; win_mem[ 17] = 16'd 3924; win_mem[ 18] = 16'd 4080; win_mem[ 19] = 16'd 4243; win_mem[ 20] = 16'd 4415; win_mem[ 21] = 16'd 4595; win_mem[ 22] = 16'd 4782; win_mem[ 23] = 16'd 4978;
        win_mem[ 24] = 16'd 5181; win_mem[ 25] = 16'd 5392; win_mem[ 26] = 16'd 5610; win_mem[ 27] = 16'd 5836; win_mem[ 28] = 16'd 6069; win_mem[ 29] = 16'd 6308; win_mem[ 30] = 16'd 6555; win_mem[ 31] = 16'd 6809;
        win_mem[ 32] = 16'd 7069; win_mem[ 33] = 16'd 7336; win_mem[ 34] = 16'd 7608; win_mem[ 35] = 16'd 7888; win_mem[ 36] = 16'd 8173; win_mem[ 37] = 16'd 8463; win_mem[ 38] = 16'd 8760; win_mem[ 39] = 16'd 9061;
        win_mem[ 40] = 16'd 9368; win_mem[ 41] = 16'd 9681; win_mem[ 42] = 16'd 9998; win_mem[ 43] = 16'd10319; win_mem[ 44] = 16'd10645; win_mem[ 45] = 16'd10976; win_mem[ 46] = 16'd11310; win_mem[ 47] = 16'd11648;
        win_mem[ 48] = 16'd11990; win_mem[ 49] = 16'd12336; win_mem[ 50] = 16'd12685; win_mem[ 51] = 16'd13036; win_mem[ 52] = 16'd13391; win_mem[ 53] = 16'd13748; win_mem[ 54] = 16'd14108; win_mem[ 55] = 16'd14470;
        win_mem[ 56] = 16'd14833; win_mem[ 57] = 16'd15199; win_mem[ 58] = 16'd15566; win_mem[ 59] = 16'd15934; win_mem[ 60] = 16'd16303; win_mem[ 61] = 16'd16674; win_mem[ 62] = 16'd17044; win_mem[ 63] = 16'd17416;
        win_mem[ 64] = 16'd17787; win_mem[ 65] = 16'd18158; win_mem[ 66] = 16'd18529; win_mem[ 67] = 16'd18900; win_mem[ 68] = 16'd19270; win_mem[ 69] = 16'd19639; win_mem[ 70] = 16'd20006; win_mem[ 71] = 16'd20372;
        win_mem[ 72] = 16'd20737; win_mem[ 73] = 16'd21100; win_mem[ 74] = 16'd21461; win_mem[ 75] = 16'd21819; win_mem[ 76] = 16'd22175; win_mem[ 77] = 16'd22528; win_mem[ 78] = 16'd22878; win_mem[ 79] = 16'd23226;
        win_mem[ 80] = 16'd23569; win_mem[ 81] = 16'd23910; win_mem[ 82] = 16'd24246; win_mem[ 83] = 16'd24578; win_mem[ 84] = 16'd24907; win_mem[ 85] = 16'd25231; win_mem[ 86] = 16'd25550; win_mem[ 87] = 16'd25864;
        win_mem[ 88] = 16'd26174; win_mem[ 89] = 16'd26478; win_mem[ 90] = 16'd26778; win_mem[ 91] = 16'd27071; win_mem[ 92] = 16'd27359; win_mem[ 93] = 16'd27641; win_mem[ 94] = 16'd27917; win_mem[ 95] = 16'd28187;
        win_mem[ 96] = 16'd28450; win_mem[ 97] = 16'd28707; win_mem[ 98] = 16'd28957; win_mem[ 99] = 16'd29201; win_mem[100] = 16'd29437; win_mem[101] = 16'd29666; win_mem[102] = 16'd29888; win_mem[103] = 16'd30103;
        win_mem[104] = 16'd30310; win_mem[105] = 16'd30509; win_mem[106] = 16'd30701; win_mem[107] = 16'd30885; win_mem[108] = 16'd31060; win_mem[109] = 16'd31228; win_mem[110] = 16'd31387; win_mem[111] = 16'd31538;
        win_mem[112] = 16'd31681; win_mem[113] = 16'd31815; win_mem[114] = 16'd31941; win_mem[115] = 16'd32058; win_mem[116] = 16'd32166; win_mem[117] = 16'd32265; win_mem[118] = 16'd32356; win_mem[119] = 16'd32438;
        win_mem[120] = 16'd32510; win_mem[121] = 16'd32574; win_mem[122] = 16'd32629; win_mem[123] = 16'd32674; win_mem[124] = 16'd32711; win_mem[125] = 16'd32738; win_mem[126] = 16'd32757; win_mem[127] = 16'd32766;
        win_mem[128] = 16'd32766; win_mem[129] = 16'd32757; win_mem[130] = 16'd32738; win_mem[131] = 16'd32711; win_mem[132] = 16'd32674; win_mem[133] = 16'd32629; win_mem[134] = 16'd32574; win_mem[135] = 16'd32510;
        win_mem[136] = 16'd32438; win_mem[137] = 16'd32356; win_mem[138] = 16'd32265; win_mem[139] = 16'd32166; win_mem[140] = 16'd32058; win_mem[141] = 16'd31941; win_mem[142] = 16'd31815; win_mem[143] = 16'd31681;
        win_mem[144] = 16'd31538; win_mem[145] = 16'd31387; win_mem[146] = 16'd31228; win_mem[147] = 16'd31060; win_mem[148] = 16'd30885; win_mem[149] = 16'd30701; win_mem[150] = 16'd30509; win_mem[151] = 16'd30310;
        win_mem[152] = 16'd30103; win_mem[153] = 16'd29888; win_mem[154] = 16'd29666; win_mem[155] = 16'd29437; win_mem[156] = 16'd29201; win_mem[157] = 16'd28957; win_mem[158] = 16'd28707; win_mem[159] = 16'd28450;
        win_mem[160] = 16'd28187; win_mem[161] = 16'd27917; win_mem[162] = 16'd27641; win_mem[163] = 16'd27359; win_mem[164] = 16'd27071; win_mem[165] = 16'd26778; win_mem[166] = 16'd26478; win_mem[167] = 16'd26174;
        win_mem[168] = 16'd25864; win_mem[169] = 16'd25550; win_mem[170] = 16'd25231; win_mem[171] = 16'd24907; win_mem[172] = 16'd24578; win_mem[173] = 16'd24246; win_mem[174] = 16'd23910; win_mem[175] = 16'd23569;
        win_mem[176] = 16'd23226; win_mem[177] = 16'd22878; win_mem[178] = 16'd22528; win_mem[179] = 16'd22175; win_mem[180] = 16'd21819; win_mem[181] = 16'd21461; win_mem[182] = 16'd21100; win_mem[183] = 16'd20737;
        win_mem[184] = 16'd20372; win_mem[185] = 16'd20006; win_mem[186] = 16'd19639; win_mem[187] = 16'd19270; win_mem[188] = 16'd18900; win_mem[189] = 16'd18529; win_mem[190] = 16'd18158; win_mem[191] = 16'd17787;
        win_mem[192] = 16'd17416; win_mem[193] = 16'd17044; win_mem[194] = 16'd16674; win_mem[195] = 16'd16303; win_mem[196] = 16'd15934; win_mem[197] = 16'd15566; win_mem[198] = 16'd15199; win_mem[199] = 16'd14833;
        win_mem[200] = 16'd14470; win_mem[201] = 16'd14108; win_mem[202] = 16'd13748; win_mem[203] = 16'd13391; win_mem[204] = 16'd13036; win_mem[205] = 16'd12685; win_mem[206] = 16'd12336; win_mem[207] = 16'd11990;
        win_mem[208] = 16'd11648; win_mem[209] = 16'd11310; win_mem[210] = 16'd10976; win_mem[211] = 16'd10645; win_mem[212] = 16'd10319; win_mem[213] = 16'd 9998; win_mem[214] = 16'd 9681; win_mem[215] = 16'd 9368;
        win_mem[216] = 16'd 9061; win_mem[217] = 16'd 8760; win_mem[218] = 16'd 8463; win_mem[219] = 16'd 8173; win_mem[220] = 16'd 7888; win_mem[221] = 16'd 7608; win_mem[222] = 16'd 7336; win_mem[223] = 16'd 7069;
        win_mem[224] = 16'd 6809; win_mem[225] = 16'd 6555; win_mem[226] = 16'd 6308; win_mem[227] = 16'd 6069; win_mem[228] = 16'd 5836; win_mem[229] = 16'd 5610; win_mem[230] = 16'd 5392; win_mem[231] = 16'd 5181;
        win_mem[232] = 16'd 4978; win_mem[233] = 16'd 4782; win_mem[234] = 16'd 4595; win_mem[235] = 16'd 4415; win_mem[236] = 16'd 4243; win_mem[237] = 16'd 4080; win_mem[238] = 16'd 3924; win_mem[239] = 16'd 3778;
        win_mem[240] = 16'd 3639; win_mem[241] = 16'd 3509; win_mem[242] = 16'd 3388; win_mem[243] = 16'd 3275; win_mem[244] = 16'd 3172; win_mem[245] = 16'd 3077; win_mem[246] = 16'd 2990; win_mem[247] = 16'd 2913;
        win_mem[248] = 16'd 2845; win_mem[249] = 16'd 2786; win_mem[250] = 16'd 2736; win_mem[251] = 16'd 2695; win_mem[252] = 16'd 2663; win_mem[253] = 16'd 2640; win_mem[254] = 16'd 2626; win_mem[255] = 16'd 2621;
    end

    // Input acquisition handshake
    reg               acq_done_in;
    reg [ADDR_W-1:0]  in_cnt;
    wire              accept_start = (state == ST_IDLE) && in_valid && in_frame_start;
    wire              accept_cont  = (state == ST_ACQUIRE) && !acq_done_in && in_valid;
    wire              accept_any   = accept_start || accept_cont;
    wire [ADDR_W-1:0] cur_in_idx   = accept_start ? {ADDR_W{1'b0}} : in_cnt;

    assign in_ready = (state == ST_IDLE) || ((state == ST_ACQUIRE) && !acq_done_in);

    // Window BRAM synchronous write & read
    reg [15:0] win_rdata;
    always @(posedge clk) begin
        if (cfg_we && !cfg_addr[8])
            win_mem[cfg_addr[ADDR_W-1:0]] <= in_sample;
        win_rdata <= win_mem[cur_in_idx];
    end

    // Pipeline Stage P1: capture PCM sample & compute prev_x * preemph_alpha
    reg signed [DATA_W-1:0] prev_x;
    reg signed [DATA_W-1:0] s1_x;
    reg signed [32:0]       s1_prev_prod;
    reg [ADDR_W-1:0]        s1_idx;
    reg                     s1_valid;
    reg                     s1_first;
    reg                     s1_last;

    wire signed [DATA_W-1:0] pre_prev_sel = accept_start ? {DATA_W{1'b0}} : prev_x;

    always @(posedge clk) begin
        if (rst) begin
            prev_x       <= {DATA_W{1'b0}};
            s1_x         <= {DATA_W{1'b0}};
            s1_prev_prod <= 33'sd0;
            s1_idx       <= {ADDR_W{1'b0}};
            s1_valid     <= 1'b0;
            s1_first     <= 1'b0;
            s1_last      <= 1'b0;
            in_cnt       <= {ADDR_W{1'b0}};
            acq_done_in  <= 1'b0;
        end else begin
            s1_valid <= accept_any;
            s1_first <= accept_start;
            s1_last  <= accept_cont && (in_cnt == FRAME_LEN - 1);
            if (accept_any) begin
                s1_x         <= in_sample;
                s1_prev_prod <= pre_prev_sel * $signed({1'b0, preemph_alpha});
                prev_x       <= in_sample;
                s1_idx       <= cur_in_idx;
                if (accept_start) begin
                    in_cnt      <= {{(ADDR_W-1){1'b0}}, 1'b1};
                    acq_done_in <= 1'b0;
                end else if (in_cnt == FRAME_LEN - 1) begin
                    acq_done_in <= 1'b1;
                end else begin
                    in_cnt      <= in_cnt + {{(ADDR_W-1){1'b0}}, 1'b1};
                end
            end else if (state == ST_IDLE) begin
                acq_done_in <= 1'b0;
            end
        end
    end

    // Pipeline Stage P2: pre-emphasis subtraction + saturation, write frame BRAM
    wire signed [17:0] pre_scaled = (s1_prev_prod + 33'sd16384) >>> 15;
    wire signed [17:0] pre_diff   = {{2{s1_x[15]}}, s1_x} - pre_scaled;
    reg  signed [15:0] pre_sat;
    always @(*) begin
        if (pre_diff > 18'sd32767)
            pre_sat = 16'sd32767;
        else if (pre_diff < -18'sd32768)
            pre_sat = -16'sd32768;
        else
            pre_sat = pre_diff[15:0];
    end

    reg [ADDR_W-1:0]        lat_rd_addr;
    reg signed [DATA_W-1:0] frame_rdata;

    always @(posedge clk) begin
        if (s1_valid)
            frame_mem[s1_idx] <= pre_sat;
        frame_rdata <= frame_mem[lat_rd_addr];
    end

    reg signed [15:0] s2_pre;
    reg [15:0]        s2_win_val;
    reg               s2_valid;
    reg               s2_first;
    reg               s2_last;

    always @(posedge clk) begin
        if (rst) begin
            s2_pre     <= 16'sd0;
            s2_win_val <= 16'd0;
            s2_valid   <= 1'b0;
            s2_first   <= 1'b0;
            s2_last    <= 1'b0;
        end else begin
            s2_valid <= s1_valid;
            s2_first <= s1_first;
            s2_last  <= s1_last;
            if (s1_valid) begin
                s2_pre     <= pre_sat;
                s2_win_val <= win_rdata;
            end
        end
    end

    // Pipeline Stage P3: window multiplication
    reg signed [32:0] s3_win_prod;
    reg               s3_valid;
    reg               s3_first;
    reg               s3_last;

    always @(posedge clk) begin
        if (rst) begin
            s3_win_prod <= 33'sd0;
            s3_valid    <= 1'b0;
            s3_first    <= 1'b0;
            s3_last     <= 1'b0;
        end else begin
            s3_valid <= s2_valid;
            s3_first <= s2_first;
            s3_last  <= s2_last;
            if (s2_valid)
                s3_win_prod <= s2_pre * $signed({1'b0, s2_win_val});
        end
    end

    // Pipeline Stage P4: rounded & saturated windowed sample s[n]
    wire signed [17:0] win_rnd = (s3_win_prod + 33'sd16384) >>> 15;
    reg  signed [15:0] win_sat;
    always @(*) begin
        if (win_rnd > 18'sd32767)
            win_sat = 16'sd32767;
        else if (win_rnd < -18'sd32768)
            win_sat = -16'sd32768;
        else
            win_sat = win_rnd[15:0];
    end

    reg signed [15:0] s4_win_s;
    reg               s4_valid;
    reg               s4_first;
    reg               s4_last;

    always @(posedge clk) begin
        if (rst) begin
            s4_win_s <= 16'sd0;
            s4_valid <= 1'b0;
            s4_first <= 1'b0;
            s4_last  <= 1'b0;
        end else begin
            s4_valid <= s3_valid;
            s4_first <= s3_first;
            s4_last  <= s3_last;
            if (s3_valid)
                s4_win_s <= win_sat;
        end
    end

    // =========================================================================
    // Subsystem 2: 13-Lag Parallel Autocorrelation Engine + Block Normalization
    //              + G.729 60 Hz Gaussian Lag-Window Bandwidth Expansion
    // =========================================================================
    // Shift register sr[0..ORDER-1] stores previous ORDER windowed samples
    wire [(ORDER+1)*DATA_W-1:0] sr_tap_flat;
    wire [(ORDER+1)*ACC_W-1:0]  ac_acc_flat;

    reg s5_valid;
    reg s5_first;
    reg s5_last;

    always @(posedge clk) begin
        if (rst) begin
            s5_valid <= 1'b0;
            s5_first <= 1'b0;
            s5_last  <= 1'b0;
        end else begin
            s5_valid <= s4_valid;
            s5_first <= s4_first;
            s5_last  <= s4_last;
        end
    end

    // Lag-0 tap is s4_win_s directly; lags 1..ORDER come from shift register
    assign sr_tap_flat[0 +: DATA_W] = s4_win_s;

    genvar g_sr;
    generate
        for (g_sr = 0; g_sr < ORDER; g_sr = g_sr + 1) begin : gen_sr
            reg signed [DATA_W-1:0] sr_q;
            wire signed [DATA_W-1:0] prev_tap = $signed(sr_tap_flat[g_sr*DATA_W +: DATA_W]);

            always @(posedge clk) begin
                if (rst) begin
                    sr_q <= {DATA_W{1'b0}};
                end else if (s4_valid) begin
                    if (g_sr == 0)
                        sr_q <= s4_win_s;
                    else
                        sr_q <= s4_first ? {DATA_W{1'b0}} : prev_tap;
                end
            end

            assign sr_tap_flat[(g_sr+1)*DATA_W +: DATA_W] = s4_first ? {DATA_W{1'b0}} : sr_q;
        end
    endgenerate

    // 13 parallel 16x16 multipliers + 44-bit accumulators
    genvar g_ac;
    generate
        for (g_ac = 0; g_ac <= ORDER; g_ac = g_ac + 1) begin : gen_ac
            wire signed [DATA_W-1:0] tap_val = $signed(sr_tap_flat[g_ac*DATA_W +: DATA_W]);
            reg  signed [31:0]       ac_prod_q;
            reg  signed [ACC_W-1:0]  ac_acc_q;

            always @(posedge clk) begin
                if (rst) begin
                    ac_prod_q <= 32'sd0;
                    ac_acc_q  <= {ACC_W{1'b0}};
                end else begin
                    if (s4_valid)
                        ac_prod_q <= s4_win_s * tap_val;
                    if (s5_valid) begin
                        if (s5_first)
                            ac_acc_q <= {{(ACC_W-32){ac_prod_q[31]}}, ac_prod_q};
                        else
                            ac_acc_q <= ac_acc_q + {{(ACC_W-32){ac_prod_q[31]}}, ac_prod_q};
                    end
                end
            end

            assign ac_acc_flat[g_ac*ACC_W +: ACC_W] = ac_acc_q;
        end
    endgenerate

    wire [ACC_W-1:0] ac_acc_0 = ac_acc_flat[0 +: ACC_W];

    // Block-exponent normalization (CLZ in 2 pipeline stages -> shift into 26-bit Q1.24)
    reg [ACC_W-1:0]  r0_adj_reg;
    reg [3:0]        clz_chunk_v;
    reg [3:0]        clz_pos0, clz_pos1, clz_pos2, clz_pos3;
    reg signed [5:0] norm_sh;
    reg [4:0]        norm_rshift;
    reg [4:0]        norm_lshift;
    reg              norm_is_rshift;

    // Helper combinational priority encoders for four 11-bit slices of 44-bit r0_adj_reg
    function [4:0] enc11;
        input [10:0] bits;
        begin
            if      (bits[10]) enc11 = {1'b1, 4'd10};
            else if (bits[9])  enc11 = {1'b1, 4'd9};
            else if (bits[8])  enc11 = {1'b1, 4'd8};
            else if (bits[7])  enc11 = {1'b1, 4'd7};
            else if (bits[6])  enc11 = {1'b1, 4'd6};
            else if (bits[5])  enc11 = {1'b1, 4'd5};
            else if (bits[4])  enc11 = {1'b1, 4'd4};
            else if (bits[3])  enc11 = {1'b1, 4'd3};
            else if (bits[2])  enc11 = {1'b1, 4'd2};
            else if (bits[1])  enc11 = {1'b1, 4'd1};
            else if (bits[0])  enc11 = {1'b1, 4'd0};
            else               enc11 = {1'b0, 4'd0};
        end
    endfunction

    wire [4:0] e3 = enc11(r0_adj_reg[43:33]);
    wire [4:0] e2 = enc11(r0_adj_reg[32:22]);
    wire [4:0] e1 = enc11(r0_adj_reg[21:11]);
    wire [4:0] e0 = enc11(r0_adj_reg[10:0]);

    reg [5:0] msb_pos_comb;
    always @(*) begin
        if      (clz_chunk_v[3]) msb_pos_comb = 6'd33 + {2'd0, clz_pos3};
        else if (clz_chunk_v[2]) msb_pos_comb = 6'd22 + {2'd0, clz_pos2};
        else if (clz_chunk_v[1]) msb_pos_comb = 6'd11 + {2'd0, clz_pos1};
        else                     msb_pos_comb = {2'd0, clz_pos0};
    end

    always @(posedge clk) begin
        if (rst) begin
            r0_adj_reg     <= {ACC_W{1'b0}};
            clz_chunk_v    <= 4'd0;
            clz_pos0       <= 4'd0;
            clz_pos1       <= 4'd0;
            clz_pos2       <= 4'd0;
            clz_pos3       <= 4'd0;
            norm_sh        <= 6'sd0;
            norm_rshift    <= 5'd0;
            norm_lshift    <= 5'd0;
            norm_is_rshift <= 1'b1;
        end else begin
            if (state == ST_NORM_CLZ1) begin
                r0_adj_reg <= ac_acc_0 + {{(ACC_W-16){1'b0}}, noise_floor}
                              + (bw_exp_en ? (ac_acc_0 >> 12) : {ACC_W{1'b0}});
            end
            if (state == ST_NORM_CLZ2) begin
                clz_chunk_v <= {e3[4], e2[4], e1[4], e0[4]};
                clz_pos3    <= e3[3:0];
                clz_pos2    <= e2[3:0];
                clz_pos1    <= e1[3:0];
                clz_pos0    <= e0[3:0];
            end
            if (state == ST_NORM_CLZ3) begin
                if (msb_pos_comb >= 6'd23) begin
                    norm_is_rshift <= 1'b1;
                    norm_rshift    <= msb_pos_comb - 6'd23;
                    norm_lshift    <= 5'd0;
                    norm_sh        <= $signed({1'b0, msb_pos_comb}) - 7'sd23;
                end else begin
                    norm_is_rshift <= 1'b0;
                    norm_rshift    <= 5'd0;
                    norm_lshift    <= 6'd23 - msb_pos_comb;
                    norm_sh        <= $signed({1'b0, msb_pos_comb}) - 7'sd23;
                end
            end
        end
    end

    // Parallel normalization shift + G.729 60 Hz Gaussian lag-window bandwidth expansion
    // Rn[0..ORDER] stored in 26-bit signed Q1.24 (Rn[0] in [2^23, 2^24-1])
    wire [(ORDER+1)*26-1:0] rn_flat;

    // Exact G.729 60 Hz Gaussian lag-window coefficients at fs=8 kHz (Q1.15, 32768 = 1.0)
    function [15:0] g729_lag_w;
        input [3:0] lag;
        begin
            case (lag)
                4'd1:  g729_lag_w = 16'd32732;
                4'd2:  g729_lag_w = 16'd32623;
                4'd3:  g729_lag_w = 16'd32442;
                4'd4:  g729_lag_w = 16'd32191;
                4'd5:  g729_lag_w = 16'd31871;
                4'd6:  g729_lag_w = 16'd31484;
                4'd7:  g729_lag_w = 16'd31033;
                4'd8:  g729_lag_w = 16'd30520;
                4'd9:  g729_lag_w = 16'd29950;
                4'd10: g729_lag_w = 16'd29324;
                4'd11: g729_lag_w = 16'd28649;
                4'd12: g729_lag_w = 16'd27926;
                default: g729_lag_w = 16'd32768;
            endcase
        end
    endfunction

    genvar g_rn;
    generate
        for (g_rn = 0; g_rn <= ORDER; g_rn = g_rn + 1) begin : gen_rn
            wire signed [ACC_W-1:0] raw_in = (g_rn == 0) ? $signed(r0_adj_reg)
                                                         : $signed(ac_acc_flat[g_rn*ACC_W +: ACC_W]);
            wire signed [ACC_W-1:0] shifted_val = norm_is_rshift ? (raw_in >>> norm_rshift)
                                                                 : (raw_in <<< norm_lshift);
            reg signed [25:0] rn_raw_q;
            reg signed [25:0] rn_q;

            if (g_rn == 0) begin : gen_rn0
                always @(posedge clk) begin
                    if (rst) begin
                        rn_raw_q <= 26'sd0;
                        rn_q     <= 26'sd0;
                    end else begin
                        if (state == ST_NORM_SHIFT)
                            rn_raw_q <= shifted_val[25:0];
                        if (state == ST_BW_EXP2)
                            rn_q <= rn_raw_q;
                    end
                end
            end else begin : gen_rnm
                localparam [3:0] LAG_ID = g_rn;
                wire [16:0] lag_coeff = bw_exp_en ? {1'b0, g729_lag_w(LAG_ID)} : 17'd32768;
                reg signed [42:0] bw_prod_q;
                wire signed [27:0] bw_rnd = (bw_prod_q + 43'sd16384) >>> 15;

                always @(posedge clk) begin
                    if (rst) begin
                        rn_raw_q  <= 26'sd0;
                        bw_prod_q <= 43'sd0;
                        rn_q      <= 26'sd0;
                    end else begin
                        if (state == ST_NORM_SHIFT)
                            rn_raw_q <= shifted_val[25:0];
                        if (state == ST_BW_EXP1)
                            bw_prod_q <= rn_raw_q * $signed({1'b0, lag_coeff});
                        if (state == ST_BW_EXP2)
                            rn_q <= bw_rnd[25:0];
                    end
                end
            end

            assign rn_flat[g_rn*26 +: 26] = rn_q;
        end
    endgenerate

    // =========================================================================
    // Subsystem 3: Exact Fixed-Point Levinson-Durbin Recursion Engine (m=1..12)
    // =========================================================================
    reg [3:0]          m_reg;          // Current Levinson order (1..ORDER)
    reg [25:0]         e_cur;          // Prediction error energy E_{m-1} (Q1.24 unsigned)
    reg signed [17:0]  k_cur_q17;      // Current k_m in Q1.17 signed
    reg signed [15:0]  k_cur_q15;      // Current k_m in Q1.15 signed
    reg                ld_clear;       // Pulse to zero a_cur and k_reg

    wire [ORDER*22-1:0] a_cur_flat;    // Internal a_cur[1..ORDER] in 22-bit signed Q4.17
    wire [ORDER*16-1:0] k_reg_flat;    // Stored reflection coeffs k_reg[1..ORDER] in Q1.15

    // Parallel inner-product multipliers (ORDER-1 = 11 lanes, j = 1..11)
    // Computes prod[j] = a_cur[j] * Rn[m - j] for j < m
    wire [(ORDER-1)*48-1:0] ip_prod_flat;

    genvar g_ip;
    generate
        for (g_ip = 1; g_ip < ORDER; g_ip = g_ip + 1) begin : gen_ld_ip
            localparam [3:0] J_ID = g_ip;
            wire signed [21:0] a_j = $signed(a_cur_flat[(g_ip-1)*22 +: 22]);
            reg  signed [25:0] rn_mj_sel;
            integer ri;

            always @(*) begin
                rn_mj_sel = 26'sd0;
                if (m_reg > J_ID) begin
                    for (ri = 1; ri < ORDER; ri = ri + 1) begin
                        if ((m_reg - J_ID) == ri[3:0])
                            rn_mj_sel = $signed(rn_flat[ri*26 +: 26]);
                    end
                end
            end

            reg signed [47:0] ip_prod_q;
            always @(posedge clk) begin
                if (rst)
                    ip_prod_q <= 48'sd0;
                else if (state == ST_LD_IP1)
                    ip_prod_q <= a_j * rn_mj_sel;
            end

            assign ip_prod_flat[(g_ip-1)*48 +: 48] = ip_prod_q;
        end
    endgenerate

    // Pipelined adder tree for 11 inner-product terms (ST_LD_IP2 -> ST_LD_IP3 -> ST_LD_IP4)
    reg signed [49:0] ip_s6_0, ip_s6_1, ip_s6_2, ip_s6_3, ip_s6_4, ip_s6_5;
    reg signed [50:0] ip_s3_0, ip_s3_1, ip_s3_2;
    reg signed [35:0] num_reg;

    wire signed [47:0] ip_p0  = $signed(ip_prod_flat[0*48 +: 48]);
    wire signed [47:0] ip_p1  = $signed(ip_prod_flat[1*48 +: 48]);
    wire signed [47:0] ip_p2  = $signed(ip_prod_flat[2*48 +: 48]);
    wire signed [47:0] ip_p3  = $signed(ip_prod_flat[3*48 +: 48]);
    wire signed [47:0] ip_p4  = $signed(ip_prod_flat[4*48 +: 48]);
    wire signed [47:0] ip_p5  = $signed(ip_prod_flat[5*48 +: 48]);
    wire signed [47:0] ip_p6  = $signed(ip_prod_flat[6*48 +: 48]);
    wire signed [47:0] ip_p7  = $signed(ip_prod_flat[7*48 +: 48]);
    wire signed [47:0] ip_p8  = $signed(ip_prod_flat[8*48 +: 48]);
    wire signed [47:0] ip_p9  = $signed(ip_prod_flat[9*48 +: 48]);
    wire signed [47:0] ip_p10 = $signed(ip_prod_flat[10*48 +: 48]);

    // Select Rn[m_reg] for num_m = Rn[m] - sum
    reg signed [25:0] rn_m_sel;
    integer rm_i;
    always @(*) begin
        rn_m_sel = 26'sd0;
        for (rm_i = 1; rm_i <= ORDER; rm_i = rm_i + 1) begin
            if (m_reg == rm_i[3:0])
                rn_m_sel = $signed(rn_flat[rm_i*26 +: 26]);
        end
    end

    wire signed [51:0] ip_total  = {{1{ip_s3_0[50]}}, ip_s3_0}
                                 + {{1{ip_s3_1[50]}}, ip_s3_1}
                                 + {{1{ip_s3_2[50]}}, ip_s3_2};
    wire signed [51:0] ip_scaled = (ip_total + 52'sd65536) >>> 17;

    always @(posedge clk) begin
        if (rst) begin
            ip_s6_0 <= 50'sd0; ip_s6_1 <= 50'sd0; ip_s6_2 <= 50'sd0;
            ip_s6_3 <= 50'sd0; ip_s6_4 <= 50'sd0; ip_s6_5 <= 50'sd0;
            ip_s3_0 <= 51'sd0; ip_s3_1 <= 51'sd0; ip_s3_2 <= 51'sd0;
            num_reg <= 36'sd0;
        end else begin
            if (state == ST_LD_IP2) begin
                ip_s6_0 <= {{2{ip_p0[47]}}, ip_p0} + {{2{ip_p1[47]}}, ip_p1};
                ip_s6_1 <= {{2{ip_p2[47]}}, ip_p2} + {{2{ip_p3[47]}}, ip_p3};
                ip_s6_2 <= {{2{ip_p4[47]}}, ip_p4} + {{2{ip_p5[47]}}, ip_p5};
                ip_s6_3 <= {{2{ip_p6[47]}}, ip_p6} + {{2{ip_p7[47]}}, ip_p7};
                ip_s6_4 <= {{2{ip_p8[47]}}, ip_p8} + {{2{ip_p9[47]}}, ip_p9};
                ip_s6_5 <= {{2{ip_p10[47]}}, ip_p10};
            end
            if (state == ST_LD_IP3) begin
                ip_s3_0 <= {{1{ip_s6_0[49]}}, ip_s6_0} + {{1{ip_s6_1[49]}}, ip_s6_1};
                ip_s3_1 <= {{1{ip_s6_2[49]}}, ip_s6_2} + {{1{ip_s6_3[49]}}, ip_s6_3};
                ip_s3_2 <= {{1{ip_s6_4[49]}}, ip_s6_4} + {{1{ip_s6_5[49]}}, ip_s6_5};
            end
            if (state == ST_LD_IP4) begin
                num_reg <= {{10{rn_m_sel[25]}}, rn_m_sel} - ip_scaled[35:0];
            end
        end
    end

    // Multi-cycle Iterative Signed Restoring Divider: k_m = num_reg / e_cur
    reg        div_sign;
    reg [25:0] div_rem;
    reg [25:0] div_den;
    reg [17:0] div_quot;
    reg [4:0]  div_cnt;

    wire [35:0] num_abs_comb  = num_reg[35] ? (~num_reg + 36'd1) : num_reg;
    wire        div_unstable  = (e_cur == 26'd0) || (num_abs_comb >= {10'd0, e_cur});
    wire [26:0] div_rem_shift = {div_rem, 1'b0};
    wire        div_ge        = (div_rem_shift >= {1'b0, div_den});

    wire [18:0] q17_rnd_tmp = ({1'b0, div_quot} + 19'd1) >> 1;
    wire [16:0] q17_mag     = (q17_rnd_tmp >= 19'd131072) ? 17'd131071 : q17_rnd_tmp[16:0];
    wire [18:0] q15_rnd_tmp = ({1'b0, div_quot} + 19'd4) >> 3;
    wire [14:0] q15_mag     = (q15_rnd_tmp >= 19'd32768) ? 15'd32767 : q15_rnd_tmp[14:0];

    always @(posedge clk) begin
        if (rst) begin
            div_sign  <= 1'b0;
            div_rem   <= 26'd0;
            div_den   <= 26'd0;
            div_quot  <= 18'd0;
            div_cnt   <= 5'd0;
            k_cur_q17 <= 18'sd0;
            k_cur_q15 <= 16'sd0;
        end else begin
            if (state == ST_LD_DIV_INIT) begin
                div_sign <= num_reg[35];
                div_rem  <= num_abs_comb[25:0];
                div_den  <= e_cur;
                div_quot <= 18'd0;
                div_cnt  <= 5'd18;
            end else if (state == ST_LD_DIV_RUN) begin
                if (div_ge) begin
                    div_rem  <= div_rem_shift - {1'b0, div_den};
                    div_quot <= {div_quot[16:0], 1'b1};
                end else begin
                    div_rem  <= div_rem_shift[25:0];
                    div_quot <= {div_quot[16:0], 1'b0};
                end
                div_cnt <= div_cnt - 5'd1;
            end else if (state == ST_LD_DIV_DONE) begin
                k_cur_q17 <= div_sign ? -$signed({1'b0, q17_mag}) : $signed({1'b0, q17_mag});
                k_cur_q15 <= div_sign ? -$signed({1'b0, q15_mag}) : $signed({1'b0, q15_mag});
            end
        end
    end

    // Parallel Order-Update Bank: a_m[j] = a_{m-1}[j] - k_m * a_{m-1}[m-j] (j < m),
    //                             a_m[m] = k_m, and stored k_reg[m] = k_cur_q15
    genvar g_upd;
    generate
        for (g_upd = 1; g_upd <= ORDER; g_upd = g_upd + 1) begin : gen_ld_upd
            localparam [3:0] U_ID = g_upd;
            reg signed [21:0] a_q;
            reg signed [15:0] k_q;

            if (g_upd < ORDER) begin : gen_upd_mul
                reg signed [21:0] a_rev_sel;
                integer ai;
                always @(*) begin
                    a_rev_sel = 22'sd0;
                    if (m_reg > U_ID) begin
                        for (ai = 1; ai < ORDER; ai = ai + 1) begin
                            if ((m_reg - U_ID) == ai[3:0])
                                a_rev_sel = $signed(a_cur_flat[(ai-1)*22 +: 22]);
                        end
                    end
                end

                reg signed [39:0] upd_prod_q;
                wire signed [22:0] upd_term = (upd_prod_q + 40'sd65536) >>> 17;
                wire signed [23:0] a_sub    = {{2{a_q[21]}}, a_q} - {{1{upd_term[22]}}, upd_term};

                reg signed [21:0] a_sat;
                always @(*) begin
                    if (a_sub > 24'sd2097151)
                        a_sat = 22'sd2097151;
                    else if (a_sub < -24'sd2097152)
                        a_sat = -22'sd2097152;
                    else
                        a_sat = a_sub[21:0];
                end

                always @(posedge clk) begin
                    if (rst || ld_clear) begin
                        upd_prod_q <= 40'sd0;
                        a_q        <= 22'sd0;
                        k_q        <= 16'sd0;
                    end else begin
                        if (state == ST_LD_UPD1)
                            upd_prod_q <= k_cur_q17 * a_rev_sel;
                        if (state == ST_LD_UPD2) begin
                            if (m_reg > U_ID)
                                a_q <= a_sat;
                            else if (m_reg == U_ID) begin
                                a_q <= {{4{k_cur_q17[17]}}, k_cur_q17};
                                k_q <= k_cur_q15;
                            end
                        end
                    end
                end
            end else begin : gen_upd_last
                always @(posedge clk) begin
                    if (rst || ld_clear) begin
                        a_q <= 22'sd0;
                        k_q <= 16'sd0;
                    end else if (state == ST_LD_UPD2 && m_reg == U_ID) begin
                        a_q <= {{4{k_cur_q17[17]}}, k_cur_q17};
                        k_q <= k_cur_q15;
                    end
                end
            end

            assign a_cur_flat[(g_upd-1)*22 +: 22] = a_q;
            assign k_reg_flat[(g_upd-1)*16 +: 16] = k_q;
        end
    endgenerate

    // Error Energy Update: E_m = E_{m-1} * (1 - k_m^2) (2 pipelined multipliers)
    reg signed [35:0] k_sq_reg;
    reg signed [18:0] one_minus_k2_reg;
    reg signed [45:0] e_prod_reg;

    wire signed [18:0] k_sq_q17     = (k_sq_reg + 36'sd65536) >>> 17;
    wire signed [18:0] omk2_raw     = 19'sd131072 - k_sq_q17;
    wire signed [18:0] omk2_clamped = (omk2_raw < 19'sd0) ? 19'sd0 : omk2_raw;
    wire signed [28:0] e_next_rnd   = (e_prod_reg + 46'sd65536) >>> 17;
    wire [25:0]        e_next_val   = (e_next_rnd < 29'sd0) ? 26'd0 : e_next_rnd[25:0];

    always @(posedge clk) begin
        if (rst) begin
            k_sq_reg         <= 36'sd0;
            one_minus_k2_reg <= 19'sd0;
            e_prod_reg       <= 46'sd0;
        end else begin
            if (state == ST_LD_UPD1)
                k_sq_reg <= k_cur_q17 * k_cur_q17;
            if (state == ST_LD_UPD2)
                one_minus_k2_reg <= omk2_clamped;
            if (state == ST_LD_UPD3)
                e_prod_reg <= $signed({1'b0, e_cur}) * one_minus_k2_reg;
        end
    end

    // Coefficient Readout Mux (streams m = 1..ORDER in ST_COEFF_OUT)
    reg [3:0] out_idx;
    reg signed [15:0] out_k_sel;
    reg signed [21:0] out_a_sel;
    integer oi;

    always @(*) begin
        out_k_sel = 16'sd0;
        out_a_sel = 22'sd0;
        for (oi = 1; oi <= ORDER; oi = oi + 1) begin
            if (out_idx == oi[3:0]) begin
                out_k_sel = $signed(k_reg_flat[(oi-1)*16 +: 16]);
                out_a_sel = $signed(a_cur_flat[(oi-1)*22 +: 22]);
            end
        end
    end

    // Round Q4.17 internal a_cur to 16-bit signed Q3.12 with saturation
    wire signed [21:0] out_a_rnd = (out_a_sel + 22'sd16) >>> 5;
    reg  signed [15:0] out_a_sat;
    always @(*) begin
        if (out_a_rnd > 22'sd32767)
            out_a_sat = 16'sd32767;
        else if (out_a_rnd < -22'sd32768)
            out_a_sat = -16'sd32768;
        else
            out_a_sat = out_a_rnd[15:0];
    end

    // =========================================================================
    // Subsystem 4: 12-Stage Pipelined Parallel Lattice Analysis (Inverse) Filter
    //   f_m[n] = f_{m-1}[n]   - k_m * b_{m-1}[n-1]
    //   b_m[n] = b_{m-1}[n-1] - k_m * f_{m-1}[n]
    //   24 multipliers (2 per stage), 1 sample/cycle throughput, 24-cycle latency
    // =========================================================================
    reg               lat_clear;
    reg               lat_rd_active;
    reg               lat_in_v;
    reg [ADDR_W-1:0]  res_out_cnt;

    wire [(ORDER+1)*20-1:0] lat_f_flat;
    wire [(ORDER+1)*20-1:0] lat_bdly_flat;
    wire [ORDER:0]          lat_v_bus;

    // Stage 0: capture pre-emphasized speech sample from frame_mem into 20-bit signed
    reg signed [19:0] f0_q, b0_q, b0_dly_q;
    reg               v0_q;

    always @(posedge clk) begin
        if (rst || lat_clear) begin
            f0_q     <= 20'sd0;
            b0_q     <= 20'sd0;
            b0_dly_q <= 20'sd0;
            v0_q     <= 1'b0;
        end else begin
            v0_q <= lat_in_v;
            if (lat_in_v) begin
                f0_q <= {{4{frame_rdata[15]}}, frame_rdata};
                b0_q <= {{4{frame_rdata[15]}}, frame_rdata};
            end
            if (v0_q)
                b0_dly_q <= b0_q;
        end
    end

    assign lat_f_flat[0 +: 20]    = f0_q;
    assign lat_bdly_flat[0 +: 20] = b0_dly_q;
    assign lat_v_bus[0]           = v0_q;

    genvar g_lat;
    generate
        for (g_lat = 1; g_lat <= ORDER; g_lat = g_lat + 1) begin : gen_lat
            wire signed [19:0] f_in    = $signed(lat_f_flat[(g_lat-1)*20 +: 20]);
            wire signed [19:0] bdly_in = $signed(lat_bdly_flat[(g_lat-1)*20 +: 20]);
            wire               v_in    = lat_v_bus[g_lat-1];
            wire signed [15:0] k_stage = $signed(k_reg_flat[(g_lat-1)*16 +: 16]);

            // Pipe stage A: multiply k_m * b_{m-1}[n-1] and k_m * f_{m-1}[n]
            reg signed [35:0] kf_prod_q;
            reg signed [35:0] kb_prod_q;
            reg signed [19:0] f_pipe_q;
            reg signed [19:0] b_pipe_q;
            reg               v_pipe_q;

            // Pipe stage B: subtract, saturate to 20-bit, and maintain 1-sample delay b_dly
            wire signed [20:0] kf_term = (kf_prod_q + 36'sd16384) >>> 15;
            wire signed [20:0] kb_term = (kb_prod_q + 36'sd16384) >>> 15;
            wire signed [21:0] f_sub   = {{2{f_pipe_q[19]}}, f_pipe_q} - {{1{kf_term[20]}}, kf_term};
            wire signed [21:0] b_sub   = {{2{b_pipe_q[19]}}, b_pipe_q} - {{1{kb_term[20]}}, kb_term};

            reg signed [19:0] f_sat, b_sat;
            always @(*) begin
                if (f_sub > 22'sd524287)       f_sat = 20'sd524287;
                else if (f_sub < -22'sd524288) f_sat = -20'sd524288;
                else                           f_sat = f_sub[19:0];

                if (b_sub > 22'sd524287)       b_sat = 20'sd524287;
                else if (b_sub < -22'sd524288) b_sat = -20'sd524288;
                else                           b_sat = b_sub[19:0];
            end

            reg signed [19:0] f_q, b_q, b_dly_q;
            reg               v_q;

            always @(posedge clk) begin
                if (rst || lat_clear) begin
                    kf_prod_q <= 36'sd0;
                    kb_prod_q <= 36'sd0;
                    f_pipe_q  <= 20'sd0;
                    b_pipe_q  <= 20'sd0;
                    v_pipe_q  <= 1'b0;
                    f_q       <= 20'sd0;
                    b_q       <= 20'sd0;
                    b_dly_q   <= 20'sd0;
                    v_q       <= 1'b0;
                end else begin
                    v_pipe_q <= v_in;
                    if (v_in) begin
                        kf_prod_q <= k_stage * bdly_in;
                        kb_prod_q <= k_stage * f_in;
                        f_pipe_q  <= f_in;
                        b_pipe_q  <= bdly_in;
                    end

                    v_q <= v_pipe_q;
                    if (v_pipe_q) begin
                        f_q <= f_sat;
                        b_q <= b_sat;
                    end
                    if (v_q)
                        b_dly_q <= b_q;
                end
            end

            assign lat_f_flat[g_lat*20 +: 20]    = f_q;
            assign lat_bdly_flat[g_lat*20 +: 20] = b_dly_q;
            assign lat_v_bus[g_lat]              = v_q;
        end
    endgenerate

    // Saturate final lattice forward error f_12[n] to 16-bit signed residual output
    wire signed [19:0] lat_final_f = $signed(lat_f_flat[ORDER*20 +: 20]);
    wire               lat_final_v = lat_v_bus[ORDER];

    reg signed [15:0] res_sat_comb;
    always @(*) begin
        if (lat_final_f > 20'sd32767)
            res_sat_comb = 16'sd32767;
        else if (lat_final_f < -20'sd32768)
            res_sat_comb = -16'sd32768;
        else
            res_sat_comb = lat_final_f[15:0];
    end

    // =========================================================================
    // Main Control FSM
    // =========================================================================
    always @(posedge clk) begin
        if (rst) begin
            state         <= ST_IDLE;
            m_reg         <= 4'd1;
            e_cur         <= 26'd0;
            ld_clear      <= 1'b0;
            lat_clear     <= 1'b0;
            lat_rd_active <= 1'b0;
            lat_rd_addr   <= {ADDR_W{1'b0}};
            lat_in_v      <= 1'b0;
            res_out_cnt   <= {ADDR_W{1'b0}};
            out_idx       <= 4'd1;
            coeff_valid   <= 1'b0;
            coeff_idx     <= 4'd0;
            coeff_k       <= 16'sd0;
            coeff_a       <= 16'sd0;
            err_energy    <= 24'd0;
            err_exp       <= 6'sd0;
            unstable      <= 1'b0;
            frame_done    <= 1'b0;
            res_sample    <= {DATA_W{1'b0}};
            res_valid     <= 1'b0;
        end else begin
            // Default single-cycle pulses
            ld_clear    <= 1'b0;
            lat_clear   <= 1'b0;
            coeff_valid <= 1'b0;
            frame_done  <= 1'b0;
            res_valid   <= lat_final_v;
            if (lat_final_v)
                res_sample <= res_sat_comb;

            case (state)
                ST_IDLE: begin
                    lat_rd_active <= 1'b0;
                    lat_in_v      <= 1'b0;
                    if (in_valid && in_frame_start) begin
                        unstable <= 1'b0;
                        state    <= ST_ACQUIRE;
                    end
                end

                ST_ACQUIRE: begin
                    if (s5_valid && s5_last) begin
                        ld_clear <= 1'b1;
                        state    <= ST_NORM_CLZ1;
                    end
                end

                ST_NORM_CLZ1: begin
                    if (ac_acc_0 == {ACC_W{1'b0}}) begin
                        // Pure silence guard: zero coefficients, zero energy, stable
                        err_energy <= 24'd0;
                        err_exp    <= 6'sd0;
                        unstable   <= 1'b0;
                        out_idx    <= 4'd1;
                        state      <= ST_COEFF_OUT;
                    end else begin
                        state <= ST_NORM_CLZ2;
                    end
                end

                ST_NORM_CLZ2:  state <= ST_NORM_CLZ3;
                ST_NORM_CLZ3:  state <= ST_NORM_SHIFT;
                ST_NORM_SHIFT: state <= ST_BW_EXP1;
                ST_BW_EXP1:    state <= ST_BW_EXP2;

                ST_BW_EXP2: begin
                    // rn_q[0] latches rn_raw_q[0] on this posedge, so preload e_cur on next cycle?
                    // Note: rn_raw_q[0] is already valid here, so load e_cur directly from rn_flat[25:0]
                    // via an extra-safe direct wire: use state transition to ST_LD_IP1 after loading e_cur.
                    m_reg <= 4'd1;
                    state <= ST_LD_IP1;
                end

                ST_LD_IP1: begin
                    if (m_reg == 4'd1)
                        e_cur <= rn_flat[25:0];
                    state <= ST_LD_IP2;
                end

                ST_LD_IP2: state <= ST_LD_IP3;
                ST_LD_IP3: state <= ST_LD_IP4;
                ST_LD_IP4: state <= ST_LD_DIV_INIT;

                ST_LD_DIV_INIT: begin
                    if (div_unstable) begin
                        unstable   <= 1'b1;
                        err_energy <= e_cur[23:0];
                        err_exp    <= norm_sh;
                        out_idx    <= 4'd1;
                        state      <= ST_COEFF_OUT;
                    end else begin
                        state <= ST_LD_DIV_RUN;
                    end
                end

                ST_LD_DIV_RUN: begin
                    if (div_cnt == 5'd1)
                        state <= ST_LD_DIV_DONE;
                end

                ST_LD_DIV_DONE: state <= ST_LD_UPD1;
                ST_LD_UPD1:     state <= ST_LD_UPD2;
                ST_LD_UPD2:     state <= ST_LD_UPD3;
                ST_LD_UPD3:     state <= ST_LD_UPD4;

                ST_LD_UPD4: begin
                    e_cur <= e_next_val;
                    if (m_reg == ORDER[3:0]) begin
                        err_energy <= e_next_val[23:0];
                        err_exp    <= norm_sh;
                        out_idx    <= 4'd1;
                        state      <= ST_COEFF_OUT;
                    end else begin
                        m_reg <= m_reg + 4'd1;
                        state <= ST_LD_IP1;
                    end
                end

                ST_COEFF_OUT: begin
                    coeff_valid <= 1'b1;
                    coeff_idx   <= out_idx;
                    coeff_k     <= out_k_sel;
                    coeff_a     <= out_a_sat;
                    if (out_idx == ORDER[3:0]) begin
                        lat_clear     <= 1'b1;
                        lat_rd_addr   <= {ADDR_W{1'b0}};
                        lat_rd_active <= 1'b1;
                        lat_in_v      <= 1'b0;
                        res_out_cnt   <= {ADDR_W{1'b0}};
                        state         <= ST_LATTICE;
                    end else begin
                        out_idx <= out_idx + 4'd1;
                    end
                end

                ST_LATTICE: begin
                    lat_in_v <= lat_rd_active;
                    if (lat_rd_active) begin
                        if (lat_rd_addr == FRAME_LEN - 1)
                            lat_rd_active <= 1'b0;
                        else
                            lat_rd_addr <= lat_rd_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                    end

                    if (lat_final_v) begin
                        if (res_out_cnt == FRAME_LEN - 1) begin
                            frame_done <= 1'b1;
                            state      <= ST_IDLE;
                        end else begin
                            res_out_cnt <= res_out_cnt + {{(ADDR_W-1){1'b0}}, 1'b1};
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
