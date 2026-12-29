`timescale 1ns/1ps

// =============================================================================
// ambisonic_hoa_dec.v
// 3rd-Order Higher-Order Ambisonics (HOA, 16 ACN/SN3D channels) Dual-Band
// 3D Spatial Audio Decoder to 12-Speaker 3D Dome/Rig in 24-bit Q1.23 Audio.
//
// Four pipelined heterogeneous audio DSP subsystems:
//   1. Dual-Band Linkwitz-Riley 2nd-Order (LR2) Crossover Bank (16 HOA ch):
//      Direct Form II Transposed biquads with 32-bit Q4.28 per-channel state
//      in synchronous BRAM and runtime-programmable 24-bit Q2.22 coefficients
//      (reset default: 700 Hz @ 48 kHz, inverted HP polarity for exact flat
//      all-pass sum |H_LP + H_HP| = 1).
//   2. Dual-Band Spherical-Harmonic Decoding Matrix Engine (Basic LF + max-rE
//      HF): 12 speakers x 16 HOA channels (192 signed 24x18 DSP multipliers),
//      multi-preset (8 presets x 2 bands) synchronous coefficient BRAMs,
//      2-stage pipelined pairwise-pre-add accumulator trees, LF+HF recombination
//      with 35-bit Q8.27 guard accumulation, rounding, and saturation.
//   3. Per-Speaker Fractional/Integer Delay-Line Alignment & Distance Trim:
//      12 parallel synchronous circular delay BRAMs (256 x 24-bit per speaker)
//      with Q0.8 linear fractional-sample interpolation and Q2.16 per-speaker
//      rig distance attenuation/trim multipliers.
//   4. Per-Speaker Envelope Follower & Soft-Knee Peak Limiter:
//      12 parallel fast-attack / slow-release IIR peak envelope detectors,
//      programmable 64-entry piecewise-linear interpolated soft-knee gain LUTs
//      in synchronous BRAM, smooth gain application, per-speaker clip/limit
//      telemetry mask, and 12-speaker channel-interleaved output serializer.
//
// Configuration Port (cfg_we, cfg_sel[2:0], cfg_addr[8:0], cfg_data[23:0]):
//   cfg_sel = 0 : LR2 crossover coeffs (Q2.22): addr 0..2=lp_b0..b2,
//                 3..5=hp_b0..b2, 6=a1, 7=a2
//   cfg_sel = 1 : LF decoding matrix D_LF[s,c] (Q2.16 in cfg_data[17:0]),
//                 cfg_addr = {1'b0, spk[3:0], ch[3:0]} -> active wr_preset
//   cfg_sel = 2 : HF decoding matrix D_HF[s,c] (Q2.16 in cfg_data[17:0]),
//                 cfg_addr = {1'b0, spk[3:0], ch[3:0]} -> active wr_preset
//   cfg_sel = 3 : Per-speaker delay (cfg_addr[3:0]=spk):
//                 cfg_data[7:0]=int_delay (0..255), cfg_data[15:8]=frac (Q0.8)
//   cfg_sel = 4 : Limiter & control regs:
//                 addr 0 = lim_thresh (unsigned Q1.23)
//                 addr 1 = lim_atk    (unsigned Q0.18 in cfg_data[17:0])
//                 addr 2 = lim_rel    (unsigned Q0.18 in cfg_data[17:0])
//                 addr 3 = lim_enable (cfg_data[0])
//                 addr 4 = preset cfg ({cfg_data[6:4]=wr_preset, [2:0]=act_preset})
//   cfg_sel = 5 : Soft-knee gain LUT (cfg_addr[5:0]=0..63, cfg_data[17:0]=Q1.17)
//                 broadcast write to all speakers
//   cfg_sel = 6 : Per-speaker distance trim (cfg_addr[3:0]=spk,
//                 cfg_data[17:0]=signed Q2.16, default +1.0 = 18'h10000)
// =============================================================================

module ambisonic_hoa_dec #(
    parameter N_HOA       = 16,
    parameter N_SPK       = 12,
    parameter DELAY_DEPTH = 256,
    parameter N_PRESETS   = 8
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // Narrow channel-interleaved 24-bit Q1.23 HOA input stream
    input  wire [3:0]             in_ch,
    input  wire signed [23:0]     in_sample,
    input  wire                   in_valid,
    input  wire                   in_frame_start,

    // Narrow coefficient / delay / limiter configuration load port
    input  wire                   cfg_we,
    input  wire [2:0]             cfg_sel,
    input  wire [8:0]             cfg_addr,
    input  wire [23:0]            cfg_data,

    // Narrow channel-interleaved 24-bit Q1.23 speaker output stream
    output reg  [3:0]             out_spk,
    output reg  signed [23:0]     out_sample,
    output reg                    out_valid,
    output reg  [N_SPK-1:0]       out_clip_mask
);

    // -------------------------------------------------------------------------
    // Elaboration-time width localparams (pure Verilog-2005, no / or %)
    // -------------------------------------------------------------------------
    localparam CH_W = (N_HOA <= 2) ? 1 :
                      (N_HOA <= 4) ? 2 :
                      (N_HOA <= 8) ? 3 : 4;
    localparam DEL_W = (DELAY_DEPTH <= 16)  ? 4 :
                       (DELAY_DEPTH <= 32)  ? 5 :
                       (DELAY_DEPTH <= 64)  ? 6 :
                       (DELAY_DEPTH <= 128) ? 7 :
                       (DELAY_DEPTH <= 256) ? 8 : 9;
    localparam PRESET_W = (N_PRESETS <= 2) ? 1 :
                          (N_PRESETS <= 4) ? 2 : 3;
    localparam COEFF_DEPTH = 2 * N_PRESETS;
    localparam HALF_HOA = N_HOA >> 1;

    // Default 700 Hz @ 48 kHz LR2 Crossover coefficients in Q2.22
    // (HP polarity inverted so H_LP(z) + H_HP(z) = H_AP(z), exact 0 dB flat)
    localparam signed [23:0] DEF_LP_B0 = 24'sh001F7C; // +0.0019216978
    localparam signed [23:0] DEF_LP_B1 = 24'sh003EF8; // +0.0038433955
    localparam signed [23:0] DEF_LP_B2 = 24'sh001F7C; // +0.0019216978
    localparam signed [23:0] DEF_HP_B0 = 24'shC57CF9; // -0.9142473513
    localparam signed [23:0] DEF_HP_B1 = 24'sh75060F; // +1.8284947026
    localparam signed [23:0] DEF_HP_B2 = 24'shC57CF9; // -0.9142473513
    localparam signed [23:0] DEF_A1    = 24'sh8B38EA; // -1.8246513071
    localparam signed [23:0] DEF_A2    = 24'sh354507; // +0.8323380981

    // Default limiter configuration
    localparam [23:0]        DEF_LIM_THRESH = 24'h5A9DF7; // ~0.7079 (-3 dBFS)
    localparam [17:0]        DEF_LIM_ATK    = 18'd65536;  // 0.25 (Q0.18)
    localparam [17:0]        DEF_LIM_REL    = 18'd1024;   // 0.00390625 (Q0.18)
    localparam signed [17:0] DEF_SPK_TRIM   = 18'sh10000; // +1.0 (Q2.16)

    // -------------------------------------------------------------------------
    // Global Configuration Registers
    // -------------------------------------------------------------------------
    reg signed [23:0] cfg_lp_b0, cfg_lp_b1, cfg_lp_b2;
    reg signed [23:0] cfg_hp_b0, cfg_hp_b1, cfg_hp_b2;
    reg signed [23:0] cfg_a1, cfg_a2;

    reg [23:0]         cfg_lim_thresh;
    reg [17:0]         cfg_lim_atk;
    reg [17:0]         cfg_lim_rel;
    reg                cfg_lim_enable;
    reg [PRESET_W-1:0] cfg_act_preset;
    reg [PRESET_W-1:0] cfg_wr_preset;

    always @(posedge clk) begin
        if (!rst_n) begin
            cfg_lp_b0      <= DEF_LP_B0;
            cfg_lp_b1      <= DEF_LP_B1;
            cfg_lp_b2      <= DEF_LP_B2;
            cfg_hp_b0      <= DEF_HP_B0;
            cfg_hp_b1      <= DEF_HP_B1;
            cfg_hp_b2      <= DEF_HP_B2;
            cfg_a1         <= DEF_A1;
            cfg_a2         <= DEF_A2;
            cfg_lim_thresh <= DEF_LIM_THRESH;
            cfg_lim_atk    <= DEF_LIM_ATK;
            cfg_lim_rel    <= DEF_LIM_REL;
            cfg_lim_enable <= 1'b1;
            cfg_act_preset <= {PRESET_W{1'b0}};
            cfg_wr_preset  <= {PRESET_W{1'b0}};
        end else if (cfg_we) begin
            if (cfg_sel == 3'd0) begin
                case (cfg_addr[2:0])
                    3'd0: cfg_lp_b0 <= $signed(cfg_data);
                    3'd1: cfg_lp_b1 <= $signed(cfg_data);
                    3'd2: cfg_lp_b2 <= $signed(cfg_data);
                    3'd3: cfg_hp_b0 <= $signed(cfg_data);
                    3'd4: cfg_hp_b1 <= $signed(cfg_data);
                    3'd5: cfg_hp_b2 <= $signed(cfg_data);
                    3'd6: cfg_a1    <= $signed(cfg_data);
                    3'd7: cfg_a2    <= $signed(cfg_data);
                endcase
            end else if (cfg_sel == 3'd4) begin
                case (cfg_addr[2:0])
                    3'd0: cfg_lim_thresh <= cfg_data;
                    3'd1: cfg_lim_atk    <= cfg_data[17:0];
                    3'd2: cfg_lim_rel    <= cfg_data[17:0];
                    3'd3: cfg_lim_enable <= cfg_data[0];
                    3'd4: begin
                        cfg_act_preset <= cfg_data[PRESET_W-1:0];
                        cfg_wr_preset  <= cfg_data[4+PRESET_W-1:4];
                    end
                    default: ;
                endcase
            end
        end
    end

    // =========================================================================
    // SUBSYSTEM 1: Dual-Band Linkwitz-Riley 2nd-Order (LR2) Crossover Bank
    //   4-stage pipelined Direct Form II Transposed biquads (1 HOA ch/clock)
    //   State BRAM: N_HOA x 128-bit ({w1_lp, w2_lp, w1_hp, w2_hp} in Q4.28)
    // =========================================================================
    reg [127:0] xover_state_mem [0:N_HOA-1];
    reg [127:0] xover_state_rd;

    reg [N_HOA-1:0] xover_ch_init;
    reg             xover_frame_armed;

    // Pipeline control signals
    reg             xo_v1, xo_v2, xo_v3, xo_v4;
    reg [CH_W-1:0]  xo_ch1, xo_ch2, xo_ch3, xo_ch4;
    reg             xo_armed1, xo_armed2, xo_armed3, xo_armed4;

    // T0 -> T1 registers
    reg signed [23:0] xo_x1;
    reg               xo_init1;

    // T1 -> T2 registers (feedforward products in Q4.28 + state pass-through)
    reg signed [31:0] xo_plp_b0_2, xo_plp_b1_2, xo_plp_b2_2;
    reg signed [31:0] xo_php_b0_2, xo_php_b1_2, xo_php_b2_2;
    reg signed [31:0] xo_w1_lp_2, xo_w2_lp_2, xo_w1_hp_2, xo_w2_hp_2;

    // T2 -> T3 registers (band outputs in Q1.23 + feedforward/state carry)
    reg signed [23:0] xo_ylp_3, xo_yhp_3;
    reg signed [31:0] xo_plp_b1_3, xo_plp_b2_3, xo_php_b1_3, xo_php_b2_3;
    reg signed [31:0] xo_w2_lp_3, xo_w2_hp_3;

    // T3 -> T4 registers (feedback products in Q4.28 + carry)
    reg signed [23:0] xo_ylp_4, xo_yhp_4;
    reg signed [31:0] xo_plp_b1_4, xo_plp_b2_4, xo_php_b1_4, xo_php_b2_4;
    reg signed [31:0] xo_plp_a1_4, xo_plp_a2_4, xo_php_a1_4, xo_php_a2_4;
    reg signed [31:0] xo_w2_lp_4, xo_w2_hp_4;

    // T4 state update wires (34-bit intermediate -> saturate to 32-bit Q4.28)
    wire signed [33:0] w1_lp_ext = $signed({{2{xo_plp_b1_4[31]}}, xo_plp_b1_4})
                                 - $signed({{2{xo_plp_a1_4[31]}}, xo_plp_a1_4})
                                 + $signed({{2{xo_w2_lp_4[31]}},  xo_w2_lp_4});
    wire signed [32:0] w2_lp_ext = $signed({xo_plp_b2_4[31], xo_plp_b2_4})
                                 - $signed({xo_plp_a2_4[31], xo_plp_a2_4});
    wire signed [33:0] w1_hp_ext = $signed({{2{xo_php_b1_4[31]}}, xo_php_b1_4})
                                 - $signed({{2{xo_php_a1_4[31]}}, xo_php_a1_4})
                                 + $signed({{2{xo_w2_hp_4[31]}},  xo_w2_hp_4});
    wire signed [32:0] w2_hp_ext = $signed({xo_php_b2_4[31], xo_php_b2_4})
                                 - $signed({xo_php_a2_4[31], xo_php_a2_4});

    wire signed [31:0] w1_lp_new = (!w1_lp_ext[33] && (|w1_lp_ext[32:31])) ? 32'sh7FFFFFFF :
                                   ( w1_lp_ext[33] && (~&w1_lp_ext[32:31])) ? 32'sh80000000 :
                                   w1_lp_ext[31:0];
    wire signed [31:0] w2_lp_new = (!w2_lp_ext[32] &&  w2_lp_ext[31]) ? 32'sh7FFFFFFF :
                                   ( w2_lp_ext[32] && !w2_lp_ext[31]) ? 32'sh80000000 :
                                   w2_lp_ext[31:0];
    wire signed [31:0] w1_hp_new = (!w1_hp_ext[33] && (|w1_hp_ext[32:31])) ? 32'sh7FFFFFFF :
                                   ( w1_hp_ext[33] && (~&w1_hp_ext[32:31])) ? 32'sh80000000 :
                                   w1_hp_ext[31:0];
    wire signed [31:0] w2_hp_new = (!w2_hp_ext[32] &&  w2_hp_ext[31]) ? 32'sh7FFFFFFF :
                                   ( w2_hp_ext[32] && !w2_hp_ext[31]) ? 32'sh80000000 :
                                   w2_hp_ext[31:0];

    // Synchronous BRAM: 1 read port (at in_ch) + 1 write port (at xo_ch4)
    always @(posedge clk) begin
        if (xo_v4) begin
            xover_state_mem[xo_ch4] <= {w1_lp_new, w2_lp_new, w1_hp_new, w2_hp_new};
        end
        xover_state_rd <= xover_state_mem[in_ch[CH_W-1:0]];
    end

    // T1 feedforward products: 24s (Q1.23) * 24s (Q2.22) = 48s (Q3.45) -> round >>> 17 -> 32s (Q4.28)
    wire signed [47:0] m_lp_b0 = xo_x1 * cfg_lp_b0;
    wire signed [47:0] m_lp_b1 = xo_x1 * cfg_lp_b1;
    wire signed [47:0] m_lp_b2 = xo_x1 * cfg_lp_b2;
    wire signed [47:0] m_hp_b0 = xo_x1 * cfg_hp_b0;
    wire signed [47:0] m_hp_b1 = xo_x1 * cfg_hp_b1;
    wire signed [47:0] m_hp_b2 = xo_x1 * cfg_hp_b2;

    wire signed [47:0] m_lp_b0_r = (m_lp_b0 + 48'sd65536) >>> 17;
    wire signed [47:0] m_lp_b1_r = (m_lp_b1 + 48'sd65536) >>> 17;
    wire signed [47:0] m_lp_b2_r = (m_lp_b2 + 48'sd65536) >>> 17;
    wire signed [47:0] m_hp_b0_r = (m_hp_b0 + 48'sd65536) >>> 17;
    wire signed [47:0] m_hp_b1_r = (m_hp_b1 + 48'sd65536) >>> 17;
    wire signed [47:0] m_hp_b2_r = (m_hp_b2 + 48'sd65536) >>> 17;

    // Mask uninitialized BRAM entries to 0 after reset
    wire signed [31:0] st_w1_lp = xo_init1 ? $signed(xover_state_rd[127:96]) : 32'sd0;
    wire signed [31:0] st_w2_lp = xo_init1 ? $signed(xover_state_rd[95:64])  : 32'sd0;
    wire signed [31:0] st_w1_hp = xo_init1 ? $signed(xover_state_rd[63:32])  : 32'sd0;
    wire signed [31:0] st_w2_hp = xo_init1 ? $signed(xover_state_rd[31:0])   : 32'sd0;

    // T2 output sums: Q4.28 -> round >>> 5 -> saturate to 24-bit Q1.23
    wire signed [32:0] ylp_q28 = $signed({xo_plp_b0_2[31], xo_plp_b0_2})
                               + $signed({xo_w1_lp_2[31],  xo_w1_lp_2});
    wire signed [32:0] yhp_q28 = $signed({xo_php_b0_2[31], xo_php_b0_2})
                               + $signed({xo_w1_hp_2[31],  xo_w1_hp_2});
    wire signed [32:0] ylp_rnd = (ylp_q28 + 33'sd16) >>> 5;
    wire signed [32:0] yhp_rnd = (yhp_q28 + 33'sd16) >>> 5;

    wire signed [23:0] ylp_sat = (!ylp_rnd[27] && (|ylp_rnd[26:23])) ? 24'sh7FFFFF :
                                 ( ylp_rnd[27] && (~&ylp_rnd[26:23])) ? 24'sh800000 :
                                 ylp_rnd[23:0];
    wire signed [23:0] yhp_sat = (!yhp_rnd[27] && (|yhp_rnd[26:23])) ? 24'sh7FFFFF :
                                 ( yhp_rnd[27] && (~&yhp_rnd[26:23])) ? 24'sh800000 :
                                 yhp_rnd[23:0];

    // T3 feedback products: 24s (Q1.23) * 24s (Q2.22) -> round >>> 17 -> 32s (Q4.28)
    wire signed [47:0] m_lp_a1 = xo_ylp_3 * cfg_a1;
    wire signed [47:0] m_lp_a2 = xo_ylp_3 * cfg_a2;
    wire signed [47:0] m_hp_a1 = xo_yhp_3 * cfg_a1;
    wire signed [47:0] m_hp_a2 = xo_yhp_3 * cfg_a2;

    wire signed [47:0] m_lp_a1_r = (m_lp_a1 + 48'sd65536) >>> 17;
    wire signed [47:0] m_lp_a2_r = (m_lp_a2 + 48'sd65536) >>> 17;
    wire signed [47:0] m_hp_a1_r = (m_hp_a1 + 48'sd65536) >>> 17;
    wire signed [47:0] m_hp_a2_r = (m_hp_a2 + 48'sd65536) >>> 17;

    // Control pipeline (resettable)
    wire next_armed = in_valid ? (in_frame_start ? 1'b1 : xover_frame_armed) : xover_frame_armed;

    always @(posedge clk) begin
        if (!rst_n) begin
            xover_ch_init     <= {N_HOA{1'b0}};
            xover_frame_armed <= 1'b0;
            xo_v1 <= 1'b0; xo_v2 <= 1'b0; xo_v3 <= 1'b0; xo_v4 <= 1'b0;
            xo_ch1 <= {CH_W{1'b0}}; xo_ch2 <= {CH_W{1'b0}};
            xo_ch3 <= {CH_W{1'b0}}; xo_ch4 <= {CH_W{1'b0}};
            xo_armed1 <= 1'b0; xo_armed2 <= 1'b0; xo_armed3 <= 1'b0; xo_armed4 <= 1'b0;
        end else begin
            if (in_valid) begin
                if (in_frame_start)
                    xover_frame_armed <= 1'b1;
                else if (in_ch[CH_W-1:0] == (N_HOA - 1))
                    xover_frame_armed <= 1'b0;
            end
            xo_v1     <= in_valid;
            xo_ch1    <= in_ch[CH_W-1:0];
            xo_armed1 <= next_armed;

            xo_v2     <= xo_v1;
            xo_ch2    <= xo_ch1;
            xo_armed2 <= xo_armed1;

            xo_v3     <= xo_v2;
            xo_ch3    <= xo_ch2;
            xo_armed3 <= xo_armed2;

            xo_v4     <= xo_v3;
            xo_ch4    <= xo_ch3;
            xo_armed4 <= xo_armed3;

            if (xo_v4) begin
                xover_ch_init[xo_ch4] <= 1'b1;
            end
        end
    end

    // Datapath pipeline (free-running, no reset LUT overhead)
    always @(posedge clk) begin
        xo_x1    <= in_sample;
        xo_init1 <= xover_ch_init[in_ch[CH_W-1:0]];

        xo_plp_b0_2 <= m_lp_b0_r[31:0];
        xo_plp_b1_2 <= m_lp_b1_r[31:0];
        xo_plp_b2_2 <= m_lp_b2_r[31:0];
        xo_php_b0_2 <= m_hp_b0_r[31:0];
        xo_php_b1_2 <= m_hp_b1_r[31:0];
        xo_php_b2_2 <= m_hp_b2_r[31:0];
        xo_w1_lp_2  <= st_w1_lp;
        xo_w2_lp_2  <= st_w2_lp;
        xo_w1_hp_2  <= st_w1_hp;
        xo_w2_hp_2  <= st_w2_hp;

        xo_ylp_3    <= ylp_sat;
        xo_yhp_3    <= yhp_sat;
        xo_plp_b1_3 <= xo_plp_b1_2;
        xo_plp_b2_3 <= xo_plp_b2_2;
        xo_php_b1_3 <= xo_php_b1_2;
        xo_php_b2_3 <= xo_php_b2_2;
        xo_w2_lp_3  <= xo_w2_lp_2;
        xo_w2_hp_3  <= xo_w2_hp_2;

        xo_ylp_4    <= xo_ylp_3;
        xo_yhp_4    <= xo_yhp_3;
        xo_plp_b1_4 <= xo_plp_b1_3;
        xo_plp_b2_4 <= xo_plp_b2_3;
        xo_php_b1_4 <= xo_php_b1_3;
        xo_php_b2_4 <= xo_php_b2_3;
        xo_plp_a1_4 <= m_lp_a1_r[31:0];
        xo_plp_a2_4 <= m_lp_a2_r[31:0];
        xo_php_a1_4 <= m_hp_a1_r[31:0];
        xo_php_a2_4 <= m_hp_a2_r[31:0];
        xo_w2_lp_4  <= xo_w2_lp_3;
        xo_w2_hp_4  <= xo_w2_hp_3;
    end

    // Frame staging registers (constant-index writes -> clean FFs)
    (* mem2reg *) reg signed [23:0] frame_lf [0:N_HOA-1];
    (* mem2reg *) reg signed [23:0] frame_hf [0:N_HOA-1];
    (* mem2reg *) reg signed [23:0] hf_snap  [0:N_HOA-1];

    wire frame_done = xo_v4 && xo_armed4 && (xo_ch4 == (N_HOA - 1));

    genvar gc;
    generate
        for (gc = 0; gc < N_HOA; gc = gc + 1) begin : gen_hoa_buf
            localparam [CH_W-1:0] CH_ID = gc;
            always @(posedge clk) begin
                if (xo_v4 && (xo_ch4 == CH_ID)) begin
                    frame_lf[gc] <= xo_ylp_4;
                    frame_hf[gc] <= xo_yhp_4;
                end
                if (frame_done) begin
                    if (gc == (N_HOA - 1))
                        hf_snap[gc] <= xo_yhp_4;
                    else
                        hf_snap[gc] <= frame_hf[gc];
                end
            end
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 2: Dual-Band Spherical-Harmonic Decoding Matrix Engine
    //   12 speakers x 16 HOA channels = 192 signed 24x18 multipliers
    //   Beat 0: LF Basic matrix (D_LF), Beat 1: HF max-rE matrix (D_HF)
    //   2-stage pipelined adder tree + LF/HF recombination + saturation
    // =========================================================================
    reg [1:0] dec_beat;  // 2'b01 = LF beat, 2'b10 = HF beat
    reg [1:0] dec_m1_b;  // beat tag at M1 output
    reg [1:0] dec_m2_b;  // beat tag at M2 output
    reg       dec_valid_out;

    // Issue BRAM read one cycle ahead:
    //   - on frame_done -> read band 0 (LF) for next cycle (Beat 0)
    //   - on Beat 0     -> read band 1 (HF) for next cycle (Beat 1)
    wire coeff_rd_band = (dec_beat == 2'b01) ? 1'b1 : 1'b0;
    wire [PRESET_W:0] coeff_rd_addr = {cfg_act_preset, coeff_rd_band};
    wire              coeff_wr_en   = cfg_we && ((cfg_sel == 3'd1) || (cfg_sel == 3'd2));
    wire [PRESET_W:0] coeff_wr_addr = {cfg_wr_preset, (cfg_sel == 3'd2)};

    always @(posedge clk) begin
        if (!rst_n) begin
            dec_beat      <= 2'b00;
            dec_m1_b      <= 2'b00;
            dec_m2_b      <= 2'b00;
            dec_valid_out <= 1'b0;
        end else begin
            if (frame_done)
                dec_beat <= 2'b01;
            else if (dec_beat == 2'b01)
                dec_beat <= 2'b10;
            else
                dec_beat <= 2'b00;

            dec_m1_b      <= dec_beat;
            dec_m2_b      <= dec_m1_b;
            dec_valid_out <= (dec_m2_b == 2'b10);
        end
    end

    // Shared LF/HF input operand mux across all 12 speakers (16 channels)
    wire signed [23:0] dec_x [0:N_HOA-1];
    generate
        for (gc = 0; gc < N_HOA; gc = gc + 1) begin : gen_dec_xmux
            assign dec_x[gc] = (dec_beat == 2'b01) ? frame_lf[gc] : hf_snap[gc];
        end
    endgenerate

    // Decoded per-speaker outputs (24-bit Q1.23) + clip flags
    (* mem2reg *) reg signed [23:0] dec_out [0:N_SPK-1];
    reg [N_SPK-1:0] dec_clip;

    genvar gs, gk;
    generate
        for (gs = 0; gs < N_SPK; gs = gs + 1) begin : gen_spk_dec
            localparam [3:0] SPK_ID = gs;
            // 16 products in 30-bit Q3.27 (round-shift >>> 12 from Q3.39)
            wire signed [29:0] prod_q27 [0:N_HOA-1];

            for (gc = 0; gc < N_HOA; gc = gc + 1) begin : gen_ch_mac
                localparam [3:0] CH_ID = gc;
                reg signed [17:0] coeff_mem [0:COEFF_DEPTH-1];
                reg signed [17:0] coeff_rd;

                wire we_this = coeff_wr_en &&
                               (cfg_addr[7:4] == SPK_ID) &&
                               (cfg_addr[3:0] == CH_ID);

                always @(posedge clk) begin
                    if (we_this)
                        coeff_mem[coeff_wr_addr] <= $signed(cfg_data[17:0]);
                    coeff_rd <= coeff_mem[coeff_rd_addr];
                end

                wire signed [41:0] raw_prod = dec_x[gc] * coeff_rd;
                wire signed [41:0] rnd_prod = (raw_prod + 42'sd2048) >>> 12;
                assign prod_q27[gc] = rnd_prod[29:0];
            end

            // Stage M1 (registered): pairwise pre-add (8 x 31-bit Q4.27)
            (* mem2reg *) reg signed [30:0] m1_sum [0:HALF_HOA-1];
            for (gk = 0; gk < HALF_HOA; gk = gk + 1) begin : gen_m1
                wire signed [30:0] pair_add =
                    $signed({prod_q27[2*gk][29],   prod_q27[2*gk]}) +
                    $signed({prod_q27[2*gk+1][29], prod_q27[2*gk+1]});
                always @(posedge clk) begin
                    m1_sum[gk] <= pair_add;
                end
            end

            // Stage M2 (registered): two 4-term sums (2 x 33-bit Q6.27 for N_HOA=16)
            reg signed [32:0] m2_lo, m2_hi;
            if (N_HOA == 16) begin : gen_m2_16
                wire signed [31:0] q0 = $signed({m1_sum[0][30], m1_sum[0]}) + $signed({m1_sum[1][30], m1_sum[1]});
                wire signed [31:0] q1 = $signed({m1_sum[2][30], m1_sum[2]}) + $signed({m1_sum[3][30], m1_sum[3]});
                wire signed [31:0] q2 = $signed({m1_sum[4][30], m1_sum[4]}) + $signed({m1_sum[5][30], m1_sum[5]});
                wire signed [31:0] q3 = $signed({m1_sum[6][30], m1_sum[6]}) + $signed({m1_sum[7][30], m1_sum[7]});
                always @(posedge clk) begin
                    m2_lo <= $signed({q0[31], q0}) + $signed({q1[31], q1});
                    m2_hi <= $signed({q2[31], q2}) + $signed({q3[31], q3});
                end
            end else begin : gen_m2_8
                wire signed [31:0] q0 = $signed({m1_sum[0][30], m1_sum[0]}) + $signed({m1_sum[1][30], m1_sum[1]});
                wire signed [31:0] q1 = $signed({m1_sum[2][30], m1_sum[2]}) + $signed({m1_sum[3][30], m1_sum[3]});
                always @(posedge clk) begin
                    m2_lo <= $signed({q0[31], q0}) + $signed({q1[31], q1});
                    m2_hi <= 33'sd0;
                end
            end

            // Stage M3 (registered): band sum + LF/HF combine + round/saturate
            reg signed [33:0] lf_acc;
            wire signed [33:0] band_sum = $signed({m2_lo[32], m2_lo}) + $signed({m2_hi[32], m2_hi});
            wire signed [34:0] total_q27 = $signed({lf_acc[33], lf_acc}) + $signed({band_sum[33], band_sum});
            wire signed [34:0] total_rnd = (total_q27 + 35'sd8) >>> 4;

            wire pos_ovf = !total_rnd[30] && (|total_rnd[29:23]);
            wire neg_ovf =  total_rnd[30] && (~&total_rnd[29:23]);
            wire signed [23:0] sat_val = pos_ovf ? 24'sh7FFFFF :
                                         neg_ovf ? 24'sh800000 :
                                         total_rnd[23:0];

            always @(posedge clk) begin
                if (dec_m2_b == 2'b01) begin
                    lf_acc <= band_sum;
                end
                if (dec_m2_b == 2'b10) begin
                    dec_out[gs]  <= sat_val;
                    dec_clip[gs] <= pos_ovf | neg_ovf;
                end
            end
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 3: Per-Speaker Fractional/Integer Delay-Line Alignment & Trim
    //   12 parallel circular BRAMs (DELAY_DEPTH x 24-bit)
    //   D0: write dec_out[s], issue read s0 (wr_ptr - int_delay)
    //   D1: capture s0 (bypass if int_delay==0), issue read s1 (wr_ptr - int_delay - 1)
    //   D2: capture s1, fractional linear interp: s0 + frac * (s1 - s0)
    //   D3: per-speaker Q2.16 distance trim gain multiply + saturate
    // =========================================================================
    reg [DEL_W-1:0] wr_ptr;
    reg [DEL_W-1:0] wr_ptr_snap;
    reg [DEL_W:0]   frame_count;
    reg [DEL_W:0]   fcnt_snap;

    reg del_v1, del_v2, del_v3, trim_valid;
    reg [N_SPK-1:0] del_clip_d1, del_clip_d2, del_clip_d3;
    reg [N_SPK-1:0] trim_clip;

    (* mem2reg *) reg [DEL_W-1:0]     cfg_int_delay  [0:N_SPK-1];
    (* mem2reg *) reg [7:0]           cfg_frac_delay [0:N_SPK-1];
    (* mem2reg *) reg signed [17:0]   cfg_spk_trim   [0:N_SPK-1];
    (* mem2reg *) reg signed [23:0]   trim_sample    [0:N_SPK-1];

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr      <= {DEL_W{1'b0}};
            wr_ptr_snap <= {DEL_W{1'b0}};
            frame_count <= {(DEL_W+1){1'b0}};
            fcnt_snap   <= {(DEL_W+1){1'b0}};
            del_v1      <= 1'b0;
            del_v2      <= 1'b0;
            del_v3      <= 1'b0;
            trim_valid  <= 1'b0;
            del_clip_d1 <= {N_SPK{1'b0}};
            del_clip_d2 <= {N_SPK{1'b0}};
            del_clip_d3 <= {N_SPK{1'b0}};
        end else begin
            del_v1     <= dec_valid_out;
            del_v2     <= del_v1;
            del_v3     <= del_v2;
            trim_valid <= del_v3;

            if (dec_valid_out) begin
                wr_ptr_snap <= wr_ptr;
                fcnt_snap   <= frame_count;
                wr_ptr      <= wr_ptr + {{(DEL_W-1){1'b0}}, 1'b1};
                if (frame_count < (DELAY_DEPTH - 1))
                    frame_count <= frame_count + {{DEL_W{1'b0}}, 1'b1};
                del_clip_d1 <= dec_clip;
            end
            if (del_v1) del_clip_d2 <= del_clip_d1;
            if (del_v2) del_clip_d3 <= del_clip_d2;
        end
    end

    generate
        for (gs = 0; gs < N_SPK; gs = gs + 1) begin : gen_spk_delay
            localparam [3:0] SPK_ID = gs;
            // Per-speaker delay & trim config registers
            always @(posedge clk) begin
                if (!rst_n) begin
                    cfg_int_delay[gs]  <= {DEL_W{1'b0}};
                    cfg_frac_delay[gs] <= 8'd0;
                    cfg_spk_trim[gs]   <= DEF_SPK_TRIM;
                end else if (cfg_we && (cfg_addr[3:0] == SPK_ID)) begin
                    if (cfg_sel == 3'd3) begin
                        cfg_int_delay[gs]  <= cfg_data[DEL_W-1:0];
                        cfg_frac_delay[gs] <= cfg_data[15:8];
                    end else if (cfg_sel == 3'd6) begin
                        cfg_spk_trim[gs]   <= $signed(cfg_data[17:0]);
                    end
                end
            end

            // Circular synchronous BRAM (DELAY_DEPTH x 24-bit)
            reg signed [23:0] delay_mem [0:DELAY_DEPTH-1];
            reg signed [23:0] delay_rd;

            wire [DEL_W-1:0] rd_addr_s0 = wr_ptr - cfg_int_delay[gs];
            wire [DEL_W-1:0] rd_addr_s1 = wr_ptr_snap - cfg_int_delay[gs] - {{(DEL_W-1){1'b0}}, 1'b1};
            wire [DEL_W-1:0] delay_rd_addr = del_v1 ? rd_addr_s1 : rd_addr_s0;

            always @(posedge clk) begin
                if (dec_valid_out)
                    delay_mem[wr_ptr] <= dec_out[gs];
                delay_rd <= delay_mem[delay_rd_addr];
            end

            reg signed [23:0] dec_out_d1;
            reg signed [23:0] s0_reg;
            reg signed [23:0] del_sample;

            wire [DEL_W:0] int_del_ext = {1'b0, cfg_int_delay[gs]};
            wire [DEL_W:0] int_del_p1  = int_del_ext + {{DEL_W{1'b0}}, 1'b1};

            wire signed [23:0] s0_val = (cfg_int_delay[gs] == {DEL_W{1'b0}}) ? dec_out_d1 :
                                        (int_del_ext <= fcnt_snap) ? delay_rd : 24'sd0;
            wire signed [23:0] s1_val = (cfg_int_delay[gs] == (DELAY_DEPTH - 1)) ? s0_reg :
                                        (int_del_p1 <= fcnt_snap) ? delay_rd : 24'sd0;

            // Fractional delay interpolation (D2)
            wire signed [24:0] diff_d = $signed({s1_val[23], s1_val}) - $signed({s0_reg[23], s0_reg});
            wire signed [33:0] interp_prod = diff_d * $signed({1'b0, cfg_frac_delay[gs]});
            wire signed [33:0] interp_rnd  = (interp_prod + 34'sd128) >>> 8;
            wire signed [24:0] y_del_ext   = $signed({s0_reg[23], s0_reg}) + interp_rnd[24:0];
            wire signed [23:0] y_del_sat   = (!y_del_ext[24] &&  y_del_ext[23]) ? 24'sh7FFFFF :
                                             ( y_del_ext[24] && !y_del_ext[23]) ? 24'sh800000 :
                                             y_del_ext[23:0];

            // Distance trim gain multiply (D3): 24s (Q1.23) * 18s (Q2.16) -> round >>> 16
            wire signed [41:0] trim_prod = del_sample * cfg_spk_trim[gs];
            wire signed [41:0] trim_rnd  = (trim_prod + 42'sd32768) >>> 16;
            wire               tr_pos_ovf = !trim_rnd[25] && (|trim_rnd[24:23]);
            wire               tr_neg_ovf =  trim_rnd[25] && (~&trim_rnd[24:23]);
            wire signed [23:0] tr_sat = tr_pos_ovf ? 24'sh7FFFFF :
                                        tr_neg_ovf ? 24'sh800000 :
                                        trim_rnd[23:0];

            always @(posedge clk) begin
                if (dec_valid_out)
                    dec_out_d1 <= dec_out[gs];
                if (del_v1)
                    s0_reg <= s0_val;
                if (del_v2)
                    del_sample <= y_del_sat;
                if (del_v3) begin
                    trim_sample[gs] <= tr_sat;
                    trim_clip[gs]   <= del_clip_d3[gs] | tr_pos_ovf | tr_neg_ovf;
                end
            end
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 4: Per-Speaker Envelope Follower & Soft-Knee Peak Limiter
    //   12 parallel peak envelope trackers + 64-entry gain LUT BRAMs +
    //   piecewise-linear gain interpolation + gain apply + output serializer
    //   L0: |x| abs + sample latch
    //   L1: env_step = (|x| - env) * (atk or rel)
    //   L2: env <= clamp(env + env_step), compute excess above lim_thresh
    //   L3: read gain_lut[idx]
    //   L4: capture g0, read gain_lut[idx+1]
    //   L5: piecewise-linear interp g0 + frac * (g1 - g0) -> g_final
    //   L6: y_out = sat(x * g_final), update clip mask, start output stream
    // =========================================================================
    reg lim_v1, lim_v2, lim_v3, lim_v4, lim_v5, lim_v6;

    always @(posedge clk) begin
        if (!rst_n) begin
            lim_v1 <= 1'b0; lim_v2 <= 1'b0; lim_v3 <= 1'b0;
            lim_v4 <= 1'b0; lim_v5 <= 1'b0; lim_v6 <= 1'b0;
        end else begin
            lim_v1 <= trim_valid;
            lim_v2 <= lim_v1;
            lim_v3 <= lim_v2;
            lim_v4 <= lim_v3;
            lim_v5 <= lim_v4;
            lim_v6 <= lim_v5;
        end
    end

    wire [N_SPK*24-1:0] out_buf_flat;
    wire [N_SPK-1:0]    lim_clip_next;

    wire gain_lut_we = cfg_we && (cfg_sel == 3'd5);

    generate
        for (gs = 0; gs < N_SPK; gs = gs + 1) begin : gen_spk_lim
            // 64 x 18-bit unsigned Q1.17 soft-knee gain reduction LUT BRAM
            reg [17:0] gain_lut [0:63];
            reg [17:0] gain_lut_rd;

            reg [23:0]        env_reg;       // unsigned Q1.23 [0, 2^23-1]
            reg [23:0]        abs_x_reg;
            reg signed [23:0] lim_x_reg;
            reg signed [24:0] env_step_reg;
            reg [22:0]        exc_reg;
            reg               above_reg;
            reg [17:0]        g0_reg;
            reg [17:0]        g_final_reg;
            reg signed [23:0] out_spk_reg;

            assign out_buf_flat[gs*24 +: 24] = out_spk_reg;

            // L0: absolute value of 24-bit signed audio (clamped to 24'h7FFFFF)
            wire [23:0] neg_x = -trim_sample[gs];
            wire [23:0] abs_x = (trim_sample[gs] == 24'sh800000) ? 24'h7FFFFF :
                                (trim_sample[gs][23]) ? neg_x : trim_sample[gs];

            // L1: envelope attack/release step
            wire signed [24:0] env_diff  = $signed({1'b0, abs_x_reg}) - $signed({1'b0, env_reg});
            wire [17:0]        env_coeff = env_diff[24] ? cfg_lim_rel : cfg_lim_atk;
            wire signed [43:0] env_prod  = env_diff * $signed({1'b0, env_coeff});
            wire signed [43:0] env_rnd   = (env_prod + 44'sd131072) >>> 18;

            // L2: envelope update + excess above threshold
            wire signed [25:0] env_sum   = $signed({2'b00, env_reg}) + $signed({env_step_reg[24], env_step_reg});
            wire [23:0]        env_next  = env_sum[25] ? 24'd0 :
                                           (env_sum[24] || env_sum[23]) ? 24'h7FFFFF :
                                           env_sum[23:0];

            wire signed [24:0] exc_diff  = $signed({1'b0, env_next}) - $signed({1'b0, cfg_lim_thresh});
            wire               is_above  = (!exc_diff[24]) && (exc_diff[23:0] != 24'd0);
            wire [22:0]        exc_val   = is_above ? exc_diff[22:0] : 23'd0;

            // L3 / L4: synchronous single-port read of g0 then g1
            wire [5:0] lut_idx0 = exc_reg[22:17];
            wire [5:0] lut_idx1 = (lut_idx0 == 6'd63) ? 6'd63 : (lut_idx0 + 6'd1);
            wire [5:0] lut_rd_addr = lim_v4 ? lut_idx1 : lut_idx0;

            always @(posedge clk) begin
                if (gain_lut_we)
                    gain_lut[cfg_addr[5:0]] <= cfg_data[17:0];
                gain_lut_rd <= gain_lut[lut_rd_addr];
            end

            // L5: piecewise-linear gain interpolation (Q1.17)
            wire signed [18:0] g_diff  = $signed({1'b0, gain_lut_rd}) - $signed({1'b0, g0_reg});
            wire signed [27:0] g_prod  = g_diff * $signed({1'b0, exc_reg[16:9]});
            wire signed [27:0] g_rnd   = (g_prod + 28'sd128) >>> 8;
            wire signed [19:0] g_sum   = $signed({2'b00, g0_reg}) + $signed({g_rnd[18], g_rnd[18:0]});
            wire [17:0]        g_clamp = g_sum[19] ? 18'd0 :
                                         (g_sum > 20'sd131072) ? 18'h20000 :
                                         g_sum[17:0];
            wire [17:0]        g_sel   = (above_reg && cfg_lim_enable) ? g_clamp : 18'h20000;

            // L6: apply gain (24s Q1.23 * 19s Q1.17 -> round >>> 17 -> sat24)
            wire signed [42:0] lim_prod = lim_x_reg * $signed({1'b0, g_final_reg});
            wire signed [42:0] lim_rnd  = (lim_prod + 43'sd65536) >>> 17;
            wire               lm_pos_ovf = !lim_rnd[25] && (|lim_rnd[24:23]);
            wire               lm_neg_ovf =  lim_rnd[25] && (~&lim_rnd[24:23]);
            wire signed [23:0] lm_sat = lm_pos_ovf ? 24'sh7FFFFF :
                                        lm_neg_ovf ? 24'sh800000 :
                                        lim_rnd[23:0];

            assign lim_clip_next[gs] = trim_clip[gs] | lm_pos_ovf | lm_neg_ovf |
                                       (above_reg && cfg_lim_enable);

            always @(posedge clk) begin
                if (!rst_n) begin
                    env_reg   <= 24'd0;
                    above_reg <= 1'b0;
                end else begin
                    if (lim_v2) begin
                        env_reg   <= env_next;
                        above_reg <= is_above;
                    end
                end
            end

            always @(posedge clk) begin
                if (trim_valid) begin
                    abs_x_reg <= abs_x;
                    lim_x_reg <= trim_sample[gs];
                end
                if (lim_v1)
                    env_step_reg <= env_rnd[24:0];
                if (lim_v2)
                    exc_reg <= exc_val;
                if (lim_v4)
                    g0_reg <= gain_lut_rd;
                if (lim_v5)
                    g_final_reg <= g_sel;
                if (lim_v6)
                    out_spk_reg <= lm_sat;
            end
        end
    endgenerate

    // =========================================================================
    // 12-Speaker Channel-Interleaved Output Serializer
    // =========================================================================
    reg       out_active;
    reg [3:0] out_idx;

    wire signed [23:0] out_mux_sample = $signed(out_buf_flat[out_idx*24 +: 24]);

    always @(posedge clk) begin
        if (!rst_n) begin
            out_active    <= 1'b0;
            out_idx       <= 4'd0;
            out_valid     <= 1'b0;
            out_spk       <= 4'd0;
            out_sample    <= 24'sd0;
            out_clip_mask <= {N_SPK{1'b0}};
        end else begin
            if (lim_v6) begin
                out_active <= 1'b1;
                out_idx    <= 4'd0;
            end else if (out_active) begin
                if (out_idx == (N_SPK - 1)) begin
                    out_active <= 1'b0;
                    out_idx    <= 4'd0;
                end else begin
                    out_idx <= out_idx + 4'd1;
                end
            end

            if (out_active && (out_idx == 4'd0))
                out_clip_mask <= lim_clip_next;

            out_valid  <= out_active;
            out_spk    <= out_idx;
            out_sample <= out_mux_sample;
        end
    end

endmodule
