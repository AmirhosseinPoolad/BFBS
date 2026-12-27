`timescale 1ns/1ps

// 16-channel polyphonic MIDI event router and arpeggiator with 16x16
// channel-remap broadcast crosspoint, per-channel signed semitone transpose
// with [0, 127] clamping, shared 8-step major-scale arpeggiator, mute gating,
// and per-channel 2048x8-bit synchronous BRAM velocity-curve lookup tables.

module midi_xbar_mux #(
    parameter N_IN  = 16,
    parameter SEL_W = 4,
    parameter W     = 14
) (
    input  wire [N_IN*W-1:0] din,
    input  wire [SEL_W-1:0]  sel,
    output wire [W-1:0]      dout
);
    wire [N_IN*W-1:0] stage [0:SEL_W];
    assign stage[0] = din;

    genvar s, k;
    generate
        for (s = 0; s < SEL_W; s = s + 1) begin : gen_lvl
            localparam integer CNT = N_IN >> (s + 1);
            for (k = 0; k < CNT; k = k + 1) begin : gen_m
                assign stage[s+1][k*W +: W] = sel[s]
                    ? stage[s][(2*k + 1)*W +: W]
                    : stage[s][(2*k)*W     +: W];
            end
            if (CNT * W < N_IN * W) begin : gen_pad
                assign stage[s+1][N_IN*W-1 : CNT*W] = {(N_IN - CNT)*W{1'b0}};
            end
        end
    endgenerate

    assign dout = stage[SEL_W][W-1:0];
endmodule

module midi_arp_router #(
    parameter N_CH      = 16,
    parameter CH_W      = 4,
    parameter NOTE_W    = 7,
    parameter LUT_DEPTH = 2048,
    parameter LUT_W     = 11
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // Shared host channel select (for input writes, config writes, BRAM writes, and readout)
    input  wire [CH_W-1:0]        ch_sel,

    // Narrow host input MIDI channel event loader
    input  wire                   in_we,
    input  wire [NOTE_W-1:0]      in_note_d,
    input  wire [NOTE_W-1:0]      in_vel_d,

    // Narrow host per-output-channel routing & arpeggiator config loader
    input  wire                   cfg_we,
    input  wire [CH_W-1:0]        cfg_src_ch,
    input  wire [4:0]             cfg_transpose,
    input  wire                   cfg_mute,
    input  wire [LUT_W-NOTE_W-1:0] cfg_curve,

    // Narrow host per-channel 2048x8 BRAM velocity-curve loader
    input  wire                   lut_we,
    input  wire [LUT_W-1:0]       lut_addr,
    input  wire [7:0]             lut_data,

    // Pipeline and shared arpeggiator control
    input  wire                   tick_strobe,
    input  wire                   arp_advance,

    // Narrow registered readout & global status
    output reg  [NOTE_W-1:0]      rd_note,
    output reg  [7:0]             rd_vel,
    output reg                    rd_active,
    output reg                    any_active,
    output reg                    out_valid
);
    localparam integer VEL_W     = NOTE_W;
    localparam integer OUT_VEL_W = 8;
    localparam integer TRANS_W   = 5;
    localparam integer CURVE_W   = LUT_W - VEL_W;
    localparam integer EVT_W     = NOTE_W + VEL_W;
    localparam integer SUM_W     = NOTE_W + 2;

    // Broadcast buses across all channels
    wire [N_CH*EVT_W-1:0]     in_evt_bus;
    wire [N_CH*NOTE_W-1:0]    s2_note_bus;
    wire [N_CH*OUT_VEL_W-1:0] s2_vel_bus;
    wire [N_CH-1:0]           s2_mute_bus;
    wire [N_CH-1:0]           ch_active_bus;

    // Shared 8-step major-scale arpeggiator state (Root, M2, M3, P4, P5, M6, M7, Oct)
    reg  [2:0] arp_step;
    reg  [3:0] arp_offset;
    wire [2:0] arp_step_next = arp_step + 3'd1;
    reg  [3:0] arp_offset_next;

    always @(*) begin
        case (arp_step_next)
            3'd0: arp_offset_next = 4'd0;
            3'd1: arp_offset_next = 4'd2;
            3'd2: arp_offset_next = 4'd4;
            3'd3: arp_offset_next = 4'd5;
            3'd4: arp_offset_next = 4'd7;
            3'd5: arp_offset_next = 4'd9;
            3'd6: arp_offset_next = 4'd11;
            default: arp_offset_next = 4'd12;
        endcase
    end

    // Pipeline control & captured arpeggiator offset
    reg       s1_valid;
    reg       s2_valid;
    reg [3:0] s1_arp_offset;

    always @(posedge clk) begin
        if (!rst_n) begin
            arp_step      <= 3'd0;
            arp_offset    <= 4'd0;
            s1_valid      <= 1'b0;
            s2_valid      <= 1'b0;
            s1_arp_offset <= 4'd0;
        end else begin
            if (arp_advance) begin
                arp_step   <= arp_step_next;
                arp_offset <= arp_offset_next;
            end
            s1_valid <= tick_strobe;
            s2_valid <= s1_valid;
            if (tick_strobe) begin
                s1_arp_offset <= arp_offset;
            end
        end
    end

    genvar i, o;

    // 16 input MIDI channel event registers: {in_note, in_vel}
    generate
        for (i = 0; i < N_CH; i = i + 1) begin : gen_in
            localparam [CH_W-1:0] IN_IDX = i;
            reg [NOTE_W-1:0] in_note_r;
            reg [VEL_W-1:0]  in_vel_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    in_note_r <= {NOTE_W{1'b0}};
                    in_vel_r  <= {VEL_W{1'b0}};
                end else if (in_we && (ch_sel == IN_IDX)) begin
                    in_note_r <= in_note_d;
                    in_vel_r  <= in_vel_d;
                end
            end

            assign in_evt_bus[i*EVT_W +: EVT_W] = {in_note_r, in_vel_r};
        end
    endgenerate

    // 16 output channels: route/arp config, 16x16 crosspoint mux, transpose+clamp,
    // and per-channel 2048x8-bit synchronous 1W1R BRAM velocity-curve lookup table
    generate
        for (o = 0; o < N_CH; o = o + 1) begin : gen_out
            localparam [CH_W-1:0] OUT_IDX = o;

            // Per-channel configuration registers
            reg [CH_W-1:0]    src_ch_r;
            reg [TRANS_W-1:0] transpose_r;
            reg               mute_r;
            reg [CURVE_W-1:0] curve_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    src_ch_r    <= OUT_IDX;
                    transpose_r <= {TRANS_W{1'b0}};
                    mute_r      <= 1'b0;
                    curve_r     <= {CURVE_W{1'b0}};
                end else if (cfg_we && (ch_sel == OUT_IDX)) begin
                    src_ch_r    <= cfg_src_ch;
                    transpose_r <= cfg_transpose;
                    mute_r      <= cfg_mute;
                    curve_r     <= cfg_curve;
                end
            end

            // Stage 1: Broadcast 16x16 crosspoint mux + mute gating
            wire [EVT_W-1:0]  mux_evt;
            wire [NOTE_W-1:0] mux_note = mux_evt[EVT_W-1:VEL_W];
            wire [VEL_W-1:0]  mux_vel  = mux_evt[VEL_W-1:0];

            midi_xbar_mux #(
                .N_IN  (N_CH),
                .SEL_W (CH_W),
                .W     (EVT_W)
            ) u_xbar_mux (
                .din (in_evt_bus),
                .sel (src_ch_r),
                .dout(mux_evt)
            );

            reg [NOTE_W-1:0] s1_note_r;
            reg [VEL_W-1:0]  s1_vel_r;
            reg              s1_mute_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    s1_note_r <= {NOTE_W{1'b0}};
                    s1_vel_r  <= {VEL_W{1'b0}};
                    s1_mute_r <= 1'b1;
                end else if (tick_strobe) begin
                    s1_note_r <= mux_note;
                    s1_vel_r  <= mute_r ? {VEL_W{1'b0}} : mux_vel;
                    s1_mute_r <= mute_r;
                end
            end

            // Stage 2a: Signed transpose + shared arpeggiator offset + clamp to [0, 127]
            wire [TRANS_W:0]  eff_offset;
            wire [SUM_W-1:0]  note_sum;
            wire [NOTE_W-1:0] clamped_note;

            assign eff_offset = {transpose_r[TRANS_W-1], transpose_r}
                              + {2'b00, s1_arp_offset};
            assign note_sum   = {2'b00, s1_note_r}
                              + {{(SUM_W-(TRANS_W+1)){eff_offset[TRANS_W]}}, eff_offset};
            assign clamped_note = note_sum[SUM_W-1] ? {NOTE_W{1'b0}} :
                                  note_sum[SUM_W-2] ? {NOTE_W{1'b1}} :
                                                      note_sum[NOTE_W-1:0];

            reg [NOTE_W-1:0] s2_note_r;
            reg              s2_mute_r;

            always @(posedge clk) begin
                if (!rst_n) begin
                    s2_note_r <= {NOTE_W{1'b0}};
                    s2_mute_r <= 1'b1;
                end else if (s1_valid) begin
                    s2_note_r <= clamped_note;
                    s2_mute_r <= s1_mute_r;
                end
            end

            // Stage 2b: Clean synchronous 1W1R 2048x8-bit BRAM velocity-curve LUT (no reset)
            reg  [OUT_VEL_W-1:0] curve_mem [0:LUT_DEPTH-1];
            reg  [OUT_VEL_W-1:0] vel_mapped_r;
            wire [LUT_W-1:0]     lut_raddr = {curve_r, s1_vel_r};

            always @(posedge clk) begin
                if (lut_we && (ch_sel == OUT_IDX)) begin
                    curve_mem[lut_addr] <= lut_data;
                end
                vel_mapped_r <= curve_mem[lut_raddr];
            end

            // Pack Stage 2 results onto readout buses
            assign s2_note_bus[o*NOTE_W +: NOTE_W]       = s2_note_r;
            assign s2_vel_bus[o*OUT_VEL_W +: OUT_VEL_W]  = vel_mapped_r;
            assign s2_mute_bus[o]                        = s2_mute_r;
            assign ch_active_bus[o]                      = (~s2_mute_r) && (|vel_mapped_r);
        end
    endgenerate

    // Stage 3: Narrow readout muxes + mute-gated output velocity & active-note flags
    wire [NOTE_W-1:0]    rd_note_mux;
    wire [OUT_VEL_W-1:0] rd_vel_mux;
    wire                 rd_mute_mux;
    wire [OUT_VEL_W-1:0] rd_vel_gated = rd_mute_mux ? {OUT_VEL_W{1'b0}} : rd_vel_mux;
    wire                 rd_active_d  = (~rd_mute_mux) && (|rd_vel_mux);

    midi_xbar_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (NOTE_W)
    ) u_rd_note_mux (
        .din (s2_note_bus),
        .sel (ch_sel),
        .dout(rd_note_mux)
    );

    midi_xbar_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (OUT_VEL_W)
    ) u_rd_vel_mux (
        .din (s2_vel_bus),
        .sel (ch_sel),
        .dout(rd_vel_mux)
    );

    midi_xbar_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (1)
    ) u_rd_mute_mux (
        .din (s2_mute_bus),
        .sel (ch_sel),
        .dout(rd_mute_mux)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_note    <= {NOTE_W{1'b0}};
            rd_vel     <= {OUT_VEL_W{1'b0}};
            rd_active  <= 1'b0;
            any_active <= 1'b0;
            out_valid  <= 1'b0;
        end else begin
            rd_note    <= rd_note_mux;
            rd_vel     <= rd_vel_gated;
            rd_active  <= rd_active_d;
            any_active <= |ch_active_bus;
            out_valid  <= s2_valid;
        end
    end
endmodule
