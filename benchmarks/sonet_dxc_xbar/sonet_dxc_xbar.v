// SONET/SDH STS-1 64x64 non-blocking digital cross-connect (DXC) time-slot
// switching crossbar with programmable connection map and per-channel BIP-8
// (Bit-Interleaved Parity-8) error monitoring.
//
// Architecture:
//   - N_CH (default 64) 8-bit ingress holding registers populated over a
//     narrow TDM/host port (in_we, in_ch, in_byte).
//   - N_CH CH_W-bit programmable connection-map registers (map_we, map_out_ch,
//     map_in_ch), supporting arbitrary unicast permutations and multicast.
//   - Full non-blocking N_CH x N_CH combinational crossbar: each egress
//     channel instantiates a dedicated N_CH:1 DW-bit binary mux tree driven
//     directly by all N_CH ingress registers and selected by its connection
//     map register.
//   - On frame_strobe, all N_CH egress registers capture their switched bytes
//     simultaneously in a single cycle and accumulate running BIP-8 XOR parity
//     (cleared synchronously by bip_clear).
//   - Registered readout muxes expose out_byte and out_bip8 for rd_ch, plus
//     all_bip_or (bitwise OR-reduction across all egress BIP-8 registers).

module dxc_mux #(
    parameter CH_W = 6,
    parameter N_CH = (1 << CH_W),
    parameter DW   = 8
) (
    input  wire [N_CH*DW-1:0] data_in,
    input  wire [CH_W-1:0]    sel,
    output wire [DW-1:0]      data_out
);
    localparam STAGE_W = N_CH * DW;

    wire [(CH_W+1)*STAGE_W-1:0] lvl;
    assign lvl[0 +: STAGE_W] = data_in;

    genvar s, j;
    generate
        for (s = 0; s < CH_W; s = s + 1) begin : gen_stage
            localparam CNT  = N_CH >> (s + 1);
            localparam USED = CNT * DW;
            localparam PAD  = STAGE_W - USED;

            for (j = 0; j < CNT; j = j + 1) begin : gen_mux2
                assign lvl[(s+1)*STAGE_W + j*DW +: DW] =
                    sel[s] ? lvl[s*STAGE_W + (2*j+1)*DW +: DW]
                           : lvl[s*STAGE_W + (2*j  )*DW +: DW];
            end

            assign lvl[(s+1)*STAGE_W + USED +: PAD] = {PAD{1'b0}};
        end
    endgenerate

    assign data_out = lvl[CH_W*STAGE_W +: DW];
endmodule

module sonet_dxc_xbar #(
    parameter N_CH = 64,
    parameter CH_W = 6,
    parameter DW   = 8
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            map_we,
    input  wire [CH_W-1:0] map_out_ch,
    input  wire [CH_W-1:0] map_in_ch,
    input  wire            in_we,
    input  wire [CH_W-1:0] in_ch,
    input  wire [DW-1:0]   in_byte,
    input  wire            frame_strobe,
    input  wire            bip_clear,
    input  wire [CH_W-1:0] rd_ch,
    output reg  [DW-1:0]   out_byte,
    output reg  [DW-1:0]   out_bip8,
    output reg  [DW-1:0]   all_bip_or
);
    localparam FLAT_W = N_CH * DW;

    wire [FLAT_W-1:0] in_flat;
    wire [FLAT_W-1:0] out_flat;
    wire [FLAT_W-1:0] bip_flat;

    // Ingress STS-1 channel registers (individual scalar registers per channel)
    genvar gi;
    generate
        for (gi = 0; gi < N_CH; gi = gi + 1) begin : gen_in
            localparam [CH_W-1:0] IN_IDX = gi;
            reg [DW-1:0] in_r;

            always @(posedge clk) begin
                if (rst) begin
                    in_r <= {DW{1'b0}};
                end else if (in_we && (in_ch == IN_IDX)) begin
                    in_r <= in_byte;
                end
            end

            assign in_flat[gi*DW +: DW] = in_r;
        end
    endgenerate

    // Egress channels: connection map, full N_CH:1 crossbar mux, output & BIP-8
    genvar go;
    generate
        for (go = 0; go < N_CH; go = go + 1) begin : gen_out
            localparam [CH_W-1:0] OUT_IDX = go;
            reg  [CH_W-1:0] map_r;
            reg  [DW-1:0]   out_r;
            reg  [DW-1:0]   bip_r;
            wire [DW-1:0]   mux_byte;

            always @(posedge clk) begin
                if (rst) begin
                    map_r <= OUT_IDX;
                end else if (map_we && (map_out_ch == OUT_IDX)) begin
                    map_r <= map_in_ch;
                end
            end

            dxc_mux #(
                .CH_W (CH_W),
                .N_CH (N_CH),
                .DW   (DW)
            ) u_xbar_mux (
                .data_in  (in_flat),
                .sel      (map_r),
                .data_out (mux_byte)
            );

            always @(posedge clk) begin
                if (rst) begin
                    out_r <= {DW{1'b0}};
                    bip_r <= {DW{1'b0}};
                end else begin
                    if (frame_strobe) begin
                        out_r <= mux_byte;
                    end
                    if (bip_clear) begin
                        bip_r <= {DW{1'b0}};
                    end else if (frame_strobe) begin
                        bip_r <= bip_r ^ mux_byte;
                    end
                end
            end

            assign out_flat[go*DW +: DW] = out_r;
            assign bip_flat[go*DW +: DW] = bip_r;
        end
    endgenerate

    // Readout multiplexers for selected egress channel
    wire [DW-1:0] rd_out_mux;
    wire [DW-1:0] rd_bip_mux;

    dxc_mux #(
        .CH_W (CH_W),
        .N_CH (N_CH),
        .DW   (DW)
    ) u_rd_out_mux (
        .data_in  (out_flat),
        .sel      (rd_ch),
        .data_out (rd_out_mux)
    );

    dxc_mux #(
        .CH_W (CH_W),
        .N_CH (N_CH),
        .DW   (DW)
    ) u_rd_bip_mux (
        .data_in  (bip_flat),
        .sel      (rd_ch),
        .data_out (rd_bip_mux)
    );

    // Balanced OR-reduction tree across all N_CH egress BIP-8 registers
    wire [(CH_W+1)*FLAT_W-1:0] or_lvl;
    assign or_lvl[0 +: FLAT_W] = bip_flat;

    genvar os, oj;
    generate
        for (os = 0; os < CH_W; os = os + 1) begin : gen_or_stage
            localparam CNT  = N_CH >> (os + 1);
            localparam USED = CNT * DW;
            localparam PAD  = FLAT_W - USED;

            for (oj = 0; oj < CNT; oj = oj + 1) begin : gen_or_node
                assign or_lvl[(os+1)*FLAT_W + oj*DW +: DW] =
                    or_lvl[os*FLAT_W + (2*oj  )*DW +: DW] |
                    or_lvl[os*FLAT_W + (2*oj+1)*DW +: DW];
            end

            assign or_lvl[(os+1)*FLAT_W + USED +: PAD] = {PAD{1'b0}};
        end
    endgenerate

    wire [DW-1:0] bip_or_comb;
    assign bip_or_comb = or_lvl[CH_W*FLAT_W +: DW];

    // Registered readout and global BIP-8 status
    always @(posedge clk) begin
        if (rst) begin
            out_byte   <= {DW{1'b0}};
            out_bip8   <= {DW{1'b0}};
            all_bip_or <= {DW{1'b0}};
        end else begin
            out_byte   <= rd_out_mux;
            out_bip8   <= rd_bip_mux;
            all_bip_or <= bip_or_comb;
        end
    end
endmodule
