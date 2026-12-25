// Optical Transport Network (OTN) ODUk 128x128 non-blocking 32-bit cross-connect
// switching fabric with programmable unicast/multicast connection map and
// per-channel BIP-16 (Bit-Interleaved Parity-16) performance monitoring.
//
// Architecture:
//   - N_CH (default 128) 32-bit ingress holding registers populated via a narrow
//     host/framing write port (in_we, in_ch, in_word).
//   - N_CH CH_W-bit programmable connection-map registers (map_we, map_out_ch,
//     map_in_ch), resetting to the identity map and supporting arbitrary unicast
//     permutations and 1-to-N multicast.
//   - Full non-blocking N_CH x N_CH combinational crossbar: each egress channel
//     instantiates a dedicated N_CH:1 DW-bit binary mux tree (oduk_mux) driven by
//     all N_CH ingress registers and selected by its connection-map register.
//   - On frame_strobe, all N_CH egress registers capture their switched 32-bit
//     words simultaneously in a single cycle and accumulate running BIP-16 parity
//     (bip[o] <= bip_clear ? 16'd0 : (bip[o] ^ switched[o][31:16] ^ switched[o][15:0])).
//   - A 2-stage pipelined readout mux serves rd_ch -> (out_word, out_bip16) with
//     2-cycle latency, while a balanced binary OR-reduction tree registers
//     all_bip_or across all egress BIP-16 registers to keep logic depth shallow.

module oduk_mux #(
    parameter CH_W = 7,
    parameter N_CH = (1 << CH_W),
    parameter DW   = 32
) (
    input  wire [N_CH*DW-1:0] data_in,
    input  wire [CH_W-1:0]    sel,
    output wire [DW-1:0]      data_out
);
    localparam TOTAL_NODES = (2 * N_CH) - 1;

    wire [TOTAL_NODES*DW-1:0] node;
    assign node[0 +: N_CH*DW] = data_in;

    genvar s, j;
    generate
        for (s = 0; s < CH_W; s = s + 1) begin : gen_stage
            localparam SRC_OFF = (2 * N_CH) - ((2 * N_CH) >> s);
            localparam DST_OFF = (2 * N_CH) - ((2 * N_CH) >> (s + 1));
            localparam CNT     = N_CH >> (s + 1);

            for (j = 0; j < CNT; j = j + 1) begin : gen_mux2
                assign node[(DST_OFF + j)*DW +: DW] =
                    sel[s] ? node[(SRC_OFF + 2*j + 1)*DW +: DW]
                           : node[(SRC_OFF + 2*j    )*DW +: DW];
            end
        end
    endgenerate

    assign data_out = node[(TOTAL_NODES - 1)*DW +: DW];
endmodule

module otn_oduk_xbar #(
    parameter N_CH = 128,
    parameter CH_W = 7,
    parameter DW   = 32
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            map_we,
    input  wire [CH_W-1:0] map_out_ch,
    input  wire [CH_W-1:0] map_in_ch,
    input  wire            in_we,
    input  wire [CH_W-1:0] in_ch,
    input  wire [DW-1:0]   in_word,
    input  wire            frame_strobe,
    input  wire            bip_clear,
    input  wire [CH_W-1:0] rd_ch,
    output reg  [DW-1:0]   out_word,
    output reg  [15:0]     out_bip16,
    output reg  [15:0]     all_bip_or
);
    localparam BIP_W    = 16;
    localparam FLAT_W   = N_CH * DW;
    localparam BIP_FW   = N_CH * BIP_W;
    localparam RD_LO_W  = CH_W / 2;
    localparam RD_HI_W  = CH_W - RD_LO_W;
    localparam RD_LO_N  = (1 << RD_LO_W);
    localparam RD_HI_N  = (1 << RD_HI_W);
    localparam OR_NODES = (2 * N_CH) - 1;

    wire [FLAT_W-1:0] in_flat;
    wire [FLAT_W-1:0] out_flat;
    wire [BIP_FW-1:0] bip_flat;

    // Ingress ODUk channel registers (individual scalar registers per channel)
    genvar gi;
    generate
        for (gi = 0; gi < N_CH; gi = gi + 1) begin : gen_in
            localparam [CH_W-1:0] IN_IDX = gi;
            reg [DW-1:0] in_reg;

            always @(posedge clk) begin
                if (rst) begin
                    in_reg <= {DW{1'b0}};
                end else if (in_we && (in_ch == IN_IDX)) begin
                    in_reg <= in_word;
                end
            end

            assign in_flat[gi*DW +: DW] = in_reg;
        end
    endgenerate

    // Egress channels: connection map, full N_CH:1 crossbar mux, output & BIP-16
    genvar go;
    generate
        for (go = 0; go < N_CH; go = go + 1) begin : gen_out
            localparam [CH_W-1:0] OUT_IDX = go;
            reg  [CH_W-1:0]  conn_map;
            reg  [DW-1:0]    out_reg;
            reg  [BIP_W-1:0] bip_reg;
            wire [DW-1:0]    mux_word;
            wire [BIP_W-1:0] word_bip16;

            always @(posedge clk) begin
                if (rst) begin
                    conn_map <= OUT_IDX;
                end else if (map_we && (map_out_ch == OUT_IDX)) begin
                    conn_map <= map_in_ch;
                end
            end

            oduk_mux #(
                .CH_W (CH_W),
                .N_CH (N_CH),
                .DW   (DW)
            ) u_xbar_mux (
                .data_in  (in_flat),
                .sel      (conn_map),
                .data_out (mux_word)
            );

            assign word_bip16 = mux_word[31:16] ^ mux_word[15:0];

            always @(posedge clk) begin
                if (rst) begin
                    out_reg <= {DW{1'b0}};
                    bip_reg <= {BIP_W{1'b0}};
                end else begin
                    if (frame_strobe) begin
                        out_reg <= mux_word;
                    end
                    if (bip_clear) begin
                        bip_reg <= {BIP_W{1'b0}};
                    end else if (frame_strobe) begin
                        bip_reg <= bip_reg ^ word_bip16;
                    end
                end
            end

            assign out_flat[go*DW    +: DW]    = out_reg;
            assign bip_flat[go*BIP_W +: BIP_W] = bip_reg;
        end
    endgenerate

    // 2-stage pipelined readout mux for rd_ch -> (out_word, out_bip16)
    wire [RD_HI_N*DW-1:0]    rd_out_s1_flat;
    wire [RD_HI_N*BIP_W-1:0] rd_bip_s1_flat;
    reg  [RD_HI_W-1:0]       rd_ch_hi_s1;

    genvar rg;
    generate
        for (rg = 0; rg < RD_HI_N; rg = rg + 1) begin : gen_rd_s1
            wire [DW-1:0]    grp_out_w;
            wire [BIP_W-1:0] grp_bip_w;
            reg  [DW-1:0]    rd_out_s1_reg;
            reg  [BIP_W-1:0] rd_bip_s1_reg;

            oduk_mux #(
                .CH_W (RD_LO_W),
                .N_CH (RD_LO_N),
                .DW   (DW)
            ) u_rd_out_s1 (
                .data_in  (out_flat[rg*RD_LO_N*DW +: RD_LO_N*DW]),
                .sel      (rd_ch[RD_LO_W-1:0]),
                .data_out (grp_out_w)
            );

            oduk_mux #(
                .CH_W (RD_LO_W),
                .N_CH (RD_LO_N),
                .DW   (BIP_W)
            ) u_rd_bip_s1 (
                .data_in  (bip_flat[rg*RD_LO_N*BIP_W +: RD_LO_N*BIP_W]),
                .sel      (rd_ch[RD_LO_W-1:0]),
                .data_out (grp_bip_w)
            );

            always @(posedge clk) begin
                if (rst) begin
                    rd_out_s1_reg <= {DW{1'b0}};
                    rd_bip_s1_reg <= {BIP_W{1'b0}};
                end else begin
                    rd_out_s1_reg <= grp_out_w;
                    rd_bip_s1_reg <= grp_bip_w;
                end
            end

            assign rd_out_s1_flat[rg*DW    +: DW]    = rd_out_s1_reg;
            assign rd_bip_s1_flat[rg*BIP_W +: BIP_W] = rd_bip_s1_reg;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            rd_ch_hi_s1 <= {RD_HI_W{1'b0}};
        end else begin
            rd_ch_hi_s1 <= rd_ch[CH_W-1:RD_LO_W];
        end
    end

    wire [DW-1:0]    rd_out_s2_w;
    wire [BIP_W-1:0] rd_bip_s2_w;

    oduk_mux #(
        .CH_W (RD_HI_W),
        .N_CH (RD_HI_N),
        .DW   (DW)
    ) u_rd_out_s2 (
        .data_in  (rd_out_s1_flat),
        .sel      (rd_ch_hi_s1),
        .data_out (rd_out_s2_w)
    );

    oduk_mux #(
        .CH_W (RD_HI_W),
        .N_CH (RD_HI_N),
        .DW   (BIP_W)
    ) u_rd_bip_s2 (
        .data_in  (rd_bip_s1_flat),
        .sel      (rd_ch_hi_s1),
        .data_out (rd_bip_s2_w)
    );

    // Balanced binary OR-reduction tree across all N_CH egress BIP-16 registers
    wire [OR_NODES*BIP_W-1:0] or_node;
    assign or_node[0 +: N_CH*BIP_W] = bip_flat;

    genvar os, oj;
    generate
        for (os = 0; os < CH_W; os = os + 1) begin : gen_or_stage
            localparam SRC_OFF = (2 * N_CH) - ((2 * N_CH) >> os);
            localparam DST_OFF = (2 * N_CH) - ((2 * N_CH) >> (os + 1));
            localparam CNT     = N_CH >> (os + 1);

            for (oj = 0; oj < CNT; oj = oj + 1) begin : gen_or_node
                assign or_node[(DST_OFF + oj)*BIP_W +: BIP_W] =
                    or_node[(SRC_OFF + 2*oj    )*BIP_W +: BIP_W] |
                    or_node[(SRC_OFF + 2*oj + 1)*BIP_W +: BIP_W];
            end
        end
    endgenerate

    wire [BIP_W-1:0] bip_or_comb;
    assign bip_or_comb = or_node[(OR_NODES - 1)*BIP_W +: BIP_W];

    // Registered stage-2 readout outputs and global BIP-16 OR status
    always @(posedge clk) begin
        if (rst) begin
            out_word   <= {DW{1'b0}};
            out_bip16  <= {BIP_W{1'b0}};
            all_bip_or <= {BIP_W{1'b0}};
        end else begin
            out_word   <= rd_out_s2_w;
            out_bip16  <= rd_bip_s2_w;
            all_bip_or <= bip_or_comb;
        end
    end
endmodule
