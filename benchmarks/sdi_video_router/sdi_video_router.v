// Broadcast 12G-SDI (SMPTE 292M/424M) non-blocking N_CH x N_CH 10-bit
// serial-digital video routing crosspoint matrix with programmable
// unicast/multicast route map, per-output TRS (3FF/000) sync-word detection,
// and per-output running CRC-10 line-check signature.

module sdi_mux #(
    parameter N_IN  = 128,
    parameter SEL_W = 7,
    parameter DW    = 10
) (
    input  wire [N_IN*DW-1:0] din,
    input  wire [SEL_W-1:0]   sel,
    output wire [DW-1:0]      dout
);
    // Complete binary tree laid out in 1-based heap order (shifted by -1):
    //   leaves:   heap nodes N_IN .. 2*N_IN-1 -> offsets (N_IN-1) .. (2*N_IN-2)
    //   internal: heap nodes 1 .. N_IN-1      -> offsets 0 .. (N_IN-2)
    //   root:     heap node 1                 -> offset 0
    wire [(2*N_IN-1)*DW-1:0] tree;

    genvar i, lvl, j;
    generate
        for (i = 0; i < N_IN; i = i + 1) begin : gen_leaf
            assign tree[(N_IN + i - 1)*DW +: DW] = din[i*DW +: DW];
        end

        for (lvl = 0; lvl < SEL_W; lvl = lvl + 1) begin : gen_lvl
            for (j = 0; j < (1 << lvl); j = j + 1) begin : gen_node
                localparam integer NODE = (1 << lvl) + j;
                assign tree[(NODE - 1)*DW +: DW] =
                    sel[SEL_W - 1 - lvl]
                        ? tree[(2*NODE)*DW +: DW]
                        : tree[(2*NODE - 1)*DW +: DW];
            end
        end
    endgenerate

    assign dout = tree[DW-1:0];
endmodule

module sdi_or_tree #(
    parameter N_IN = 128,
    parameter DW   = 10
) (
    input  wire [N_IN*DW-1:0] din,
    output wire [DW-1:0]      dout
);
    wire [(2*N_IN-1)*DW-1:0] tree;

    genvar i, k;
    generate
        for (i = 0; i < N_IN; i = i + 1) begin : gen_leaf
            assign tree[(N_IN + i - 1)*DW +: DW] = din[i*DW +: DW];
        end

        for (k = 1; k < N_IN; k = k + 1) begin : gen_or
            assign tree[(k - 1)*DW +: DW] =
                tree[(2*k - 1)*DW +: DW] | tree[(2*k)*DW +: DW];
        end
    endgenerate

    assign dout = tree[DW-1:0];
endmodule

module sdi_video_router #(
    parameter N_CH = 128,
    parameter CH_W = 7,
    parameter DW   = 10
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            map_we,
    input  wire [CH_W-1:0] map_out_ch,
    input  wire [CH_W-1:0] map_in_ch,
    input  wire            in_we,
    input  wire [CH_W-1:0] in_ch,
    input  wire [DW-1:0]   in_sample,
    input  wire            sample_strobe,
    input  wire            crc_clear,
    input  wire [CH_W-1:0] rd_ch,
    output reg  [DW-1:0]   out_sample,
    output reg  [DW-1:0]   out_crc10,
    output reg             out_trs_flag,
    output wire [DW-1:0]   all_crc_or
);
    // ITU-T / SMPTE CRC-10 polynomial: x^10 + x^9 + x^5 + x^4 + x + 1 (0x233)
    localparam [DW-1:0] CRC_POLY = 10'h233;

    // 2-stage readout mux dimensions (works for any power-of-2 N_CH >= 4)
    localparam integer RD_W   = (2 * DW) + 1;
    localparam integer STG1_W = (CH_W + 1) / 2;
    localparam integer STG2_W = CH_W - STG1_W;
    localparam integer GRP_SZ = (1 << STG1_W);
    localparam integer N_GRP  = (1 << STG2_W);

    wire [N_CH*DW-1:0]   in_flat;
    wire [N_CH*RD_W-1:0] rd_flat;
    wire [N_CH*DW-1:0]   crc_flat;

    // Ingress 10-bit SDI sample register bank (scalar registers per channel)
    genvar i;
    generate
        for (i = 0; i < N_CH; i = i + 1) begin : gen_in
            localparam [CH_W-1:0] IN_IDX = i;
            reg [DW-1:0] in_reg;

            always @(posedge clk) begin
                if (rst) begin
                    in_reg <= {DW{1'b0}};
                end else if (in_we && (in_ch == IN_IDX)) begin
                    in_reg <= in_sample;
                end
            end

            assign in_flat[i*DW +: DW] = in_reg;
        end
    endgenerate

    // Non-blocking N_CH x N_CH crosspoint matrix, route map, TRS detector, CRC-10
    genvar o;
    generate
        for (o = 0; o < N_CH; o = o + 1) begin : gen_out
            localparam [CH_W-1:0] OUT_IDX = o;
            reg [CH_W-1:0] conn_map;
            reg [DW-1:0]   out_reg;
            reg            trs_reg;
            reg [DW-1:0]   crc_reg;

            wire [DW-1:0] sw;
            wire          trs_hit;
            wire [DW-1:0] crc_next;

            sdi_mux #(
                .N_IN  (N_CH),
                .SEL_W (CH_W),
                .DW    (DW)
            ) u_xpt_mux (
                .din  (in_flat),
                .sel  (conn_map),
                .dout (sw)
            );

            // SMPTE 292M/424M TRS sync words: 10'h3FF (all-1) and 10'h000 (all-0)
            assign trs_hit  = (&sw) | (~|sw);
            assign crc_next = {crc_reg[DW-2:0], 1'b0}
                              ^ (crc_reg[DW-1] ? CRC_POLY : {DW{1'b0}})
                              ^ sw;

            always @(posedge clk) begin
                if (rst) begin
                    conn_map <= OUT_IDX;
                    out_reg  <= {DW{1'b0}};
                    trs_reg  <= 1'b0;
                    crc_reg  <= {DW{1'b0}};
                end else begin
                    if (map_we && (map_out_ch == OUT_IDX)) begin
                        conn_map <= map_in_ch;
                    end
                    if (sample_strobe) begin
                        out_reg <= sw;
                        trs_reg <= trs_hit;
                    end
                    if (crc_clear) begin
                        crc_reg <= {DW{1'b0}};
                    end else if (sample_strobe) begin
                        crc_reg <= crc_next;
                    end
                end
            end

            assign rd_flat[o*RD_W +: RD_W] = {out_reg, crc_reg, trs_reg};
            assign crc_flat[o*DW +: DW]    = crc_reg;
        end
    endgenerate

    // Balanced OR-reduction tree across all egress CRC-10 signatures
    sdi_or_tree #(
        .N_IN (N_CH),
        .DW   (DW)
    ) u_crc_or (
        .din  (crc_flat),
        .dout (all_crc_or)
    );

    // 2-stage pipelined readout mux: rd_ch -> (out_sample, out_crc10, out_trs_flag)
    wire [N_GRP*RD_W-1:0] stg1_flat;
    reg  [STG2_W-1:0]     rd_ch_s1;

    always @(posedge clk) begin
        if (rst) begin
            rd_ch_s1 <= {STG2_W{1'b0}};
        end else begin
            rd_ch_s1 <= rd_ch[CH_W-1:STG1_W];
        end
    end

    genvar g;
    generate
        for (g = 0; g < N_GRP; g = g + 1) begin : gen_rd_s1
            wire [RD_W-1:0] grp_mux_out;
            reg  [RD_W-1:0] grp_reg;

            sdi_mux #(
                .N_IN  (GRP_SZ),
                .SEL_W (STG1_W),
                .DW    (RD_W)
            ) u_rd_s1_mux (
                .din  (rd_flat[g*GRP_SZ*RD_W +: GRP_SZ*RD_W]),
                .sel  (rd_ch[STG1_W-1:0]),
                .dout (grp_mux_out)
            );

            always @(posedge clk) begin
                if (rst) begin
                    grp_reg <= {RD_W{1'b0}};
                end else begin
                    grp_reg <= grp_mux_out;
                end
            end

            assign stg1_flat[g*RD_W +: RD_W] = grp_reg;
        end
    endgenerate

    wire [RD_W-1:0] stg2_mux_out;

    sdi_mux #(
        .N_IN  (N_GRP),
        .SEL_W (STG2_W),
        .DW    (RD_W)
    ) u_rd_s2_mux (
        .din  (stg1_flat),
        .sel  (rd_ch_s1),
        .dout (stg2_mux_out)
    );

    always @(posedge clk) begin
        if (rst) begin
            out_sample   <= {DW{1'b0}};
            out_crc10    <= {DW{1'b0}};
            out_trs_flag <= 1'b0;
        end else begin
            out_sample   <= stg2_mux_out[RD_W-1 : DW+1];
            out_crc10    <= stg2_mux_out[DW     : 1];
            out_trs_flag <= stg2_mux_out[0];
        end
    end
endmodule
