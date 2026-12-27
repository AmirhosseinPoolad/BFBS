// 5G/LTE CPRI/eCPRI 32x32 20-bit complex I/Q Antenna-Carrier (AxC)
// non-blocking crosspoint switching fabric with programmable unicast/multicast
// route map, per-output frame-sync marker detection, and per-output 10-bit
// folded I/Q XOR parity monitoring.

module cpri_mux #(
    parameter N_IN  = 32,
    parameter SEL_W = 5,
    parameter W     = 20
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

module cpri_or_tree #(
    parameter N_IN = 32,
    parameter LVLS = 5,
    parameter W    = 10
) (
    input  wire [N_IN*W-1:0] din,
    output wire [W-1:0]      dout
);
    wire [N_IN*W-1:0] stage [0:LVLS];
    assign stage[0] = din;

    genvar s, k;
    generate
        for (s = 0; s < LVLS; s = s + 1) begin : gen_lvl
            localparam integer CNT = N_IN >> (s + 1);
            for (k = 0; k < CNT; k = k + 1) begin : gen_o
                assign stage[s+1][k*W +: W] = stage[s][(2*k)*W     +: W]
                                            | stage[s][(2*k + 1)*W +: W];
            end
            if (CNT * W < N_IN * W) begin : gen_pad
                assign stage[s+1][N_IN*W-1 : CNT*W] = {(N_IN - CNT)*W{1'b0}};
            end
        end
    endgenerate

    assign dout = stage[LVLS][W-1:0];
endmodule

module cpri_axc_xbar #(
    parameter N_CH = 32,
    parameter CH_W = 5,
    parameter DW   = 20
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            map_we,
    input  wire [CH_W-1:0] map_out_ch,
    input  wire [CH_W-1:0] map_in_ch,
    input  wire            in_we,
    input  wire [CH_W-1:0] in_ch,
    input  wire [DW-1:0]   in_iq,
    input  wire            frame_strobe,
    input  wire            par_clear,
    input  wire [CH_W-1:0] rd_ch,
    output reg  [DW-1:0]   out_iq,
    output reg  [DW/2-1:0] out_par,
    output reg             out_sync,
    output wire [DW/2-1:0] all_par_or
);
    localparam integer PW = DW >> 1;
    localparam [DW-1:0] SYNC_WORD = 20'hABCDE;

    wire [N_CH*DW-1:0] in_bus;
    wire [N_CH*DW-1:0] out_bus;
    wire [N_CH*PW-1:0] par_bus;
    wire [N_CH-1:0]    sync_bus;

    genvar i, o;

    // Ingress AxC sample registers (scalar regs via generate, no memory inference)
    generate
        for (i = 0; i < N_CH; i = i + 1) begin : gen_in
            localparam [CH_W-1:0] IN_IDX = i;
            reg [DW-1:0] in_reg;

            always @(posedge clk) begin
                if (rst) begin
                    in_reg <= {DW{1'b0}};
                end else if (in_we && (in_ch == IN_IDX)) begin
                    in_reg <= in_iq;
                end
            end

            assign in_bus[i*DW +: DW] = in_reg;
        end
    endgenerate

    // Programmable route map and per-egress crossbar mux + sync + parity
    generate
        for (o = 0; o < N_CH; o = o + 1) begin : gen_out
            localparam [CH_W-1:0] OUT_IDX = o;
            reg  [CH_W-1:0] conn_map;
            reg  [DW-1:0]   out_reg;
            reg             sync_reg;
            reg  [PW-1:0]   par_reg;
            wire [DW-1:0]   sw;

            always @(posedge clk) begin
                if (rst) begin
                    conn_map <= OUT_IDX;
                end else if (map_we && (map_out_ch == OUT_IDX)) begin
                    conn_map <= map_in_ch;
                end
            end

            cpri_mux #(
                .N_IN  (N_CH),
                .SEL_W (CH_W),
                .W     (DW)
            ) u_xbar_mux (
                .din (in_bus),
                .sel (conn_map),
                .dout(sw)
            );

            always @(posedge clk) begin
                if (rst) begin
                    out_reg  <= {DW{1'b0}};
                    sync_reg <= 1'b0;
                    par_reg  <= {PW{1'b0}};
                end else begin
                    if (frame_strobe) begin
                        out_reg  <= sw;
                        sync_reg <= (sw == SYNC_WORD);
                    end
                    if (par_clear) begin
                        par_reg <= {PW{1'b0}};
                    end else if (frame_strobe) begin
                        par_reg <= par_reg ^ sw[DW-1:PW] ^ sw[PW-1:0];
                    end
                end
            end

            assign out_bus[o*DW +: DW] = out_reg;
            assign par_bus[o*PW +: PW] = par_reg;
            assign sync_bus[o]         = sync_reg;
        end
    endgenerate

    // Balanced OR-reduction tree over all egress folded parity accumulators
    cpri_or_tree #(
        .N_IN (N_CH),
        .LVLS (CH_W),
        .W    (PW)
    ) u_par_or_tree (
        .din (par_bus),
        .dout(all_par_or)
    );

    // Registered readout muxes for egress data, parity, and sync flag
    wire [DW-1:0] rd_iq_w;
    wire [PW-1:0] rd_par_w;
    wire          rd_sync_w;

    cpri_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (DW)
    ) u_rd_iq_mux (
        .din (out_bus),
        .sel (rd_ch),
        .dout(rd_iq_w)
    );

    cpri_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (PW)
    ) u_rd_par_mux (
        .din (par_bus),
        .sel (rd_ch),
        .dout(rd_par_w)
    );

    cpri_mux #(
        .N_IN  (N_CH),
        .SEL_W (CH_W),
        .W     (1)
    ) u_rd_sync_mux (
        .din (sync_bus),
        .sel (rd_ch),
        .dout(rd_sync_w)
    );

    always @(posedge clk) begin
        if (rst) begin
            out_iq   <= {DW{1'b0}};
            out_par  <= {PW{1'b0}};
            out_sync <= 1'b0;
        end else begin
            out_iq   <= rd_iq_w;
            out_par  <= rd_par_w;
            out_sync <= rd_sync_w;
        end
    end
endmodule
