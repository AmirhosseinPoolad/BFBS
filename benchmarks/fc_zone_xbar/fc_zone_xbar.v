// Fibre Channel (64GFC) 256x256 non-blocking 48-bit crosspoint switch fabric
// with programmable unicast/multicast route map, per-port hardware zoning ACL
// enforcement, BIP-16 folded parity checking, SOF ordered-set detection
// (16'hBC95), and per-port dual 256K-entry BRAM ingress/egress virtual-output
// frame buffers.

module fc_mux #(
    parameter integer N_IN  = 256,
    parameter integer SEL_W = 8,
    parameter integer W     = 48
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

module fc_or_tree #(
    parameter integer N_IN = 16,
    parameter integer LVLS = 4,
    parameter integer W    = 16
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

module fc_zone_xbar #(
    parameter integer N_PORTS   = 256,
    parameter integer PORT_W    = 8,
    parameter integer DW        = 48,
    parameter integer BUF_DEPTH = 262144,
    parameter integer BUF_W     = 18,
    parameter integer ZONE_W    = 4,
    parameter integer VIOL_W    = 8
) (
    input  wire              clk,
    input  wire              rst,

    // Narrow ingress BRAM write interface
    input  wire              ing_we,
    input  wire [PORT_W-1:0] ing_port,
    input  wire [BUF_W-1:0]  ing_addr,
    input  wire [DW-1:0]     ing_data,

    // Route map & hardware zoning ACL configuration
    input  wire              map_we,
    input  wire              izone_we,
    input  wire [PORT_W-1:0] cfg_port,
    input  wire [PORT_W-1:0] cfg_src,
    input  wire [ZONE_W-1:0] cfg_zone,
    input  wire              cfg_zen,

    // Frame switching execution control
    input  wire              frame_step,
    input  wire [BUF_W-1:0]  step_rd_addr,
    input  wire [BUF_W-1:0]  step_wr_addr,
    input  wire              par_clear,

    // Narrow pipelined egress buffer & status readout
    input  wire [PORT_W-1:0] rd_port,
    input  wire [BUF_W-1:0]  rd_addr,
    output reg  [DW-1:0]     rd_eg_data,
    output reg  [15:0]       rd_bip16,
    output reg               rd_sof_det,
    output reg               rd_zone_viol,
    output reg  [VIOL_W-1:0] rd_viol_cnt,
    output reg               any_zone_viol,
    output reg  [15:0]       all_bip_or
);
    localparam [15:0]  SOF_MARKER = 16'hBC95;
    localparam integer LO_W       = PORT_W >> 1;
    localparam integer HI_W       = PORT_W - LO_W;
    localparam integer N_LO       = 1 << LO_W;
    localparam integer N_HI       = 1 << HI_W;

    // Frame switching pipeline control registers
    reg             step_d1;
    reg             step_d2;
    reg [BUF_W-1:0] wr_addr_d1;
    reg [BUF_W-1:0] wr_addr_d2;

    always @(posedge clk) begin
        if (rst) begin
            step_d1    <= 1'b0;
            step_d2    <= 1'b0;
            wr_addr_d1 <= {BUF_W{1'b0}};
            wr_addr_d2 <= {BUF_W{1'b0}};
        end else begin
            step_d1    <= frame_step;
            step_d2    <= step_d1;
            wr_addr_d1 <= step_wr_addr;
            wr_addr_d2 <= wr_addr_d1;
        end
    end

    // Packed interconnect buses across ports
    wire [N_PORTS*DW-1:0]     ing_word_bus;
    wire [N_PORTS*ZONE_W-1:0] in_zone_bus;
    wire [N_PORTS*DW-1:0]     eg_rd_bus;
    wire [N_PORTS*16-1:0]     bip16_bus;
    wire [N_PORTS-1:0]        sof_bus;
    wire [N_PORTS-1:0]        viol_bus;
    wire [N_PORTS*VIOL_W-1:0] vcnt_bus;

    genvar i, o, g;

    // -------------------------------------------------------------------------
    // Ingress ports: per-port 1W1R sync BRAM + hardware ingress zone ID
    // -------------------------------------------------------------------------
    generate
        for (i = 0; i < N_PORTS; i = i + 1) begin : gen_ing
            localparam [PORT_W-1:0] IN_IDX = i;

            reg [DW-1:0]     ing_mem [0:BUF_DEPTH-1];
            reg [DW-1:0]     ing_rd_q;
            reg [ZONE_W-1:0] in_zone;

            wire ing_port_we = ing_we && (ing_port == IN_IDX);

            // Simple dual-port BRAM (no reset for clean $mem_v2 inference)
            always @(posedge clk) begin
                if (ing_port_we) begin
                    ing_mem[ing_addr] <= ing_data;
                end
                ing_rd_q <= ing_mem[step_rd_addr];
            end

            always @(posedge clk) begin
                if (rst) begin
                    in_zone <= {ZONE_W{1'b0}};
                end else if (izone_we && (cfg_port == IN_IDX)) begin
                    in_zone <= cfg_zone;
                end
            end

            assign ing_word_bus[i*DW +: DW]         = ing_rd_q;
            assign in_zone_bus[i*ZONE_W +: ZONE_W]  = in_zone;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Egress ports: route/zone config, 256:1 crosspoint + ACL, egress BRAM,
    //               BIP-16 accumulator, SOF marker detect, violation counter
    // -------------------------------------------------------------------------
    generate
        for (o = 0; o < N_PORTS; o = o + 1) begin : gen_eg
            localparam [PORT_W-1:0] OUT_IDX = o;

            // Route map & zoning ACL configuration registers
            reg [PORT_W-1:0] route_src;
            reg [ZONE_W-1:0] out_zone;
            reg              zone_en;

            always @(posedge clk) begin
                if (rst) begin
                    route_src <= OUT_IDX;
                    out_zone  <= {ZONE_W{1'b0}};
                    zone_en   <= 1'b0;
                end else if (map_we && (cfg_port == OUT_IDX)) begin
                    route_src <= cfg_src;
                    out_zone  <= cfg_zone;
                    zone_en   <= cfg_zen;
                end
            end

            // Stage 1 (in parallel with ingress BRAM read): look up source zone
            wire [ZONE_W-1:0] src_zone_w;
            reg  [ZONE_W-1:0] src_zone_d1;
            reg  [PORT_W-1:0] route_src_d1;
            reg  [ZONE_W-1:0] out_zone_d1;
            reg               zone_en_d1;

            fc_mux #(
                .N_IN  (N_PORTS),
                .SEL_W (PORT_W),
                .W     (ZONE_W)
            ) u_zone_mux (
                .din  (in_zone_bus),
                .sel  (route_src),
                .dout (src_zone_w)
            );

            always @(posedge clk) begin
                src_zone_d1  <= src_zone_w;
                route_src_d1 <= route_src;
                out_zone_d1  <= out_zone;
                zone_en_d1   <= zone_en;
            end

            // Stage 2: 256:1 48-bit crosspoint mux + hardware zoning ACL mask
            wire [DW-1:0] mux_word;
            wire          zone_ok = (~zone_en_d1) | (src_zone_d1 == out_zone_d1);

            fc_mux #(
                .N_IN  (N_PORTS),
                .SEL_W (PORT_W),
                .W     (DW)
            ) u_data_mux (
                .din  (ing_word_bus),
                .sel  (route_src_d1),
                .dout (mux_word)
            );

            reg [DW-1:0] eg_word;
            reg          eg_viol;

            always @(posedge clk) begin
                if (rst) begin
                    eg_word <= {DW{1'b0}};
                    eg_viol <= 1'b0;
                end else if (step_d1) begin
                    eg_word <= zone_ok ? mux_word : {DW{1'b0}};
                    eg_viol <= ~zone_ok;
                end
            end

            // Stage 3: per-port 1W1R sync egress BRAM + BIP-16 + SOF + viol_cnt
            reg [DW-1:0]     eg_mem [0:BUF_DEPTH-1];
            reg [DW-1:0]     eg_rd_q;
            reg [15:0]       bip16;
            reg              sof_det;
            reg [VIOL_W-1:0] viol_cnt;

            wire [15:0] bip_fold = eg_word[47:32] ^ eg_word[31:16] ^ eg_word[15:0];
            wire        sof_hit  = (eg_word[47:32] == SOF_MARKER);

            // Simple dual-port BRAM (no reset for clean $mem_v2 inference)
            always @(posedge clk) begin
                if (step_d2) begin
                    eg_mem[wr_addr_d2] <= eg_word;
                end
                eg_rd_q <= eg_mem[rd_addr];
            end

            always @(posedge clk) begin
                if (rst) begin
                    bip16    <= 16'h0000;
                    sof_det  <= 1'b0;
                    viol_cnt <= {VIOL_W{1'b0}};
                end else begin
                    if (par_clear) begin
                        bip16 <= 16'h0000;
                    end else if (step_d2) begin
                        bip16 <= bip16 ^ bip_fold;
                    end
                    if (step_d2) begin
                        sof_det <= sof_hit;
                        if (eg_viol) begin
                            viol_cnt <= viol_cnt + {{(VIOL_W-1){1'b0}}, 1'b1};
                        end
                    end
                end
            end

            assign eg_rd_bus[o*DW +: DW]         = eg_rd_q;
            assign bip16_bus[o*16 +: 16]         = bip16;
            assign sof_bus[o]                    = sof_det;
            assign viol_bus[o]                   = eg_viol;
            assign vcnt_bus[o*VIOL_W +: VIOL_W]  = viol_cnt;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipelined 2-stage readout muxes (N_HI groups of N_LO -> 1)
    // Latency from (rd_port, rd_addr) to rd_* outputs: 3 clock cycles
    // -------------------------------------------------------------------------
    reg [PORT_W-1:0] rd_port_r1;
    reg [HI_W-1:0]   rd_port_hi_r2;

    always @(posedge clk) begin
        if (rst) begin
            rd_port_r1    <= {PORT_W{1'b0}};
            rd_port_hi_r2 <= {HI_W{1'b0}};
        end else begin
            rd_port_r1    <= rd_port;
            rd_port_hi_r2 <= rd_port_r1[PORT_W-1:LO_W];
        end
    end

    wire [N_HI*DW-1:0]     rd_eg_mid_bus;
    wire [N_HI*16-1:0]     rd_bip_mid_bus;
    wire [N_HI-1:0]        rd_sof_mid_bus;
    wire [N_HI-1:0]        rd_viol_mid_bus;
    wire [N_HI*VIOL_W-1:0] rd_vcnt_mid_bus;
    wire [N_HI-1:0]        any_viol_mid_bus;
    wire [N_HI*16-1:0]     bip_or_mid_bus;

    generate
        for (g = 0; g < N_HI; g = g + 1) begin : gen_rd_grp
            wire [DW-1:0]     eg_grp_w;
            wire [15:0]       bip_grp_w;
            wire              sof_grp_w;
            wire              viol_grp_w;
            wire [VIOL_W-1:0] vcnt_grp_w;
            wire              any_viol_grp_w;
            wire [15:0]       bip_or_grp_w;

            fc_mux #(
                .N_IN  (N_LO),
                .SEL_W (LO_W),
                .W     (DW)
            ) u_rd_eg_s1 (
                .din  (eg_rd_bus[g*N_LO*DW +: N_LO*DW]),
                .sel  (rd_port_r1[LO_W-1:0]),
                .dout (eg_grp_w)
            );

            fc_mux #(
                .N_IN  (N_LO),
                .SEL_W (LO_W),
                .W     (16)
            ) u_rd_bip_s1 (
                .din  (bip16_bus[g*N_LO*16 +: N_LO*16]),
                .sel  (rd_port_r1[LO_W-1:0]),
                .dout (bip_grp_w)
            );

            fc_mux #(
                .N_IN  (N_LO),
                .SEL_W (LO_W),
                .W     (1)
            ) u_rd_sof_s1 (
                .din  (sof_bus[g*N_LO +: N_LO]),
                .sel  (rd_port_r1[LO_W-1:0]),
                .dout (sof_grp_w)
            );

            fc_mux #(
                .N_IN  (N_LO),
                .SEL_W (LO_W),
                .W     (1)
            ) u_rd_viol_s1 (
                .din  (viol_bus[g*N_LO +: N_LO]),
                .sel  (rd_port_r1[LO_W-1:0]),
                .dout (viol_grp_w)
            );

            fc_mux #(
                .N_IN  (N_LO),
                .SEL_W (LO_W),
                .W     (VIOL_W)
            ) u_rd_vcnt_s1 (
                .din  (vcnt_bus[g*N_LO*VIOL_W +: N_LO*VIOL_W]),
                .sel  (rd_port_r1[LO_W-1:0]),
                .dout (vcnt_grp_w)
            );

            fc_or_tree #(
                .N_IN (N_LO),
                .LVLS (LO_W),
                .W    (1)
            ) u_any_viol_s1 (
                .din  (viol_bus[g*N_LO +: N_LO]),
                .dout (any_viol_grp_w)
            );

            fc_or_tree #(
                .N_IN (N_LO),
                .LVLS (LO_W),
                .W    (16)
            ) u_bip_or_s1 (
                .din  (bip16_bus[g*N_LO*16 +: N_LO*16]),
                .dout (bip_or_grp_w)
            );

            reg [DW-1:0]     eg_grp_q;
            reg [15:0]       bip_grp_q;
            reg              sof_grp_q;
            reg              viol_grp_q;
            reg [VIOL_W-1:0] vcnt_grp_q;
            reg              any_viol_grp_q;
            reg [15:0]       bip_or_grp_q;

            always @(posedge clk) begin
                if (rst) begin
                    eg_grp_q       <= {DW{1'b0}};
                    bip_grp_q      <= 16'h0000;
                    sof_grp_q      <= 1'b0;
                    viol_grp_q     <= 1'b0;
                    vcnt_grp_q     <= {VIOL_W{1'b0}};
                    any_viol_grp_q <= 1'b0;
                    bip_or_grp_q   <= 16'h0000;
                end else begin
                    eg_grp_q       <= eg_grp_w;
                    bip_grp_q      <= bip_grp_w;
                    sof_grp_q      <= sof_grp_w;
                    viol_grp_q     <= viol_grp_w;
                    vcnt_grp_q     <= vcnt_grp_w;
                    any_viol_grp_q <= any_viol_grp_w;
                    bip_or_grp_q   <= bip_or_grp_w;
                end
            end

            assign rd_eg_mid_bus[g*DW +: DW]          = eg_grp_q;
            assign rd_bip_mid_bus[g*16 +: 16]         = bip_grp_q;
            assign rd_sof_mid_bus[g]                  = sof_grp_q;
            assign rd_viol_mid_bus[g]                 = viol_grp_q;
            assign rd_vcnt_mid_bus[g*VIOL_W +: VIOL_W] = vcnt_grp_q;
            assign any_viol_mid_bus[g]                = any_viol_grp_q;
            assign bip_or_mid_bus[g*16 +: 16]         = bip_or_grp_q;
        end
    endgenerate

    wire [DW-1:0]     rd_eg_s2_w;
    wire [15:0]       rd_bip_s2_w;
    wire              rd_sof_s2_w;
    wire              rd_viol_s2_w;
    wire [VIOL_W-1:0] rd_vcnt_s2_w;
    wire              any_viol_s2_w;
    wire [15:0]       bip_or_s2_w;

    fc_mux #(
        .N_IN  (N_HI),
        .SEL_W (HI_W),
        .W     (DW)
    ) u_rd_eg_s2 (
        .din  (rd_eg_mid_bus),
        .sel  (rd_port_hi_r2),
        .dout (rd_eg_s2_w)
    );

    fc_mux #(
        .N_IN  (N_HI),
        .SEL_W (HI_W),
        .W     (16)
    ) u_rd_bip_s2 (
        .din  (rd_bip_mid_bus),
        .sel  (rd_port_hi_r2),
        .dout (rd_bip_s2_w)
    );

    fc_mux #(
        .N_IN  (N_HI),
        .SEL_W (HI_W),
        .W     (1)
    ) u_rd_sof_s2 (
        .din  (rd_sof_mid_bus),
        .sel  (rd_port_hi_r2),
        .dout (rd_sof_s2_w)
    );

    fc_mux #(
        .N_IN  (N_HI),
        .SEL_W (HI_W),
        .W     (1)
    ) u_rd_viol_s2 (
        .din  (rd_viol_mid_bus),
        .sel  (rd_port_hi_r2),
        .dout (rd_viol_s2_w)
    );

    fc_mux #(
        .N_IN  (N_HI),
        .SEL_W (HI_W),
        .W     (VIOL_W)
    ) u_rd_vcnt_s2 (
        .din  (rd_vcnt_mid_bus),
        .sel  (rd_port_hi_r2),
        .dout (rd_vcnt_s2_w)
    );

    fc_or_tree #(
        .N_IN (N_HI),
        .LVLS (HI_W),
        .W    (1)
    ) u_any_viol_s2 (
        .din  (any_viol_mid_bus),
        .dout (any_viol_s2_w)
    );

    fc_or_tree #(
        .N_IN (N_HI),
        .LVLS (HI_W),
        .W    (16)
    ) u_bip_or_s2 (
        .din  (bip_or_mid_bus),
        .dout (bip_or_s2_w)
    );

    always @(posedge clk) begin
        if (rst) begin
            rd_eg_data    <= {DW{1'b0}};
            rd_bip16      <= 16'h0000;
            rd_sof_det    <= 1'b0;
            rd_zone_viol  <= 1'b0;
            rd_viol_cnt   <= {VIOL_W{1'b0}};
            any_zone_viol <= 1'b0;
            all_bip_or    <= 16'h0000;
        end else begin
            rd_eg_data    <= rd_eg_s2_w;
            rd_bip16      <= rd_bip_s2_w;
            rd_sof_det    <= rd_sof_s2_w;
            rd_zone_viol  <= rd_viol_s2_w;
            rd_viol_cnt   <= rd_vcnt_s2_w;
            any_zone_viol <= any_viol_s2_w;
            all_bip_or    <= bip_or_s2_w;
        end
    end
endmodule
