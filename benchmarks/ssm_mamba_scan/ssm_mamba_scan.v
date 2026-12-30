// =============================================================================
// ssm_mamba_scan.v
// Selective State-Space Model (Mamba / S6, Gu & Dao 2023) Parallel Associative
// Prefix-Scan Accelerator in signed 16-bit Q4.12 fixed-point (Verilog-2005).
//
// Five heterogeneous Mamba S6 subsystems:
//   1. Input/Gate/Selective-Param BRAMs (X, Z, DT, B, C) & Param Regs
//      (conv_w[d][0..3], A_neg[d][n] > 0, D_skip[d]).
//   2. Stage 1 - Causal Depthwise 1D Conv (d_conv=4) with persistent cross-chunk
//      3-tap causal history + 64-entry piecewise-linear BRAM SiLU LUT.
//   3. Stage 2 - Input-Dependent ZOH Discretization across PAR_DN=32 parallel
//      (channel, state) lanes: A_bar = exp(-Delta * |A|) via 64-entry PWL BRAM
//      Exp LUT, and B_bar*u = (Delta * B) * u.
//   4. Stage 3 - 5-Stage Pipelined Kogge-Stone Parallel Associative Prefix-Scan
//      Tree (L=32, PAR_DN=32, 2 passes covering D_MODEL=16 x N_STATE=4) plus
//      cross-chunk hidden-state carry-in & checkpointing.
//   5. Stage 4 - State Projection (sum_n C*h), Skip Connection (D*u), SiLU
//      Output Gating (y * SiLU(z)) via 64-entry PWL BRAM SiLU LUT & Output BRAM.
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Simple Dual-Port Synchronous BRAM (1 write port, 1 read port)
// -----------------------------------------------------------------------------
module mamba_sdp_ram #(
    parameter DEPTH  = 32,
    parameter ADDR_W = 5,
    parameter DATA_W = 16
) (
    input  wire                     clk,
    input  wire                     we,
    input  wire [ADDR_W-1:0]        waddr,
    input  wire signed [DATA_W-1:0] wdata,
    input  wire [ADDR_W-1:0]        raddr,
    output reg  signed [DATA_W-1:0] rdata
);
    reg signed [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// -----------------------------------------------------------------------------
// 64-Entry Piecewise-Linear BRAM LUT for exp(-p), p in [0, 8.0), step = 0.125
// Format: rdata[31:16] = signed Q4.12 base, rdata[15:0] = signed Q4.12 delta
// -----------------------------------------------------------------------------
module mamba_exp_lut (
    input  wire        clk,
    input  wire [5:0]  addr,
    output reg  [31:0] rdata
);
    reg [31:0] mem [0:63];

    initial begin
        mem[ 0] = 32'h1000fe1f; // p=0.000: base=4096, slope=-481
        mem[ 1] = 32'h0e1ffe57; // p=0.125: base=3615, slope=-425
        mem[ 2] = 32'h0c76fe89; // p=0.250: base=3190, slope=-375
        mem[ 3] = 32'h0afffeb5; // p=0.375: base=2815, slope=-331
        mem[ 4] = 32'h09b4fedc; // p=0.500: base=2484, slope=-292
        mem[ 5] = 32'h0890fefe; // p=0.625: base=2192, slope=-258
        mem[ 6] = 32'h078fff1d; // p=0.750: base=1935, slope=-227
        mem[ 7] = 32'h06abff37; // p=0.875: base=1707, slope=-201
        mem[ 8] = 32'h05e3ff4f; // p=1.000: base=1507, slope=-177
        mem[ 9] = 32'h0532ff64; // p=1.125: base=1330, slope=-156
        mem[10] = 32'h0496ff76; // p=1.250: base=1174, slope=-138
        mem[11] = 32'h040cff86; // p=1.375: base=1036, slope=-122
        mem[12] = 32'h0392ff95; // p=1.500: base= 914, slope=-107
        mem[13] = 32'h0327ffa1; // p=1.625: base= 807, slope= -95
        mem[14] = 32'h02c8ffac; // p=1.750: base= 712, slope= -84
        mem[15] = 32'h0274ffb6; // p=1.875: base= 628, slope= -74
        mem[16] = 32'h022affbf; // p=2.000: base= 554, slope= -65
        mem[17] = 32'h01e9ffc7; // p=2.125: base= 489, slope= -57
        mem[18] = 32'h01b0ffcd; // p=2.250: base= 432, slope= -51
        mem[19] = 32'h017dffd3; // p=2.375: base= 381, slope= -45
        mem[20] = 32'h0150ffd8; // p=2.500: base= 336, slope= -40
        mem[21] = 32'h0129ffdd; // p=2.625: base= 297, slope= -35
        mem[22] = 32'h0106ffe1; // p=2.750: base= 262, slope= -31
        mem[23] = 32'h00e7ffe5; // p=2.875: base= 231, slope= -27
        mem[24] = 32'h00ccffe8; // p=3.000: base= 204, slope= -24
        mem[25] = 32'h00b4ffeb; // p=3.125: base= 180, slope= -21
        mem[26] = 32'h009fffed; // p=3.250: base= 159, slope= -19
        mem[27] = 32'h008cfff0; // p=3.375: base= 140, slope= -16
        mem[28] = 32'h007cfff1; // p=3.500: base= 124, slope= -15
        mem[29] = 32'h006dfff3; // p=3.625: base= 109, slope= -13
        mem[30] = 32'h0060fff5; // p=3.750: base=  96, slope= -11
        mem[31] = 32'h0055fff6; // p=3.875: base=  85, slope= -10
        mem[32] = 32'h004bfff7; // p=4.000: base=  75, slope=  -9
        mem[33] = 32'h0042fff8; // p=4.125: base=  66, slope=  -8
        mem[34] = 32'h003afff9; // p=4.250: base=  58, slope=  -7
        mem[35] = 32'h0034fffa; // p=4.375: base=  52, slope=  -6
        mem[36] = 32'h002efffb; // p=4.500: base=  46, slope=  -5
        mem[37] = 32'h0028fffb; // p=4.625: base=  40, slope=  -5
        mem[38] = 32'h0023fffc; // p=4.750: base=  35, slope=  -4
        mem[39] = 32'h001ffffc; // p=4.875: base=  31, slope=  -4
        mem[40] = 32'h001cfffd; // p=5.000: base=  28, slope=  -3
        mem[41] = 32'h0018fffd; // p=5.125: base=  24, slope=  -3
        mem[42] = 32'h0015fffd; // p=5.250: base=  21, slope=  -3
        mem[43] = 32'h0013fffe; // p=5.375: base=  19, slope=  -2
        mem[44] = 32'h0011fffe; // p=5.500: base=  17, slope=  -2
        mem[45] = 32'h000ffffe; // p=5.625: base=  15, slope=  -2
        mem[46] = 32'h000dfffe; // p=5.750: base=  13, slope=  -2
        mem[47] = 32'h000cffff; // p=5.875: base=  12, slope=  -1
        mem[48] = 32'h000affff; // p=6.000: base=  10, slope=  -1
        mem[49] = 32'h0009ffff; // p=6.125: base=   9, slope=  -1
        mem[50] = 32'h0008ffff; // p=6.250: base=   8, slope=  -1
        mem[51] = 32'h0007ffff; // p=6.375: base=   7, slope=  -1
        mem[52] = 32'h0006ffff; // p=6.500: base=   6, slope=  -1
        mem[53] = 32'h0005ffff; // p=6.625: base=   5, slope=  -1
        mem[54] = 32'h0005ffff; // p=6.750: base=   5, slope=  -1
        mem[55] = 32'h00040000; // p=6.875: base=   4, slope=   0
        mem[56] = 32'h00040000; // p=7.000: base=   4, slope=   0
        mem[57] = 32'h00030000; // p=7.125: base=   3, slope=   0
        mem[58] = 32'h00030000; // p=7.250: base=   3, slope=   0
        mem[59] = 32'h00030000; // p=7.375: base=   3, slope=   0
        mem[60] = 32'h00020000; // p=7.500: base=   2, slope=   0
        mem[61] = 32'h00020000; // p=7.625: base=   2, slope=   0
        mem[62] = 32'h00020000; // p=7.750: base=   2, slope=   0
        mem[63] = 32'h00020000; // p=7.875: base=   2, slope=   0
    end

    always @(posedge clk) begin
        rdata <= mem[addr];
    end
endmodule

// -----------------------------------------------------------------------------
// 64-Entry Piecewise-Linear BRAM LUT for SiLU(x) = x / (1 + exp(-x)),
// x in [-8.0, +8.0), step = 0.25.
// Format: rdata[31:16] = signed Q4.12 base, rdata[15:0] = signed Q4.12 delta
// -----------------------------------------------------------------------------
module mamba_silu_lut (
    input  wire        clk,
    input  wire [5:0]  addr,
    output reg  [31:0] rdata
);
    reg [31:0] mem [0:63];

    initial begin
        mem[ 0] = 32'hfff5fffd; // x= -8.00: base=   -11, slope=   -3
        mem[ 1] = 32'hfff2fffd; // x= -7.75: base=   -14, slope=   -3
        mem[ 2] = 32'hffeffffc; // x= -7.50: base=   -17, slope=   -4
        mem[ 3] = 32'hffebfffb; // x= -7.25: base=   -21, slope=   -5
        mem[ 4] = 32'hffe6fffa; // x= -7.00: base=   -26, slope=   -6
        mem[ 5] = 32'hffe0fff8; // x= -6.75: base=   -32, slope=   -8
        mem[ 6] = 32'hffd8fff7; // x= -6.50: base=   -40, slope=   -9
        mem[ 7] = 32'hffcffff5; // x= -6.25: base=   -49, slope=  -11
        mem[ 8] = 32'hffc3fff2; // x= -6.00: base=   -61, slope=  -14
        mem[ 9] = 32'hffb5ffef; // x= -5.75: base=   -75, slope=  -17
        mem[10] = 32'hffa4ffeb; // x= -5.50: base=   -92, slope=  -21
        mem[11] = 32'hff90ffe7; // x= -5.25: base=  -112, slope=  -25
        mem[12] = 32'hff77ffe2; // x= -5.00: base=  -137, slope=  -30
        mem[13] = 32'hff59ffdc; // x= -4.75: base=  -167, slope=  -36
        mem[14] = 32'hff35ffd6; // x= -4.50: base=  -203, slope=  -42
        mem[15] = 32'hff0bffce; // x= -4.25: base=  -245, slope=  -50
        mem[16] = 32'hfed9ffc6; // x= -4.00: base=  -295, slope=  -58
        mem[17] = 32'hfe9fffbd; // x= -3.75: base=  -353, slope=  -67
        mem[18] = 32'hfe5cffb3; // x= -3.50: base=  -420, slope=  -77
        mem[19] = 32'hfe0fffaa; // x= -3.25: base=  -497, slope=  -86
        mem[20] = 32'hfdb9ffa2; // x= -3.00: base=  -583, slope=  -94
        mem[21] = 32'hfd5bff9c; // x= -2.75: base=  -677, slope= -100
        mem[22] = 32'hfcf7ff9a; // x= -2.50: base=  -777, slope= -102
        mem[23] = 32'hfc91ff9e; // x= -2.25: base=  -879, slope=  -98
        mem[24] = 32'hfc2fffab; // x= -2.00: base=  -977, slope=  -85
        mem[25] = 32'hfbdbffc4; // x= -1.75: base= -1061, slope=  -60
        mem[26] = 32'hfb9fffed; // x= -1.50: base= -1121, slope=  -19
        mem[27] = 32'hfb8c0027; // x= -1.25: base= -1140, slope=   39
        mem[28] = 32'hfbb20074; // x= -1.00: base= -1102, slope=  116
        mem[29] = 32'hfc2600d4; // x= -0.75: base=  -986, slope=  212
        mem[30] = 32'hfcfb0145; // x= -0.50: base=  -773, slope=  325
        mem[31] = 32'hfe4001c0; // x= -0.25: base=  -448, slope=  448
        mem[32] = 32'h00000240; // x=  0.00: base=     0, slope=  576
        mem[33] = 32'h024002bb; // x=  0.25: base=   576, slope=  699
        mem[34] = 32'h04fb032c; // x=  0.50: base=  1275, slope=  812
        mem[35] = 32'h0826038c; // x=  0.75: base=  2086, slope=  908
        mem[36] = 32'h0bb203d9; // x=  1.00: base=  2994, slope=  985
        mem[37] = 32'h0f8c0413; // x=  1.25: base=  3980, slope= 1043
        mem[38] = 32'h139f043c; // x=  1.50: base=  5023, slope= 1084
        mem[39] = 32'h17db0455; // x=  1.75: base=  6107, slope= 1109
        mem[40] = 32'h1c2f0462; // x=  2.00: base=  7215, slope= 1122
        mem[41] = 32'h20910466; // x=  2.25: base=  8337, slope= 1126
        mem[42] = 32'h24f70464; // x=  2.50: base=  9463, slope= 1124
        mem[43] = 32'h295b045e; // x=  2.75: base= 10587, slope= 1118
        mem[44] = 32'h2db90456; // x=  3.00: base= 11705, slope= 1110
        mem[45] = 32'h320f044d; // x=  3.25: base= 12815, slope= 1101
        mem[46] = 32'h365c0443; // x=  3.50: base= 13916, slope= 1091
        mem[47] = 32'h3a9f043a; // x=  3.75: base= 15007, slope= 1082
        mem[48] = 32'h3ed90432; // x=  4.00: base= 16089, slope= 1074
        mem[49] = 32'h430b042a; // x=  4.25: base= 17163, slope= 1066
        mem[50] = 32'h47350424; // x=  4.50: base= 18229, slope= 1060
        mem[51] = 32'h4b59041e; // x=  4.75: base= 19289, slope= 1054
        mem[52] = 32'h4f770419; // x=  5.00: base= 20343, slope= 1049
        mem[53] = 32'h53900415; // x=  5.25: base= 21392, slope= 1045
        mem[54] = 32'h57a40411; // x=  5.50: base= 22436, slope= 1041
        mem[55] = 32'h5bb5040e; // x=  5.75: base= 23477, slope= 1038
        mem[56] = 32'h5fc3040b; // x=  6.00: base= 24515, slope= 1035
        mem[57] = 32'h63cf0409; // x=  6.25: base= 25551, slope= 1033
        mem[58] = 32'h67d80408; // x=  6.50: base= 26584, slope= 1032
        mem[59] = 32'h6be00406; // x=  6.75: base= 27616, slope= 1030
        mem[60] = 32'h6fe60405; // x=  7.00: base= 28646, slope= 1029
        mem[61] = 32'h73eb0404; // x=  7.25: base= 29675, slope= 1028
        mem[62] = 32'h77ef0403; // x=  7.50: base= 30703, slope= 1027
        mem[63] = 32'h7bf20403; // x=  7.75: base= 31730, slope= 1027
    end

    always @(posedge clk) begin
        rdata <= mem[addr];
    end
endmodule

// -----------------------------------------------------------------------------
// Associative Linear-Recurrence Combine Node (2-stage pipeline):
//   (a_cur, b_cur) o (a_prev, b_prev) = (a_cur * a_prev, a_cur * b_prev + b_cur)
// Stage 1: signed 16x16 multiplies -> M-register [31:11] + b_cur pipeline reg
// Stage 2: Q4.12 round-to-nearest, b accumulation, signed saturation -> outputs
// -----------------------------------------------------------------------------
module mamba_assoc_node #(
    parameter DATA_W = 16,
    parameter FRAC_W = 12
) (
    input  wire                     clk,
    input  wire signed [DATA_W-1:0] a_cur,
    input  wire signed [DATA_W-1:0] b_cur,
    input  wire signed [DATA_W-1:0] a_prev,
    input  wire signed [DATA_W-1:0] b_prev,
    output reg  signed [DATA_W-1:0] a_out,
    output reg  signed [DATA_W-1:0] b_out
);
    localparam PROD_W = 2 * DATA_W;
    localparam HI_W   = PROD_W - (FRAC_W - 1); // 21 bits [31:11]
    localparam RND_W  = HI_W - 1;              // 20 bits [31:12]
    localparam signed [DATA_W-1:0] MAX_POS = {1'b0, {(DATA_W-1){1'b1}}};
    localparam signed [DATA_W-1:0] MIN_NEG = {1'b1, {(DATA_W-1){1'b0}}};

    wire signed [PROD_W-1:0] prod_a = a_cur * a_prev;
    wire signed [PROD_W-1:0] prod_b = a_cur * b_prev;

    reg signed [HI_W-1:0]   pa_hi_q;
    reg signed [HI_W-1:0]   pb_hi_q;
    reg signed [DATA_W-1:0] b_cur_q;

    wire signed [RND_W-1:0] pa_rnd    = pa_hi_q[HI_W-1:1] + {{(RND_W-1){1'b0}}, pa_hi_q[0]};
    wire signed [RND_W-1:0] pb_rnd    = pb_hi_q[HI_W-1:1] + {{(RND_W-1){1'b0}}, pb_hi_q[0]};
    wire signed [RND_W-1:0] b_cur_ext = {{(RND_W-DATA_W){b_cur_q[DATA_W-1]}}, b_cur_q};
    wire signed [RND_W-1:0] b_sum     = pb_rnd + b_cur_ext;

    wire pa_ovf_pos = !pa_rnd[RND_W-1] && (|pa_rnd[RND_W-2 : DATA_W-1]);
    wire pa_ovf_neg =  pa_rnd[RND_W-1] && !(&pa_rnd[RND_W-2 : DATA_W-1]);
    wire b_ovf_pos  = !b_sum[RND_W-1]  && (|b_sum[RND_W-2  : DATA_W-1]);
    wire b_ovf_neg  =  b_sum[RND_W-1]  && !(&b_sum[RND_W-2  : DATA_W-1]);

    always @(posedge clk) begin
        pa_hi_q <= prod_a[PROD_W-1 : FRAC_W-1];
        pb_hi_q <= prod_b[PROD_W-1 : FRAC_W-1];
        b_cur_q <= b_cur;

        if (pa_ovf_pos)      a_out <= MAX_POS;
        else if (pa_ovf_neg) a_out <= MIN_NEG;
        else                 a_out <= pa_rnd[DATA_W-1:0];

        if (b_ovf_pos)       b_out <= MAX_POS;
        else if (b_ovf_neg)  b_out <= MIN_NEG;
        else                 b_out <= b_sum[DATA_W-1:0];
    end
endmodule

// -----------------------------------------------------------------------------
// Single Kogge-Stone Parallel Associative Prefix-Scan Lane (SEQ_LEN = 32, LOG_L = 5)
// Latency: 2 * LOG_L = 10 clock cycles.
// Active combine nodes: 31 + 30 + 28 + 24 + 16 = 129 nodes (258 multipliers).
// -----------------------------------------------------------------------------
module mamba_ks_lane #(
    parameter SEQ_LEN = 32,
    parameter LOG_L   = 5,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 12
) (
    input  wire                        clk,
    input  wire [SEQ_LEN*DATA_W-1:0]   a_in_flat,
    input  wire [SEQ_LEN*DATA_W-1:0]   b_in_flat,
    output wire [SEQ_LEN*DATA_W-1:0]   a_out_flat,
    output wire [SEQ_LEN*DATA_W-1:0]   b_out_flat
);
    wire [SEQ_LEN*DATA_W-1:0] stg_a [0:LOG_L];
    wire [SEQ_LEN*DATA_W-1:0] stg_b [0:LOG_L];

    assign stg_a[0]   = a_in_flat;
    assign stg_b[0]   = b_in_flat;
    assign a_out_flat = stg_a[LOG_L];
    assign b_out_flat = stg_b[LOG_L];

    genvar gs, gt;
    generate
        for (gs = 0; gs < LOG_L; gs = gs + 1) begin : gen_stage
            localparam integer STRIDE = (1 << gs);
            for (gt = 0; gt < SEQ_LEN; gt = gt + 1) begin : gen_tok
                if (gt < STRIDE) begin : gen_pass
                    reg signed [DATA_W-1:0] pa_d1, pa_d2;
                    reg signed [DATA_W-1:0] pb_d1, pb_d2;
                    always @(posedge clk) begin
                        pa_d1 <= stg_a[gs][gt*DATA_W +: DATA_W];
                        pb_d1 <= stg_b[gs][gt*DATA_W +: DATA_W];
                        pa_d2 <= pa_d1;
                        pb_d2 <= pb_d1;
                    end
                    assign stg_a[gs+1][gt*DATA_W +: DATA_W] = pa_d2;
                    assign stg_b[gs+1][gt*DATA_W +: DATA_W] = pb_d2;
                end else begin : gen_comb
                    wire signed [DATA_W-1:0] node_a_out;
                    wire signed [DATA_W-1:0] node_b_out;
                    mamba_assoc_node #(
                        .DATA_W(DATA_W),
                        .FRAC_W(FRAC_W)
                    ) u_node (
                        .clk   (clk),
                        .a_cur (stg_a[gs][gt*DATA_W +: DATA_W]),
                        .b_cur (stg_b[gs][gt*DATA_W +: DATA_W]),
                        .a_prev(stg_a[gs][(gt-STRIDE)*DATA_W +: DATA_W]),
                        .b_prev(stg_b[gs][(gt-STRIDE)*DATA_W +: DATA_W]),
                        .a_out (node_a_out),
                        .b_out (node_b_out)
                    );
                    assign stg_a[gs+1][gt*DATA_W +: DATA_W] = node_a_out;
                    assign stg_b[gs+1][gt*DATA_W +: DATA_W] = node_b_out;
                end
            end
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Top-Level Module: ssm_mamba_scan
// -----------------------------------------------------------------------------
module ssm_mamba_scan #(
    parameter SEQ_LEN = 32,
    parameter LOG_L   = 5,
    parameter D_MODEL = 16,
    parameter LOG_D   = 4,
    parameter N_STATE = 4,
    parameter LOG_N   = 2,
    parameter DATA_W  = 16,
    parameter FRAC_W  = 12
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // Control interface
    input  wire                     start,
    input  wire                     reset_state,
    output wire                     busy,
    output reg                      done,

    // Host write port (inputs X/Z/DT/B/C and model params conv_w/A_neg/D_skip)
    // wr_sel:
    //   0: X[t][d]      addr = {t[LOG_L-1:0], d[LOG_D-1:0]}
    //   1: Z[t][d]      addr = {t[LOG_L-1:0], d[LOG_D-1:0]}
    //   2: DT[t][d]     addr = {t[LOG_L-1:0], d[LOG_D-1:0]}
    //   3: B[t][n]      addr = {t[LOG_L-1:0], n[LOG_N-1:0]}
    //   4: C[t][n]      addr = {t[LOG_L-1:0], n[LOG_N-1:0]}
    //   5: conv_w[d][k] addr = {d[LOG_D-1:0], k[1:0]}
    //   6: A_neg[d][n]  addr = {d[LOG_D-1:0], n[LOG_N-1:0]}
    //   7: D_skip[d]    addr = d[LOG_D-1:0]
    input  wire                     wr_en,
    input  wire [2:0]               wr_sel,
    input  wire [LOG_L+LOG_D-1:0]   wr_addr,
    input  wire signed [DATA_W-1:0] wr_data,

    // Host readout port (1-cycle synchronous latency)
    // rd_sel = 0: Y[t][d]      addr = {t[LOG_L-1:0], d[LOG_D-1:0]}
    // rd_sel = 1: H_ckpt[d][n] addr = {d[LOG_D-1:0], n[LOG_N-1:0]}
    input  wire                     rd_sel,
    input  wire [LOG_L+LOG_D-1:0]   rd_addr,
    output wire signed [DATA_W-1:0] rd_data
);
    localparam PASS_CH = D_MODEL / 2;              // 8 channels per pass
    localparam PAR_DN  = PASS_CH * N_STATE;        // 32 parallel (d, n) lanes
    localparam TOT_DN  = D_MODEL * N_STATE;        // 64 total state tracks
    localparam ADDR_W  = LOG_L + LOG_D;            // 9 bits
    localparam PROD_W  = 2 * DATA_W;               // 32
    localparam HI_W    = PROD_W - (FRAC_W - 1);    // 21
    localparam RND_W   = HI_W - 1;                 // 20
    localparam KS_LAT  = 2 * LOG_L;                // 10 cycles

    localparam signed [DATA_W-1:0] MAX_POS = {1'b0, {(DATA_W-1){1'b1}}};
    localparam signed [DATA_W-1:0] MIN_NEG = {1'b1, {(DATA_W-1){1'b0}}};

    // FSM states
    localparam [2:0] ST_IDLE   = 3'd0;
    localparam [2:0] ST_STAGE1 = 3'd1;
    localparam [2:0] ST_STAGE2 = 3'd2;
    localparam [2:0] ST_SCAN   = 3'd3;
    localparam [2:0] ST_STAGE4 = 3'd4;

    reg [2:0]       state;
    reg             pass_id;
    reg [LOG_L+1:0] stg_cnt;

    assign busy = (state != ST_IDLE);

    wire start_fire = (state == ST_IDLE) && start;
    wire clear_hist = start_fire && reset_state;

    // -------------------------------------------------------------------------
    // Pipeline control & token-index tracking registers
    // -------------------------------------------------------------------------
    // Stage 1: Conv1D + SiLU -> U_mem (6 pipeline stages after BRAM issue)
    reg             s1_v0, s1_v1, s1_v2, s1_v3, s1_v4, s1_v5;
    reg [LOG_L-1:0] s1_t0, s1_t1, s1_t2, s1_t3, s1_t4, s1_t5;

    // Stage 2: ZOH Discretization -> scan_in shift register (4 stages after BRAM issue)
    reg             s2_v0, s2_v1, s2_v2, s2_v3;

    // Stage 3: Kogge-Stone capture pulse
    wire            ks_capture = (state == ST_SCAN) && (stg_cnt == KS_LAT);

    // Stage 4: Carry-in + C*h + D*u + SiLU(z) -> Y_mem (7 stages after issue)
    reg             s4_v1, s4_v2, s4_v3, s4_v4, s4_v5, s4_v6, s4_v7;
    reg [LOG_L-1:0] s4_t1, s4_t2, s4_t3, s4_t4, s4_t5, s4_t6, s4_t7;
    wire            s4_shift_en = (state == ST_STAGE4) && (stg_cnt < SEQ_LEN);

    // BRAM read addresses for each stage
    wire [LOG_L-1:0] s1_rd_t = stg_cnt[LOG_L-1:0];
    wire [LOG_L-1:0] s2_rd_t = stg_cnt[LOG_L-1:0];
    wire [LOG_L-1:0] s4_rd_t = stg_cnt[LOG_L-1:0];
    wire [LOG_L-1:0] u_rd_t  = (state == ST_STAGE2) ? s2_rd_t : s4_rd_t;

    // Main FSM & stage counters
    always @(posedge clk) begin
        if (!rst_n) begin
            state   <= ST_IDLE;
            pass_id <= 1'b0;
            stg_cnt <= {(LOG_L+2){1'b0}};
            done    <= 1'b0;

            s1_v0 <= 1'b0; s1_v1 <= 1'b0; s1_v2 <= 1'b0;
            s1_v3 <= 1'b0; s1_v4 <= 1'b0; s1_v5 <= 1'b0;
            s1_t0 <= {LOG_L{1'b0}}; s1_t1 <= {LOG_L{1'b0}}; s1_t2 <= {LOG_L{1'b0}};
            s1_t3 <= {LOG_L{1'b0}}; s1_t4 <= {LOG_L{1'b0}}; s1_t5 <= {LOG_L{1'b0}};

            s2_v0 <= 1'b0; s2_v1 <= 1'b0; s2_v2 <= 1'b0; s2_v3 <= 1'b0;

            s4_v1 <= 1'b0; s4_v2 <= 1'b0; s4_v3 <= 1'b0; s4_v4 <= 1'b0;
            s4_v5 <= 1'b0; s4_v6 <= 1'b0; s4_v7 <= 1'b0;
            s4_t1 <= {LOG_L{1'b0}}; s4_t2 <= {LOG_L{1'b0}}; s4_t3 <= {LOG_L{1'b0}};
            s4_t4 <= {LOG_L{1'b0}}; s4_t5 <= {LOG_L{1'b0}}; s4_t6 <= {LOG_L{1'b0}};
            s4_t7 <= {LOG_L{1'b0}};
        end else begin
            // Stage 1 valid/token shift pipeline
            s1_v0 <= (state == ST_STAGE1) && (stg_cnt < SEQ_LEN);
            s1_t0 <= stg_cnt[LOG_L-1:0];
            s1_v1 <= s1_v0; s1_t1 <= s1_t0;
            s1_v2 <= s1_v1; s1_t2 <= s1_t1;
            s1_v3 <= s1_v2; s1_t3 <= s1_t2;
            s1_v4 <= s1_v3; s1_t4 <= s1_t3;
            s1_v5 <= s1_v4; s1_t5 <= s1_t4;

            // Stage 2 valid shift pipeline
            s2_v0 <= (state == ST_STAGE2) && (stg_cnt < SEQ_LEN);
            s2_v1 <= s2_v0;
            s2_v2 <= s2_v1;
            s2_v3 <= s2_v2;

            // Stage 4 valid/token shift pipeline
            s4_v1 <= s4_shift_en;
            s4_t1 <= stg_cnt[LOG_L-1:0];
            s4_v2 <= s4_v1; s4_t2 <= s4_t1;
            s4_v3 <= s4_v2; s4_t3 <= s4_t2;
            s4_v4 <= s4_v3; s4_t4 <= s4_t3;
            s4_v5 <= s4_v4; s4_t5 <= s4_t4;
            s4_v6 <= s4_v5; s4_t6 <= s4_t5;
            s4_v7 <= s4_v6; s4_t7 <= s4_t6;

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        done    <= 1'b0;
                        pass_id <= 1'b0;
                        stg_cnt <= {(LOG_L+2){1'b0}};
                        state   <= ST_STAGE1;
                    end
                end

                ST_STAGE1: begin
                    if (stg_cnt == SEQ_LEN + 5) begin
                        stg_cnt <= {(LOG_L+2){1'b0}};
                        state   <= ST_STAGE2;
                    end else begin
                        stg_cnt <= stg_cnt + 1'b1;
                    end
                end

                ST_STAGE2: begin
                    if (stg_cnt == SEQ_LEN + 3) begin
                        stg_cnt <= {(LOG_L+2){1'b0}};
                        state   <= ST_SCAN;
                    end else begin
                        stg_cnt <= stg_cnt + 1'b1;
                    end
                end

                ST_SCAN: begin
                    if (stg_cnt == KS_LAT) begin
                        stg_cnt <= {(LOG_L+2){1'b0}};
                        state   <= ST_STAGE4;
                    end else begin
                        stg_cnt <= stg_cnt + 1'b1;
                    end
                end

                ST_STAGE4: begin
                    if (stg_cnt == SEQ_LEN + 6) begin
                        stg_cnt <= {(LOG_L+2){1'b0}};
                        if (pass_id == 1'b0) begin
                            pass_id <= 1'b1;
                            state   <= ST_STAGE2;
                        end else begin
                            done    <= 1'b1;
                            state   <= ST_IDLE;
                        end
                    end else begin
                        stg_cnt <= stg_cnt + 1'b1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

    // =========================================================================
    // SUBSYSTEM 1: Banked Input/Intermediate/Output BRAMs & Parameter Registers
    // =========================================================================
    wire [LOG_L-1:0] wr_tok = wr_addr[LOG_L+LOG_D-1 : LOG_D];
    wire [LOG_D-1:0] wr_ch  = wr_addr[LOG_D-1:0];
    wire [LOG_L-1:0] wr_bc_tok = wr_addr[LOG_L+LOG_N-1 : LOG_N];
    wire [LOG_N-1:0] wr_bc_n   = wr_addr[LOG_N-1:0];

    wire signed [DATA_W-1:0] x_rd  [0:D_MODEL-1];
    wire signed [DATA_W-1:0] z_rd  [0:D_MODEL-1];
    wire signed [DATA_W-1:0] dt_rd [0:D_MODEL-1];
    wire signed [DATA_W-1:0] u_rd  [0:D_MODEL-1];
    wire signed [DATA_W-1:0] y_rd  [0:D_MODEL-1];
    wire signed [DATA_W-1:0] b_rd  [0:N_STATE-1];
    wire signed [DATA_W-1:0] c_rd  [0:N_STATE-1];

    // Stage 1 output -> U_mem write data
    wire signed [DATA_W-1:0] s1_u_wdata [0:D_MODEL-1];
    // Stage 4 output -> Y_mem write data (PASS_CH channels per pass)
    wire signed [DATA_W-1:0] s4_y_wdata [0:PASS_CH-1];

    // Parameter register wires (scalar FFs inside generate to avoid mem inference)
    wire signed [DATA_W-1:0] conv_w_w [0:D_MODEL*4-1];
    wire signed [DATA_W-1:0] a_neg_w  [0:TOT_DN-1];
    wire signed [DATA_W-1:0] d_skip_w [0:D_MODEL-1];

    // Hidden-state checkpoint wires (TOT_DN = 64 tracks)
    wire signed [DATA_W-1:0] h_ckpt_w     [0:TOT_DN-1];
    wire signed [DATA_W-1:0] s4_h_next_w  [0:PAR_DN-1];
    wire                     h_ckpt_wr_en = s4_v1 && (s4_t1 == SEQ_LEN - 1);

    genvar gd, gn, gk;
    generate
        for (gd = 0; gd < D_MODEL; gd = gd + 1) begin : gen_ch_mem
            // X_mem[gd]
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_x_ram (
                .clk  (clk),
                .we   (wr_en && (wr_sel == 3'd0) && (wr_ch == gd[LOG_D-1:0])),
                .waddr(wr_tok),
                .wdata(wr_data),
                .raddr(s1_rd_t),
                .rdata(x_rd[gd])
            );
            // Z_mem[gd]
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_z_ram (
                .clk  (clk),
                .we   (wr_en && (wr_sel == 3'd1) && (wr_ch == gd[LOG_D-1:0])),
                .waddr(wr_tok),
                .wdata(wr_data),
                .raddr(s4_rd_t),
                .rdata(z_rd[gd])
            );
            // DT_mem[gd]
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_dt_ram (
                .clk  (clk),
                .we   (wr_en && (wr_sel == 3'd2) && (wr_ch == gd[LOG_D-1:0])),
                .waddr(wr_tok),
                .wdata(wr_data),
                .raddr(s2_rd_t),
                .rdata(dt_rd[gd])
            );
            // U_mem[gd] (Stage 1 -> Stage 2 & Stage 4)
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_u_ram (
                .clk  (clk),
                .we   (s1_v5),
                .waddr(s1_t5),
                .wdata(s1_u_wdata[gd]),
                .raddr(u_rd_t),
                .rdata(u_rd[gd])
            );
            // Y_mem[gd] (Stage 4 -> Host)
            if (gd < PASS_CH) begin : gen_y_lo
                mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_y_ram (
                    .clk  (clk),
                    .we   (s4_v7 && (pass_id == 1'b0)),
                    .waddr(s4_t7),
                    .wdata(s4_y_wdata[gd]),
                    .raddr(rd_addr[LOG_L+LOG_D-1 : LOG_D]),
                    .rdata(y_rd[gd])
                );
            end else begin : gen_y_hi
                mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_y_ram (
                    .clk  (clk),
                    .we   (s4_v7 && (pass_id == 1'b1)),
                    .waddr(s4_t7),
                    .wdata(s4_y_wdata[gd - PASS_CH]),
                    .raddr(rd_addr[LOG_L+LOG_D-1 : LOG_D]),
                    .rdata(y_rd[gd])
                );
            end

            // D_skip[gd] register
            reg signed [DATA_W-1:0] d_skip_r;
            always @(posedge clk) begin
                if (!rst_n)
                    d_skip_r <= {DATA_W{1'b0}};
                else if (wr_en && (wr_sel == 3'd7) && (wr_addr[LOG_D-1:0] == gd[LOG_D-1:0]))
                    d_skip_r <= wr_data;
            end
            assign d_skip_w[gd] = d_skip_r;

            // conv_w[gd][0..3] registers
            for (gk = 0; gk < 4; gk = gk + 1) begin : gen_cw
                localparam [LOG_D+1:0] CW_IDX = gd * 4 + gk;
                reg signed [DATA_W-1:0] cw_r;
                always @(posedge clk) begin
                    if (!rst_n)
                        cw_r <= {DATA_W{1'b0}};
                    else if (wr_en && (wr_sel == 3'd5) && (wr_addr[LOG_D+1:0] == CW_IDX))
                        cw_r <= wr_data;
                end
                assign conv_w_w[gd*4 + gk] = cw_r;
            end

            // A_neg[gd][0..N_STATE-1] & h_ckpt[gd][0..N_STATE-1] registers
            for (gn = 0; gn < N_STATE; gn = gn + 1) begin : gen_an_hc
                localparam [LOG_D+LOG_N-1:0] DN_IDX = gd * N_STATE + gn;
                reg signed [DATA_W-1:0] an_r;
                always @(posedge clk) begin
                    if (!rst_n)
                        an_r <= {DATA_W{1'b0}};
                    else if (wr_en && (wr_sel == 3'd6) && (wr_addr[LOG_D+LOG_N-1:0] == DN_IDX))
                        an_r <= wr_data;
                end
                assign a_neg_w[gd*N_STATE + gn] = an_r;

                reg signed [DATA_W-1:0] hc_r;
                if (gd < PASS_CH) begin : gen_hc_lo
                    always @(posedge clk) begin
                        if (!rst_n || clear_hist)
                            hc_r <= {DATA_W{1'b0}};
                        else if (h_ckpt_wr_en && (pass_id == 1'b0))
                            hc_r <= s4_h_next_w[gd*N_STATE + gn];
                    end
                end else begin : gen_hc_hi
                    always @(posedge clk) begin
                        if (!rst_n || clear_hist)
                            hc_r <= {DATA_W{1'b0}};
                        else if (h_ckpt_wr_en && (pass_id == 1'b1))
                            hc_r <= s4_h_next_w[(gd - PASS_CH)*N_STATE + gn];
                    end
                end
                assign h_ckpt_w[gd*N_STATE + gn] = hc_r;
            end
        end

        // B_mem[0..N_STATE-1] and C_mem[0..N_STATE-1]
        for (gn = 0; gn < N_STATE; gn = gn + 1) begin : gen_bc_mem
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_b_ram (
                .clk  (clk),
                .we   (wr_en && (wr_sel == 3'd3) && (wr_bc_n == gn[LOG_N-1:0])),
                .waddr(wr_bc_tok),
                .wdata(wr_data),
                .raddr(s2_rd_t),
                .rdata(b_rd[gn])
            );
            mamba_sdp_ram #(.DEPTH(SEQ_LEN), .ADDR_W(LOG_L), .DATA_W(DATA_W)) u_c_ram (
                .clk  (clk),
                .we   (wr_en && (wr_sel == 3'd4) && (wr_bc_n == gn[LOG_N-1:0])),
                .waddr(wr_bc_tok),
                .wdata(wr_data),
                .raddr(s4_rd_t),
                .rdata(c_rd[gn])
            );
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 2 (Stage 1): Causal Depthwise 1D Conv (d_conv=4) + SiLU PWL LUT
    // Processes all D_MODEL = 16 channels in parallel (64 conv + 16 SiLU mults).
    // =========================================================================
    generate
        for (gd = 0; gd < D_MODEL; gd = gd + 1) begin : gen_stage1
            // Persistent 3-tap causal history shift register across chunks
            reg signed [DATA_W-1:0] sr1, sr2, sr3;
            reg signed [PROD_W-1:0] p0_q, p1_q, p2_q, p3_q;

            always @(posedge clk) begin
                if (!rst_n || clear_hist) begin
                    sr1 <= {DATA_W{1'b0}};
                    sr2 <= {DATA_W{1'b0}};
                    sr3 <= {DATA_W{1'b0}};
                end else if (s1_v0) begin
                    sr1 <= x_rd[gd];
                    sr2 <= sr1;
                    sr3 <= sr2;
                end

                if (s1_v0) begin
                    p0_q <= x_rd[gd] * conv_w_w[gd*4 + 0];
                    p1_q <= sr1      * conv_w_w[gd*4 + 1];
                    p2_q <= sr2      * conv_w_w[gd*4 + 2];
                    p3_q <= sr3      * conv_w_w[gd*4 + 3];
                end
            end

            // Sum 4 products in 34-bit Q10.24, round & saturate to Q4.12
            wire signed [PROD_W+1:0] conv_sum =
                {{2{p0_q[PROD_W-1]}}, p0_q} + {{2{p1_q[PROD_W-1]}}, p1_q} +
                {{2{p2_q[PROD_W-1]}}, p2_q} + {{2{p3_q[PROD_W-1]}}, p3_q};
            wire signed [PROD_W+1:0] conv_rnd_full = conv_sum + 34'sd2048;
            wire signed [PROD_W+1-FRAC_W:0] conv_sh = conv_rnd_full[PROD_W+1 : FRAC_W];
            wire c_ovf_pos = !conv_sh[PROD_W+1-FRAC_W] && (|conv_sh[PROD_W-FRAC_W : DATA_W-1]);
            wire c_ovf_neg =  conv_sh[PROD_W+1-FRAC_W] && !(&conv_sh[PROD_W-FRAC_W : DATA_W-1]);

            reg signed [DATA_W-1:0] conv_out_q;
            always @(posedge clk) begin
                if (c_ovf_pos)      conv_out_q <= MAX_POS;
                else if (c_ovf_neg) conv_out_q <= MIN_NEG;
                else                conv_out_q <= conv_sh[DATA_W-1:0];
            end

            // 64-entry SiLU PWL BRAM LUT: map [-8, 8) -> unsigned [0, 65535]
            wire [5:0] silu1_addr = {!conv_out_q[DATA_W-1], conv_out_q[DATA_W-2 : 10]};
            wire [31:0] silu1_rdata;
            mamba_silu_lut u_silu1_lut (
                .clk  (clk),
                .addr (silu1_addr),
                .rdata(silu1_rdata)
            );

            reg [9:0] silu1_frac_q;
            always @(posedge clk) begin
                silu1_frac_q <= conv_out_q[9:0];
            end

            // Linear interpolation multiply (16x11 signed)
            wire signed [15:0] silu1_base_w  = silu1_rdata[31:16];
            wire signed [15:0] silu1_slope_w = silu1_rdata[15:0];
            reg  signed [15:0] silu1_base_q;
            reg  signed [26:0] silu1_prod_q;

            always @(posedge clk) begin
                silu1_base_q <= silu1_base_w;
                silu1_prod_q <= silu1_slope_w * $signed({1'b0, silu1_frac_q});
            end

            // Round (>> 10), add base, saturate to Q4.12 -> u[t][gd]
            wire signed [26:0] silu1_delta_full = silu1_prod_q + 27'sd512;
            wire signed [16:0] silu1_sum = {silu1_base_q[15], silu1_base_q} +
                                           silu1_delta_full[26:10];
            reg  signed [DATA_W-1:0] u_out_q;
            always @(posedge clk) begin
                if (silu1_sum[16:15] == 2'b01)      u_out_q <= MAX_POS;
                else if (silu1_sum[16:15] == 2'b10) u_out_q <= MIN_NEG;
                else                                u_out_q <= silu1_sum[15:0];
            end
            assign s1_u_wdata[gd] = u_out_q;
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 3 (Stage 2): Input-Dependent ZOH Discretization (PAR_DN=32 lanes)
    // Computes A_bar = exp(-Delta * |A|) via 64-entry PWL Exp LUT and
    // B_bar*u = (Delta * B) * u, shifting all 32 tokens into Kogge-Stone input.
    // Multipliers: 32 (dt*A) + 32 (dt*B) + 32 (dtb*u) + 32 (exp PWL) = 128.
    // =========================================================================
    wire [SEQ_LEN*DATA_W-1:0] ks_in_a [0:PAR_DN-1];
    wire [SEQ_LEN*DATA_W-1:0] ks_in_b [0:PAR_DN-1];

    genvar gdc;
    generate
        for (gdc = 0; gdc < PASS_CH; gdc = gdc + 1) begin : gen_s2_ch
            wire signed [DATA_W-1:0] dt_sel = pass_id ? dt_rd[gdc + PASS_CH] : dt_rd[gdc];
            wire signed [DATA_W-1:0] u_sel  = pass_id ? u_rd[gdc + PASS_CH]  : u_rd[gdc];
            // Clamp Delta >= 0 (softplus output is strictly non-negative)
            wire signed [DATA_W-1:0] dt_pos = dt_sel[DATA_W-1] ? {DATA_W{1'b0}} : dt_sel;

            reg signed [DATA_W-1:0] s2_u_d1, s2_u_d2;
            always @(posedge clk) begin
                s2_u_d1 <= u_sel;
                s2_u_d2 <= s2_u_d1;
            end

            for (gn = 0; gn < N_STATE; gn = gn + 1) begin : gen_s2_lane
                localparam integer LANE = gdc * N_STATE + gn;

                wire signed [DATA_W-1:0] an_raw = pass_id ?
                    a_neg_w[(gdc + PASS_CH)*N_STATE + gn] : a_neg_w[gdc*N_STATE + gn];
                wire signed [DATA_W-1:0] an_pos = an_raw[DATA_W-1] ? {DATA_W{1'b0}} : an_raw;

                // Cycle 1: p_raw = dt_pos * |A| and dtb_raw = dt_pos * B
                wire signed [PROD_W-1:0] p_prod   = dt_pos * an_pos;
                wire signed [PROD_W-1:0] dtb_prod = dt_pos * b_rd[gn];

                reg signed [PROD_W-1:0] p_raw_q;
                reg signed [HI_W-1:0]   dtb_hi_q;
                always @(posedge clk) begin
                    p_raw_q  <= p_prod;
                    dtb_hi_q <= dtb_prod[PROD_W-1 : FRAC_W-1];
                end

                // Cycle 2: Clamp p to [0, 8.0) -> Exp LUT read; round & sat dtb -> reg
                wire signed [RND_W-1:0] p_rnd = p_raw_q[PROD_W-1:FRAC_W] +
                                                {{(RND_W-1){1'b0}}, p_raw_q[FRAC_W-1]};
                wire [14:0] p_clamped = p_rnd[RND_W-1] ? 15'd0 :
                                        ((|p_rnd[RND_W-2:15]) ? 15'd32767 : p_rnd[14:0]);

                wire [5:0]  exp_addr = p_clamped[14:9];
                wire [31:0] exp_rdata;
                mamba_exp_lut u_exp_lut (
                    .clk  (clk),
                    .addr (exp_addr),
                    .rdata(exp_rdata)
                );

                wire signed [RND_W-1:0] dtb_rnd = dtb_hi_q[HI_W-1:1] +
                                                  {{(RND_W-1){1'b0}}, dtb_hi_q[0]};
                wire dtb_ovf_pos = !dtb_rnd[RND_W-1] && (|dtb_rnd[RND_W-2 : DATA_W-1]);
                wire dtb_ovf_neg =  dtb_rnd[RND_W-1] && !(&dtb_rnd[RND_W-2 : DATA_W-1]);

                reg [8:0]               exp_frac_q;
                reg signed [DATA_W-1:0] dtb_q;
                always @(posedge clk) begin
                    exp_frac_q <= p_clamped[8:0];
                    if (dtb_ovf_pos)      dtb_q <= MAX_POS;
                    else if (dtb_ovf_neg) dtb_q <= MIN_NEG;
                    else                  dtb_q <= dtb_rnd[DATA_W-1:0];
                end

                // Cycle 3: Exp PWL interp multiply & (dt*B)*u multiply
                wire signed [15:0] exp_base_w  = exp_rdata[31:16];
                wire signed [15:0] exp_slope_w = exp_rdata[15:0];
                wire signed [PROD_W-1:0] bu_prod = dtb_q * s2_u_d2;

                reg signed [15:0]     exp_base_q;
                reg signed [25:0]     exp_interp_q;
                reg signed [HI_W-1:0] bu_hi_q;
                always @(posedge clk) begin
                    exp_base_q   <= exp_base_w;
                    exp_interp_q <= exp_slope_w * $signed({1'b0, exp_frac_q});
                    bu_hi_q      <= bu_prod[PROD_W-1 : FRAC_W-1];
                end

                // Cycle 4: Finalize A_bar in [0, 4096] and B_bar*u, shift into scan_in
                wire signed [25:0] exp_delta_full = exp_interp_q + 26'sd256;
                wire signed [16:0] a_bar_sum = {exp_base_q[15], exp_base_q} +
                                               exp_delta_full[25:9];
                wire signed [DATA_W-1:0] a_bar_val =
                    a_bar_sum[16] ? {DATA_W{1'b0}} :
                    ((a_bar_sum > 17'sd4096) ? 16'sd4096 : a_bar_sum[15:0]);

                wire signed [RND_W-1:0] bu_rnd = bu_hi_q[HI_W-1:1] +
                                                 {{(RND_W-1){1'b0}}, bu_hi_q[0]};
                wire bu_ovf_pos = !bu_rnd[RND_W-1] && (|bu_rnd[RND_W-2 : DATA_W-1]);
                wire bu_ovf_neg =  bu_rnd[RND_W-1] && !(&bu_rnd[RND_W-2 : DATA_W-1]);
                wire signed [DATA_W-1:0] bu_val =
                    bu_ovf_pos ? MAX_POS : (bu_ovf_neg ? MIN_NEG : bu_rnd[DATA_W-1:0]);

                // 32-token packed shift-in register feeding Kogge-Stone lane
                reg [SEQ_LEN*DATA_W-1:0] sa_sr, sb_sr;
                always @(posedge clk) begin
                    if (s2_v3) begin
                        sa_sr <= {a_bar_val, sa_sr[SEQ_LEN*DATA_W-1 : DATA_W]};
                        sb_sr <= {bu_val,    sb_sr[SEQ_LEN*DATA_W-1 : DATA_W]};
                    end
                end
                assign ks_in_a[LANE] = sa_sr;
                assign ks_in_b[LANE] = sb_sr;
            end
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 4 (Stage 3): 5-Stage Pipelined Kogge-Stone Parallel Prefix Scan
    // PAR_DN = 32 lanes x 129 combine nodes x 2 mults = 8,256 DSP multipliers!
    // =========================================================================
    wire [SEQ_LEN*DATA_W-1:0] ks_out_a [0:PAR_DN-1];
    wire [SEQ_LEN*DATA_W-1:0] ks_out_b [0:PAR_DN-1];

    wire signed [DATA_W-1:0] sout_a_head [0:PAR_DN-1];
    wire signed [DATA_W-1:0] sout_b_head [0:PAR_DN-1];

    genvar gl;
    generate
        for (gl = 0; gl < PAR_DN; gl = gl + 1) begin : gen_ks_lanes
            mamba_ks_lane #(
                .SEQ_LEN(SEQ_LEN),
                .LOG_L  (LOG_L),
                .DATA_W (DATA_W),
                .FRAC_W (FRAC_W)
            ) u_ks_lane (
                .clk       (clk),
                .a_in_flat (ks_in_a[gl]),
                .b_in_flat (ks_in_b[gl]),
                .a_out_flat(ks_out_a[gl]),
                .b_out_flat(ks_out_b[gl])
            );

            // 32-token packed capture & shift-out register feeding Stage 4
            reg [SEQ_LEN*DATA_W-1:0] oa_sr, ob_sr;
            always @(posedge clk) begin
                if (ks_capture) begin
                    oa_sr <= ks_out_a[gl];
                    ob_sr <= ks_out_b[gl];
                end else if (s4_shift_en) begin
                    oa_sr <= {{DATA_W{1'b0}}, oa_sr[SEQ_LEN*DATA_W-1 : DATA_W]};
                    ob_sr <= {{DATA_W{1'b0}}, ob_sr[SEQ_LEN*DATA_W-1 : DATA_W]};
                end
            end
            assign sout_a_head[gl] = oa_sr[DATA_W-1:0];
            assign sout_b_head[gl] = ob_sr[DATA_W-1:0];
        end
    endgenerate

    // =========================================================================
    // SUBSYSTEM 5 (Stage 4): Cross-Chunk Carry-In, State Projection (C*h),
    // Skip Connection (D*u), SiLU(z) Output Gating & Output BRAM Write.
    // Multipliers: 32 (carry-in) + 32 (C*h) + 8 (D*u) + 8 (SiLU) + 8 (gate) = 88.
    // =========================================================================
    // Register C_mem reads (shared across PASS_CH channels) to align with h_val_q
    reg signed [DATA_W-1:0] s4_c_q [0:N_STATE-1];
    generate
        for (gn = 0; gn < N_STATE; gn = gn + 1) begin : gen_s4_c
            always @(posedge clk) begin
                s4_c_q[gn] <= c_rd[gn];
            end
        end
    endgenerate

    generate
        for (gdc = 0; gdc < PASS_CH; gdc = gdc + 1) begin : gen_s4_ch
            // Align u_rd and z_rd with h_val_q (Cycle 1)
            wire signed [DATA_W-1:0] s4_u_sel = pass_id ? u_rd[gdc + PASS_CH] : u_rd[gdc];
            wire signed [DATA_W-1:0] s4_z_sel = pass_id ? z_rd[gdc + PASS_CH] : z_rd[gdc];
            wire signed [DATA_W-1:0] d_skip_sel = pass_id ? d_skip_w[gdc + PASS_CH] : d_skip_w[gdc];

            reg signed [DATA_W-1:0] s4_u_q, s4_z_q;
            always @(posedge clk) begin
                s4_u_q <= s4_u_sel;
                s4_z_q <= s4_z_sel;
            end

            // Per-state Carry-In (Cycle 0-1) & C*h multiply (Cycle 2)
            wire signed [PROD_W-1:0] ch_prod_w [0:N_STATE-1];
            for (gn = 0; gn < N_STATE; gn = gn + 1) begin : gen_s4_state
                localparam integer LANE = gdc * N_STATE + gn;
                wire signed [DATA_W-1:0] h_prev_sel = pass_id ?
                    h_ckpt_w[(gdc + PASS_CH)*N_STATE + gn] : h_ckpt_w[gdc*N_STATE + gn];

                // Cycle 0: A_pre * h_prev
                wire signed [PROD_W-1:0] h_mul = sout_a_head[LANE] * h_prev_sel;
                reg  signed [HI_W-1:0]   h_mul_hi_q;
                reg  signed [DATA_W-1:0] b_pre_q;
                always @(posedge clk) begin
                    h_mul_hi_q <= h_mul[PROD_W-1 : FRAC_W-1];
                    b_pre_q    <= sout_b_head[LANE];
                end

                // Cycle 1: h_t = sat16(round(A_pre * h_prev) + B_pre)
                wire signed [RND_W-1:0] h_rnd = h_mul_hi_q[HI_W-1:1] +
                                                {{(RND_W-1){1'b0}}, h_mul_hi_q[0]};
                wire signed [RND_W-1:0] b_ext = {{(RND_W-DATA_W){b_pre_q[DATA_W-1]}}, b_pre_q};
                wire signed [RND_W-1:0] h_sum = h_rnd + b_ext;
                wire h_ovf_pos = !h_sum[RND_W-1] && (|h_sum[RND_W-2 : DATA_W-1]);
                wire h_ovf_neg =  h_sum[RND_W-1] && !(&h_sum[RND_W-2 : DATA_W-1]);
                wire signed [DATA_W-1:0] h_next_val =
                    h_ovf_pos ? MAX_POS : (h_ovf_neg ? MIN_NEG : h_sum[DATA_W-1:0]);

                assign s4_h_next_w[LANE] = h_next_val;

                reg signed [DATA_W-1:0] h_val_q;
                always @(posedge clk) begin
                    h_val_q <= h_next_val;
                end

                // Cycle 2: C[t][n] * h[t][d][n] (full Q8.24)
                reg signed [PROD_W-1:0] ch_prod_q;
                always @(posedge clk) begin
                    ch_prod_q <= s4_c_q[gn] * h_val_q;
                end
                assign ch_prod_w[gn] = ch_prod_q;
            end

            // Cycle 2: Skip connection D[d] * u[t][d] + SiLU(z) LUT read
            reg signed [PROD_W-1:0] du_prod_q;
            always @(posedge clk) begin
                du_prod_q <= d_skip_sel * s4_u_q;
            end

            wire [5:0]  silu4_addr = {!s4_z_q[DATA_W-1], s4_z_q[DATA_W-2 : 10]};
            wire [31:0] silu4_rdata;
            mamba_silu_lut u_silu4_lut (
                .clk  (clk),
                .addr (silu4_addr),
                .rdata(silu4_rdata)
            );
            reg [9:0] silu4_frac_q;
            always @(posedge clk) begin
                silu4_frac_q <= s4_z_q[9:0];
            end

            // Cycle 3: Pairwise C*h sums + SiLU(z) interpolation multiply
            reg signed [PROD_W:0]   s01_q, s23_q;
            reg signed [PROD_W-1:0] du_d1_q;
            reg signed [15:0]       silu4_base_q;
            reg signed [26:0]       silu4_prod_q;

            wire signed [15:0] silu4_base_w  = silu4_rdata[31:16];
            wire signed [15:0] silu4_slope_w = silu4_rdata[15:0];

            always @(posedge clk) begin
                s01_q <= {ch_prod_w[0][PROD_W-1], ch_prod_w[0]} +
                         {ch_prod_w[1][PROD_W-1], ch_prod_w[1]};
                s23_q <= {ch_prod_w[2][PROD_W-1], ch_prod_w[2]} +
                         {ch_prod_w[3][PROD_W-1], ch_prod_w[3]};
                du_d1_q      <= du_prod_q;
                silu4_base_q <= silu4_base_w;
                silu4_prod_q <= silu4_slope_w * $signed({1'b0, silu4_frac_q});
            end

            // Cycle 4: Final SSM sum (C*h + D*u) -> y_ssm_q; SiLU(z) -> z_gate_q
            wire signed [PROD_W+2:0] y_sum_full =
                {{2{s01_q[PROD_W]}}, s01_q} + {{2{s23_q[PROD_W]}}, s23_q} +
                {{3{du_d1_q[PROD_W-1]}}, du_d1_q} + 35'sd2048;
            wire signed [PROD_W+2-FRAC_W:0] y_sh = y_sum_full[PROD_W+2 : FRAC_W];
            wire y_ovf_pos = !y_sh[PROD_W+2-FRAC_W] && (|y_sh[PROD_W+1-FRAC_W : DATA_W-1]);
            wire y_ovf_neg =  y_sh[PROD_W+2-FRAC_W] && !(&y_sh[PROD_W+1-FRAC_W : DATA_W-1]);

            wire signed [26:0] silu4_delta_full = silu4_prod_q + 27'sd512;
            wire signed [16:0] silu4_sum = {silu4_base_q[15], silu4_base_q} +
                                           silu4_delta_full[26:10];

            reg signed [DATA_W-1:0] y_ssm_q, z_gate_q;
            always @(posedge clk) begin
                if (y_ovf_pos)      y_ssm_q <= MAX_POS;
                else if (y_ovf_neg) y_ssm_q <= MIN_NEG;
                else                y_ssm_q <= y_sh[DATA_W-1:0];

                if (silu4_sum[16:15] == 2'b01)      z_gate_q <= MAX_POS;
                else if (silu4_sum[16:15] == 2'b10) z_gate_q <= MIN_NEG;
                else                                z_gate_q <= silu4_sum[15:0];
            end

            // Cycle 5: Output Gating y_ssm * SiLU(z)
            wire signed [PROD_W-1:0] y_gate_prod = y_ssm_q * z_gate_q;
            reg  signed [HI_W-1:0]   y_gate_hi_q;
            always @(posedge clk) begin
                y_gate_hi_q <= y_gate_prod[PROD_W-1 : FRAC_W-1];
            end

            // Cycle 6: Round & saturate -> Y_mem write data (written on s4_v7)
            wire signed [RND_W-1:0] yg_rnd = y_gate_hi_q[HI_W-1:1] +
                                             {{(RND_W-1){1'b0}}, y_gate_hi_q[0]};
            wire yg_ovf_pos = !yg_rnd[RND_W-1] && (|yg_rnd[RND_W-2 : DATA_W-1]);
            wire yg_ovf_neg =  yg_rnd[RND_W-1] && !(&yg_rnd[RND_W-2 : DATA_W-1]);

            reg signed [DATA_W-1:0] y_final_q;
            always @(posedge clk) begin
                if (yg_ovf_pos)      y_final_q <= MAX_POS;
                else if (yg_ovf_neg) y_final_q <= MIN_NEG;
                else                 y_final_q <= yg_rnd[DATA_W-1:0];
            end
            assign s4_y_wdata[gdc] = y_final_q;
        end
    endgenerate

    // =========================================================================
    // Host Readout Mux (1-cycle synchronous latency)
    // =========================================================================
    reg                       rd_sel_q;
    reg [LOG_D-1:0]           rd_ch_q;
    reg signed [DATA_W-1:0]   h_rd_q;

    always @(posedge clk) begin
        rd_sel_q <= rd_sel;
        rd_ch_q  <= rd_addr[LOG_D-1:0];
        h_rd_q   <= h_ckpt_w[rd_addr[LOG_D+LOG_N-1:0]];
    end

    assign rd_data = rd_sel_q ? h_rd_q : y_rd[rd_ch_q];

endmodule
