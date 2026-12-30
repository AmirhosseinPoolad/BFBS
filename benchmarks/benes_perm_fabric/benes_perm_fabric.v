// =============================================================================
// benes_perm_fabric.v
// 64x64 11-Stage Pipelined Non-Blocking Benes Permutation & Multicast Fabric
//
// Architecture:
//   - N_PORTS=64 (LOG_N=6), STAGES=2*LOG_N-1=11 pipelined Benes stages,
//     N_PORTS/2=32 2x2 switches per stage (352 switches total).
//   - Authentic recursive Benes inter-stage topology:
//       * First half  (s < LOG_N-1): inverse-shuffle (right bit-rotation)
//         within sub-blocks of size N_PORTS >> s.
//       * Second half (s >= LOG_N-1): shuffle (left bit-rotation)
//         within sub-blocks of size 4 << (s - (LOG_N-1)).
//   - 4-mode 2x2 switches:
//       2'b00 = Straight        (0->0, 1->1)
//       2'b01 = Cross           (0->1, 1->0)
//       2'b10 = Upper Broadcast (0->0, 0->1)
//       2'b11 = Lower Broadcast (1->0, 1->1)
//   - Double-buffered switch configuration (Bank 0 / Bank 1) with wavefront
//     bank-ID propagation for zero-bubble hitless epoch swaps.
//   - 64 per-port synchronous BRAM ingress FIFOs (32 x 73b incl. even parity)
//     and 64 per-port synchronous BRAM egress FIFOs (32 x 72b).
//   - Pipeline-aware per-port credit controller preventing egress drops under
//     arbitrary unicast/multicast/broadcast traffic at full line rate.
//   - Per-stage even-parity checking on all 64 flits, sticky stage error
//     bitmap, exact parity error counter, and delivered packet counter.
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Synchronous-read single-clock BRAM FIFO
// -----------------------------------------------------------------------------
module benes_sync_fifo #(
    parameter WIDTH = 72,
    parameter DEPTH = 32,
    parameter AW    = 5
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             we,
    input  wire [WIDTH-1:0] wdata,
    input  wire             re,
    output reg  [WIDTH-1:0] rdata,
    output reg              empty,
    output reg              full
);
    localparam [AW:0]   DEPTH_VAL = DEPTH;
    localparam [AW:0]   ZERO_CNT  = {(AW+1){1'b0}};
    localparam [AW:0]   ONE_CNT   = {{AW{1'b0}}, 1'b1};
    localparam [AW-1:0] ONE_PTR   = {{(AW-1){1'b0}}, 1'b1};

    // Inferred simple dual-port synchronous BRAM (no reset on memory array)
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    reg [AW-1:0] wr_ptr;
    reg [AW-1:0] rd_ptr;
    reg [AW:0]   count;

    wire wr_fire = we && !full;
    wire rd_fire = re && !empty;

    reg [AW:0] next_count;
    always @(*) begin
        case ({wr_fire, rd_fire})
            2'b10:   next_count = count + ONE_CNT;
            2'b01:   next_count = count - ONE_CNT;
            default: next_count = count;
        endcase
    end

    always @(posedge clk) begin
        if (wr_fire)
            mem[wr_ptr] <= wdata;
        if (rd_fire)
            rdata <= mem[rd_ptr];
    end

    always @(posedge clk) begin
        if (rst) begin
            wr_ptr <= {AW{1'b0}};
            rd_ptr <= {AW{1'b0}};
            count  <= ZERO_CNT;
            empty  <= 1'b1;
            full   <= 1'b0;
        end else begin
            if (wr_fire)
                wr_ptr <= wr_ptr + ONE_PTR;
            if (rd_fire)
                rd_ptr <= rd_ptr + ONE_PTR;
            count <= next_count;
            empty <= (next_count == ZERO_CNT);
            full  <= (next_count == DEPTH_VAL);
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Pipelined 2x2 Benes / Multicast Switch Cell with Double-Buffered Config
// Flit layout: {valid (1b), even_parity (1b), tag (TAG_W), data (DATA_W)}
// -----------------------------------------------------------------------------
module benes_switch_2x2 #(
    parameter DATA_W   = 64,
    parameter TAG_W    = 8,
    parameter LOG_N    = 6,
    parameter STAGE_ID = 0,
    parameter SW_ID    = 0
) (
    input  wire                         clk,
    input  wire                         rst,

    // Double-buffered config write port
    input  wire                         cfg_we,
    input  wire                         cfg_bank,
    input  wire [3:0]                   cfg_stage,
    input  wire [LOG_N-2:0]             cfg_sw,
    input  wire [1:0]                   cfg_mode,

    // Active bank ID traveling with this stage's wavefront
    input  wire                         stage_bank,

    // 2x2 Flit I/O
    input  wire [DATA_W+TAG_W+1:0]      in0,
    input  wire [DATA_W+TAG_W+1:0]      in1,
    output reg  [DATA_W+TAG_W+1:0]      out0,
    output reg  [DATA_W+TAG_W+1:0]      out1,

    // Registered incoming parity error flags (1 per input)
    output reg                          perr0,
    output reg                          perr1
);
    localparam FLIT_W    = DATA_W + TAG_W + 2;
    localparam PAYLOAD_W = DATA_W + TAG_W + 1; // parity + tag + data
    localparam [3:0]       MY_STAGE = STAGE_ID;
    localparam [LOG_N-2:0] MY_SW    = SW_ID;

    reg [1:0] mode_bank0;
    reg [1:0] mode_bank1;

    wire cfg_hit = cfg_we && (cfg_stage == MY_STAGE) && (cfg_sw == MY_SW);

    always @(posedge clk) begin
        if (rst) begin
            mode_bank0 <= 2'b00;
            mode_bank1 <= 2'b00;
        end else if (cfg_hit) begin
            if (!cfg_bank)
                mode_bank0 <= cfg_mode;
            else
                mode_bank1 <= cfg_mode;
        end
    end

    // Active 2-bit switch mode:
    //   2'b00: Straight        (out0=in0, out1=in1) -> sel0=0, sel1=1
    //   2'b01: Cross           (out0=in1, out1=in0) -> sel0=1, sel1=0
    //   2'b10: Upper Broadcast (out0=in0, out1=in0) -> sel0=0, sel1=0
    //   2'b11: Lower Broadcast (out0=in1, out1=in1) -> sel0=1, sel1=1
    wire [1:0] active_mode = stage_bank ? mode_bank1 : mode_bank0;
    wire sel0 = active_mode[0];
    wire sel1 = ~(active_mode[1] ^ active_mode[0]);

    wire in0_valid = in0[FLIT_W-1];
    wire in1_valid = in1[FLIT_W-1];
    wire in0_pbad  = in0_valid && (^in0[PAYLOAD_W-1:0]);
    wire in1_pbad  = in1_valid && (^in1[PAYLOAD_W-1:0]);

    wire [FLIT_W-1:0] next_out0 = sel0 ? in1 : in0;
    wire [FLIT_W-1:0] next_out1 = sel1 ? in1 : in0;

    always @(posedge clk) begin
        if (rst) begin
            out0[FLIT_W-1] <= 1'b0;
            out1[FLIT_W-1] <= 1'b0;
            perr0          <= 1'b0;
            perr1          <= 1'b0;
        end else begin
            out0[FLIT_W-1] <= next_out0[FLIT_W-1];
            out1[FLIT_W-1] <= next_out1[FLIT_W-1];
            perr0          <= in0_pbad;
            perr1          <= in1_pbad;
        end
    end

    // Free-running payload/tag/parity pipeline registers (minimal LUT overhead)
    always @(posedge clk) begin
        out0[PAYLOAD_W-1:0] <= next_out0[PAYLOAD_W-1:0];
        out1[PAYLOAD_W-1:0] <= next_out1[PAYLOAD_W-1:0];
    end
endmodule

// -----------------------------------------------------------------------------
// 3-Stage Pipelined Exact Popcount for Power-of-2 Widths (N_PORTS >= 4)
// Uses only packed vectors (no unpacked arrays). Latency = 3 clocks.
// -----------------------------------------------------------------------------
module benes_popcount #(
    parameter N_PORTS = 64,
    parameter LOG_N   = 6
) (
    input  wire               clk,
    input  wire               rst,
    input  wire [N_PORTS-1:0] in_vec,
    output reg  [LOG_N:0]     count_out
);
    localparam NG1 = N_PORTS / 4;
    localparam NG2 = (NG1 >= 4) ? (NG1 / 4) : 1;

    // Stage 1: 4-bit popcounts (0..4, 3 bits each)
    reg [NG1*3-1:0] s1;
    integer i1;
    always @(posedge clk) begin
        if (rst) begin
            s1 <= {(NG1*3){1'b0}};
        end else begin
            for (i1 = 0; i1 < NG1; i1 = i1 + 1) begin
                s1[i1*3 +: 3] <= {2'b00, in_vec[4*i1]}
                               + {2'b00, in_vec[4*i1 + 1]}
                               + {2'b00, in_vec[4*i1 + 2]}
                               + {2'b00, in_vec[4*i1 + 3]};
            end
        end
    end

    // Stage 2: sum up to 4 Stage-1 counts per group (0..16, 5 bits each)
    reg [NG2*5-1:0] s2;
    integer i2;
    always @(posedge clk) begin
        if (rst) begin
            s2 <= {(NG2*5){1'b0}};
        end else begin
            if (NG1 >= 4) begin
                for (i2 = 0; i2 < NG2; i2 = i2 + 1) begin
                    s2[i2*5 +: 5] <= {2'b00, s1[(4*i2 + 0)*3 +: 3]}
                                   + {2'b00, s1[(4*i2 + 1)*3 +: 3]}
                                   + {2'b00, s1[(4*i2 + 2)*3 +: 3]}
                                   + {2'b00, s1[(4*i2 + 3)*3 +: 3]};
                end
            end else if (NG1 == 2) begin
                s2[4:0] <= {2'b00, s1[2:0]} + {2'b00, s1[5:3]};
            end else begin
                s2[4:0] <= {2'b00, s1[2:0]};
            end
        end
    end

    // Stage 3: final sum across NG2 groups
    reg [LOG_N:0] s3_sum;
    integer i3;
    generate
        if (LOG_N + 1 > 5) begin : gen_s3_wide
            always @(*) begin
                s3_sum = {(LOG_N+1){1'b0}};
                for (i3 = 0; i3 < NG2; i3 = i3 + 1)
                    s3_sum = s3_sum + {{(LOG_N+1-5){1'b0}}, s2[i3*5 +: 5]};
            end
        end else begin : gen_s3_narrow
            always @(*) begin
                s3_sum = {(LOG_N+1){1'b0}};
                for (i3 = 0; i3 < NG2; i3 = i3 + 1)
                    s3_sum = s3_sum + s2[i3*5 +: (LOG_N+1)];
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            count_out <= {(LOG_N+1){1'b0}};
        else
            count_out <= s3_sum;
    end
endmodule

// -----------------------------------------------------------------------------
// Top Module: benes_perm_fabric
// -----------------------------------------------------------------------------
module benes_perm_fabric #(
    parameter N_PORTS    = 64,
    parameter LOG_N      = 6,
    parameter STAGES     = 2*LOG_N - 1,
    parameter DATA_W     = 64,
    parameter TAG_W      = 8,
    parameter FIFO_DEPTH = 32,
    parameter FIFO_AW    = 5
) (
    input  wire                  clk,
    input  wire                  rst,

    // Packet ingress injection port
    input  wire                  ing_we,
    input  wire [LOG_N-1:0]      ing_port,
    input  wire [DATA_W-1:0]     ing_data,
    input  wire [TAG_W-1:0]      ing_tag,
    output wire                  ing_full,

    // Double-buffered switch-table programming port
    input  wire                  cfg_we,
    input  wire                  cfg_bank,
    input  wire [3:0]            cfg_stage,
    input  wire [LOG_N-2:0]      cfg_sw,
    input  wire [1:0]            cfg_mode,

    // Fabric run/step, hitless epoch swap, error injection, credit readout
    input  wire                  fabric_en,
    input  wire                  epoch_swap,
    input  wire                  inject_parity_err,
    output wire [LOG_N-1:0]      eg_credits,

    // Packet egress readout port
    input  wire                  eg_re,
    input  wire [LOG_N-1:0]      eg_port,
    output wire [DATA_W-1:0]     eg_data,
    output wire [TAG_W-1:0]      eg_tag,
    output wire                  eg_valid,
    output wire                  eg_empty,

    // Diagnostics & telemetry
    output wire [15:0]           parity_err_cnt,
    output wire [STAGES-1:0]     parity_err_stage,
    output wire [31:0]           pkt_delivered
);
    localparam ING_ENTRY_W = DATA_W + TAG_W + 1; // {even_parity, tag, data}
    localparam EG_ENTRY_W  = DATA_W + TAG_W;     // {tag, data}
    localparam FLIT_W      = DATA_W + TAG_W + 2; // {valid, even_parity, tag, data}
    localparam N_SW        = N_PORTS / 2;
    localparam CRED_W      = FIFO_AW + 1;
    localparam [CRED_W-1:0] CRED_INIT = FIFO_DEPTH;
    localparam [CRED_W-1:0] CRED_ZERO = {CRED_W{1'b0}};

    // -------------------------------------------------------------------------
    // 1. Active Bank State & Wavefront Bank/Active Pipeline
    // -------------------------------------------------------------------------
    reg active_bank_r;
    wire bank_for_launch = epoch_swap ? ~active_bank_r : active_bank_r;

    always @(posedge clk) begin
        if (rst)
            active_bank_r <= 1'b0;
        else if (epoch_swap)
            active_bank_r <= ~active_bank_r;
    end

    // -------------------------------------------------------------------------
    // 2. Per-Port Ingress BRAM FIFOs (64 x 32 x 73b with stored even parity)
    // -------------------------------------------------------------------------
    wire ing_wr_parity = ^{ing_tag, ing_data};
    wire [ING_ENTRY_W-1:0] ing_wr_entry = {ing_wr_parity, ing_tag, ing_data};

    wire [N_PORTS-1:0]     ing_empty_vec;
    wire [N_PORTS-1:0]     ing_full_vec;
    wire [ING_ENTRY_W-1:0] ing_rdata [0:N_PORTS-1];

    // Credit readiness from egress queues
    wire [N_PORTS-1:0] eg_has_cred_vec;
    wire ing_any_valid = |(~ing_empty_vec);
    wire all_eg_ready  = &eg_has_cred_vec;
    wire launch_wave   = fabric_en && ing_any_valid && all_eg_ready;

    assign ing_full = ing_full_vec[ing_port];

    genvar gp;
    generate
        for (gp = 0; gp < N_PORTS; gp = gp + 1) begin : gen_ing_fifo
            localparam [LOG_N-1:0] PORT_ID = gp;
            wire port_ing_we = ing_we && (ing_port == PORT_ID);
            benes_sync_fifo #(
                .WIDTH (ING_ENTRY_W),
                .DEPTH (FIFO_DEPTH),
                .AW    (FIFO_AW)
            ) u_ing_fifo (
                .clk   (clk),
                .rst   (rst),
                .we    (port_ing_we),
                .wdata (ing_wr_entry),
                .re    (launch_wave),
                .rdata (ing_rdata[gp]),
                .empty (ing_empty_vec[gp]),
                .full  (ing_full_vec[gp])
            );
        end
    endgenerate

    // Ingress read-stage control registers (aligned 1 cycle after launch_wave)
    reg [N_PORTS-1:0] ing_rvalid_r;
    reg               ing_rbank_r;
    reg               ing_rwave_r;
    reg               ing_rerr_inj_r;

    always @(posedge clk) begin
        if (rst) begin
            ing_rvalid_r   <= {N_PORTS{1'b0}};
            ing_rbank_r    <= 1'b0;
            ing_rwave_r    <= 1'b0;
            ing_rerr_inj_r <= 1'b0;
        end else begin
            ing_rvalid_r   <= launch_wave ? (~ing_empty_vec) : {N_PORTS{1'b0}};
            ing_rbank_r    <= bank_for_launch;
            ing_rwave_r    <= launch_wave;
            ing_rerr_inj_r <= inject_parity_err;
        end
    end

    // Wavefront bank-ID and wave-active shift registers across STAGES
    reg [STAGES-1:0] stage_bank_r;
    reg [STAGES-1:0] stage_wave_r;

    always @(posedge clk) begin
        if (rst) begin
            stage_bank_r <= {STAGES{1'b0}};
            stage_wave_r <= {STAGES{1'b0}};
        end else begin
            stage_bank_r <= {stage_bank_r[STAGES-2:0], ing_rbank_r};
            stage_wave_r <= {stage_wave_r[STAGES-2:0], ing_rwave_r};
        end
    end

    // -------------------------------------------------------------------------
    // 3. 11-Stage Pipelined Benes Switch Network with Exact Recursive Wiring
    // -------------------------------------------------------------------------
    wire [FLIT_W-1:0]  stage_in   [0:STAGES*N_PORTS-1];
    wire [FLIT_W-1:0]  stage_out  [0:STAGES*N_PORTS-1];
    wire [N_PORTS-1:0] stage_perr [0:STAGES-1];

    // Connect ingress BRAM readout + optional parity error injection to Stage 0
    generate
        for (gp = 0; gp < N_PORTS; gp = gp + 1) begin : gen_s0_in
            wire [ING_ENTRY_W-1:0] raw_entry = ing_rdata[gp];
            wire flit_parity = raw_entry[ING_ENTRY_W-1] ^ ing_rerr_inj_r;
            assign stage_in[gp] = {ing_rvalid_r[gp], flit_parity, raw_entry[EG_ENTRY_W-1:0]};
        end
    endgenerate

    // Instantiate STAGES x (N_PORTS/2) switches and inter-stage Benes wiring
    genvar gs, gw, gq;
    generate
        for (gs = 0; gs < STAGES; gs = gs + 1) begin : gen_stage
            wire s_bank;
            if (gs == 0) begin : gen_bank_s0
                assign s_bank = ing_rbank_r;
            end else begin : gen_bank_sn
                assign s_bank = stage_bank_r[gs-1];
            end

            for (gw = 0; gw < N_SW; gw = gw + 1) begin : gen_sw
                localparam IDX0 = gs*N_PORTS + 2*gw;
                localparam IDX1 = gs*N_PORTS + 2*gw + 1;
                benes_switch_2x2 #(
                    .DATA_W   (DATA_W),
                    .TAG_W    (TAG_W),
                    .LOG_N    (LOG_N),
                    .STAGE_ID (gs),
                    .SW_ID    (gw)
                ) u_sw (
                    .clk        (clk),
                    .rst        (rst),
                    .cfg_we     (cfg_we),
                    .cfg_bank   (cfg_bank),
                    .cfg_stage  (cfg_stage),
                    .cfg_sw     (cfg_sw),
                    .cfg_mode   (cfg_mode),
                    .stage_bank (s_bank),
                    .in0        (stage_in[IDX0]),
                    .in1        (stage_in[IDX1]),
                    .out0       (stage_out[IDX0]),
                    .out1       (stage_out[IDX1]),
                    .perr0      (stage_perr[gs][2*gw]),
                    .perr1      (stage_perr[gs][2*gw + 1])
                );
            end

            // Inter-stage Benes wiring: stage gs -> stage gs+1
            if (gs < STAGES - 1) begin : gen_wire
                if (gs < LOG_N - 1) begin : gen_unshuffle
                    // First half: forward map is right-rotate of lower M bits
                    // (unshuffle within sub-blocks of size 2^M, M = LOG_N - gs).
                    // Inverse map (source port SRC for destination gq) is left-rotate.
                    localparam M    = LOG_N - gs;
                    localparam MASK = (1 << M) - 1;
                    for (gq = 0; gq < N_PORTS; gq = gq + 1) begin : gen_dst
                        localparam HI     = gq >> M;
                        localparam LO     = gq & MASK;
                        localparam SRC_LO = ((LO << 1) & MASK) | (LO >> (M - 1));
                        localparam SRC    = (HI << M) | SRC_LO;
                        assign stage_in[(gs+1)*N_PORTS + gq] = stage_out[gs*N_PORTS + SRC];
                    end
                end else begin : gen_shuffle
                    // Second half: forward map is left-rotate of lower M bits
                    // (shuffle within sub-blocks of size 2^M, M = gs - LOG_N + 3).
                    // Inverse map (source port SRC for destination gq) is right-rotate.
                    localparam M    = gs - LOG_N + 3;
                    localparam MASK = (1 << M) - 1;
                    for (gq = 0; gq < N_PORTS; gq = gq + 1) begin : gen_dst
                        localparam HI     = gq >> M;
                        localparam LO     = gq & MASK;
                        localparam SRC_LO = (LO >> 1) | ((LO & 1) << (M - 1));
                        localparam SRC    = (HI << M) | SRC_LO;
                        assign stage_in[(gs+1)*N_PORTS + gq] = stage_out[gs*N_PORTS + SRC];
                    end
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4. Per-Port Egress BRAM FIFOs & Exact Pipeline-Aware Credit Accounting
    // -------------------------------------------------------------------------
    wire [N_PORTS-1:0]            eg_empty_vec;
    wire [N_PORTS-1:0]            eg_full_vec;
    wire [N_PORTS-1:0]            eg_wr_fire_vec;
    wire [N_PORTS-1:0]            eg_rd_fire_vec;
    wire [N_PORTS*EG_ENTRY_W-1:0] eg_rdata_flat;
    wire [N_PORTS*CRED_W-1:0]     eg_cred_flat;

    wire wave_exit = stage_wave_r[STAGES-1];

    generate
        for (gp = 0; gp < N_PORTS; gp = gp + 1) begin : gen_eg_fifo
            localparam [LOG_N-1:0] PORT_ID = gp;
            localparam LAST_IDX = (STAGES-1)*N_PORTS + gp;

            wire [FLIT_W-1:0]     out_flit   = stage_out[LAST_IDX];
            wire                  wr_v       = out_flit[FLIT_W-1];
            wire [EG_ENTRY_W-1:0] wr_payload = out_flit[EG_ENTRY_W-1:0];
            wire                  port_eg_re = eg_re && (eg_port == PORT_ID);

            assign eg_wr_fire_vec[gp] = wr_v && !eg_full_vec[gp];
            assign eg_rd_fire_vec[gp] = port_eg_re && !eg_empty_vec[gp];

            benes_sync_fifo #(
                .WIDTH (EG_ENTRY_W),
                .DEPTH (FIFO_DEPTH),
                .AW    (FIFO_AW)
            ) u_eg_fifo (
                .clk   (clk),
                .rst   (rst),
                .we    (wr_v),
                .wdata (wr_payload),
                .re    (port_eg_re),
                .rdata (eg_rdata_flat[gp*EG_ENTRY_W +: EG_ENTRY_W]),
                .empty (eg_empty_vec[gp]),
                .full  (eg_full_vec[gp])
            );

            // Per-port egress credit counter:
            //   Invariant: port_cred_r + eg_count + inflight_waves == FIFO_DEPTH
            reg [CRED_W-1:0] port_cred_r;
            reg              port_has_cred_r;

            wire unused_return = wave_exit && !wr_v;
            wire [1:0] cred_inc = {1'b0, eg_rd_fire_vec[gp]} + {1'b0, unused_return};
            wire [1:0] cred_dec = {1'b0, launch_wave};
            wire [CRED_W-1:0] next_cred = port_cred_r
                                        + {{(CRED_W-2){1'b0}}, cred_inc}
                                        - {{(CRED_W-2){1'b0}}, cred_dec};

            always @(posedge clk) begin
                if (rst) begin
                    port_cred_r     <= CRED_INIT;
                    port_has_cred_r <= 1'b1;
                end else begin
                    port_cred_r     <= next_cred;
                    port_has_cred_r <= (next_cred != CRED_ZERO);
                end
            end

            assign eg_cred_flat[gp*CRED_W +: CRED_W] = port_cred_r;
            assign eg_has_cred_vec[gp]               = port_has_cred_r;
        end
    endgenerate

    assign eg_empty = eg_empty_vec[eg_port];

    // Live credit count for currently addressed eg_port
    wire [CRED_W-1:0] sel_eg_cred = eg_cred_flat[eg_port*CRED_W +: CRED_W];
    generate
        if (LOG_N == CRED_W) begin : gen_cred_eq
            assign eg_credits = sel_eg_cred;
        end else if (LOG_N > CRED_W) begin : gen_cred_pad
            assign eg_credits = {{(LOG_N-CRED_W){1'b0}}, sel_eg_cred};
        end else begin : gen_cred_clamp
            localparam [CRED_W-1:0] MAX_CRED_OUT = (1 << LOG_N) - 1;
            assign eg_credits = (sel_eg_cred > MAX_CRED_OUT) ? {LOG_N{1'b1}} : sel_eg_cred[LOG_N-1:0];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 5. Pipelined Egress Readout Mux (2-cycle latency: BRAM read -> 64:1 mux)
    // -------------------------------------------------------------------------
    reg [LOG_N-1:0]  eg_rd_port_d1;
    reg              eg_rd_valid_d1;
    reg [DATA_W-1:0] eg_data_r;
    reg [TAG_W-1:0]  eg_tag_r;
    reg              eg_valid_r;

    wire [EG_ENTRY_W-1:0] eg_mux_entry = eg_rdata_flat[eg_rd_port_d1*EG_ENTRY_W +: EG_ENTRY_W];

    always @(posedge clk) begin
        if (rst) begin
            eg_rd_port_d1  <= {LOG_N{1'b0}};
            eg_rd_valid_d1 <= 1'b0;
            eg_data_r      <= {DATA_W{1'b0}};
            eg_tag_r       <= {TAG_W{1'b0}};
            eg_valid_r     <= 1'b0;
        end else begin
            eg_rd_port_d1  <= eg_port;
            eg_rd_valid_d1 <= eg_re && !eg_empty_vec[eg_port];
            eg_data_r      <= eg_mux_entry[DATA_W-1:0];
            eg_tag_r       <= eg_mux_entry[DATA_W +: TAG_W];
            eg_valid_r     <= eg_rd_valid_d1;
        end
    end

    assign eg_data  = eg_data_r;
    assign eg_tag   = eg_tag_r;
    assign eg_valid = eg_valid_r;

    // -------------------------------------------------------------------------
    // 6. Per-Stage Parity Error Telemetry & Delivered Packet Counter
    // -------------------------------------------------------------------------
    reg  [STAGES-1:0]           parity_err_stage_r;
    wire [STAGES*(LOG_N+1)-1:0] stage_err_cnt_flat;

    generate
        for (gs = 0; gs < STAGES; gs = gs + 1) begin : gen_stage_err
            always @(posedge clk) begin
                if (rst)
                    parity_err_stage_r[gs] <= 1'b0;
                else if (|stage_perr[gs])
                    parity_err_stage_r[gs] <= 1'b1;
            end

            benes_popcount #(
                .N_PORTS (N_PORTS),
                .LOG_N   (LOG_N)
            ) u_stage_pcnt (
                .clk       (clk),
                .rst       (rst),
                .in_vec    (stage_perr[gs]),
                .count_out (stage_err_cnt_flat[gs*(LOG_N+1) +: (LOG_N+1)])
            );
        end
    endgenerate

    // Pipelined 4-way reduction of stage_err_cnt into 16-bit counter
    reg [15:0] err_psum0_c, err_psum1_c, err_psum2_c, err_psum3_c;
    integer ks;
    always @(*) begin
        err_psum0_c = 16'd0;
        err_psum1_c = 16'd0;
        err_psum2_c = 16'd0;
        err_psum3_c = 16'd0;
        for (ks = 0; ks < STAGES; ks = ks + 1) begin
            case (ks & 3)
                0: err_psum0_c = err_psum0_c + {{(16-(LOG_N+1)){1'b0}}, stage_err_cnt_flat[ks*(LOG_N+1) +: (LOG_N+1)]};
                1: err_psum1_c = err_psum1_c + {{(16-(LOG_N+1)){1'b0}}, stage_err_cnt_flat[ks*(LOG_N+1) +: (LOG_N+1)]};
                2: err_psum2_c = err_psum2_c + {{(16-(LOG_N+1)){1'b0}}, stage_err_cnt_flat[ks*(LOG_N+1) +: (LOG_N+1)]};
                3: err_psum3_c = err_psum3_c + {{(16-(LOG_N+1)){1'b0}}, stage_err_cnt_flat[ks*(LOG_N+1) +: (LOG_N+1)]};
            endcase
        end
    end

    reg [15:0] err_psum0_r, err_psum1_r, err_psum2_r, err_psum3_r;
    reg [15:0] parity_err_cnt_r;
    always @(posedge clk) begin
        if (rst) begin
            err_psum0_r      <= 16'd0;
            err_psum1_r      <= 16'd0;
            err_psum2_r      <= 16'd0;
            err_psum3_r      <= 16'd0;
            parity_err_cnt_r <= 16'd0;
        end else begin
            err_psum0_r      <= err_psum0_c;
            err_psum1_r      <= err_psum1_c;
            err_psum2_r      <= err_psum2_c;
            err_psum3_r      <= err_psum3_c;
            parity_err_cnt_r <= parity_err_cnt_r
                              + (err_psum0_r + err_psum1_r)
                              + (err_psum2_r + err_psum3_r);
        end
    end

    assign parity_err_stage = parity_err_stage_r;
    assign parity_err_cnt   = parity_err_cnt_r;

    // Delivered packet counter (pipelined 64-bit popcount of egress writes)
    wire [LOG_N:0] deliv_cycle_cnt;
    benes_popcount #(
        .N_PORTS (N_PORTS),
        .LOG_N   (LOG_N)
    ) u_deliv_pcnt (
        .clk       (clk),
        .rst       (rst),
        .in_vec    (eg_wr_fire_vec),
        .count_out (deliv_cycle_cnt)
    );

    reg [31:0] pkt_delivered_r;
    always @(posedge clk) begin
        if (rst)
            pkt_delivered_r <= 32'd0;
        else
            pkt_delivered_r <= pkt_delivered_r + {{(32-(LOG_N+1)){1'b0}}, deliv_cycle_cnt};
    end

    assign pkt_delivered = pkt_delivered_r;

endmodule
