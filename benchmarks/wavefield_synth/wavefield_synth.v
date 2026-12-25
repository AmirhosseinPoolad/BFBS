// Higher-Order Ambisonics (3rd-order HOA, 16 spherical-harmonic channels) /
// Wave Field Synthesis spatial audio decoder for a large loudspeaker array.
//
// Each loudspeaker s computes the inner product of the 16-channel HOA audio
// frame x[0..15] (signed Q1.11) against its programmable decoding vector
// D[s][0..15] (signed Q1.11):
//     y[s] = clamp_q15(round_q15(sum_{c=0}^{15} D[s][c] * x[c]))
//
// Pipeline latency:
//   - in_commit -> spk_reg / clip_reg updated : 6 cycles
//   - in_commit -> clip_count & out_valid     : 13 cycles
//   - rd_spk    -> spk_out                    : 4 cycles
module wavefield_synth #(
    parameter N_SPK = 256,
    parameter N_HOA = 16,
    parameter W     = 12,
    parameter SPK_W = 8,
    parameter CH_W  = 4
) (
    input  wire                clk,
    input  wire                rst,
    // Programmable decoding matrix write interface (signed Q1.11)
    input  wire                gain_we,
    input  wire [SPK_W-1:0]    gain_spk,
    input  wire [CH_W-1:0]     gain_ch,
    input  wire signed [W-1:0] gain_data,
    // 16-channel HOA audio frame input interface (signed Q1.11)
    input  wire                in_valid,
    input  wire [CH_W-1:0]     in_ch,
    input  wire signed [W-1:0] in_sample,
    input  wire                in_commit,
    // Decoded speaker readout and clipping telemetry
    output wire                out_valid,
    input  wire [SPK_W-1:0]    rd_spk,
    output reg  signed [15:0]  spk_out,
    output reg  [SPK_W:0]      clip_count
);

    localparam PW     = 2 * W;          // 24-bit signed product (Q2.22)
    localparam S1W    = PW + 1;         // 25-bit signed (Q3.22)
    localparam S2W    = PW + 2;         // 26-bit signed (Q4.22)
    localparam S3W    = PW + 3;         // 27-bit signed (Q5.22)
    localparam S4W    = PW + 4;         // 28-bit signed (Q6.22)
    localparam RSHIFT = PW - 17;        // 7 bits: Q6.22 -> Q1.15
    localparam RW     = S4W - RSHIFT;   // 21-bit signed rounded Q1.15
    localparam MAX_SPK = 256;

    localparam signed [S4W-1:0] ROUND_BIAS = (1 << (RSHIFT - 1));

    function [2:0] popcount4;
        input [3:0] bits;
        begin
            case (bits)
                4'b0000: popcount4 = 3'd0;
                4'b0001, 4'b0010, 4'b0100, 4'b1000: popcount4 = 3'd1;
                4'b0011, 4'b0101, 4'b0110, 4'b1001, 4'b1010, 4'b1100: popcount4 = 3'd2;
                4'b0111, 4'b1011, 4'b1101, 4'b1110: popcount4 = 3'd3;
                4'b1111: popcount4 = 3'd4;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // Valid pipeline tracking committed frames through decoder + clip tree
    // -------------------------------------------------------------------------
    reg [13:0] v_pipe;

    always @(posedge clk) begin
        if (rst)
            v_pipe <= 14'd0;
        else
            v_pipe <= {v_pipe[12:0], in_commit};
    end

    assign out_valid = v_pipe[13];

    // -------------------------------------------------------------------------
    // HOA input channel buffer + frame broadcast register (feeds all speakers)
    // -------------------------------------------------------------------------
    wire [N_HOA-1:0]      ch_dec;
    wire [N_HOA*W-1:0]    hoa_bcast_flat;

    genvar c;
    generate
        for (c = 0; c < N_HOA; c = c + 1) begin : gen_hoa
            localparam [CH_W-1:0] CH_ID = c;

            reg signed [W-1:0] hoa_buf;
            reg signed [W-1:0] hoa_bcast;

            assign ch_dec[c] = (gain_ch == CH_ID);

            always @(posedge clk) begin
                if (rst) begin
                    hoa_buf   <= {W{1'b0}};
                    hoa_bcast <= {W{1'b0}};
                end else begin
                    if (in_valid && (in_ch == CH_ID))
                        hoa_buf <= in_sample;
                    if (in_commit) begin
                        if (in_valid && (in_ch == CH_ID))
                            hoa_bcast <= in_sample;
                        else
                            hoa_bcast <= hoa_buf;
                    end
                end
            end

            assign hoa_bcast_flat[c*W +: W] = hoa_bcast;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Parallel loudspeaker decoder array (N_SPK channels, 16-tap MAC each)
    // -------------------------------------------------------------------------
    wire [MAX_SPK*16-1:0] spk_pad;
    wire [MAX_SPK-1:0]    clip_pad;

    genvar s, k;
    generate
        for (s = 0; s < N_SPK; s = s + 1) begin : gen_spk
            localparam [SPK_W-1:0] SPK_ID = s;

            wire spk_we = gain_we && (gain_spk == SPK_ID);

            wire [N_HOA*PW-1:0] prod_bus;
            wire [8*S1W-1:0]    s1_bus;
            wire [4*S2W-1:0]    s2_bus;
            wire [2*S3W-1:0]    s3_bus;

            // Stage 1: per-channel gain register and signed 12x12 multiplier
            for (c = 0; c < N_HOA; c = c + 1) begin : gen_ch
                reg signed [W-1:0]  gain_reg;
                reg signed [PW-1:0] prod_reg;

                wire signed [W-1:0] hoa_c = $signed(hoa_bcast_flat[c*W +: W]);
                wire                we_sc = spk_we & ch_dec[c];

                always @(posedge clk) begin
                    if (rst)
                        gain_reg <= {W{1'b0}};
                    else if (we_sc)
                        gain_reg <= gain_data;
                end

                always @(posedge clk) begin
                    prod_reg <= hoa_c * gain_reg;
                end

                assign prod_bus[c*PW +: PW] = prod_reg;
            end

            // Stage 2: binary adder tree level 1 (16 -> 8)
            for (k = 0; k < 8; k = k + 1) begin : gen_s1
                wire signed [S1W-1:0] a = $signed(prod_bus[(2*k)*PW   +: PW]);
                wire signed [S1W-1:0] b = $signed(prod_bus[(2*k+1)*PW +: PW]);
                reg  signed [S1W-1:0] sum_reg;

                always @(posedge clk) begin
                    sum_reg <= a + b;
                end

                assign s1_bus[k*S1W +: S1W] = sum_reg;
            end

            // Stage 3: binary adder tree level 2 (8 -> 4)
            for (k = 0; k < 4; k = k + 1) begin : gen_s2
                wire signed [S2W-1:0] a = $signed(s1_bus[(2*k)*S1W   +: S1W]);
                wire signed [S2W-1:0] b = $signed(s1_bus[(2*k+1)*S1W +: S1W]);
                reg  signed [S2W-1:0] sum_reg;

                always @(posedge clk) begin
                    sum_reg <= a + b;
                end

                assign s2_bus[k*S2W +: S2W] = sum_reg;
            end

            // Stage 4: binary adder tree level 3 (4 -> 2)
            for (k = 0; k < 2; k = k + 1) begin : gen_s3
                wire signed [S3W-1:0] a = $signed(s2_bus[(2*k)*S2W   +: S2W]);
                wire signed [S3W-1:0] b = $signed(s2_bus[(2*k+1)*S2W +: S2W]);
                reg  signed [S3W-1:0] sum_reg;

                always @(posedge clk) begin
                    sum_reg <= a + b;
                end

                assign s3_bus[k*S3W +: S3W] = sum_reg;
            end

            // Stage 5: binary adder tree level 4 (2 -> 1)
            wire signed [S4W-1:0] s3_a = $signed(s3_bus[0     +: S3W]);
            wire signed [S4W-1:0] s3_b = $signed(s3_bus[S3W   +: S3W]);
            reg  signed [S4W-1:0] s4_reg;

            always @(posedge clk) begin
                s4_reg <= s3_a + s3_b;
            end

            // Stage 6: Q6.22 -> Q1.15 rounding, signed saturation, output hold
            wire signed [S4W-1:0] sum_rnd = s4_reg + ROUND_BIAS;
            wire signed [RW-1:0]  rnd_q15 = sum_rnd[S4W-1:RSHIFT];

            wire ovf_pos = (~rnd_q15[RW-1]) & (|rnd_q15[RW-2:15]);
            wire ovf_neg =   rnd_q15[RW-1]  & (~(&rnd_q15[RW-2:15]));
            wire clip_d  = ovf_pos | ovf_neg;

            wire signed [15:0] spk_d = ovf_pos ? 16'sh7FFF :
                                       ovf_neg ? 16'sh8000 :
                                                 rnd_q15[15:0];

            reg signed [15:0] spk_reg;
            reg               clip_reg;

            always @(posedge clk) begin
                if (rst) begin
                    spk_reg  <= 16'sd0;
                    clip_reg <= 1'b0;
                end else if (v_pipe[5]) begin
                    spk_reg  <= spk_d;
                    clip_reg <= clip_d;
                end
            end

            assign spk_pad[s*16 +: 16] = spk_reg;
            assign clip_pad[s]         = clip_reg;
        end

        for (s = N_SPK; s < MAX_SPK; s = s + 1) begin : gen_pad
            assign spk_pad[s*16 +: 16] = 16'sd0;
            assign clip_pad[s]         = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Pipelined 4-stage 4:1 readout mux (256 -> 64 -> 16 -> 4 -> 1, depth 1)
    // -------------------------------------------------------------------------
    reg [5:0] rd_spk_d1;
    reg [3:0] rd_spk_d2;
    reg [1:0] rd_spk_d3;

    always @(posedge clk) begin
        if (rst) begin
            rd_spk_d1 <= 6'd0;
            rd_spk_d2 <= 4'd0;
            rd_spk_d3 <= 2'd0;
        end else begin
            rd_spk_d1 <= rd_spk[7:2];
            rd_spk_d2 <= rd_spk_d1[5:2];
            rd_spk_d3 <= rd_spk_d2[3:2];
        end
    end

    wire [64*16-1:0] m0_bus;
    wire [16*16-1:0] m1_bus;
    wire [4*16-1:0]  m2_bus;

    generate
        for (k = 0; k < 64; k = k + 1) begin : gen_m0
            reg [15:0] m0_reg;
            always @(posedge clk) begin
                if (rst)
                    m0_reg <= 16'd0;
                else begin
                    case (rd_spk[1:0])
                        2'd0: m0_reg <= spk_pad[(4*k+0)*16 +: 16];
                        2'd1: m0_reg <= spk_pad[(4*k+1)*16 +: 16];
                        2'd2: m0_reg <= spk_pad[(4*k+2)*16 +: 16];
                        2'd3: m0_reg <= spk_pad[(4*k+3)*16 +: 16];
                    endcase
                end
            end
            assign m0_bus[k*16 +: 16] = m0_reg;
        end

        for (k = 0; k < 16; k = k + 1) begin : gen_m1
            reg [15:0] m1_reg;
            always @(posedge clk) begin
                if (rst)
                    m1_reg <= 16'd0;
                else begin
                    case (rd_spk_d1[1:0])
                        2'd0: m1_reg <= m0_bus[(4*k+0)*16 +: 16];
                        2'd1: m1_reg <= m0_bus[(4*k+1)*16 +: 16];
                        2'd2: m1_reg <= m0_bus[(4*k+2)*16 +: 16];
                        2'd3: m1_reg <= m0_bus[(4*k+3)*16 +: 16];
                    endcase
                end
            end
            assign m1_bus[k*16 +: 16] = m1_reg;
        end

        for (k = 0; k < 4; k = k + 1) begin : gen_m2
            reg [15:0] m2_reg;
            always @(posedge clk) begin
                if (rst)
                    m2_reg <= 16'd0;
                else begin
                    case (rd_spk_d2[1:0])
                        2'd0: m2_reg <= m1_bus[(4*k+0)*16 +: 16];
                        2'd1: m2_reg <= m1_bus[(4*k+1)*16 +: 16];
                        2'd2: m2_reg <= m1_bus[(4*k+2)*16 +: 16];
                        2'd3: m2_reg <= m1_bus[(4*k+3)*16 +: 16];
                    endcase
                end
            end
            assign m2_bus[k*16 +: 16] = m2_reg;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            spk_out <= 16'sd0;
        else begin
            case (rd_spk_d3)
                2'd0: spk_out <= $signed(m2_bus[0*16 +: 16]);
                2'd1: spk_out <= $signed(m2_bus[1*16 +: 16]);
                2'd2: spk_out <= $signed(m2_bus[2*16 +: 16]);
                2'd3: spk_out <= $signed(m2_bus[3*16 +: 16]);
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Pipelined clip_count reduction tree (256 bits -> 9-bit sum, 7 stages)
    // -------------------------------------------------------------------------
    wire [64*3-1:0] c0_bus;
    wire [32*4-1:0] c1_bus;
    wire [16*5-1:0] c2_bus;
    wire [8*6-1:0]  c3_bus;
    wire [4*7-1:0]  c4_bus;
    wire [2*8-1:0]  c5_bus;

    generate
        for (k = 0; k < 64; k = k + 1) begin : gen_c0
            reg [2:0] c0_reg;
            always @(posedge clk) begin
                if (rst)
                    c0_reg <= 3'd0;
                else
                    c0_reg <= popcount4(clip_pad[4*k +: 4]);
            end
            assign c0_bus[k*3 +: 3] = c0_reg;
        end

        for (k = 0; k < 32; k = k + 1) begin : gen_c1
            reg [3:0] c1_reg;
            always @(posedge clk) begin
                if (rst)
                    c1_reg <= 4'd0;
                else
                    c1_reg <= {1'b0, c0_bus[(2*k)*3 +: 3]} +
                              {1'b0, c0_bus[(2*k+1)*3 +: 3]};
            end
            assign c1_bus[k*4 +: 4] = c1_reg;
        end

        for (k = 0; k < 16; k = k + 1) begin : gen_c2
            reg [4:0] c2_reg;
            always @(posedge clk) begin
                if (rst)
                    c2_reg <= 5'd0;
                else
                    c2_reg <= {1'b0, c1_bus[(2*k)*4 +: 4]} +
                              {1'b0, c1_bus[(2*k+1)*4 +: 4]};
            end
            assign c2_bus[k*5 +: 5] = c2_reg;
        end

        for (k = 0; k < 8; k = k + 1) begin : gen_c3
            reg [5:0] c3_reg;
            always @(posedge clk) begin
                if (rst)
                    c3_reg <= 6'd0;
                else
                    c3_reg <= {1'b0, c2_bus[(2*k)*5 +: 5]} +
                              {1'b0, c2_bus[(2*k+1)*5 +: 5]};
            end
            assign c3_bus[k*6 +: 6] = c3_reg;
        end

        for (k = 0; k < 4; k = k + 1) begin : gen_c4
            reg [6:0] c4_reg;
            always @(posedge clk) begin
                if (rst)
                    c4_reg <= 7'd0;
                else
                    c4_reg <= {1'b0, c3_bus[(2*k)*6 +: 6]} +
                              {1'b0, c3_bus[(2*k+1)*6 +: 6]};
            end
            assign c4_bus[k*7 +: 7] = c4_reg;
        end

        for (k = 0; k < 2; k = k + 1) begin : gen_c5
            reg [7:0] c5_reg;
            always @(posedge clk) begin
                if (rst)
                    c5_reg <= 8'd0;
                else
                    c5_reg <= {1'b0, c4_bus[(2*k)*7 +: 7]} +
                              {1'b0, c4_bus[(2*k+1)*7 +: 7]};
            end
            assign c5_bus[k*8 +: 8] = c5_reg;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst)
            clip_count <= {(SPK_W+1){1'b0}};
        else
            clip_count <= {1'b0, c5_bus[0 +: 8]} + {1'b0, c5_bus[8 +: 8]};
    end

endmodule
