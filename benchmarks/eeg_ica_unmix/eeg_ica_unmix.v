// Real-time 128-electrode High-Density EEG / BCI Independent Component Analysis (ICA)
// spatial unmixing and artifact-detection engine:
//   s[k] = round_sat((sum_{e=0}^{N_ELEC-1} W[k][e] * x[e] + 64) >>> 7)
//   art_flag[k] = (abs(s[k]) > thresh_val)
// Pure Verilog-2005, portable behavioral RTL.

module ica_source_pipe #(
    parameter N_ELEC   = 128,
    parameter LOG_ELEC = 7,
    parameter W        = 8
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire                     src_we,
    input  wire [N_ELEC-1:0]        elec_we_mask,
    input  wire signed [W-1:0]      w_data_d,
    input  wire [N_ELEC*W-1:0]      elec_snap_flat,
    input  wire [15:0]              thresh_reg,
    input  wire                     valid_comp,
    input  wire                     valid_art,
    output reg  signed [15:0]       comp_reg,
    output reg                      art_flag
);
    localparam PROD_W = 2 * W;
    localparam SUM_W  = PROD_W + LOG_ELEC;

    // Flat interconnect across adder-tree stages (unused upper bits/slots pruned by synth)
    wire [(LOG_ELEC+1)*N_ELEC*SUM_W-1:0] stage_bus;

    // Stage 0: weight registers, 8x8 signed multipliers, registered 16-bit products
    genvar e;
    generate
        for (e = 0; e < N_ELEC; e = e + 1) begin : g_elec
            reg signed [W-1:0] w_reg;
            always @(posedge clk) begin
                if (rst)
                    w_reg <= {W{1'b0}};
                else if (src_we && elec_we_mask[e])
                    w_reg <= w_data_d;
            end

            wire signed [W-1:0]      x_sample  = elec_snap_flat[e*W +: W];
            wire signed [PROD_W-1:0] prod_comb = w_reg * x_sample;

            reg signed [PROD_W-1:0] prod_reg;
            always @(posedge clk) begin
                prod_reg <= prod_comb;
            end

            assign stage_bus[e*SUM_W +: PROD_W] = prod_reg;
        end
    endgenerate

    // Pipelined LOG_ELEC-stage signed binary adder tree with exact growing bitwidths
    genvar st, i;
    generate
        for (st = 0; st < LOG_ELEC; st = st + 1) begin : g_st
            localparam N_PAIR = N_ELEC >> (st + 1);
            localparam IN_W   = PROD_W + st;
            localparam OUT_W  = IN_W + 1;

            for (i = 0; i < N_PAIR; i = i + 1) begin : g_add
                wire signed [IN_W-1:0]  a_in  = stage_bus[(st*N_ELEC + 2*i)*SUM_W +: IN_W];
                wire signed [IN_W-1:0]  b_in  = stage_bus[(st*N_ELEC + 2*i + 1)*SUM_W +: IN_W];
                wire signed [OUT_W-1:0] a_ext = a_in;
                wire signed [OUT_W-1:0] b_ext = b_in;

                reg signed [OUT_W-1:0] sum_reg;
                always @(posedge clk) begin
                    sum_reg <= a_ext + b_ext;
                end

                assign stage_bus[((st + 1)*N_ELEC + i)*SUM_W +: OUT_W] = sum_reg;
            end
        end
    endgenerate

    // Output rounding (+64, >>> 7) and signed 16-bit saturation
    wire signed [SUM_W-1:0] tree_sum = stage_bus[(LOG_ELEC*N_ELEC)*SUM_W +: SUM_W];
    wire signed [SUM_W-1:0] sum_rnd  = tree_sum + $signed({{(SUM_W-7){1'b0}}, 7'd64});
    wire signed [SUM_W-1:0] sum_shr  = sum_rnd >>> 7;

    localparam signed [SUM_W-1:0] SAT_MAX = 32767;
    localparam signed [SUM_W-1:0] SAT_MIN = -32768;

    reg signed [15:0] comp_next;
    always @(*) begin
        if (sum_shr > SAT_MAX)
            comp_next = 16'sh7fff;
        else if (sum_shr < SAT_MIN)
            comp_next = 16'sh8000;
        else
            comp_next = sum_shr[15:0];
    end

    always @(posedge clk) begin
        if (rst)
            comp_reg <= 16'sd0;
        else if (valid_comp)
            comp_reg <= comp_next;
    end

    // Artifact detection: abs(comp_reg) > thresh_reg (unsigned 16-bit magnitude)
    wire [15:0] comp_u   = comp_reg;
    wire [15:0] abs_comp = comp_reg[15] ? (~comp_u + 16'd1) : comp_u;
    wire        art_hit  = (abs_comp > thresh_reg);

    always @(posedge clk) begin
        if (rst)
            art_flag <= 1'b0;
        else if (valid_art)
            art_flag <= art_hit;
    end
endmodule


module eeg_ica_unmix #(
    parameter N_SRC    = 48,
    parameter N_ELEC   = 128,
    parameter LOG_ELEC = 7,
    parameter W        = 8
) (
    input  wire               clk,
    input  wire               rst,

    // ICA unmixing weight loader
    input  wire               w_we,
    input  wire [5:0]         w_src,
    input  wire [6:0]         w_elec,
    input  wire signed [7:0]  w_data,

    // Artifact threshold configuration
    input  wire               thresh_we,
    input  wire [15:0]        thresh_val,

    // EEG electrode epoch loader
    input  wire               elec_we,
    input  wire [6:0]         elec_idx,
    input  wire signed [7:0]  elec_data,
    input  wire               frame_commit,

    // Component readout and artifact summary
    output wire               out_valid,
    input  wire [5:0]         rd_src,
    output reg  signed [15:0] comp_out,
    output reg                artifact_any,
    output reg  [5:0]         artifact_cnt
);
    // Pipeline latency:
    //  0: elec_snap latched (frame_commit)
    //  1: prod_reg latched
    //  2 .. LOG_ELEC+1: adder tree stages 0 .. LOG_ELEC-1
    //  LOG_ELEC+2: comp_reg latched (enabled by valid_pipe[LOG_ELEC+1])
    //  LOG_ELEC+3: art_flag latched (enabled by valid_pipe[LOG_ELEC+2]), mux_s1
    //  LOG_ELEC+4: pop_s1 / any_s1, mux_s2
    //  LOG_ELEC+5: pop_s2 / any_s2, mux_s3
    //  LOG_ELEC+6: artifact_cnt / artifact_any / comp_out / out_valid
    localparam PIPE_LEN = LOG_ELEC + 7;

    reg [PIPE_LEN-1:0] valid_pipe;
    always @(posedge clk) begin
        if (rst)
            valid_pipe <= {PIPE_LEN{1'b0}};
        else
            valid_pipe <= {valid_pipe[PIPE_LEN-2:0], frame_commit};
    end
    assign out_valid = valid_pipe[PIPE_LEN-1];

    wire valid_comp = valid_pipe[LOG_ELEC + 1];
    wire valid_art  = valid_pipe[LOG_ELEC + 2];

    // Artifact threshold register
    reg [15:0] thresh_reg;
    always @(posedge clk) begin
        if (rst)
            thresh_reg <= 16'd0;
        else if (thresh_we)
            thresh_reg <= thresh_val;
    end

    // 1-cycle pre-decoded weight write strobes (keeps weight FF enable depth at 1 LUT)
    reg [N_SRC-1:0]   w_src_en;
    reg [N_ELEC-1:0]  w_elec_en;
    reg signed [W-1:0] w_data_d;

    always @(posedge clk) begin
        if (rst)
            w_data_d <= {W{1'b0}};
        else
            w_data_d <= w_data;
    end

    genvar s, e;
    generate
        for (s = 0; s < N_SRC; s = s + 1) begin : g_wsrc_dec
            localparam [5:0] S_IDX = s;
            always @(posedge clk) begin
                if (rst)
                    w_src_en[s] <= 1'b0;
                else
                    w_src_en[s] <= w_we && (w_src == S_IDX);
            end
        end

        for (e = 0; e < N_ELEC; e = e + 1) begin : g_welec_dec
            localparam [6:0] E_IDX = e;
            always @(posedge clk) begin
                if (rst)
                    w_elec_en[e] <= 1'b0;
                else
                    w_elec_en[e] <= w_we && (w_elec == E_IDX);
            end
        end
    endgenerate

    // Electrode input buffer and broadcast epoch snapshot registers
    wire [N_ELEC*W-1:0] elec_snap_flat;
    generate
        for (e = 0; e < N_ELEC; e = e + 1) begin : g_elec_in
            localparam [6:0] E_IDX = e;
            reg signed [W-1:0] elec_buf;
            reg signed [W-1:0] elec_snap;

            always @(posedge clk) begin
                if (rst)
                    elec_buf <= {W{1'b0}};
                else if (elec_we && (elec_idx == E_IDX))
                    elec_buf <= elec_data;
            end

            always @(posedge clk) begin
                if (rst)
                    elec_snap <= {W{1'b0}};
                else if (frame_commit)
                    elec_snap <= elec_buf;
            end

            assign elec_snap_flat[e*W +: W] = elec_snap;
        end
    endgenerate

    // N_SRC parallel ICA component unmixing pipelines
    wire [64*16-1:0] comp_pad_flat;
    wire [65:0]      art_pad;

    generate
        for (s = 0; s < N_SRC; s = s + 1) begin : g_src
            wire signed [15:0] comp_s;
            wire               art_s;

            ica_source_pipe #(
                .N_ELEC   (N_ELEC),
                .LOG_ELEC (LOG_ELEC),
                .W        (W)
            ) u_pipe (
                .clk            (clk),
                .rst            (rst),
                .src_we         (w_src_en[s]),
                .elec_we_mask   (w_elec_en),
                .w_data_d       (w_data_d),
                .elec_snap_flat (elec_snap_flat),
                .thresh_reg     (thresh_reg),
                .valid_comp     (valid_comp),
                .valid_art      (valid_art),
                .comp_reg       (comp_s),
                .art_flag       (art_s)
            );

            assign comp_pad_flat[s*16 +: 16] = comp_s;
            assign art_pad[s]                = art_s;
        end

        for (s = N_SRC; s < 64; s = s + 1) begin : g_comp_pad
            assign comp_pad_flat[s*16 +: 16] = 16'sd0;
        end

        for (s = N_SRC; s < 66; s = s + 1) begin : g_art_pad
            assign art_pad[s] = 1'b0;
        end
    endgenerate

    // Pipelined 3-stage radix-4 readout mux (64 -> 16 -> 4 -> 1) + output align reg
    wire [16*16-1:0] mux_s1_flat;
    reg  [3:0]       rd_hi_s1;

    always @(posedge clk) begin
        rd_hi_s1 <= rd_src[5:2];
    end

    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : g_mux1
            wire [15:0] d0 = comp_pad_flat[(4*g + 0)*16 +: 16];
            wire [15:0] d1 = comp_pad_flat[(4*g + 1)*16 +: 16];
            wire [15:0] d2 = comp_pad_flat[(4*g + 2)*16 +: 16];
            wire [15:0] d3 = comp_pad_flat[(4*g + 3)*16 +: 16];
            reg  [15:0] q1;

            always @(posedge clk) begin
                case (rd_src[1:0])
                    2'd0: q1 <= d0;
                    2'd1: q1 <= d1;
                    2'd2: q1 <= d2;
                    default: q1 <= d3;
                endcase
            end

            assign mux_s1_flat[g*16 +: 16] = q1;
        end
    endgenerate

    wire [4*16-1:0] mux_s2_flat;
    reg  [1:0]      rd_top_s2;

    always @(posedge clk) begin
        rd_top_s2 <= rd_hi_s1[3:2];
    end

    generate
        for (g = 0; g < 4; g = g + 1) begin : g_mux2
            wire [15:0] d0 = mux_s1_flat[(4*g + 0)*16 +: 16];
            wire [15:0] d1 = mux_s1_flat[(4*g + 1)*16 +: 16];
            wire [15:0] d2 = mux_s1_flat[(4*g + 2)*16 +: 16];
            wire [15:0] d3 = mux_s1_flat[(4*g + 3)*16 +: 16];
            reg  [15:0] q2;

            always @(posedge clk) begin
                case (rd_hi_s1[1:0])
                    2'd0: q2 <= d0;
                    2'd1: q2 <= d1;
                    2'd2: q2 <= d2;
                    default: q2 <= d3;
                endcase
            end

            assign mux_s2_flat[g*16 +: 16] = q2;
        end
    endgenerate

    reg [15:0] mux_s3;
    always @(posedge clk) begin
        case (rd_top_s2)
            2'd0: mux_s3 <= mux_s2_flat[0*16 +: 16];
            2'd1: mux_s3 <= mux_s2_flat[1*16 +: 16];
            2'd2: mux_s3 <= mux_s2_flat[2*16 +: 16];
            default: mux_s3 <= mux_s2_flat[3*16 +: 16];
        endcase
    end

    always @(posedge clk) begin
        if (rst)
            comp_out <= 16'sd0;
        else
            comp_out <= mux_s3;
    end

    // Pipelined 3-stage popcount & OR tree for artifact_cnt and artifact_any
    // Stage 1: 11 groups of 6 bits -> 3-bit counts (0..6) and 1-bit ORs
    wire [11*3-1:0] pop_s1_flat;
    reg  [10:0]     any_s1;

    generate
        for (g = 0; g < 11; g = g + 1) begin : g_pop1
            wire [5:0] grp = art_pad[g*6 +: 6];
            wire [2:0] cnt6 = {2'b00, grp[0]} + {2'b00, grp[1]} + {2'b00, grp[2]}
                            + {2'b00, grp[3]} + {2'b00, grp[4]} + {2'b00, grp[5]};
            reg  [2:0] q_cnt;

            always @(posedge clk) begin
                q_cnt     <= cnt6;
                any_s1[g] <= |grp;
            end

            assign pop_s1_flat[g*3 +: 3] = q_cnt;
        end
    endgenerate

    // Stage 2: reduce 11 3-bit counts into 4 5-bit partial sums
    reg [4:0] pop_s2_0, pop_s2_1, pop_s2_2, pop_s2_3;
    reg [3:0] any_s2;

    always @(posedge clk) begin
        pop_s2_0 <= {2'b00, pop_s1_flat[0*3 +: 3]}
                  + {2'b00, pop_s1_flat[1*3 +: 3]}
                  + {2'b00, pop_s1_flat[2*3 +: 3]};
        pop_s2_1 <= {2'b00, pop_s1_flat[3*3 +: 3]}
                  + {2'b00, pop_s1_flat[4*3 +: 3]}
                  + {2'b00, pop_s1_flat[5*3 +: 3]};
        pop_s2_2 <= {2'b00, pop_s1_flat[6*3 +: 3]}
                  + {2'b00, pop_s1_flat[7*3 +: 3]}
                  + {2'b00, pop_s1_flat[8*3 +: 3]};
        pop_s2_3 <= {2'b00, pop_s1_flat[9*3 +: 3]}
                  + {2'b00, pop_s1_flat[10*3 +: 3]};

        any_s2[0] <= |any_s1[2:0];
        any_s2[1] <= |any_s1[5:3];
        any_s2[2] <= |any_s1[8:6];
        any_s2[3] <= |any_s1[10:9];
    end

    // Stage 3: final artifact_cnt and artifact_any
    wire [5:0] cnt_sum_lo = {1'b0, pop_s2_0} + {1'b0, pop_s2_1};
    wire [5:0] cnt_sum_hi = {1'b0, pop_s2_2} + {1'b0, pop_s2_3};
    wire [5:0] cnt_total  = cnt_sum_lo + cnt_sum_hi;

    always @(posedge clk) begin
        if (rst) begin
            artifact_cnt <= 6'd0;
            artifact_any <= 1'b0;
        end else begin
            artifact_cnt <= cnt_total;
            artifact_any <= |any_s2;
        end
    end
endmodule
