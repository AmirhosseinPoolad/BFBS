// Positron Emission Tomography (PET) Dual-Bin Time-of-Flight (TOF)
// Line-of-Response (LOR) Gaussian-Weighted MLEM Reconstruction Accelerator
// Pure Verilog-2005, portable behavioral RTL.
//
// Each of N_LOR parallel LOR pipelines processes VOX_DEPTH voxel-tube entries.
// Each entry stores 4 contiguous 12-bit voxel activities {x3, x2, x1, x0} in
// act_mem (48b), dual-bin TOF coincidence counts and inverse sensitivity
// {measB[15:0], measA[15:0], sens[15:0]} in meas_mem (48b), and writes the
// updated 4-voxel activities {x3', x2', x1', x0'} into out_mem (48b).
//
// Fixed-point formats:
//   x0..x3      : 12-bit unsigned integer [0..4095]
//   gA0..3,gB0..3: 10-bit unsigned Q2.8 (256 = 1.0)
//   projA,projB : 16-bit unsigned integer = (sum_k g_k * x_k) >> 8
//   measA,measB : 16-bit unsigned integer coincidence counts
//   ratioA,B    : 14-bit unsigned Q4.10 (1024 = 1.0), sat14((meas<<10)/den)
//   backA,B_k   : 14-bit unsigned Q6.8 = (g_k * ratio) >> 10
//   back_sum_k  : 15-bit unsigned Q7.8 = backA_k + backB_k
//   sens        : 16-bit unsigned Q6.10 inverse sensitivity (1024 = 1.0)
//   sens_back_k : 16-bit unsigned Q8.8 = sat16((back_sum_k * sens) >> 10)
//   x_new_k     : 12-bit unsigned integer = sat12((x_k * sens_back_k) >> 8)

module pet_div14 (
    input  wire [15:0] meas,
    input  wire [15:0] den,
    output wire [13:0] ratio
);
    wire        ovf;
    wire [13:0] low14;
    wire [15:0] rem [0:14];
    wire [13:0] quot;

    // Overflow when (meas << 10) >= (den << 14), i.e., (meas >> 4) >= den
    assign ovf    = ({4'd0, meas[15:4]} >= den);
    assign rem[0] = {4'd0, meas[15:4]};
    assign low14  = {meas[3:0], 10'd0};

    genvar s;
    generate
        for (s = 0; s < 14; s = s + 1) begin : gen_step
            wire [16:0] trial;
            wire [16:0] diff;
            assign trial        = {rem[s], low14[13 - s]};
            assign diff         = trial - {1'b0, den};
            assign quot[13 - s] = ~diff[16];
            assign rem[s + 1]   = diff[16] ? trial[15:0] : diff[15:0];
        end
    endgenerate

    assign ratio = ovf ? 14'h3FFF : quot;
endmodule


module pet_lor_pipe #(
    parameter VOX_DEPTH = 16384,
    parameter ADDR_W    = 14
) (
    input  wire              clk,
    // Broadcast dual-bin TOF Gaussian kernels (Q2.8)
    input  wire [9:0]        gA0,
    input  wire [9:0]        gA1,
    input  wire [9:0]        gA2,
    input  wire [9:0]        gA3,
    input  wire [9:0]        gB0,
    input  wire [9:0]        gB1,
    input  wire [9:0]        gB2,
    input  wire [9:0]        gB3,
    // Host BRAM load ports
    input  wire              act_we,
    input  wire              meas_we,
    input  wire [ADDR_W-1:0] vox_addr,
    input  wire [47:0]       act_wdata,
    input  wire [47:0]       meas_wdata,
    // Shared pipeline control
    input  wire [ADDR_W-1:0] s0_addr,
    input  wire              s2_valid,
    input  wire [ADDR_W-1:0] s2_addr,
    // Host synchronous readout port
    input  wire [ADDR_W-1:0] rd_addr,
    output reg  [47:0]       rd_word_q
);
    // Three 48-bit BRAMs per LOR lane (1 write port, 1 sync read port, no reset)
    reg [47:0] act_mem  [0:VOX_DEPTH-1];
    reg [47:0] meas_mem [0:VOX_DEPTH-1];
    reg [47:0] out_mem  [0:VOX_DEPTH-1];

    reg [47:0] s1_act_q;
    reg [47:0] s1_meas_q;

    // BRAM write / sync-read ports
    always @(posedge clk) begin
        if (act_we)
            act_mem[vox_addr] <= act_wdata;
    end

    always @(posedge clk) begin
        s1_act_q <= act_mem[s0_addr];
    end

    always @(posedge clk) begin
        if (meas_we)
            meas_mem[vox_addr] <= meas_wdata;
    end

    always @(posedge clk) begin
        s1_meas_q <= meas_mem[s0_addr];
    end

    // -------------------------------------------------------------------------
    // Stage 1: Dual-bin TOF forward projection (8 multipliers)
    // -------------------------------------------------------------------------
    wire [11:0] s1_x0 = s1_act_q[11:0];
    wire [11:0] s1_x1 = s1_act_q[23:12];
    wire [11:0] s1_x2 = s1_act_q[35:24];
    wire [11:0] s1_x3 = s1_act_q[47:36];

    wire [21:0] pA0 = gA0 * s1_x0;
    wire [21:0] pA1 = gA1 * s1_x1;
    wire [21:0] pA2 = gA2 * s1_x2;
    wire [21:0] pA3 = gA3 * s1_x3;
    wire [23:0] sumA = {2'd0, pA0} + {2'd0, pA1} + {2'd0, pA2} + {2'd0, pA3};

    wire [21:0] pB0 = gB0 * s1_x0;
    wire [21:0] pB1 = gB1 * s1_x1;
    wire [21:0] pB2 = gB2 * s1_x2;
    wire [21:0] pB3 = gB3 * s1_x3;
    wire [23:0] sumB = {2'd0, pB0} + {2'd0, pB1} + {2'd0, pB2} + {2'd0, pB3};

    reg [15:0] s2_projA;
    reg [15:0] s2_projB;
    reg [47:0] s2_act;
    reg [47:0] s2_meas;

    always @(posedge clk) begin
        s2_projA <= sumA[23:8];
        s2_projB <= sumB[23:8];
        s2_act   <= s1_act_q;
        s2_meas  <= s1_meas_q;
    end

    // -------------------------------------------------------------------------
    // Stage 2: MLEM ratio division, dual-bin back-projection, sensitivity
    //          scaling, and multiplicative voxel update (16 multipliers)
    // -------------------------------------------------------------------------
    wire [11:0] s2_x0    = s2_act[11:0];
    wire [11:0] s2_x1    = s2_act[23:12];
    wire [11:0] s2_x2    = s2_act[35:24];
    wire [11:0] s2_x3    = s2_act[47:36];
    wire [15:0] s2_sens  = s2_meas[15:0];
    wire [15:0] s2_measA = s2_meas[31:16];
    wire [15:0] s2_measB = s2_meas[47:32];

    wire [15:0] denA = (s2_projA == 16'd0) ? 16'd1 : s2_projA;
    wire [15:0] denB = (s2_projB == 16'd0) ? 16'd1 : s2_projB;

    wire [13:0] ratioA;
    wire [13:0] ratioB;

    pet_div14 u_divA (
        .meas  (s2_measA),
        .den   (denA),
        .ratio (ratioA)
    );

    pet_div14 u_divB (
        .meas  (s2_measB),
        .den   (denB),
        .ratio (ratioB)
    );

    // Back-projection: bin A (4 mults) and bin B (4 mults)
    wire [23:0] prod_bA0 = gA0 * ratioA;
    wire [23:0] prod_bA1 = gA1 * ratioA;
    wire [23:0] prod_bA2 = gA2 * ratioA;
    wire [23:0] prod_bA3 = gA3 * ratioA;

    wire [23:0] prod_bB0 = gB0 * ratioB;
    wire [23:0] prod_bB1 = gB1 * ratioB;
    wire [23:0] prod_bB2 = gB2 * ratioB;
    wire [23:0] prod_bB3 = gB3 * ratioB;

    wire [14:0] back_sum0 = {1'b0, prod_bA0[23:10]} + {1'b0, prod_bB0[23:10]};
    wire [14:0] back_sum1 = {1'b0, prod_bA1[23:10]} + {1'b0, prod_bB1[23:10]};
    wire [14:0] back_sum2 = {1'b0, prod_bA2[23:10]} + {1'b0, prod_bB2[23:10]};
    wire [14:0] back_sum3 = {1'b0, prod_bA3[23:10]} + {1'b0, prod_bB3[23:10]};

    // Inverse sensitivity scaling per voxel (4 mults) + Q8.8 saturation
    wire [30:0] prod_s0 = back_sum0 * s2_sens;
    wire [30:0] prod_s1 = back_sum1 * s2_sens;
    wire [30:0] prod_s2 = back_sum2 * s2_sens;
    wire [30:0] prod_s3 = back_sum3 * s2_sens;

    wire [15:0] sens_b0 = (|prod_s0[30:26]) ? 16'hFFFF : prod_s0[25:10];
    wire [15:0] sens_b1 = (|prod_s1[30:26]) ? 16'hFFFF : prod_s1[25:10];
    wire [15:0] sens_b2 = (|prod_s2[30:26]) ? 16'hFFFF : prod_s2[25:10];
    wire [15:0] sens_b3 = (|prod_s3[30:26]) ? 16'hFFFF : prod_s3[25:10];

    // Multiplicative MLEM update per voxel (4 mults) + 12-bit saturation
    wire [27:0] prod_u0 = s2_x0 * sens_b0;
    wire [27:0] prod_u1 = s2_x1 * sens_b1;
    wire [27:0] prod_u2 = s2_x2 * sens_b2;
    wire [27:0] prod_u3 = s2_x3 * sens_b3;

    wire [11:0] x_new0 = (|prod_u0[27:20]) ? 12'hFFF : prod_u0[19:8];
    wire [11:0] x_new1 = (|prod_u1[27:20]) ? 12'hFFF : prod_u1[19:8];
    wire [11:0] x_new2 = (|prod_u2[27:20]) ? 12'hFFF : prod_u2[19:8];
    wire [11:0] x_new3 = (|prod_u3[27:20]) ? 12'hFFF : prod_u3[19:8];

    wire [47:0] out_word_w = {x_new3, x_new2, x_new1, x_new0};

    // Output BRAM write and synchronous readout
    always @(posedge clk) begin
        if (s2_valid)
            out_mem[s2_addr] <= out_word_w;
    end

    always @(posedge clk) begin
        rd_word_q <= out_mem[rd_addr];
    end
endmodule


module pet_lor_recon #(
    parameter N_LOR     = 16,
    parameter VOX_DEPTH = 16384,
    parameter ADDR_W    = 14,
    parameter LOR_W     = 4
) (
    input  wire              clk,
    input  wire              rst,
    // Broadcast Gaussian TOF kernel configuration (2 bins x 4 taps, 10b Q2.8)
    input  wire              ker_we,
    input  wire              ker_bin,
    input  wire [1:0]        ker_tap,
    input  wire [9:0]        ker_data,
    // Voxel activity & measurement/sensitivity BRAM loader (24b staged to 48b)
    //   vox_word=0: stage low  24b {x1, x0}
    //   vox_word=1: commit 48b {x3, x2, x1, x0} into act_mem[vox_addr]
    //   vox_word=2: stage low  24b {measA[7:0], sens[15:0]}
    //   vox_word=3: commit 48b {measB[15:0], measA[15:0], sens[15:0]} into meas_mem[vox_addr]
    input  wire              vox_we,
    input  wire [LOR_W-1:0]  vox_lor,
    input  wire [ADDR_W-1:0] vox_addr,
    input  wire [1:0]        vox_word,
    input  wire [23:0]       vox_data,
    // Execution control
    input  wire              start,
    input  wire [ADDR_W:0]   n_vox,
    output reg               busy,
    output reg               done,
    // Synchronous readout of updated voxel activities (1-cycle latency)
    input  wire [LOR_W-1:0]  rd_lor,
    input  wire [ADDR_W-1:0] rd_addr,
    input  wire [1:0]        rd_sel,
    output reg  [11:0]       rd_act
);
    // Broadcast dual-bin TOF Gaussian kernel registers
    reg [9:0] gA0, gA1, gA2, gA3;
    reg [9:0] gB0, gB1, gB2, gB3;

    // 24-bit staging registers for 48-bit BRAM writes
    reg [23:0] act_stage;
    reg [23:0] meas_stage;

    // Pipeline control registers
    reg              issue_active;
    reg [ADDR_W-1:0] issue_addr;
    reg [ADDR_W:0]   issue_rem;
    reg              s1_valid;
    reg [ADDR_W-1:0] s1_addr;
    reg              s2_valid;
    reg [ADDR_W-1:0] s2_addr;

    // Readout alignment registers (match 1-cycle BRAM sync read)
    reg [LOR_W-1:0] rd_lor_d1;
    reg [1:0]       rd_sel_d1;

    always @(posedge clk) begin
        if (rst) begin
            gA0 <= 10'd256; gA1 <= 10'd192; gA2 <= 10'd64;  gA3 <= 10'd0;
            gB0 <= 10'd0;   gB1 <= 10'd64;  gB2 <= 10'd192; gB3 <= 10'd256;
            act_stage    <= 24'd0;
            meas_stage   <= 24'd0;
            busy         <= 1'b0;
            done         <= 1'b0;
            issue_active <= 1'b0;
            issue_addr   <= {ADDR_W{1'b0}};
            issue_rem    <= {(ADDR_W+1){1'b0}};
            s1_valid     <= 1'b0;
            s1_addr      <= {ADDR_W{1'b0}};
            s2_valid     <= 1'b0;
            s2_addr      <= {ADDR_W{1'b0}};
            rd_lor_d1    <= {LOR_W{1'b0}};
            rd_sel_d1    <= 2'd0;
        end else begin
            // Kernel weight programming
            if (ker_we) begin
                case ({ker_bin, ker_tap})
                    3'd0: gA0 <= ker_data;
                    3'd1: gA1 <= ker_data;
                    3'd2: gA2 <= ker_data;
                    3'd3: gA3 <= ker_data;
                    3'd4: gB0 <= ker_data;
                    3'd5: gB1 <= ker_data;
                    3'd6: gB2 <= ker_data;
                    3'd7: gB3 <= ker_data;
                endcase
            end

            // BRAM loader staging
            if (vox_we) begin
                if (vox_word == 2'd0)
                    act_stage <= vox_data;
                else if (vox_word == 2'd2)
                    meas_stage <= vox_data;
            end

            // Pipeline advance
            s1_valid <= issue_active;
            s1_addr  <= issue_addr;
            s2_valid <= s1_valid;
            s2_addr  <= s1_addr;

            // Issue FSM
            if (!busy) begin
                if (start) begin
                    if (n_vox == {(ADDR_W+1){1'b0}}) begin
                        done <= 1'b1;
                    end else begin
                        busy         <= 1'b1;
                        done         <= 1'b0;
                        issue_active <= 1'b1;
                        issue_addr   <= {ADDR_W{1'b0}};
                        issue_rem    <= n_vox;
                    end
                end
            end else begin
                if (issue_active) begin
                    if (issue_rem == {{ADDR_W{1'b0}}, 1'b1}) begin
                        issue_active <= 1'b0;
                        issue_rem    <= {(ADDR_W+1){1'b0}};
                    end else begin
                        issue_addr <= issue_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        issue_rem  <= issue_rem - {{ADDR_W{1'b0}}, 1'b1};
                    end
                end
                if (!issue_active && !s1_valid && s2_valid) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end

            // Readout selector alignment
            rd_lor_d1 <= rd_lor;
            rd_sel_d1 <= rd_sel;
        end
    end

    wire [47:0] act_wdata_w  = {vox_data, act_stage};
    wire [47:0] meas_wdata_w = {vox_data, meas_stage};
    wire [N_LOR-1:0] lor_we_mask = ({{(N_LOR-1){1'b0}}, 1'b1} << vox_lor);

    wire [N_LOR*48-1:0] lane_rd_words;

    genvar g;
    generate
        for (g = 0; g < N_LOR; g = g + 1) begin : gen_lor
            wire lane_act_we  = vox_we & (vox_word == 2'd1) & lor_we_mask[g];
            wire lane_meas_we = vox_we & (vox_word == 2'd3) & lor_we_mask[g];

            pet_lor_pipe #(
                .VOX_DEPTH (VOX_DEPTH),
                .ADDR_W    (ADDR_W)
            ) u_pipe (
                .clk        (clk),
                .gA0        (gA0),
                .gA1        (gA1),
                .gA2        (gA2),
                .gA3        (gA3),
                .gB0        (gB0),
                .gB1        (gB1),
                .gB2        (gB2),
                .gB3        (gB3),
                .act_we     (lane_act_we),
                .meas_we    (lane_meas_we),
                .vox_addr   (vox_addr),
                .act_wdata  (act_wdata_w),
                .meas_wdata (meas_wdata_w),
                .s0_addr    (issue_addr),
                .s2_valid   (s2_valid),
                .s2_addr    (s2_addr),
                .rd_addr    (rd_addr),
                .rd_word_q  (lane_rd_words[g*48 +: 48])
            );
        end
    endgenerate

    // Readout lane + voxel mux
    reg [47:0] rd_word_mux;
    integer li;
    always @(*) begin
        rd_word_mux = 48'd0;
        for (li = 0; li < N_LOR; li = li + 1) begin
            if (rd_lor_d1 == li[LOR_W-1:0])
                rd_word_mux = lane_rd_words[li*48 +: 48];
        end
    end

    always @(*) begin
        case (rd_sel_d1)
            2'd0:    rd_act = rd_word_mux[11:0];
            2'd1:    rd_act = rd_word_mux[23:12];
            2'd2:    rd_act = rd_word_mux[35:24];
            default: rd_act = rd_word_mux[47:36];
        endcase
    end
endmodule
