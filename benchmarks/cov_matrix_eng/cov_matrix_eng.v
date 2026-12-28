// Streaming online uncentered sample covariance (second-moment / Gram) matrix estimator
// for a multi-sensor array.
// Computes the upper-triangle outer-product sum R[i][j] = sum_t x_t[i] * x_t[j]
// for 0 <= i <= j < N, with symmetric pipelined readout for any query (rd_i, rd_j).
module cov_matrix_eng #(
    parameter N       = 24,
    parameter W       = 12,
    parameter ACC_W   = 36,
    parameter CNT_W   = 16,
    parameter IDX_W   = 5
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    clear,
    input  wire                    sample_we,
    input  wire [IDX_W-1:0]        sample_idx,
    input  wire signed [W-1:0]     sample_data,
    input  wire                    frame_commit,
    input  wire [IDX_W-1:0]        rd_i,
    input  wire [IDX_W-1:0]        rd_j,
    output reg  signed [ACC_W-1:0] rd_data,
    output reg  [CNT_W-1:0]        frame_count
);

    // Control state: one-cycle outer-product accumulation triggered by frame_commit
    reg acc_en;

    always @(posedge clk) begin
        if (rst || clear) begin
            acc_en      <= 1'b0;
            frame_count <= {CNT_W{1'b0}};
        end else begin
            acc_en <= frame_commit;
            if (acc_en)
                frame_count <= frame_count + {{(CNT_W-1){1'b0}}, 1'b1};
        end
    end

    // Double-buffered sensor vector: x_buf (host load) -> x_reg (active frame)
    wire [N*W-1:0] x_reg_flat;

    genvar k;
    generate
        for (k = 0; k < N; k = k + 1) begin : gen_sensor
            localparam [IDX_W-1:0] K_IDX = k;
            reg signed [W-1:0] x_buf_q;
            reg signed [W-1:0] x_reg_q;

            always @(posedge clk) begin
                if (rst || clear) begin
                    x_buf_q <= {W{1'b0}};
                    x_reg_q <= {W{1'b0}};
                end else begin
                    if (sample_we && (sample_idx == K_IDX))
                        x_buf_q <= sample_data;
                    if (frame_commit)
                        x_reg_q <= x_buf_q;
                end
            end

            assign x_reg_flat[k*W +: W] = x_reg_q;
        end
    endgenerate

    // Readout pipeline stage 1: canonicalize (rd_i, rd_j) to upper triangle lo <= hi
    reg [IDX_W-1:0] lo_q;
    reg [IDX_W-1:0] hi_q;
    reg [IDX_W-1:0] lo_q2;

    always @(posedge clk) begin
        if (rst) begin
            lo_q  <= {IDX_W{1'b0}};
            hi_q  <= {IDX_W{1'b0}};
            lo_q2 <= {IDX_W{1'b0}};
        end else begin
            if (rd_i <= rd_j) begin
                lo_q <= rd_i;
                hi_q <= rd_j;
            end else begin
                lo_q <= rd_j;
                hi_q <= rd_i;
            end
            lo_q2 <= lo_q;
        end
    end

    // Upper-triangle outer-product MAC array (N*(N+1)/2 cells) and row-level readout muxes
    wire [N*ACC_W-1:0] row_sel_flat;

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : gen_row
            wire [(N-i)*ACC_W-1:0] row_acc;

            for (j = i; j < N; j = j + 1) begin : gen_col
                wire signed [W-1:0]     xi = x_reg_flat[i*W +: W];
                wire signed [W-1:0]     xj = x_reg_flat[j*W +: W];
                wire signed [2*W-1:0]   prod = xi * xj;
                wire signed [ACC_W-1:0] prod_ext = prod;

                reg signed [ACC_W-1:0]  acc_q;

                always @(posedge clk) begin
                    if (rst || clear)
                        acc_q <= {ACC_W{1'b0}};
                    else if (acc_en)
                        acc_q <= acc_q + prod_ext;
                end

                assign row_acc[(j - i)*ACC_W +: ACC_W] = acc_q;
            end

            // Readout pipeline stage 2: select column hi_q within row i
            reg signed [ACC_W-1:0] row_mux_comb;
            integer c;
            always @(*) begin
                row_mux_comb = {ACC_W{1'b0}};
                for (c = i; c < N; c = c + 1) begin
                    if (hi_q == c[IDX_W-1:0])
                        row_mux_comb = row_acc[(c - i)*ACC_W +: ACC_W];
                end
            end

            reg signed [ACC_W-1:0] row_mux_q;
            always @(posedge clk) begin
                if (rst)
                    row_mux_q <= {ACC_W{1'b0}};
                else
                    row_mux_q <= row_mux_comb;
            end

            assign row_sel_flat[i*ACC_W +: ACC_W] = row_mux_q;
        end
    endgenerate

    // Readout pipeline stage 3: select row lo_q2 into registered rd_data
    reg signed [ACC_W-1:0] rd_mux_comb;
    integer r;
    always @(*) begin
        rd_mux_comb = {ACC_W{1'b0}};
        for (r = 0; r < N; r = r + 1) begin
            if (lo_q2 == r[IDX_W-1:0])
                rd_mux_comb = row_sel_flat[r*ACC_W +: ACC_W];
        end
    end

    always @(posedge clk) begin
        if (rst)
            rd_data <= {ACC_W{1'b0}};
        else
            rd_data <= rd_mux_comb;
    end

endmodule
