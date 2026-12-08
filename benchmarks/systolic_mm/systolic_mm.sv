// Output-stationary int8 systolic-array matrix multiplier (TPU-style).
// Computes C[N][N] = A[N][K] * B[K][N] (signed int8 in, int32 accumulate), K <= KMAX.
//  Load : ld_sel=0 writes A column k (elements A[0..N-1][k]); ld_sel=1 writes B row k
//         (elements B[k][0..N-1]). ld_addr = {k, lane}; one 64-bit lane = 8 elements,
//         element e of the vector lives in byte (e % 8) of lane (e / 8).
//  Run  : pulse start with k_len; operands are skewed into the PE grid, then the
//         accumulators are drained through a serpentine chain on c_data/c_valid.
//  Drain order: chain position p = i*N + (i even ? j : N-1-j); words leave from
//         p = N*N-1 down to p = 0.
module systolic_mm #(
    parameter int N    = 32,
    parameter int KMAX = 256,
    parameter int AW   = 32
) (
    input  logic                      clk,
    input  logic                      rst,
    input  logic                      ld_valid,
    input  logic                      ld_sel,
    input  logic [$clog2(KMAX)+$clog2(N/8)-1:0] ld_addr,
    input  logic [63:0]               ld_data,
    input  logic                      start,
    input  logic [$clog2(KMAX):0]     k_len,
    output logic                      busy,
    output logic                      done,
    output logic [AW-1:0]             c_data,
    output logic                      c_valid
);
    localparam int LANES = N / 8;
    localparam int KB    = $clog2(KMAX);
    localparam int LB    = $clog2(LANES);
    localparam int P     = N * N;

    typedef enum logic [1:0] {IDLE, COMP, DRAIN} state_t;
    state_t state;

    logic [KB:0]          t;          // compute-phase cycle
    logic [$clog2(P):0]   dcnt;       // drain counter
    logic [KB:0]          klen_r;
    logic                 rd_valid;   // buffer read data valid (1-cycle BRAM latency)
    logic                 clear, draining;

    // ---------------- operand buffers (BRAM) ----------------
    logic [8*N-1:0] a_vec, b_vec;
    for (genvar l = 0; l < LANES; l++) begin : g_lane
        logic [63:0] amem [KMAX];
        logic [63:0] bmem [KMAX];
        logic [63:0] aq, bq;
        always_ff @(posedge clk) begin
            if (ld_valid && !ld_sel && ld_addr[LB-1:0] == LB'(l)) amem[ld_addr[LB+KB-1:LB]] <= ld_data;
            if (ld_valid &&  ld_sel && ld_addr[LB-1:0] == LB'(l)) bmem[ld_addr[LB+KB-1:LB]] <= ld_data;
            aq <= amem[t[KB-1:0]];
            bq <= bmem[t[KB-1:0]];
        end
        assign a_vec[64*l +: 64] = rd_valid ? aq : '0;
        assign b_vec[64*l +: 64] = rd_valid ? bq : '0;
    end

    // ---------------- control ----------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE; t <= '0; dcnt <= '0; klen_r <= '0;
            rd_valid <= 1'b0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            rd_valid <= (state == COMP) && (t < klen_r);
            case (state)
                IDLE: if (start) begin state <= COMP; t <= '0; klen_r <= k_len; end
                COMP: begin
                    t <= t + 1'b1;
                    if (t == klen_r + (KB+1)'(2*N + 2)) begin state <= DRAIN; dcnt <= '0; end
                end
                DRAIN: begin
                    dcnt <= dcnt + 1'b1;
                    if (dcnt == ($clog2(P)+1)'(P - 1)) begin state <= IDLE; done <= 1'b1; end
                end
                default: state <= IDLE;
            endcase
        end
    end
    assign busy     = (state != IDLE);
    assign clear    = (state == IDLE) && start;
    assign draining = (state == DRAIN);

    // ---------------- input skew (row i / column j delayed by i / j cycles) ----------------
    // packed arrays throughout so synthesis keeps them as registers (not memories)
    logic [N-1:0][7:0] a_west, b_north;
    for (genvar i = 0; i < N; i++) begin : g_skew
        if (i == 0) begin : g0
            assign a_west[0]  = a_vec[7:0];
            assign b_north[0] = b_vec[7:0];
        end else begin : gd
            logic [i-1:0][7:0] sa, sb;
            always_ff @(posedge clk) begin
                if (rst) begin
                    sa <= '0; sb <= '0;
                end else begin
                    sa[0] <= a_vec[8*i +: 8];
                    sb[0] <= b_vec[8*i +: 8];
                    for (int d = 1; d < i; d++) begin sa[d] <= sa[d-1]; sb[d] <= sb[d-1]; end
                end
            end
            assign a_west[i]  = sa[i-1];
            assign b_north[i] = sb[i-1];
        end
    end

    // ---------------- PE grid ----------------
    logic [N-1:0][N-1:0][7:0]    a_r, b_r;
    logic [N-1:0][N-1:0][AW-1:0] acc;

    for (genvar i = 0; i < N; i++) begin : g_row
        for (genvar j = 0; j < N; j++) begin : g_col
            localparam int PP = i * N + ((i % 2 == 0) ? j : N - 1 - j);   // chain position
            localparam int QI = (PP - 1) / N;                                   // previous chain
            localparam int QJ = (QI % 2 == 0) ? (PP - 1) % N : N - 1 - (PP - 1) % N; // position
            logic signed [7:0]    a_in, b_in;
            logic signed [AW-1:0] prev;
            if (j == 0) begin : ga0 assign a_in = a_west[i];   end
            else        begin : gan assign a_in = a_r[i][j-1]; end
            if (i == 0) begin : gb0 assign b_in = b_north[j];  end
            else        begin : gbn assign b_in = b_r[i-1][j]; end
            if (PP == 0) begin : gfirst
                assign prev = '0;
            end else begin : gprev
                assign prev = acc[QI][QJ];
            end
            always_ff @(posedge clk) begin
                if (rst) begin
                    a_r[i][j] <= '0; b_r[i][j] <= '0; acc[i][j] <= '0;
                end else begin
                    a_r[i][j] <= a_in;
                    b_r[i][j] <= b_in;
                    if (clear)         acc[i][j] <= '0;
                    else if (draining) acc[i][j] <= prev;
                    else               acc[i][j] <= $signed(acc[i][j]) + AW'(a_in * b_in);
                end
            end
        end
    end

    localparam int LI = (P - 1) / N;
    localparam int LJ = ((LI % 2) == 0) ? (P - 1) % N : N - 1 - (P - 1) % N;
    always_ff @(posedge clk) begin
        c_valid <= draining;
        c_data  <= acc[LI][LJ];
    end
endmodule
