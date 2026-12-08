// GROUP BY aggregation engine (SQL: SELECT key, SUM(v), COUNT(*), MIN(v), MAX(v) ... GROUP BY key)
// for a direct-addressed key domain of 2^KEYW groups.
//
//   * LANES tuples per cycle. Each lane owns a private aggregate table in BRAM (2^KEYW x
//     {sum48, cnt32, min32, max32}) so lanes never conflict; a one-deep forwarding register
//     resolves back-to-back read-modify-write hazards on the same key.
//   * flush: input stops, every key is read from all lane tables, the partial aggregates
//     are merged (sum/count added, min/max reduced), non-empty groups are streamed out as
//     3 x 64-bit beats {key16, sum48}, {cnt32, min32}, {max32, 32'0}, and the entries are
//     cleared for the next query. After reset the tables are cleared the same way.
module groupby_agg #(
    parameter int LANES = 4,
    parameter int KEYW  = 15
) (
    input  logic                       clk,
    input  logic                       rst,
    input  logic [LANES-1:0]           in_valid,
    input  logic [LANES-1:0][KEYW-1:0] in_key,
    input  logic [LANES-1:0][31:0]     in_val,
    output logic                       in_ready,
    input  logic                       flush,       // pulse: emit and clear all groups
    output logic                       out_valid,
    input  logic                       out_ready,
    output logic [63:0]                out_data,
    output logic                       out_last,    // last beat of a group record
    output logic                       done         // pulse after the last record of a flush
);
    localparam int AW = 144;      // {sum48, cnt32, min32, max32}
    localparam int NK = 1 << KEYW;

    typedef enum logic [2:0] {S_CLEAR, S_RUN, S_DRAIN, S_RD, S_MERGE, S_EMIT, S_NEXT} st_t;
    st_t st;
    logic [KEYW-1:0] scan;
    logic [1:0]      drain, beat;

    // ------------------------------------------------------------ per-lane tables
    logic [LANES-1:0][AW-1:0] q;
    logic                     clr_we;      // clear write of `scan` in all lanes
    for (genvar l = 0; l < LANES; l++) begin : g_lane
        logic [AW-1:0] tbl [NK];
        logic          v1;
        logic [KEYW-1:0] k1, kw;
        logic [31:0]   val1;
        logic [AW-1:0] fwd, nxt;
        logic          fwd_v;

        wire [KEYW-1:0] ra = (st == S_RUN) ? in_key[l] : scan;
        // stage 1: old aggregate (from BRAM or forwarded) + value
        wire  [AW-1:0]  old = (fwd_v && kw == k1) ? fwd : q[l];
        wire signed [47:0] o_sum = old[143:96];
        wire        [31:0] o_cnt = old[95:64];
        wire signed [31:0] o_min = old[63:32];
        wire signed [31:0] o_max = old[31:0];
        wire signed [31:0] v     = val1;
        always_comb begin
            nxt[143:96] = o_sum + 48'(v);
            nxt[95:64]  = o_cnt + 32'd1;
            nxt[63:32]  = (o_cnt == 0 || v < o_min) ? v : o_min;
            nxt[31:0]   = (o_cnt == 0 || v > o_max) ? v : o_max;
        end
        wire           we = v1 || clr_we;
        wire [KEYW-1:0] wa = v1 ? k1 : scan;
        wire [AW-1:0]  wd = v1 ? nxt : '0;
        always_ff @(posedge clk) begin
            if (we) tbl[wa] <= wd;
            q[l] <= tbl[ra];
        end
        always_ff @(posedge clk) begin
            if (rst) begin
                v1 <= 1'b0; fwd_v <= 1'b0;
            end else begin
                v1    <= (st == S_RUN) && in_ready && in_valid[l];
                k1    <= in_key[l];
                val1  <= in_val[l];
                fwd_v <= v1;
                kw    <= k1;
                fwd   <= nxt;
            end
        end
    end

    // ------------------------------------------------------------ merge across lanes
    logic signed [47:0] m_sum;
    logic        [31:0] m_cnt;
    logic signed [31:0] m_min, m_max;
    always_comb begin
        logic [AW-1:0] ql;
        m_sum = '0; m_cnt = '0; m_min = 32'sh7fffffff; m_max = 32'sh80000000;
        for (int l = 0; l < LANES; l++) begin
            ql = q[l];
            m_sum = m_sum + $signed(ql[143:96]);
            m_cnt = m_cnt + ql[95:64];
            if (ql[95:64] != 0 && $signed(ql[63:32]) < m_min) m_min = $signed(ql[63:32]);
            if (ql[95:64] != 0 && $signed(ql[31:0]) > m_max)  m_max = $signed(ql[31:0]);
        end
    end
    logic [47:0] r_sum;
    logic [31:0] r_cnt, r_min, r_max;
    logic [KEYW-1:0] r_key;

    assign in_ready = (st == S_RUN) && !flush;
    assign clr_we   = (st == S_CLEAR) || (st == S_MERGE);
    wire   fire     = !out_valid || out_ready;

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            st <= S_CLEAR; scan <= '0; out_valid <= 1'b0; drain <= '0; beat <= '0;
        end else begin
            if (out_valid && out_ready) out_valid <= 1'b0;
            case (st)
                S_CLEAR: begin
                    scan <= scan + 1'b1;
                    if (scan == KEYW'(NK - 1)) st <= S_RUN;
                end
                S_RUN: if (flush) begin st <= S_DRAIN; drain <= '0; end
                S_DRAIN: begin                       // let in-flight tuples write back
                    drain <= drain + 1'b1;
                    if (drain == 2'd2) begin st <= S_RD; scan <= '0; end
                end
                S_RD: st <= S_MERGE;                 // read of `scan` issued
                S_MERGE: begin                       // q valid; entry cleared this cycle
                    r_sum <= m_sum; r_cnt <= m_cnt; r_min <= m_min; r_max <= m_max; r_key <= scan;
                    beat  <= '0;
                    st    <= st_t'((m_cnt != 0) ? S_EMIT : S_NEXT);
                end
                S_EMIT: if (fire) begin
                    out_valid <= 1'b1;
                    case (beat)
                        2'd0:    begin out_data <= {16'(r_key), r_sum}; out_last <= 1'b0; end
                        2'd1:    begin out_data <= {r_cnt, r_min};      out_last <= 1'b0; end
                        default: begin out_data <= {r_max, 32'd0};      out_last <= 1'b1; end
                    endcase
                    beat <= beat + 1'b1;
                    if (beat == 2'd2) st <= S_NEXT;
                end
                S_NEXT: begin
                    scan <= scan + 1'b1;
                    if (scan == KEYW'(NK - 1)) begin st <= S_RUN; done <= 1'b1; end
                    else st <= S_RD;
                end
                default: st <= S_RUN;
            endcase
        end
    end
endmodule
