// Count-Min sketch frequency estimator (Cormode & Muthukrishnan) for 32-bit flow keys
// (e.g. IPv4 source addresses), multi-lane line-rate ingest.
// - LANES keys per cycle. Every lane owns a private D x W sketch (CW-bit counters, one BRAM per
//   lane and row), so lanes never contend; sketches are linear, so the query merges them.
// - Row r uses an H3 hash (GF(2) matrix of fixed pseudo-random constants): bucket = XOR of the
//   matrix rows selected by the key bits. All lanes use the same D hash functions.
// - Update: hash -> read counter -> +1 -> write back (read-modify-write with forwarding of the
//   previous write, so back-to-back hits on one bucket count correctly).
// - Query (second read port, any time): estimate(k) = min_r sum_lanes C[lane][r][h_r(k)],
//   result 4 cycles later. total_count counts all ingested keys (stream length).
// - clear: sweeps all W buckets writing zero (busy for W cycles; updates dropped meanwhile).
module cm_sketch #(
    parameter int LANES = 8,
    parameter int D     = 4,
    parameter int LOGW  = 15,
    parameter int CW    = 32,
    parameter int KW    = 32
) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic [LANES-1:0]     upd_valid,
    input  logic [LANES*KW-1:0]  upd_key,
    input  logic                 q_valid,
    input  logic [KW-1:0]        q_key,
    output logic                 q_res_valid,
    output logic [CW+2:0]        q_estimate,
    input  logic                 clear,
    output logic                 busy,
    output logic [47:0]          total_count
);
    localparam int W  = 1 << LOGW;
    localparam int SW = CW + $clog2(LANES);   // merged-sum width

    // ---- H3 hash matrices: D x KW rows of LOGW bits, from a 64-bit xorshift generator ----
    typedef logic [D*KW*LOGW-1:0] h3_t;
    function automatic h3_t gen_h3();
        logic [63:0] s; h3_t m;
        m = '0;
        s = 64'h9E37_79B9_7F4A_7C15;
        for (int r = 0; r < D; r++)
            for (int i = 0; i < KW; i++) begin
                s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                m = m | (h3_t'(s[LOGW+20:21]) << ((r * KW + i) * LOGW));
            end
        return m;
    endfunction
    localparam h3_t H3 = gen_h3();
    logic [D*KW*LOGW-1:0] H3W;
    assign H3W = H3;

    function automatic logic [LOGW-1:0] h3(input int r, input logic [KW-1:0] k);
        logic [LOGW-1:0] h; h = '0;
        for (int i = 0; i < KW; i++) if (k[i]) h ^= H3W[(r * KW + i) * LOGW +: LOGW];
        return h;
    endfunction

    // ---- clear sweep ----
    logic [LOGW-1:0] clr_addr;
    always_ff @(posedge clk) begin
        if (rst) begin busy <= 1'b0; clr_addr <= '0; end
        else if (!busy && clear) begin busy <= 1'b1; clr_addr <= '0; end
        else if (busy) begin
            clr_addr <= clr_addr + 1'b1;
            if (clr_addr == LOGW'(W - 1)) busy <= 1'b0;
        end
    end

    // ---- ingest stage 0: register keys; total count ----
    logic [$clog2(LANES+1)-1:0] nvalid;
    always_comb begin
        nvalid = '0;
        for (int l = 0; l < LANES; l++) nvalid += upd_valid[l];
    end
    logic [LANES-1:0]          v0;
    logic [LANES-1:0][KW-1:0]  k0;
    always_ff @(posedge clk) begin
        if (rst) begin v0 <= '0; total_count <= '0; end
        else begin
            v0 <= busy ? '0 : upd_valid;
            if (!busy) total_count <= total_count + 48'(nvalid);
            if (clear && !busy) total_count <= '0;
        end
        k0 <= upd_key;
    end

    // ---- query stage 0 ----
    logic          qv0, qv1, qv2, qv3;
    logic [KW-1:0] qk0;
    always_ff @(posedge clk) begin
        qv0 <= rst ? 1'b0 : q_valid;
        qk0 <= q_key;
    end
    logic [D-1:0][LOGW-1:0] qa1;
    always_ff @(posedge clk) begin
        qv1 <= rst ? 1'b0 : qv0;
        for (int r = 0; r < D; r++) qa1[r] <= h3(r, qk0);
    end

    logic [D*LANES*CW-1:0] qrd;   // query read data (stage 2)

    for (genvar l = 0; l < LANES; l++) begin : lane
        for (genvar r = 0; r < D; r++) begin : row
            logic [CW-1:0]   mem [W];
            logic            v1, v2, lw_v;
            logic [LOGW-1:0] a1, a2, lw_a;
            logic [CW-1:0]   rd2, lw_d, inc;
            // stage 1: bucket address
            always_ff @(posedge clk) begin
                v1 <= rst ? 1'b0 : v0[l];
                a1 <= h3(r, k0[l]);
            end
            // stage 2: read data available, increment with forwarding, write back
            always_ff @(posedge clk) begin
                v2 <= rst ? 1'b0 : (v1 && !busy);
                a2 <= a1;
                rd2 <= mem[a1];
                qrd[(r * LANES + l) * CW +: CW] <= mem[qa1[r]];
            end
            assign inc = ((lw_v && lw_a == a2) ? lw_d : rd2) + 1'b1;
            always_ff @(posedge clk) begin
                if (busy) mem[clr_addr] <= '0;
                else if (v2) mem[a2] <= inc;
                lw_v <= !rst && !busy && v2;
                lw_a <= a2;
                lw_d <= inc;
            end
        end
    end

    // ---- query stage 3: per-row merged sums; stage 4: minimum over rows ----
    logic [D-1:0][SW-1:0] rsum;
    always_ff @(posedge clk) begin
        qv2 <= rst ? 1'b0 : qv1;
        qv3 <= rst ? 1'b0 : qv2;
        for (int r = 0; r < D; r++) begin
            logic [SW-1:0] s; s = '0;
            for (int l = 0; l < LANES; l++) s += SW'(qrd[(r * LANES + l) * CW +: CW]);
            rsum[r] <= s;
        end
    end
    always_ff @(posedge clk) begin
        logic [SW-1:0] m; m = rsum[0];
        for (int r = 1; r < D; r++) if (rsum[r] < m) m = rsum[r];
        q_res_valid <= rst ? 1'b0 : qv3;
        q_estimate  <= (CW+3)'(m);
    end
endmodule
