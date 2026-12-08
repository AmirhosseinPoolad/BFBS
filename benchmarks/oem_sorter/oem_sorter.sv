// Batcher odd-even merge sorting network, fully pipelined.
// N keys of KW bits (unsigned, ascending). log2(N)(log2(N)+1)/2 comparator layers (28 for N=128,
// 1471 compare-and-swap units); a pipeline register after every REG_EVERY layers.
// Streaming I/O: a frame of N keys enters as N/L beats of L keys (lane 0 = lowest index);
// it is launched into the network when complete; the sorted frame leaves as N/L beats of L keys
// (out_first on the first beat). The network itself accepts one frame per cycle.
module oem_sorter #(
    parameter int N         = 128,
    parameter int LOGN      = 7,
    parameter int KW        = 32,
    parameter int L         = 4,
    parameter int REG_EVERY = 3
) (
    input  logic            clk,
    input  logic            rst,
    input  logic            in_valid,
    input  logic [L*KW-1:0] in_data,
    output logic            out_valid,
    output logic            out_first,
    output logic [L*KW-1:0] out_data
);
    localparam int BEATS  = N / L;
    localparam int LAYERS = LOGN * (LOGN + 1) / 2;
    localparam int BW     = $clog2(BEATS);

    // ---------------- input deserializer ----------------
    logic [N-1:0][KW-1:0] inbuf;
    logic [BW-1:0]        icnt;
    logic                 launch;
    always_ff @(posedge clk) begin
        if (rst) begin icnt <= '0; launch <= 1'b0; end
        else begin
            launch <= 1'b0;
            if (in_valid) begin
                // shift down by L keys, newest beat at the top
                inbuf <= {in_data, inbuf[N-1:L]};
                icnt  <= icnt + 1'b1;
                if (icnt == BW'(BEATS - 1)) launch <= 1'b1;
            end
        end
    end

    // ---------------- comparator network ----------------
    logic [LAYERS:0][N-1:0][KW-1:0] st;
    logic [LAYERS:0]                sv;
    assign st[0] = inbuf;
    assign sv[0] = launch;

    for (genvar lp = 0; lp < LOGN; lp++) begin : gp
        for (genvar lk = lp; lk >= 0; lk--) begin : gk
            localparam int P  = 1 << lp;
            localparam int K  = 1 << lk;
            localparam int S  = lp * (lp + 1) / 2 + (lp - lk);   // layer index
            logic [N-1:0][KW-1:0] cur, nxt;
            assign cur = st[S];
            always_comb begin
                nxt = cur;
                for (int j = K % P; j <= N - 1 - K; j += 2 * K)
                    for (int i = 0; i < K; i++)
                        if (i + j + K < N && ((i + j) >> (lp + 1)) == ((i + j + K) >> (lp + 1)))
                            if (cur[i + j] > cur[i + j + K]) begin
                                nxt[i + j]     = cur[i + j + K];
                                nxt[i + j + K] = cur[i + j];
                            end
            end
            if ((S + 1) % REG_EVERY == 0 || S + 1 == LAYERS) begin : greg
                always_ff @(posedge clk) begin
                    st[S + 1] <= nxt;
                    sv[S + 1] <= rst ? 1'b0 : sv[S];
                end
            end else begin : gwire
                assign st[S + 1] = nxt;
                assign sv[S + 1] = sv[S];
            end
        end
    end

    // ---------------- output serializer ----------------
    logic [N-1:0][KW-1:0] obuf;
    logic [BW-1:0]        ocnt;
    logic                 obusy;
    always_ff @(posedge clk) begin
        if (rst) begin obusy <= 1'b0; ocnt <= '0; out_valid <= 1'b0; out_first <= 1'b0; end
        else begin
            out_valid <= 1'b0; out_first <= 1'b0;
            if (sv[LAYERS]) begin
                obuf <= st[LAYERS]; obusy <= 1'b1; ocnt <= '0;
            end else if (obusy) begin
                out_valid <= 1'b1;
                out_first <= (ocnt == '0);
                out_data  <= obuf[L-1:0];
                obuf      <= {{L{KW'(0)}}, obuf[N-1:L]};
                ocnt      <= ocnt + 1'b1;
                if (ocnt == BW'(BEATS - 1)) obusy <= 1'b0;
            end
        end
    end
endmodule
