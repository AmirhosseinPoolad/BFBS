// Reed-Solomon erasure-coding encoder for distributed storage, RS(14,10) as in HDFS/Facebook
// f4: K = 10 data shards -> M = 4 parity shards over GF(2^8) (poly 0x11D) with a Cauchy generator
// matrix (MDS: any 10 of the 14 shards recover the stripe).
// A stripe chunk is SW = 512 bits (64 bytes) per shard. Data arrives on a 64-bit stream,
// shard-major (8 beats of shard 0, then shard 1, ...); after the 80th beat all 4 x 64 parity
// bytes are computed in one cycle by a fully parallel GF(2) XOR network (each parity byte is
// the XOR of constant GF multiplications of the 10 data bytes at the same offset), latched into
// an output buffer and streamed out as 32 beats (parity shard-major) while the next chunk loads.
module rs_erasure #(
    parameter int K = 10,
    parameter int M = 4,
    parameter int SW = 512
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    input  logic [63:0] in_data,
    output logic        out_valid,
    output logic        out_first,
    output logic [63:0] out_data
);
    `include "cauchy.svh"
    localparam int BPS = SW / 64;            // beats per shard
    localparam int NB  = SW / 8;             // bytes per shard

    // constant GF(2^8) multiply: XOR network
    function automatic logic [7:0] gmul(input logic [7:0] c, input logic [7:0] x);
        logic [7:0] r, a; r = '0; a = x;
        for (int b = 0; b < 8; b++) begin
            if (c[b]) r ^= a;
            a = {a[6:0], 1'b0} ^ (a[7] ? 8'h1D : 8'h00);
        end
        return r;
    endfunction

    // input staging: K*SW bits
    logic [K*SW-1:0] stage;
    logic [$clog2(K*BPS)-1:0] icnt;
    logic go;
    always_ff @(posedge clk) begin
        go <= 1'b0;
        if (rst) icnt <= '0;
        else if (in_valid) begin
            for (int s = 0; s < K * BPS; s++) if (icnt == s) stage[s*64 +: 64] <= in_data;
            if (icnt == K * BPS - 1) begin icnt <= '0; go <= 1'b1; end
            else icnt <= icnt + 1'b1;
        end
    end

    // parity network
    logic [M*SW-1:0] par;
    always_comb begin
        for (int i = 0; i < M; i++)
            for (int n = 0; n < NB; n++) begin
                logic [7:0] acc; acc = '0;
                for (int j = 0; j < K; j++) acc ^= gmul(coef(i, j), stage[j*SW + n*8 +: 8]);
                par[i*SW + n*8 +: 8] = acc;
            end
    end

    // output buffer + serializer
    logic [M*SW-1:0] obuf;
    logic [$clog2(M*BPS):0] ocnt;
    always_ff @(posedge clk) begin
        out_valid <= 1'b0; out_first <= 1'b0;
        if (rst) ocnt <= '0;
        else if (go) begin obuf <= par; ocnt <= ($clog2(M*BPS)+1)'(M * BPS); end
        else if (ocnt != 0) begin
            out_valid <= 1'b1;
            out_first <= ocnt == ($clog2(M*BPS)+1)'(M * BPS);
            out_data  <= obuf[63:0];
            obuf      <= obuf >> 64;
            ocnt      <= ocnt - 1'b1;
        end
    end
endmodule
