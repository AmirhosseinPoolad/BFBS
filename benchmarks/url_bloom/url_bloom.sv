// Bloom-filter URL blocklist. LANES independent byte streams (one URL byte per lane and clock) are
// hashed on the fly with two 32-bit FNV-1a hashes; the K probe positions follow from double hashing
// (Kirsch & Mitzenmacher, g_i = h1 + i*h2). Every lane owns a private copy of the K partitioned bit
// arrays, so lookups never contend; inserts go through lane 0's hash unit and update all copies.
module url_bloom #(
    parameter LANES = 16, parameter K = 8, parameter AW = 14, parameter DW = 64, parameter IDW = 8
) (
    input  logic               clk,
    input  logic               rst,
    input  logic               clear,           // wipe the filter (2^AW clocks)
    output logic               ready,           // low while clearing or inserting
    input  logic [LANES-1:0]   in_valid,
    input  logic [LANES-1:0]   in_last,         // last byte of the URL
    input  logic [8*LANES-1:0] in_byte,
    input  logic               insert,          // with lane 0's last byte: add instead of look up
    output logic [LANES-1:0]   out_valid,
    output logic [LANES-1:0]   out_hit,         // URL is possibly on the list
    output logic [31:0]        n_inserted
);
    localparam int BW = $clog2(DW);
    localparam int PW = AW + BW;                // probe bits: {word, bit}
    localparam logic [31:0] PRIME = 32'h01000193, SEED1 = 32'h811C9DC5, SEED2 = 32'h5BD1E995;

    // ---- filter write port shared by all copies
    logic            clr;
    logic [AW-1:0]   ca;
    logic            ins1, ins2, ins3;          // insert pipeline: read, modify, write
    logic [K*PW-1:0] ipos;
    logic [K*DW-1:0] iword;                     // words read by lane 0
    logic            w_we;
    logic [K*AW-1:0] w_addr;
    logic [K*DW-1:0] w_data;
    logic            ins_start;
    always_ff @(posedge clk) begin
        if (rst) begin clr <= 1'b0; ca <= '0; n_inserted <= '0; end
        else if (clear && ready) begin clr <= 1'b1; ca <= '0; n_inserted <= '0; end
        else begin
            if (clr) begin ca <= ca + 1'b1; if (&ca) clr <= 1'b0; end
            if (ins3) n_inserted <= n_inserted + 1'b1;
        end
    end

    logic pend;                                 // an insert has been accepted but not yet written
    assign ready = ~clr & ~pend;
    always_ff @(posedge clk)
        if (rst) pend <= 1'b0;
        else if (ready && in_valid[0] && in_last[0] && insert) pend <= 1'b1;
        else if (ins3) pend <= 1'b0;

    for (genvar k = 0; k < K; k++) begin : wr
        wire [DW-1:0] onehot = {{(DW-1){1'b0}}, 1'b1} << ipos[k*PW +: BW];
        always_ff @(posedge clk) begin
            w_addr[k*AW +: AW] <= clr ? ca : ipos[k*PW+BW +: AW];
            w_data[k*DW +: DW] <= clr ? '0 : iword[k*DW +: DW] | onehot;
        end
    end
    always_ff @(posedge clk) begin
        w_we <= (clr | ins2) & ~rst;
        ins2 <= ins1 & ~rst;                    // word available at lane 0's RAM output
        ins3 <= ins2 & ~rst;
        ins1 <= ins_start & ~rst;
    end

    for (genvar l = 0; l < LANES; l++) begin : lane
        logic [31:0] h1, h2;
        logic        fresh;                     // next byte starts a URL
        logic        fin, fin_ins;
        wire  [7:0]  b = in_byte[8*l +: 8];
        wire  [31:0] s1 = (fresh ? SEED1 : h1) ^ {24'd0, b};
        wire  [31:0] s2 = (fresh ? SEED2 : h2) ^ {24'd0, b};
        wire         take = in_valid[l] & ready;
        always_ff @(posedge clk) begin
            if (take) begin h1 <= s1 * PRIME; h2 <= s2 * PRIME; end
            if (rst) fresh <= 1'b1; else if (take) fresh <= in_last[l];
            fin <= take & in_last[l] & ~rst;
            fin_ins <= insert & (l == 0);
        end
        // probe positions, pipelined: g_i = h1 + i * h2 formed from shifted copies of h2
        logic [31:0] a, d;
        logic        q0, q1, q2, q3, q4;
        logic [K*PW-1:0] pos;
        logic [K-1:0]    bitv;
        always_ff @(posedge clk) begin
            a <= h1 ^ (h1 >> 15); d <= (h2 ^ (h2 >> 15)) | 32'd1;
            q0 <= fin & ~fin_ins & ~rst; q1 <= q0 & ~rst; q2 <= q1 & ~rst; q3 <= q2 & ~rst;
            q4 <= q3 & ~rst;
        end
        for (genvar k = 0; k < K; k++) begin : probe
            logic [31:0] m, g;
            // k * d as at most one addition of shifted terms (k < 8)
            wire [31:0] t = (k[0] ? d : 32'd0);
            wire [31:0] u = (k == 7) ? (d << 3) - d
                          : (k[2:1] == 0) ? t : t + (k[2:1] == 1 ? d << 1 : k[2:1] == 2 ? d << 2 : (d << 2) + (d << 1));
            logic [31:0] a1;
            always_ff @(posedge clk) begin m <= u; a1 <= a; end
            assign g = a1 + m;
            always_ff @(posedge clk) pos[k*PW +: PW] <= g[31 -: PW];
            logic [DW-1:0] mem [0:(1<<AW)-1];
            logic [DW-1:0] rd;
            logic [BW-1:0] bs;
            always_ff @(posedge clk) begin
                if (w_we) mem[w_addr[k*AW +: AW]] <= w_data[k*DW +: DW];
                rd <= mem[pos[k*PW+BW +: AW]];
                bs <= pos[k*PW +: BW];
                bitv[k] <= rd[bs];
            end
            if (l == 0) begin : tap
                assign iword[k*DW +: DW] = rd;
                always_ff @(posedge clk) ipos[k*PW +: PW] <= pos[k*PW +: PW];
            end
        end
        if (l == 0) begin : insctl
            logic i0, i1;
            always_ff @(posedge clk) begin i0 <= fin & fin_ins & ~rst; i1 <= i0 & ~rst; end
            assign ins_start = i1;
        end
        always_ff @(posedge clk) begin
            out_valid[l] <= q4 & ~rst;
            out_hit[l]   <= &bitv;
        end
    end
endmodule
