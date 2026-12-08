// bitsplit_dpi: multi-port deep-packet-inspection string matcher using bit-split
// Aho-Corasick state machines (Tan & Sherwood, ISCA 2005).
//
// The rule set is partitioned into NT tiles of 16 patterns. For each tile and each input bit
// position b (0..7) a binary Aho-Corasick automaton is built over the bit-b projections of
// the 16 patterns. Its table (256 states x {next0[7:0], next1[7:0], pmv[15:0]}) sits in a
// small RAM; pmv (partial match vector) marks the patterns whose bit-b projection is a suffix
// of the input's bit-b projection. ANDing the 8 pmvs of a tile gives the exact set of tile
// patterns that end at the current byte. Every port (NP network ports, one byte per clock
// each) has its own copy of all tile machines; the tables are written once for all ports.
// Per port and tile: number of byte positions with a match and a sticky pattern-hit bitmap.
// Matches do not cross packets (sof restarts every machine at its root).
// Host: tbl_we/tbl_tile/tbl_bit/tbl_state/tbl_data write table entries; root_we writes the
// root's {next0, next1} of machine (tile, bit) (tbl_data[15:0]); clr clears the statistics;
// rd_port/rd_tile -> rd_data = {count[15:0], bitmap[15:0]} three clocks later.

module bs_tile #(parameter NP = 10) (
    input               clk,
    input               clr,
    input               we,             // table write for this tile
    input      [2:0]    wbit,
    input      [7:0]    wstate,
    input      [31:0]   wdata,
    input               root_we,
    input      [NP-1:0] in_v,
    input      [NP-1:0] in_sof,
    input      [8*NP-1:0] in_b,
    output     [32*NP-1:0] stat         // per port {count, bitmap}
);
    // root transitions per bit machine (shared by all ports)
    reg [127:0] rootf;
    genvar b, p;
    generate for (b = 0; b < 8; b = b + 1) begin : g_root
        always @(posedge clk) if (root_we && wbit == b) rootf[16*b +: 16] <= wdata[15:0];
    end endgenerate

    generate for (p = 0; p < NP; p = p + 1) begin : g_port
        wire [127:0] pmvs;
        for (b = 0; b < 8; b = b + 1) begin : g_bm
            reg  [31:0] tbl [0:255];
            reg  [31:0] q;               // table entry of the current state
            wire        bit_in = in_b[8*p + b];
            wire [15:0] nx = in_sof[p] ? rootf[16*b +: 16] : q[31:16];
            wire [7:0]  na = bit_in ? nx[7:0] : nx[15:8];
            always @(posedge clk) begin
                if (we && wbit == b) tbl[wstate] <= wdata;
                if (in_v[p]) q <= tbl[na];
            end
            assign pmvs[16*b +: 16] = q[15:0];
        end
        wire [15:0] m = pmvs[15:0] & pmvs[31:16] & pmvs[47:32] & pmvs[63:48] &
                        pmvs[79:64] & pmvs[95:80] & pmvs[111:96] & pmvs[127:112];
        reg        v_q;
        reg [15:0] cnt, bm;
        always @(posedge clk) begin
            v_q <= in_v[p];
            if (clr) begin cnt <= 16'd0; bm <= 16'd0; end
            else if (v_q) begin
                if (m != 16'd0) cnt <= cnt + 1'b1;
                bm <= bm | m;
            end
        end
        assign stat[32*p +: 32] = {cnt, bm};
    end endgenerate
endmodule

module bitsplit_dpi #(
    parameter NT = 1600,              // tiles (16 patterns each)
    parameter TW = 11,
    parameter NP = 10,                // network ports
    parameter PW = 4
) (
    input               clk,
    input               tbl_we,
    input               root_we,
    input      [TW-1:0] tbl_tile,
    input      [2:0]    tbl_bit,
    input      [7:0]    tbl_state,
    input      [31:0]   tbl_data,
    input               clr,
    input      [NP-1:0] in_v,
    input      [NP-1:0] in_sof,
    input      [8*NP-1:0] in_b,
    input      [PW-1:0] rd_port,
    input      [TW-1:0] rd_tile,
    output reg [31:0]   rd_data
);
    // registered host and stream inputs
    reg            we_q, rwe_q, clr_q;
    reg [TW-1:0]   t_q;
    reg [2:0]      b_q;
    reg [7:0]      s_q;
    reg [31:0]     d_q;
    reg [NP-1:0]   v_q, sof_q;
    reg [8*NP-1:0] b_in;
    always @(posedge clk) begin
        we_q <= tbl_we; rwe_q <= root_we; clr_q <= clr; t_q <= tbl_tile; b_q <= tbl_bit;
        s_q <= tbl_state; d_q <= tbl_data; v_q <= in_v; sof_q <= in_sof; b_in <= in_b;
    end

    wire [32*NP*NT-1:0] stat;
    genvar t;
    generate for (t = 0; t < NT; t = t + 1) begin : g_tile
        bs_tile #(.NP(NP)) u_tile(.clk(clk), .clr(clr_q), .we(we_q && t_q == t), .wbit(b_q),
            .wstate(s_q), .wdata(d_q), .root_we(rwe_q && t_q == t), .in_v(v_q), .in_sof(sof_q),
            .in_b(b_in), .stat(stat[32*NP*t +: 32*NP]));
    end endgenerate

    // readout: tile select, then port select
    reg [32*NP-1:0] ts;
    reg [PW-1:0]    p_q;
    integer k;
    always @(posedge clk) begin
        ts <= {32*NP{1'b0}};
        for (k = 0; k < NT; k = k + 1) if (rd_tile == k) ts <= stat[32*NP*k +: 32*NP];
        p_q <= rd_port;
        rd_data <= 32'd0;
        for (k = 0; k < NP; k = k + 1) if (p_q == k) rd_data <= ts[32*k +: 32];
    end
endmodule
