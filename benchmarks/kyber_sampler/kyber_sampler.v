// kyber_sampler: batch ML-KEM (FIPS 203 / Kyber-1024) public-matrix generator.
//
// For G seeds rho, all 16 entries A^[i][j] (k = 4) of each matrix are sampled in parallel:
// lane L = 16*g + 4*i + j runs SampleNTT(rho_g || j || i) (FIPS 203 Algorithm 7):
//   SHAKE128 absorb of the 34-byte message (one 168-byte block, pad 0x1F .. 0x80), then
//   squeeze blocks; every 3 bytes give d1 = b0 + 256*(b1 mod 16), d2 = (b1 >> 4) + 16*b2,
//   each accepted if < q = 3329, until 256 coefficients are collected.
// Per lane: a Keccak-f[1600] core (one round per clock), a 1344-bit rate buffer, and a
// rejection sampler that consumes one 3-byte group per clock (2 candidates), packs accepted
// coefficients in pairs and writes them to a 128 x 24-bit polynomial RAM.
// All lanes run in lockstep on a 56-clock block period: rounds 0..23 in phases 0..23; at the
// end of each period the permuted state is copied to the rate buffer and sampled during the
// next period while the core produces the next squeeze block.
// Host: seed_we/seed_grp/seed_word/seed_data load rho (32-bit words, little-endian bytes),
// start runs all lanes until each has 256 coefficients (done), rd_lane/rd_addr read a
// coefficient pair {c[2a+1], c[2a]} two clocks later on rd_data.

module keccak_round (
    input  [1599:0] s,
    input  [63:0]   rc,
    output [1599:0] o
);
    function [5:0] rho_off(input integer x, input integer y);
        case (x + 5*y)
            0: rho_off = 0;   1: rho_off = 1;   2: rho_off = 62;  3: rho_off = 28;  4: rho_off = 27;
            5: rho_off = 36;  6: rho_off = 44;  7: rho_off = 6;   8: rho_off = 55;  9: rho_off = 20;
            10: rho_off = 3;  11: rho_off = 10; 12: rho_off = 43; 13: rho_off = 25; 14: rho_off = 39;
            15: rho_off = 41; 16: rho_off = 45; 17: rho_off = 15; 18: rho_off = 21; 19: rho_off = 8;
            20: rho_off = 18; 21: rho_off = 2;  22: rho_off = 61; 23: rho_off = 56; default: rho_off = 14;
        endcase
    endfunction
    wire [319:0]  c;          // column parities C[x]
    wire [319:0]  d;          // D[x] = C[x-1] ^ rot(C[x+1], 1)
    wire [1599:0] th, b;
    genvar x, y;
    generate
        for (x = 0; x < 5; x = x + 1) begin : g_c
            assign c[64*x +: 64] = s[64*x +: 64] ^ s[64*(x+5) +: 64] ^ s[64*(x+10) +: 64] ^
                                   s[64*(x+15) +: 64] ^ s[64*(x+20) +: 64];
        end
        for (x = 0; x < 5; x = x + 1) begin : g_d
            wire [63:0] cp = c[64*((x+1)%5) +: 64];
            assign d[64*x +: 64] = c[64*((x+4)%5) +: 64] ^ {cp[62:0], cp[63]};
        end
        for (y = 0; y < 5; y = y + 1) begin : g_y
            for (x = 0; x < 5; x = x + 1) begin : g_x
                wire [63:0] t = s[64*(x+5*y) +: 64] ^ d[64*x +: 64];
                localparam integer R = rho_off(x, y);
                // pi: B[y][(2x+3y) % 5] = rot(A[x][y], r[x][y])
                if (R == 0) begin : g_r0
                    assign b[64*(y + 5*((2*x+3*y)%5)) +: 64] = t;
                end else begin : g_r
                    assign b[64*(y + 5*((2*x+3*y)%5)) +: 64] = {t[63-R:0], t[63:64-R]};
                end
            end
        end
        for (y = 0; y < 5; y = y + 1) begin : g_chi_y
            for (x = 0; x < 5; x = x + 1) begin : g_chi_x
                wire [63:0] v = b[64*(x+5*y) +: 64] ^ (~b[64*(((x+1)%5)+5*y) +: 64] & b[64*(((x+2)%5)+5*y) +: 64]);
                if (x == 0 && y == 0) begin : g_iota
                    assign o[63:0] = v ^ rc;
                end else begin : g_n
                    assign o[64*(x+5*y) +: 64] = v;
                end
            end
        end
    endgenerate
endmodule

module kyber_lane #(parameter LANE = 0) (
    input             clk,
    input             start,
    input             en,             // sequencer running
    input      [255:0] rho,
    input      [5:0]  phase,
    input      [63:0] rc,
    input      [6:0]  rd_addr,
    output reg [23:0] rd_q,
    output            done
);
    localparam [7:0] J = LANE % 4, I = (LANE / 4) % 4;
    reg  [1599:0] st;
    reg  [1343:0] rbuf;
    reg           rvalid;
    wire [1599:0] rnd;
    keccak_round u_round(.s(st), .rc(rc), .o(rnd));

    // absorbed block: rho || j || i, pad 0x1F at byte 34, 0x80 at byte 167, capacity zero
    wire [1599:0] blk = {256'd0, 8'h80, {132{8'h00}}, 8'h1F, I, J, rho};

    // rejection sampler over 3-byte groups of rbuf (group index = phase)
    reg  [23:0] grp;
    integer k;
    always @* begin
        grp = 24'd0;
        for (k = 0; k < 56; k = k + 1) if (phase == k) grp = rbuf[24*k +: 24];
    end
    wire [11:0] d1 = {grp[11:8], grp[7:0]};
    wire [11:0] d2 = {grp[23:16], grp[15:12]};
    reg  [8:0]  cnt;                  // coefficients accepted so far (0..256)
    reg         hold_v;
    reg  [11:0] hold;
    wire        a1 = rvalid && d1 < 12'd3329 && cnt != 9'd256;
    wire        a2 = rvalid && d2 < 12'd3329 && (cnt + a1) < 9'd256;
    wire [1:0]  nitems = hold_v + a1 + a2;
    // ordered items: hold, d1, d2 (those present)
    wire [11:0] it0 = hold_v ? hold : (a1 ? d1 : d2);
    wire [11:0] it1 = hold_v ? (a1 ? d1 : d2) : d2;
    reg  [23:0] poly [0:127];
    wire        we = nitems >= 2'd2;
    wire [6:0]  wa = cnt[8:1];        // pair index of the first item (cnt counts hold too)
    always @(posedge clk) begin
        if (we) poly[wa] <= {it1, it0};
        rd_q <= poly[rd_addr];
    end
    always @(posedge clk) begin
        if (start) begin
            st <= blk; rvalid <= 1'b0; cnt <= 9'd0; hold_v <= 1'b0;
        end else begin
            if (en && phase < 6'd24) st <= rnd;
            if (en && phase == 6'd55) begin rbuf <= st[1343:0]; rvalid <= 1'b1; end
            cnt <= cnt + a1 + a2;
            if (nitems == 2'd3 || nitems == 2'd1) begin
                hold_v <= 1'b1;
                hold   <= (nitems == 2'd3) ? d2 : (a1 ? d1 : (a2 ? d2 : hold));
            end else hold_v <= 1'b0;
        end
    end
    assign done = (cnt == 9'd256);
endmodule

module kyber_sampler #(
    parameter G  = 55,                // seeds (matrices) in parallel; 16 lanes each
    parameter LW = 10                 // lane index width
) (
    input              clk,
    input              rst,
    input              seed_we,
    input      [5:0]   seed_grp,
    input      [2:0]   seed_word,
    input      [31:0]  seed_data,
    input              start,
    output             busy,
    output             done,
    input      [LW-1:0] rd_lane,
    input      [6:0]   rd_addr,
    output reg [23:0]  rd_data
);
    localparam NL = 16 * G;
    reg [256*G-1:0] rho;
    genvar g, w;
    generate for (g = 0; g < G; g = g + 1) begin : g_seed
        for (w = 0; w < 8; w = w + 1) begin : g_w
            always @(posedge clk)
                if (seed_we && seed_grp == g && seed_word == w) rho[256*g + 32*w +: 32] <= seed_data;
        end
    end endgenerate

    // global block-period sequencer and round constants
    reg [5:0] phase;
    reg       run, st_q;
    reg [63:0] rc;
    always @* case (phase)
        6'd0:  rc = 64'h0000000000000001; 6'd1:  rc = 64'h0000000000008082;
        6'd2:  rc = 64'h800000000000808A; 6'd3:  rc = 64'h8000000080008000;
        6'd4:  rc = 64'h000000000000808B; 6'd5:  rc = 64'h0000000080000001;
        6'd6:  rc = 64'h8000000080008081; 6'd7:  rc = 64'h8000000000008009;
        6'd8:  rc = 64'h000000000000008A; 6'd9:  rc = 64'h0000000000000088;
        6'd10: rc = 64'h0000000080008009; 6'd11: rc = 64'h000000008000000A;
        6'd12: rc = 64'h000000008000808B; 6'd13: rc = 64'h800000000000008B;
        6'd14: rc = 64'h8000000000008089; 6'd15: rc = 64'h8000000000008003;
        6'd16: rc = 64'h8000000000008002; 6'd17: rc = 64'h8000000000000080;
        6'd18: rc = 64'h000000000000800A; 6'd19: rc = 64'h800000008000000A;
        6'd20: rc = 64'h8000000080008081; 6'd21: rc = 64'h8000000000008080;
        6'd22: rc = 64'h0000000080000001; 6'd23: rc = 64'h8000000080008008;
        default: rc = 64'h0;
    endcase

    wire [NL-1:0]    ldone;
    wire [24*NL-1:0] q;
    reg  [LW-1:0]    lane_q;
    generate for (g = 0; g < NL; g = g + 1) begin : g_lane
        kyber_lane #(.LANE(g)) u_lane(.clk(clk), .start(st_q), .en(run), .rho(rho[256*(g/16) +: 256]),
            .phase(phase), .rc(rc), .rd_addr(rd_addr), .rd_q(q[24*g +: 24]), .done(ldone[g]));
    end endgenerate

    wire all_done = &ldone;
    always @(posedge clk) begin
        if (rst) begin
            run <= 1'b0; st_q <= 1'b0; phase <= 6'd0;
        end else begin
            st_q <= start && !run;
            if (st_q) begin run <= 1'b1; phase <= 6'd0; end
            else if (run) begin
                phase <= (phase == 6'd55) ? 6'd0 : phase + 6'd1;
                if (all_done) run <= 1'b0;
            end
        end
    end
    assign busy = run || st_q;
    assign done = !busy && all_done;

    // readout: lane RAMs read in parallel, lane mux one clock later
    integer k;
    always @(posedge clk) begin
        lane_q <= rd_lane;
        rd_data <= 24'd0;
        for (k = 0; k < NL; k = k + 1) if (lane_q == k) rd_data <= q[24*k +: 24];
    end
endmodule
