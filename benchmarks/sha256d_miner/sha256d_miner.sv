// Bitcoin proof-of-work scanner: NCORES fully unrolled double-SHA256 pipelines (FIPS 180-4),
// each hashing one block-header nonce per clock.
// The host supplies the SHA-256 midstate of header bytes 0..63 and the three remaining header
// words (merkle-root tail, time, bits). Per nonce n the core computes
//   H1 = compress(midstate, {tail0, tail1, tail2, bswap(n), 0x80000000, 0 x10, 640})
//   H  = compress(IV, {H1, 0x80000000, 0 x6, 256})
// with 64 registered rounds per compression (message schedule computed on the fly in a
// 16-word window), 129-cycle latency. Share test: (H7 & mask) == 0 and bswap(H6) <= target.
// Core c scans nonces base + c + NCORES*k for ncycles cycles; found[c] pulses with found_nonce.
// Config (cfg_we): 0..7 midstate, 8..10 tail words, 11 mask, 12 target, 13 nonce base, 14 ncycles.
module sha256d_miner #(
    parameter int NCORES = 4
) (
    input  logic                 clk,
    input  logic                 rst,
    input  logic                 cfg_we,
    input  logic [3:0]           cfg_addr,
    input  logic [31:0]          cfg_data,
    input  logic                 start,
    output logic                 busy,
    output logic [NCORES-1:0]    found,
    output logic [NCORES*32-1:0] found_nonce
);
    localparam int LAT = 129;
    // round constants and initial hash value (case tables: constant-folded per pipeline stage)
    function automatic logic [31:0] kc(input int i);
        case (i)
            0: kc = 32'h428a2f98;
            1: kc = 32'h71374491;
            2: kc = 32'hb5c0fbcf;
            3: kc = 32'he9b5dba5;
            4: kc = 32'h3956c25b;
            5: kc = 32'h59f111f1;
            6: kc = 32'h923f82a4;
            7: kc = 32'hab1c5ed5;
            8: kc = 32'hd807aa98;
            9: kc = 32'h12835b01;
            10: kc = 32'h243185be;
            11: kc = 32'h550c7dc3;
            12: kc = 32'h72be5d74;
            13: kc = 32'h80deb1fe;
            14: kc = 32'h9bdc06a7;
            15: kc = 32'hc19bf174;
            16: kc = 32'he49b69c1;
            17: kc = 32'hefbe4786;
            18: kc = 32'h0fc19dc6;
            19: kc = 32'h240ca1cc;
            20: kc = 32'h2de92c6f;
            21: kc = 32'h4a7484aa;
            22: kc = 32'h5cb0a9dc;
            23: kc = 32'h76f988da;
            24: kc = 32'h983e5152;
            25: kc = 32'ha831c66d;
            26: kc = 32'hb00327c8;
            27: kc = 32'hbf597fc7;
            28: kc = 32'hc6e00bf3;
            29: kc = 32'hd5a79147;
            30: kc = 32'h06ca6351;
            31: kc = 32'h14292967;
            32: kc = 32'h27b70a85;
            33: kc = 32'h2e1b2138;
            34: kc = 32'h4d2c6dfc;
            35: kc = 32'h53380d13;
            36: kc = 32'h650a7354;
            37: kc = 32'h766a0abb;
            38: kc = 32'h81c2c92e;
            39: kc = 32'h92722c85;
            40: kc = 32'ha2bfe8a1;
            41: kc = 32'ha81a664b;
            42: kc = 32'hc24b8b70;
            43: kc = 32'hc76c51a3;
            44: kc = 32'hd192e819;
            45: kc = 32'hd6990624;
            46: kc = 32'hf40e3585;
            47: kc = 32'h106aa070;
            48: kc = 32'h19a4c116;
            49: kc = 32'h1e376c08;
            50: kc = 32'h2748774c;
            51: kc = 32'h34b0bcb5;
            52: kc = 32'h391c0cb3;
            53: kc = 32'h4ed8aa4a;
            54: kc = 32'h5b9cca4f;
            55: kc = 32'h682e6ff3;
            56: kc = 32'h748f82ee;
            57: kc = 32'h78a5636f;
            58: kc = 32'h84c87814;
            59: kc = 32'h8cc70208;
            60: kc = 32'h90befffa;
            61: kc = 32'ha4506ceb;
            62: kc = 32'hbef9a3f7;
            63: kc = 32'hc67178f2;
            default: kc = 32'h0;
        endcase
    endfunction
    function automatic logic [31:0] iv(input int i);
        case (i)
            0: iv = 32'h6a09e667;
            1: iv = 32'hbb67ae85;
            2: iv = 32'h3c6ef372;
            3: iv = 32'ha54ff53a;
            4: iv = 32'h510e527f;
            5: iv = 32'h9b05688c;
            6: iv = 32'h1f83d9ab;
            7: iv = 32'h5be0cd19;
            default: iv = 32'h0;
        endcase
    endfunction

    function automatic logic [31:0] ror(input logic [31:0] x, input int n);
        return (x >> n) | (x << (32 - n));
    endfunction
    function automatic logic [31:0] bswap(input logic [31:0] x);
        return {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // one SHA-256 round on state {a..h} (word 0 = a) with message window w (word 0 = W[t])
    typedef logic [0:7][31:0]  st_t;
    typedef logic [0:15][31:0] win_t;
    function automatic st_t rnd(input st_t s, input logic [31:0] wt, input logic [31:0] kt);
        logic [31:0] t1, t2;
        t1 = s[7] + (ror(s[4], 6) ^ ror(s[4], 11) ^ ror(s[4], 25)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + kt + wt;
        t2 = (ror(s[0], 2) ^ ror(s[0], 13) ^ ror(s[0], 22)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
        return {t1 + t2, s[0], s[1], s[2], s[3] + t1, s[4], s[5], s[6]};
    endfunction
    function automatic win_t sched(input win_t w);
        logic [31:0] s0, s1;
        s0 = ror(w[1], 7) ^ ror(w[1], 18) ^ (w[1] >> 3);
        s1 = ror(w[14], 17) ^ ror(w[14], 19) ^ (w[14] >> 10);
        return {w[1:15], w[0] + s0 + w[9] + s1};
    endfunction

    // ---------------- configuration / control ----------------
    st_t         mid;
    logic [31:0] tail0, tail1, tail2, mask, target, base, ncyc;
    logic [31:0] icnt;          // injections remaining
    logic [7:0]  drain;
    logic        inj;
    always_ff @(posedge clk) begin
        if (rst) begin busy <= 1'b0; inj <= 1'b0; icnt <= '0; drain <= '0; end
        else begin
            if (cfg_we && !busy) case (cfg_addr)
                4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd5, 4'd6, 4'd7: mid[cfg_addr[2:0]] <= cfg_data;
                4'd8:  tail0  <= cfg_data;
                4'd9:  tail1  <= cfg_data;
                4'd10: tail2  <= cfg_data;
                4'd11: mask   <= cfg_data;
                4'd12: target <= cfg_data;
                4'd13: base   <= cfg_data;
                4'd14: ncyc   <= cfg_data;
                default: ;
            endcase
            if (start && !busy) begin
                busy <= 1'b1; inj <= ncyc != 0; icnt <= ncyc; drain <= 8'(LAT + 1);
            end else if (busy) begin
                if (inj) begin
                    icnt <= icnt - 1'b1;
                    if (icnt == 32'd1) inj <= 1'b0;
                end else begin
                    drain <= drain - 1'b1;
                    if (drain == 8'd1) busy <= 1'b0;
                end
            end
        end
    end

    // ---------------- cores ----------------
    for (genvar c = 0; c < NCORES; c++) begin : core
        logic [31:0]    nonce;                 // free-running while busy
        logic [LAT-1:0] vchain;
        logic [0:64][0:7][31:0]  s1, s2;      // packed: pipeline registers, not memories
        logic [0:64][0:15][31:0] w1, w2;

        always_ff @(posedge clk) begin
            if (start && !busy) nonce <= base + 32'(c);
            else if (busy) nonce <= nonce + 32'(NCORES);
            vchain <= rst ? '0 : {vchain[LAT-2:0], busy && inj};
        end

        // first compression: injection stage + 64 rounds
        always_ff @(posedge clk) begin
            s1[0] <= mid;
            w1[0] <= {tail0, tail1, tail2, bswap(nonce), 32'h8000_0000, 320'h0, 32'd640};
        end
        for (genvar r = 0; r < 64; r++) begin : h1
            always_ff @(posedge clk) begin
                s1[r+1] <= rnd(s1[r], w1[r][0], kc(r));
                w1[r+1] <= sched(w1[r]);
            end
        end
        // second compression over the 32-byte digest
        always_comb begin
            for (int i = 0; i < 8; i++) w2[0][i] = mid[i] + s1[64][i];
            w2[0][8:15] = {32'h8000_0000, 192'h0, 32'd256};
            for (int i = 0; i < 8; i++) s2[0][i] = iv(i);
        end
        for (genvar r = 0; r < 64; r++) begin : h2
            always_ff @(posedge clk) begin
                s2[r+1] <= rnd(s2[r], w2[r][0], kc(r));
                w2[r+1] <= sched(w2[r]);
            end
        end
        // share test
        wire [31:0] h7 = iv(7) + s2[64][7];
        wire [31:0] h6 = iv(6) + s2[64][6];
        always_ff @(posedge clk) begin
            found[c] <= !rst && vchain[LAT-1] && ((h7 & mask) == 0) && (bswap(h6) <= target);
            found_nonce[c*32 +: 32] <= nonce - 32'(LAT * NCORES);
        end
    end
endmodule
