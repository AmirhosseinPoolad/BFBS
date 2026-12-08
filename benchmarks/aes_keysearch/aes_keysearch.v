// aes_keysearch: AES-128 reduced-keyspace key search engine (cryptanalysis), e.g. recovering a
// key whose low KB bits are unknown from one known plaintext/ciphertext pair.
//
// NC cores, each a fully unrolled and pipelined AES-128 encryptor (11 stages, one key per
// clock) with logic (LUT) S-boxes and on-the-fly pipelined key expansion, so every clock
// every core tries a new key: core c tries base + c, base + c + NC, base + c + 2 NC, ...
// (low KB bits of the key enumerated). Each core compares its ciphertext with the target and
// records the first matching key. Host: cfg_we/cfg_sel/cfg_data load base key (sel 0..3),
// plaintext (4..7), target (8..11) as big-endian 32-bit words and the number of keys per core
// (12); start; done/found; rd_core/rd_word -> rd_data (hit key words 0..3, word 4 =
// {hit, ...}) one clock later.

module aes_core #(parameter KB = 40) (
    input              clk,
    input              clr,           // clear the hit record
    input              en,            // a new key enters this clock
    input      [127:0] key,
    input      [127:0] pt,
    input      [127:0] target,
    output reg         hit,
    output reg [127:0] hkey
);
`include "aes_sbox.vh"
    function [7:0] xt(input [7:0] b);
        xt = {b[6:0], 1'b0} ^ (b[7] ? 8'h1b : 8'h00);
    endfunction
    function [31:0] mixcol(input [31:0] c);
        reg [7:0] a0, a1, a2, a3;
        begin
            {a0, a1, a2, a3} = c;
            mixcol = {xt(a0) ^ xt(a1) ^ a1 ^ a2 ^ a3, a0 ^ xt(a1) ^ xt(a2) ^ a2 ^ a3,
                      a0 ^ a1 ^ xt(a2) ^ xt(a3) ^ a3, xt(a0) ^ a0 ^ a1 ^ a2 ^ xt(a3)};
        end
    endfunction
    // byte i of the block at [127-8i -: 8]; state column c = bytes 4c..4c+3
    function [127:0] round(input [127:0] s, input last);
        reg [127:0] t;
        integer r, c;
        begin
            for (c = 0; c < 4; c = c + 1)
                for (r = 0; r < 4; r = r + 1)
                    t[127 - 8*(4*c + r) -: 8] = sbox(s[127 - 8*(4*((c + r) % 4) + r) -: 8]);
            if (!last)
                for (c = 0; c < 4; c = c + 1) t[127 - 32*c -: 32] = mixcol(t[127 - 32*c -: 32]);
            round = t;
        end
    endfunction
    function [127:0] nextkey(input [127:0] k, input [7:0] rcon);
        reg [31:0] w0, w1, w2, w3, g;
        begin
            {w0, w1, w2, w3} = k;
            g  = {sbox(w3[23:16]) ^ rcon, sbox(w3[15:8]), sbox(w3[7:0]), sbox(w3[31:24])};
            w0 = w0 ^ g; w1 = w1 ^ w0; w2 = w2 ^ w1; w3 = w3 ^ w2;
            nextkey = {w0, w1, w2, w3};
        end
    endfunction
    function [7:0] rc(input integer r);
        case (r)
            1: rc = 8'h01; 2: rc = 8'h02; 3: rc = 8'h04; 4: rc = 8'h08; 5: rc = 8'h10;
            6: rc = 8'h20; 7: rc = 8'h40; 8: rc = 8'h80; 9: rc = 8'h1b; default: rc = 8'h36;
        endcase
    endfunction

    // stage r (0..10): state after round r, round key r, the trial key, valid
    reg [128*11-1:0] st, rk, tk;
    reg [10:0]       v;
    always @(posedge clk) begin
        st[127:0] <= pt ^ key; rk[127:0] <= key; tk[127:0] <= key; v[0] <= en;
    end
    genvar r;
    generate for (r = 1; r <= 10; r = r + 1) begin : g_r
        wire [127:0] k = nextkey(rk[128*(r-1) +: 128], rc(r));
        always @(posedge clk) begin
            st[128*r +: 128] <= round(st[128*(r-1) +: 128], r == 10) ^ k;
            rk[128*r +: 128] <= k;
            tk[128*r +: 128] <= tk[128*(r-1) +: 128];
            v[r] <= v[r-1];
        end
    end endgenerate
    // compare (registered) and record the first hit
    reg        m;
    reg [127:0] mk;
    always @(posedge clk) begin
        m  <= v[10] && st[128*10 +: 128] == target;
        mk <= tk[128*10 +: 128];
        if (clr) hit <= 1'b0;
        else if (m && !hit) begin hit <= 1'b1; hkey <= mk; end
    end
endmodule

module aes_keysearch #(
    parameter NC = 40,
    parameter CW = 6,
    parameter KB = 40                 // enumerated low key bits
) (
    input              clk,
    input              rst,
    input              cfg_we,
    input      [3:0]   cfg_sel,
    input      [31:0]  cfg_data,
    input              start,
    output             busy,
    output             found,
    input      [CW-1:0] rd_core,
    input      [2:0]   rd_word,
    output reg [31:0]  rd_data
);
    reg [127:0] base, pt, target;
    reg [KB-1:0] nkeys;
    always @(posedge clk) if (cfg_we) case (cfg_sel)
        4'd0: base[127:96] <= cfg_data; 4'd1: base[95:64] <= cfg_data; 4'd2: base[63:32] <= cfg_data; 4'd3: base[31:0] <= cfg_data;
        4'd4: pt[127:96] <= cfg_data;   4'd5: pt[95:64] <= cfg_data;   4'd6: pt[63:32] <= cfg_data;   4'd7: pt[31:0] <= cfg_data;
        4'd8: target[127:96] <= cfg_data; 4'd9: target[95:64] <= cfg_data; 4'd10: target[63:32] <= cfg_data; 4'd11: target[31:0] <= cfg_data;
        default: nkeys <= cfg_data;
    endcase

    reg          run, clr;
    reg [KB-1:0] cnt;                 // keys issued per core
    reg [4:0]    drain;
    always @(posedge clk) begin
        if (rst) begin run <= 1'b0; clr <= 1'b0; end
        else begin
            clr <= start && !busy;
            if (clr) begin run <= 1'b1; cnt <= 0; drain <= 5'd14; end
            else if (run) begin
                if (cnt != nkeys) cnt <= cnt + 1'b1;
                else if (drain != 0) drain <= drain - 1'b1;
                else run <= 1'b0;
            end
        end
    end
    assign busy = run || clr;
    wire issue = run && cnt != nkeys;

    wire [NC-1:0]     hit;
    wire [128*NC-1:0] hk;
    genvar c;
    generate for (c = 0; c < NC; c = c + 1) begin : g_c
        // low KB bits of the trial key: base + c + NC * cnt
        wire [KB-1:0] lo = base[KB-1:0] + c + cnt * NC;
        reg  [127:0]  key;
        reg           en;
        always @(posedge clk) begin key <= {base[127:KB], lo}; en <= issue; end
        aes_core #(.KB(KB)) u_core(.clk(clk), .clr(clr || rst), .en(en), .key(key), .pt(pt), .target(target), .hit(hit[c]), .hkey(hk[128*c +: 128]));
    end endgenerate
    assign found = |hit;

    reg [127:0] ks;
    reg         hs;
    reg [2:0]   wq;
    integer k;
    always @(posedge clk) begin
        hs <= 1'b0; ks <= 128'd0; wq <= rd_word;
        for (k = 0; k < NC; k = k + 1) if (rd_core == k) begin hs <= hit[k]; ks <= hk[128*k +: 128]; end
    end
    always @* case (wq)
        3'd0: rd_data = ks[127:96]; 3'd1: rd_data = ks[95:64]; 3'd2: rd_data = ks[63:32]; 3'd3: rd_data = ks[31:0];
        default: rd_data = {31'd0, hs};
    endcase
endmodule
