// Self-checking TB for lz77_compress: every lane compresses two blocks of mixed data
// (text-like, random, long runs, a >32 KB block that wraps the window). The TB decodes the
// token stream of each lane (LZ77 byte-wise copy) and compares with the original bytes.
`define LZ77_SIM_INIT
`timescale 1ns/1ps
module tb_lz77_compress;
    localparam LANES = 8, BLK = 2, MAXB = 40000;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg        in_valid, in_last, out_ready;
    reg  [2:0] in_lane;
    reg  [7:0] in_data;
    wire       in_ready, out_valid;
    wire [2:0] out_lane;
    wire [1:0] out_type;
    wire [7:0] out_lit, out_len;
    wire [15:0] out_dist;

    lz77_compress dut(.clk(clk), .rst(rst), .in_valid(in_valid), .in_lane(in_lane), .in_data(in_data),
        .in_last(in_last), .in_ready(in_ready), .out_valid(out_valid), .out_ready(out_ready),
        .out_lane(out_lane), .out_type(out_type), .out_lit(out_lit), .out_len(out_len), .out_dist(out_dist));

    reg [7:0] src [0:LANES*BLK*MAXB-1];
    reg [7:0] dec [0:LANES*MAXB-1];
    integer   blen [0:LANES*BLK-1];
    integer   ipos [0:LANES-1], iblk [0:LANES-1], opos [0:LANES-1], oblk [0:LANES-1];
    integer   seed, i, j, k, l, b, n, w, errors, ntok, nmatch, tot_in, tot_tok;
    reg [8*8-1:0] words [0:15];

    task gen(input integer idx, input integer len, input integer mode);
        integer p, q, r, c;
        begin
            blen[idx] = len; p = 0;
            while (p < len) begin
                r = (mode == 3) ? ($random(seed) & 3) % 3 : mode;
                if (r == 0) begin                       // words
                    w = $random(seed) & 15;
                    for (q = 0; q < 8 && p < len; q = q + 1) begin
                        c = words[w][8*(7-q) +: 8];
                        if (c != 0) begin src[idx*MAXB + p] = c; p = p + 1; end
                    end
                    if (p < len) begin src[idx*MAXB + p] = 8'h20; p = p + 1; end
                end else if (r == 1) begin              // random bytes
                    src[idx*MAXB + p] = $random(seed); p = p + 1;
                end else begin                          // run
                    c = $random(seed); q = ($random(seed) & 511) + 1;
                    while (q > 0 && p < len) begin src[idx*MAXB + p] = c; p = p + 1; q = q - 1; end
                end
            end
        end
    endtask

    // drive input
    reg [LANES-1:0] in_done;
    integer pick;
    always @(posedge clk) if (!rst) begin
        if (in_valid && in_ready) begin
            l = in_lane;
            ipos[l] = ipos[l] + 1;
            if (ipos[l] == blen[l*BLK + iblk[l]]) begin
                ipos[l] = 0; iblk[l] = iblk[l] + 1;
                if (iblk[l] == BLK) in_done[l] = 1'b1;
            end
        end
        // choose next lane (keep the same lane a while for bursts)
        if (in_done != {LANES{1'b1}}) begin
            pick = in_lane;
            if (($random(seed) & 7) == 0 || in_done[pick]) begin
                pick = $random(seed) & 7;
                while (in_done[pick]) pick = (pick + 1) % LANES;
            end
            in_lane  <= pick;
            in_valid <= ($random(seed) & 7) != 0;
            in_data  <= src[(pick*BLK + iblk[pick])*MAXB + ipos[pick]];
            in_last  <= (ipos[pick] == blen[pick*BLK + iblk[pick]] - 1);
        end else in_valid <= 1'b0;
        out_ready <= ($random(seed) & 3) != 0;
    end

    // decode output
    reg [LANES-1:0] out_done;
    always @(posedge clk) if (!rst && out_valid && out_ready) begin
        l = out_lane; ntok = ntok + 1;
        b = l*BLK + oblk[l];
        if (oblk[l] >= BLK) begin errors = errors + 1; $display("FAIL lane %0d extra token", l); end
        else if (out_type == 0) begin
            dec[l*MAXB + opos[l]] = out_lit; opos[l] = opos[l] + 1;
        end else if (out_type == 1) begin
            nmatch = nmatch + 1;
            if (out_dist == 0 || out_dist > opos[l] || out_len < 4) begin
                errors = errors + 1;
                $display("FAIL lane %0d bad match len %0d dist %0d at %0d", l, out_len, out_dist, opos[l]);
            end else
                for (k = 0; k < out_len; k = k + 1) begin
                    dec[l*MAXB + opos[l]] = dec[l*MAXB + opos[l] - out_dist]; opos[l] = opos[l] + 1;
                end
        end else begin
            if (opos[l] != blen[b]) begin
                errors = errors + 1; $display("FAIL lane %0d blk %0d length %0d != %0d", l, oblk[l], opos[l], blen[b]);
            end
            n = 0;
            for (k = 0; k < blen[b] && k < opos[l]; k = k + 1)
                if (dec[l*MAXB + k] !== src[b*MAXB + k]) n = n + 1;
            if (n) begin errors = errors + 1; $display("FAIL lane %0d blk %0d: %0d bytes differ", l, oblk[l], n); end
            $display("lane %0d blk %0d: %0d bytes, ok=%0d", l, oblk[l], blen[b], n == 0);
            opos[l] = 0; oblk[l] = oblk[l] + 1;
            if (oblk[l] == BLK) out_done[l] = 1'b1;
        end
    end

    initial begin
        seed = 12345; errors = 0; ntok = 0; nmatch = 0;
        words[0] = "the"; words[1] = "of"; words[2] = "and"; words[3] = "circuit";
        words[4] = "field"; words[5] = "logic"; words[6] = "routing"; words[7] = "a";
        words[8] = "placement"; words[9] = "to"; words[10] = "is"; words[11] = "netlist";
        words[12] = "in"; words[13] = "block"; words[14] = "timing"; words[15] = "LUT";
        gen(0, 40000, 3); gen(1, 1, 0);
        gen(2, 3000, 0);  gen(3, 2, 1);
        gen(4, 2500, 1);  gen(5, 4000, 3);
        gen(6, 6000, 2);  gen(7, 3, 2);
        gen(8, 5000, 3);  gen(9, 17, 0);
        gen(10, 4096, 0); gen(11, 33, 2);
        gen(12, 3500, 3); gen(13, 5, 1);
        gen(14, 4, 0);    gen(15, 2999, 3);
        tot_in = 0;
        for (i = 0; i < LANES*BLK; i = i + 1) tot_in = tot_in + blen[i];
        for (i = 0; i < LANES; i = i + 1) begin ipos[i] = 0; iblk[i] = 0; opos[i] = 0; oblk[i] = 0; end
        in_done = 0; out_done = 0; in_valid = 0; in_lane = 0; in_data = 0; in_last = 0; out_ready = 1;
        repeat (4) @(posedge clk);
        rst = 0;
        fork
            begin wait (out_done == {LANES{1'b1}}); end
            begin repeat (3000000) @(posedge clk); $display("FAIL timeout"); errors = errors + 1; end
        join_any
        repeat (20) @(posedge clk);
        $display("%0d input bytes -> %0d tokens (%0d matches), errors %0d", tot_in, ntok, nmatch, errors);
        if (errors == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end
endmodule
