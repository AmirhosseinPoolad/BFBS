// Self-checking TB for motion_est: for NB blocks (flat window -> all ties, random window and
// block, block copied from the window at a random offset with noise, gradient window), load the
// block and window through the host ports, start, and compare best_mvx/best_mvy/best_sad with an
// exhaustive SAD search in the TB (raster-order tie break: smallest dy, then smallest dx).
`timescale 1ns/1ps
module tb_motion_est;
    localparam int BS = 16, R = 16, PX = 8, WS = BS + 2 * R, NC = 2 * R + 1, NB = 8;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg                      cur_wr_en, ref_wr_en, start;
    reg  [$clog2(BS*BS/PX)-1:0] cur_wr_addr;
    reg  [$clog2(WS)-1:0]    ref_wr_row;
    reg  [$clog2(WS/PX)-1:0] ref_wr_word;
    reg  [8*PX-1:0]          cur_wr_data, ref_wr_data;
    wire                     busy, done;
    wire signed [7:0]        best_mvx, best_mvy;
    wire [15:0]              best_sad;

    motion_est #(.BS(BS), .R(R), .PX(PX)) dut(.clk(clk), .rst(rst), .cur_wr_en(cur_wr_en),
        .cur_wr_addr(cur_wr_addr), .cur_wr_data(cur_wr_data), .ref_wr_en(ref_wr_en),
        .ref_wr_row(ref_wr_row), .ref_wr_word(ref_wr_word), .ref_wr_data(ref_wr_data),
        .start(start), .busy(busy), .done(done), .best_mvx(best_mvx), .best_mvy(best_mvy),
        .best_sad(best_sad));

    reg [7:0] cb [0:BS-1][0:BS-1];
    reg [7:0] wn [0:WS-1][0:WS-1];
    integer seed, b, r, c, k, dx, dy, ox, oy, sad, bsad, bx, by, errors, t, v;

    initial begin
        seed = 5; errors = 0;
        cur_wr_en = 0; ref_wr_en = 0; start = 0; cur_wr_addr = 0; ref_wr_row = 0; ref_wr_word = 0;
        cur_wr_data = 0; ref_wr_data = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (b = 0; b < NB; b = b + 1) begin
            ox = {$random(seed)} % NC; oy = {$random(seed)} % NC;
            for (r = 0; r < WS; r = r + 1)
                for (c = 0; c < WS; c = c + 1)
                    wn[r][c] = (b == 0) ? 8'd77 : (b == 3) ? 8'(r * 5 + c * 3) : $random(seed);
            for (r = 0; r < BS; r = r + 1)
                for (c = 0; c < BS; c = c + 1) begin
                    if (b == 0 || b == 1) cb[r][c] = (b == 0) ? 8'd77 : $random(seed);
                    else begin
                        v = wn[oy + r][ox + c] + ($random(seed) % 4);
                        cb[r][c] = v < 0 ? 0 : v > 255 ? 255 : v;
                    end
                end
            // reference
            bsad = 1 << 30; bx = 0; by = 0;
            for (dy = 0; dy < NC; dy = dy + 1)
                for (dx = 0; dx < NC; dx = dx + 1) begin
                    sad = 0;
                    for (r = 0; r < BS; r = r + 1)
                        for (c = 0; c < BS; c = c + 1) begin
                            v = cb[r][c] - wn[dy + r][dx + c];
                            sad = sad + (v < 0 ? -v : v);
                        end
                    if (sad < bsad) begin bsad = sad; bx = dx; by = dy; end
                end
            // load
            for (k = 0; k < BS * BS / PX; k = k + 1) begin
                cur_wr_en = 1; cur_wr_addr = k;
                for (c = 0; c < PX; c = c + 1) cur_wr_data[8*c +: 8] = cb[(k*PX + c) / BS][(k*PX + c) % BS];
                @(negedge clk);
            end
            cur_wr_en = 0;
            for (r = 0; r < WS; r = r + 1)
                for (k = 0; k < WS / PX; k = k + 1) begin
                    ref_wr_en = 1; ref_wr_row = r; ref_wr_word = k;
                    for (c = 0; c < PX; c = c + 1) ref_wr_data[8*c +: 8] = wn[r][k*PX + c];
                    @(negedge clk);
                end
            ref_wr_en = 0;
            start = 1; @(negedge clk); start = 0;
            t = 0;
            while (!done && t < 1000) begin @(negedge clk); t = t + 1; end
            if (!done) begin errors = errors + 1; $display("FAIL block %0d: no done", b); end
            else if (best_mvx !== bx - R || best_mvy !== by - R || best_sad !== bsad) begin
                errors = errors + 1;
                $display("FAIL block %0d: got mv (%0d,%0d) sad %0d, exp (%0d,%0d) sad %0d", b,
                    best_mvx, best_mvy, best_sad, bx - R, by - R, bsad);
            end else $display("block %0d: mv (%0d,%0d) sad %0d, %0d cycles", b, best_mvx, best_mvy, best_sad, t);
            @(negedge clk);
        end
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
