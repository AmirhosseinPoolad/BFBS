// Census-transform stereo matcher (dense disparity, as in embedded stereo cameras).
// Rectified left/right 8-bit raster streams, one pixel pair per clock, line width W.
// - 5x5 census transform on both images (24-bit signature: neighbour < centre), line buffers
//   as free-running register chains.
// - Right census signatures of the last D pixels kept in a shift register (disparity history).
// - Matching cost for disparity d = Hamming distance between the left signature at x and the
//   right signature at x - d; winner-take-all = first disparity with the minimum cost (linear
//   scan). Output: disparity and its cost for each pixel whose window and disparity range lie in
//   the image (x >= 4 + D - 1, y >= 4 of the newest pixel), in raster order.
module census_stereo #(
    parameter int W = 128,
    parameter int D = 32
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       sof,
    input  logic [7:0] lpix,
    input  logic [7:0] rpix,
    output logic       out_valid,
    output logic [4:0] disp,
    output logic [4:0] cost
);
    localparam int L = 4 * W + 5;
    logic [L*8-1:0] lsr, rsr;
    always_ff @(posedge clk) begin
        lsr <= {lsr[(L-1)*8-1:0], lpix};
        rsr <= {rsr[(L-1)*8-1:0], rpix};
    end

    function automatic logic [23:0] census(input logic [L*8-1:0] s);
        logic [7:0] c; int n; logic [23:0] v;
        c = s[(2*W + 2)*8 +: 8]; n = 0; v = '0;
        for (int r = 0; r < 5; r++)
            for (int q = 0; q < 5; q++)
                if (r != 2 || q != 2) begin
                    v[n] = s[(r*W + q)*8 +: 8] < c;
                    n++;
                end
        return v;
    endfunction

    // raster position of the newest pixel
    logic [$clog2(W)-1:0] x; logic [11:0] y; logic started;
    always_ff @(posedge clk) begin
        if (rst) begin started <= 1'b0; x <= '0; y <= '0; end
        else if (sof) begin started <= 1'b1; x <= '0; y <= '0; end
        else if (started) begin
            if (x == ($clog2(W))'(W - 1)) begin x <= '0; y <= y + 1'b1; end
            else x <= x + 1'b1;
        end
    end

    // census stage (registered) and right-signature history
    logic [23:0] lc;
    logic [D*24-1:0] rhist;                  // rhist[d] = right census d pixels ago
    logic v1;
    always_ff @(posedge clk) begin
        lc    <= census(lsr);
        rhist <= {rhist[(D-1)*24-1:0], census(rsr)};
        v1    <= !rst && started && x >= ($clog2(W))'(4 + D - 1) && y >= 4;
    end

    // costs + winner-take-all (linear scan)
    always_ff @(posedge clk) begin : wta
        logic [4:0] bc, bd, cd; logic [23:0] h;
        bc = 5'd31; bd = '0;
        for (int d = 0; d < D; d++) begin
            h = lc ^ rhist[d*24 +: 24];
            cd = '0;
            for (int b = 0; b < 24; b++) cd += 5'(h[b]);
            if (d == 0 || cd < bc) begin bc = cd; bd = 5'(d); end
        end
        out_valid <= v1;
        disp <= bd;
        cost <= bc;
    end
endmodule
