// Radar CFAR (constant false-alarm rate) detector over a range-cell stream, one 16-bit
// magnitude per clock. Sliding window: NREF leading reference cells, NG guard cells, the cell
// under test (CUT), NG guard cells, NREF lagging reference cells (free-running shift register).
// Leading/lagging sums are kept as running sums. Noise estimate by mode: 0 CA (cell averaging,
// both sides), 1 GO (greatest-of the two side averages), 2 SO (smallest-of).
// Detection: CUT * 2^8 * Nsel > alpha * Ssel  (alpha in Q8.8, Nsel = cells in Ssel), i.e.
// CUT > alpha * mean noise. sop marks the first cell of a pulse (range line); outputs are valid
// once the whole window lies within the current line. range = index of the CUT in the line.
module cfar_detector #(
    parameter NREF = 32,
    parameter NG   = 4
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        sop,
    input  wire [15:0] x,
    input  wire [15:0] alpha,
    input  wire [1:0]  mode,
    output reg         out_valid,
    output reg         det,
    output reg  [15:0] cut_out,
    output reg  [15:0] range
);
    localparam L   = 2 * (NREF + NG) + 1;
    localparam CUT = NREF + NG;              // window index of the CUT (0 = newest)
    localparam LAG0 = CUT + NG + 1;          // first lagging reference cell
    reg [L*16-1:0] w;
    always @(posedge clk) w <= {w[(L-1)*16-1:0], x};

    // running sums over w[0 .. NREF-1] (leading) and w[LAG0 .. LAG0+NREF-1] (lagging)
    reg [15:0] fill;                         // cells received in this line (saturating)
    reg [21:0] s_lead, s_lag;
    wire [15:0] lead_out = w[(NREF-1)*16 +: 16];          // leaves the leading window next
    wire [15:0] lag_in   = w[(LAG0-1)*16 +: 16];          // enters the lagging window next
    wire [15:0] lag_out  = w[(LAG0+NREF-1)*16 +: 16];     // leaves the lagging window next
    always @(posedge clk) begin
        if (rst || sop) begin
            fill   <= sop ? 16'd1 : 16'd0;
            s_lead <= sop ? {6'd0, x} : 22'd0;
            s_lag  <= 22'd0;
        end else begin
            if (fill != 16'hFFFF) fill <= fill + 16'd1;
            s_lead <= s_lead + x - ((fill >= NREF) ? lead_out : 16'd0);
            s_lag  <= s_lag + ((fill >= LAG0) ? lag_in : 16'd0) - ((fill >= LAG0 + NREF) ? lag_out : 16'd0);
        end
    end

    // noise selection and threshold test
    wire [15:0] cutv = w[CUT*16 +: 16];
    reg  [22:0] ssel;
    reg  [6:0]  nsel;
    always @(*) begin
        case (mode)
            2'd1:    begin ssel = (s_lead > s_lag) ? s_lead : s_lag; nsel = NREF; end
            2'd2:    begin ssel = (s_lead < s_lag) ? s_lead : s_lag; nsel = NREF; end
            default: begin ssel = s_lead + s_lag; nsel = 2 * NREF; end
        endcase
    end
    wire [38:0] lhs = {cutv, 8'd0} * nsel;
    wire [38:0] rhs = alpha * ssel;
    always @(posedge clk) begin
        out_valid <= !rst && !sop && fill >= L;
        det       <= lhs > rhs;
        cut_out   <= cutv;
        range     <= fill - CUT - 1;
    end
endmodule
