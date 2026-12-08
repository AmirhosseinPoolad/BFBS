// Z-buffered triangle rasterizer for a 3840x2160 render target (24-bit depth + 30-bit RGB colour
// buffers in on-chip RAM). Per triangle: vertices with integer pixel coordinates (12-bit) and
// 24-bit depth, flat 30-bit colour. Setup computes the three edge functions at the corner of the
// screen-clipped bounding box (6 multipliers), the doubled signed area, and normalizes the
// orientation (both windings are drawn; degenerate triangles are skipped). The scan walks the
// bounding box one pixel per clock with incremental edge functions; a pixel centre p is inside
// when all edge functions are >= 0. Per pixel the depth is interpolated exactly:
//   z = z0 + trunc((w1*(z1-z0) + w2*(z2-z0)) / area)
// with two multipliers and a fully unrolled 25-stage restoring divider; the z-buffer is read,
// and the pixel is written when z < stored z (depth test LESS). A clear sweep writes far depth
// and a background colour; a host read port returns depth and colour of any pixel.
module zbuf_raster4k #(
    parameter W = 3840,
    parameter H = 2160
) (
    input  wire        clk,
    input  wire        rst,
    // vertex / triangle loading
    input  wire        v_we,
    input  wire [1:0]  v_sel,
    input  wire [11:0] v_x, v_y,
    input  wire [23:0] v_z,
    input  wire [29:0] tri_color,
    input  wire        tri_go,
    input  wire        clr,
    input  wire [29:0] bg_color,
    output wire        busy,
    // host readback
    input  wire [11:0] rd_x, rd_y,
    output reg  [23:0] rd_z,
    output reg  [29:0] rd_color,
    output reg  [31:0] pix_written
);
    localparam NPIX = W * H;
    reg [23:0] zbuf [0:NPIX-1];
    reg [29:0] cbuf [0:NPIX-1];

    reg [11:0] x0, y0, x1, y1, x2, y2; reg [23:0] z0, z1, z2; reg [29:0] col;
    always @(posedge clk) if (v_we) case (v_sel)
        2'd0: begin x0 <= v_x; y0 <= v_y; z0 <= v_z; end
        2'd1: begin x1 <= v_x; y1 <= v_y; z1 <= v_z; end
        default: begin x2 <= v_x; y2 <= v_y; z2 <= v_z; end
    endcase

    function [11:0] min3(input [11:0] a, b, c); begin min3 = a < b ? a : b; if (c < min3) min3 = c; end endfunction
    function [11:0] max3(input [11:0] a, b, c); begin max3 = a > b ? a : b; if (c > max3) max3 = c; end endfunction

    // edge function E(a,b,p) = (bx-ax)*(py-ay) - (by-ay)*(px-ax)
    function signed [27:0] edgef(input [11:0] ax, ay, bx, by, px, py);
        edgef = $signed({1'b0, bx} - {1'b0, ax}) * $signed({1'b0, py} - {1'b0, ay})
              - $signed({1'b0, by} - {1'b0, ay}) * $signed({1'b0, px} - {1'b0, ax});
    endfunction

    localparam S_IDLE = 3'd0, S_SET1 = 3'd1, S_SET2 = 3'd2, S_SCAN = 3'd3, S_DRAIN = 3'd4, S_CLR = 3'd5;
    reg [2:0] st;
    reg [11:0] bx0, bx1, by0, by1, px, py;
    reg signed [27:0] e0, e1, e2, r0, r1, r2, dx0, dx1, dx2, dy0, dy1, dy2;
    reg signed [27:0] area;
    reg signed [24:0] dz1, dz2;
    reg [2:0] drain;
    reg [22:0] ccnt;
    assign busy = st != S_IDLE;

    wire [11:0] mnx = min3(x0, x1, x2), mxx = max3(x0, x1, x2), mny = min3(y0, y1, y2), mxy = max3(y0, y1, y2);
    wire signed [27:0] area_n = e0 + e1 + e2;
    wire neg = area_n < 0;

    // pixel pipeline stage 0 (scan output)
    reg v0; reg [11:0] qx, qy; reg signed [27:0] w0, w1, w2;
    always @(posedge clk) begin
        v0 <= 1'b0;
        if (rst) st <= S_IDLE;
        else case (st)
            S_IDLE: if (clr) begin st <= S_CLR; ccnt <= 0; end
                    else if (tri_go) begin st <= S_SET1; col <= tri_color; end
            S_SET1: begin
                bx0 <= mnx; bx1 <= (mxx > W - 1) ? W - 1 : mxx;
                by0 <= mny; by1 <= (mxy > H - 1) ? H - 1 : mxy;
                e0 <= edgef(x1, y1, x2, y2, mnx, mny);
                e1 <= edgef(x2, y2, x0, y0, mnx, mny);
                e2 <= edgef(x0, y0, x1, y1, mnx, mny);
                dz1 <= {1'b0, z1} - {1'b0, z0}; dz2 <= {1'b0, z2} - {1'b0, z0};
                st <= S_SET2;
            end
            S_SET2: begin
                // orientation normalization: negate everything for clockwise triangles
                area <= neg ? -area_n : area_n;
                e0 <= neg ? -e0 : e0; e1 <= neg ? -e1 : e1; e2 <= neg ? -e2 : e2;
                r0 <= neg ? -e0 : e0; r1 <= neg ? -e1 : e1; r2 <= neg ? -e2 : e2;
                dx0 <= neg ? $signed({16'd0, y2}) - $signed({16'd0, y1}) : $signed({16'd0, y1}) - $signed({16'd0, y2});
                dx1 <= neg ? $signed({16'd0, y0}) - $signed({16'd0, y2}) : $signed({16'd0, y2}) - $signed({16'd0, y0});
                dx2 <= neg ? $signed({16'd0, y1}) - $signed({16'd0, y0}) : $signed({16'd0, y0}) - $signed({16'd0, y1});
                dy0 <= neg ? $signed({16'd0, x1}) - $signed({16'd0, x2}) : $signed({16'd0, x2}) - $signed({16'd0, x1});
                dy1 <= neg ? $signed({16'd0, x2}) - $signed({16'd0, x0}) : $signed({16'd0, x0}) - $signed({16'd0, x2});
                dy2 <= neg ? $signed({16'd0, x0}) - $signed({16'd0, x1}) : $signed({16'd0, x1}) - $signed({16'd0, x0});
                px <= bx0; py <= by0;
                st <= (area_n == 0 || bx0 > bx1 || by0 > by1) ? S_IDLE : S_SCAN;
            end
            S_SCAN: begin
                v0 <= 1'b1; qx <= px; qy <= py; w0 <= e0; w1 <= e1; w2 <= e2;
                if (px == bx1) begin
                    px <= bx0;
                    e0 <= r0 + dy0; e1 <= r1 + dy1; e2 <= r2 + dy2;
                    r0 <= r0 + dy0; r1 <= r1 + dy1; r2 <= r2 + dy2;
                    if (py == by1) begin st <= S_DRAIN; drain <= 3'd5; end
                    else py <= py + 1'b1;
                end else begin
                    px <= px + 1'b1;
                    e0 <= e0 + dx0; e1 <= e1 + dx1; e2 <= e2 + dx2;
                end
            end
            S_DRAIN: begin drain <= drain - 1'b1; if (drain == 0) st <= S_IDLE; end
            S_CLR: begin ccnt <= ccnt + 1'b1; if (ccnt == NPIX - 1) st <= S_IDLE; end
            default: st <= S_IDLE;
        endcase
    end

    // stage 1: inside test, products, address
    reg v1, in1; reg [22:0] a1; reg signed [52:0] m1, m2;
    always @(posedge clk) begin
        v1  <= v0 && !rst;
        in1 <= !w0[27] && !w1[27] && !w2[27];
        a1  <= ({11'd0, qy} << 12) - ({11'd0, qy} << 8) + qx;
        m1  <= w1 * dz1;
        m2  <= w2 * dz2;
    end

    // stage 2: exact division (inside pixels: |num| < area * 2^25), z-buffer read
    reg v2; reg [22:0] a2; reg [23:0] zn2;
    reg [53:0] num; reg sgn; reg [25:0] rem; reg [24:0] q; reg [25:0] ar; integer i;
    always @(*) begin
        num = m1 + m2;
        sgn = num[53];
        if (sgn) num = -num;
        ar  = area[25:0];
        rem = {1'b0, num[49:25]};
        q   = 0;
        for (i = 24; i >= 0; i = i - 1) begin
            rem = {rem[24:0], num[i]};
            if (rem >= ar) begin rem = rem - ar; q[i] = 1'b1; end
        end
    end
    reg [23:0] zq;
    always @(posedge clk) begin
        v2  <= v1 && in1 && !rst;
        a2  <= a1;
        zn2 <= sgn ? z0 - q[23:0] : z0 + q[23:0];
        zq  <= zbuf[a1];
    end

    // stage 3: depth test and write; clear sweep
    always @(posedge clk) begin
        if (st == S_CLR) begin
            zbuf[ccnt] <= 24'hFFFFFF;
            cbuf[ccnt] <= bg_color;
        end else if (v2 && zn2 < zq) begin
            zbuf[a2] <= zn2;
            cbuf[a2] <= col;
        end
        if (rst || st == S_CLR) pix_written <= 0;
        else if (v2 && zn2 < zq) pix_written <= pix_written + 1'b1;
    end

    // host readback
    wire [22:0] ra = ({11'd0, rd_y} << 12) - ({11'd0, rd_y} << 8) + rd_x;
    always @(posedge clk) begin
        rd_z     <= zbuf[ra];
        rd_color <= cbuf[ra];
    end
endmodule
