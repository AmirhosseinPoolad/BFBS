// 2D Barycentric Coordinate, Inside-Triangle Classifier, and Attribute Interpolator
// Evaluates N_PTS parallel query points against a broadcast 2D triangle (V0, V1, V2)
// with unsigned 8-bit vertex attributes (a0, a1, a2) and signed 8-bit coordinates.
//
// Geometry (all exact integer arithmetic):
//   area2 = (x1 - x0)*(y2 - y0) - (x2 - x0)*(y1 - y0)         in [-65025, +65025]
//   e0    = (x2 - x1)*(py - y1) - (y2 - y1)*(px - x1)         (opposite V0)
//   e1    = (x0 - x2)*(py - y2) - (y0 - y2)*(px - x2)         (opposite V1)
//   e2    = (x1 - x0)*(py - y0) - (y1 - y0)*(px - x0)         (opposite V2)
//   Invariant: e0 + e1 + e2 == area2
//   Winding-invariant inclusive inside test:
//     inside = (area2 > 0) ? (e0 >= 0 && e1 >= 0 && e2 >= 0) :
//              (area2 < 0) ? (e0 <= 0 && e1 <= 0 && e2 <= 0) : 1'b0
//   Weighted attribute sum:
//     attr_sum = e0*a0 + e1*a1 + e2*a2
//   Normalized interpolated attribute (when inside):
//     attr_out = floor(|attr_sum| / |area2|) in [0, 255]

module barycentric_2d #(
    parameter N_PTS = 3
) (
    input  wire             clk,
    input  wire             rst,
    // Triangle vertex & attribute loader:
    // tri_sel: 0=x0, 1=y0, 2=x1, 3=y1, 4=x2, 5=y2 (signed 8-bit)
    //          6=a0, 7=a1, 8=a2 (unsigned 8-bit)
    input  wire             tri_we,
    input  wire [3:0]       tri_sel,
    input  wire [7:0]       tri_data,
    // Parallel query point loader and evaluation trigger
    input  wire             pt_we,
    input  wire [1:0]       pt_idx,
    input  wire [7:0]       pt_x,
    input  wire [7:0]       pt_y,
    input  wire             eval_en,
    // Result readback selection:
    // rd_pt: 0..N_PTS-1 selects evaluated query point
    // rd_w_sel: 0=w0(e0), 1=w1(e1), 2=w2(e2), 3=tri_area2
    input  wire [1:0]       rd_pt,
    input  wire [1:0]       rd_w_sel,
    // Outputs
    output reg              out_valid,
    output wire [N_PTS-1:0] inside_mask,
    output reg              degen_tri,
    output reg  [16:0]      w_out,
    output wire [7:0]       attr_out
);

    // Broadcast triangle vertices (signed 8-bit) and attributes (unsigned 8-bit)
    reg signed [7:0] x0, y0, x1, y1, x2, y2;
    reg        [7:0] a0, a1, a2;

    always @(posedge clk) begin
        if (rst) begin
            x0 <= 8'sd0;
            y0 <= 8'sd0;
            x1 <= 8'sd0;
            y1 <= 8'sd0;
            x2 <= 8'sd0;
            y2 <= 8'sd0;
            a0 <= 8'd0;
            a1 <= 8'd0;
            a2 <= 8'd0;
        end else if (tri_we) begin
            case (tri_sel)
                4'd0: x0 <= tri_data;
                4'd1: y0 <= tri_data;
                4'd2: x1 <= tri_data;
                4'd3: y1 <= tri_data;
                4'd4: x2 <= tri_data;
                4'd5: y2 <= tri_data;
                4'd6: a0 <= tri_data;
                4'd7: a1 <= tri_data;
                4'd8: a2 <= tri_data;
                default: ;
            endcase
        end
    end

    // Zero-extended signed 9-bit vertex attributes [0..255]
    wire signed [8:0] a0_s = $signed({1'b0, a0});
    wire signed [8:0] a1_s = $signed({1'b0, a1});
    wire signed [8:0] a2_s = $signed({1'b0, a2});

    // Triangle edge vectors (signed 9-bit, range [-255, +255])
    wire signed [8:0] dx01 = $signed({x1[7], x1}) - $signed({x0[7], x0});
    wire signed [8:0] dy01 = $signed({y1[7], y1}) - $signed({y0[7], y0});
    wire signed [8:0] dx02 = $signed({x2[7], x2}) - $signed({x0[7], x0});
    wire signed [8:0] dy02 = $signed({y2[7], y2}) - $signed({y0[7], y0});
    wire signed [8:0] dx12 = $signed({x2[7], x2}) - $signed({x1[7], x1});
    wire signed [8:0] dy12 = $signed({y2[7], y2}) - $signed({y1[7], y1});
    wire signed [8:0] dx20 = $signed({x0[7], x0}) - $signed({x2[7], x2});
    wire signed [8:0] dy20 = $signed({y0[7], y0}) - $signed({y2[7], y2});

    // Triangle signed double-area: 2 signed 9x9 multipliers
    wire signed [17:0] area_p0 = dx01 * dy02;
    wire signed [17:0] area_p1 = dx02 * dy01;
    wire signed [17:0] area2_w = area_p0 - area_p1;
    wire signed [16:0] area2   = area2_w[16:0];

    wire area_zero = (area2 == 17'sd0);
    wire area_neg  = area2[16];
    wire area_pos  = !area_neg && !area_zero;

    reg signed [16:0] area2_r;

    always @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
            degen_tri <= 1'b0;
            area2_r   <= 17'sd0;
        end else begin
            out_valid <= eval_en;
            if (eval_en) begin
                degen_tri <= area_zero;
                area2_r   <= area2;
            end
        end
    end

    // Flattened per-point registered result buses
    wire [N_PTS*17-1:0] e0_all;
    wire [N_PTS*17-1:0] e1_all;
    wire [N_PTS*25-1:0] attr_all;
    wire [N_PTS-1:0]    inside_all;

    assign inside_mask = inside_all;

    genvar g;
    generate
        for (g = 0; g < N_PTS; g = g + 1) begin : gen_pt
            reg signed [7:0] px_r;
            reg signed [7:0] py_r;

            always @(posedge clk) begin
                if (rst) begin
                    px_r <= 8'sd0;
                    py_r <= 8'sd0;
                end else if (pt_we && ({30'd0, pt_idx} == g)) begin
                    px_r <= pt_x;
                    py_r <= pt_y;
                end
            end

            // Query-point offsets from triangle vertices (signed 9-bit)
            wire signed [8:0] dpx0 = $signed({px_r[7], px_r}) - $signed({x0[7], x0});
            wire signed [8:0] dpy0 = $signed({py_r[7], py_r}) - $signed({y0[7], y0});
            wire signed [8:0] dpx1 = $signed({px_r[7], px_r}) - $signed({x1[7], x1});
            wire signed [8:0] dpy1 = $signed({py_r[7], py_r}) - $signed({y1[7], y1});
            wire signed [8:0] dpx2 = $signed({px_r[7], px_r}) - $signed({x2[7], x2});
            wire signed [8:0] dpy2 = $signed({py_r[7], py_r}) - $signed({y2[7], y2});

            // Signed edge functions: 6 signed 9x9 multipliers per query point
            wire signed [17:0] e0_p0 = dx12 * dpy1;
            wire signed [17:0] e0_p1 = dy12 * dpx1;
            wire signed [17:0] e0_w  = e0_p0 - e0_p1;
            wire signed [16:0] e0    = e0_w[16:0];

            wire signed [17:0] e1_p0 = dx20 * dpy2;
            wire signed [17:0] e1_p1 = dy20 * dpx2;
            wire signed [17:0] e1_w  = e1_p0 - e1_p1;
            wire signed [16:0] e1    = e1_w[16:0];

            wire signed [17:0] e2_p0 = dx01 * dpy0;
            wire signed [17:0] e2_p1 = dy01 * dpx0;
            wire signed [17:0] e2_w  = e2_p0 - e2_p1;
            wire signed [16:0] e2    = e2_w[16:0];

            // Winding-invariant inclusive point-in-triangle classifier
            wire e0_ge0 = !e0[16];
            wire e1_ge0 = !e1[16];
            wire e2_ge0 = !e2[16];

            wire e0_le0 = e0[16] || (e0 == 17'sd0);
            wire e1_le0 = e1[16] || (e1 == 17'sd0);
            wire e2_le0 = e2[16] || (e2 == 17'sd0);

            wire inside_w = (area_pos && e0_ge0 && e1_ge0 && e2_ge0) ||
                            (area_neg && e0_le0 && e1_le0 && e2_le0);

            // Unnormalized weighted attribute sum: 3 signed 17x9 multipliers per point
            wire signed [25:0] attr_t0 = e0 * a0_s;
            wire signed [25:0] attr_t1 = e1 * a1_s;
            wire signed [25:0] attr_t2 = e2 * a2_s;
            wire signed [24:0] attr_sum_w = attr_t0[24:0] + attr_t1[24:0] + attr_t2[24:0];

            reg signed [16:0] e0_r;
            reg signed [16:0] e1_r;
            reg signed [24:0] attr_sum_r;
            reg               inside_r;

            always @(posedge clk) begin
                if (rst) begin
                    e0_r       <= 17'sd0;
                    e1_r       <= 17'sd0;
                    attr_sum_r <= 25'sd0;
                    inside_r   <= 1'b0;
                end else if (eval_en) begin
                    e0_r       <= e0;
                    e1_r       <= e1;
                    attr_sum_r <= attr_sum_w;
                    inside_r   <= inside_w;
                end
            end

            assign e0_all[g*17 +: 17]   = e0_r;
            assign e1_all[g*17 +: 17]   = e1_r;
            assign attr_all[g*25 +: 25] = attr_sum_r;
            assign inside_all[g]        = inside_r;
        end
    endgenerate

    // Readback multiplexer across query points
    reg signed [16:0] e0_sel;
    reg signed [16:0] e1_sel;
    reg signed [24:0] attr_sel;
    reg               inside_sel;
    integer           m;

    always @* begin
        e0_sel     = e0_all[0 +: 17];
        e1_sel     = e1_all[0 +: 17];
        attr_sel   = attr_all[0 +: 25];
        inside_sel = inside_all[0];
        for (m = 1; m < N_PTS; m = m + 1) begin
            if ({30'd0, rd_pt} == m) begin
                e0_sel     = e0_all[m*17 +: 17];
                e1_sel     = e1_all[m*17 +: 17];
                attr_sel   = attr_all[m*25 +: 25];
                inside_sel = inside_all[m];
            end
        end
    end

    // Reconstruct w2 via exact barycentric identity e0 + e1 + e2 == area2
    wire signed [16:0] e2_sel = area2_r - e0_sel - e1_sel;

    always @* begin
        case (rd_w_sel)
            2'd0:    w_out = e0_sel;
            2'd1:    w_out = e1_sel;
            2'd2:    w_out = e2_sel;
            default: w_out = area2_r;
        endcase
    end

    // Winding-invariant magnitudes for attribute normalization:
    // For any inside point, sign(attr_sum) == sign(area2) and |attr_sum| <= 255*|area2| < 2^24.
    wire [16:0] abs_den_full = area2_r[16] ? (~area2_r + 17'd1) : area2_r;
    wire [15:0] abs_den      = abs_den_full[15:0];

    wire [24:0] abs_num_full = area2_r[16] ? (~attr_sel + 25'd1) : attr_sel;
    wire [23:0] abs_num      = abs_num_full[23:0];

    // Exact 8-bit restoring divider: div_q = floor(abs_num / abs_den)
    reg [15:0] div_rem;
    reg [16:0] div_trial;
    reg [17:0] div_diff;
    reg [7:0]  div_q;
    integer    k;

    always @* begin
        div_rem   = abs_num[23:8];
        div_trial = 17'd0;
        div_diff  = 18'd0;
        div_q     = 8'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            div_trial = {div_rem, abs_num[k]};
            div_diff  = {1'b0, div_trial} - {2'b00, abs_den};
            if (!div_diff[17]) begin
                div_q[k] = 1'b1;
                div_rem  = div_diff[15:0];
            end else begin
                div_q[k] = 1'b0;
                div_rem  = div_trial[15:0];
            end
        end
    end

    assign attr_out = inside_sel ? div_q : 8'd0;

endmodule
