// Broad-phase collision detection: all-pairs 3D axis-aligned bounding-box (AABB) overlap test
// between NA moving boxes (e.g. robot links, agents) and NB obstacle boxes, as used in physics
// engines and robot motion-planning collision checkers.
// Box = {max_z, max_y, max_x, min_z, min_y, min_x}, 16-bit signed coordinates each.
// Boxes i (set A) and j (set B) overlap iff on every axis a.min <= b.max and b.min <= a.max
// (touching counts). All NA x NB tests (6 comparators each) are evaluated every clock into a
// registered overlap matrix; per-A-box hit flags and a global hit flag are derived from it.
// Host: box_we writes box_data to set box_set (0 = A, 1 = B), slot box_idx; rd_row returns the
// NB-bit overlap row of A box rd_idx. Latency from a box write to updated results: 2 cycles.
module aabb_collide #(
    parameter int NA = 64,
    parameter int NB = 64,
    parameter int CW = 16
) (
    input  logic              clk,
    input  logic              rst,
    input  logic              box_we,
    input  logic              box_set,
    input  logic [5:0]        box_idx,
    input  logic [6*CW-1:0]   box_data,
    input  logic [5:0]        rd_idx,
    output logic [NB-1:0]     rd_row,
    output logic [NA-1:0]     a_hit,
    output logic              any_hit
);
    localparam int BW = 6 * CW;
    localparam logic [BW-1:0] EMPTY = {{3{1'b1, {(CW-1){1'b0}}}}, {3{1'b0, {(CW-1){1'b1}}}}};  // min > max
    logic [NA*BW-1:0] boxa;
    logic [NB*BW-1:0] boxb;
    always_ff @(posedge clk) begin
        if (rst) begin
            boxa <= {NA{EMPTY}};
            boxb <= {NB{EMPTY}};
        end else if (box_we) begin
            if (!box_set) boxa[box_idx*BW +: BW] <= box_data;
            else          boxb[box_idx*BW +: BW] <= box_data;
        end
    end

    function automatic logic overlap(input logic [BW-1:0] a, input logic [BW-1:0] b);
        logic ok; logic signed [CW-1:0] amin, amax, bmin, bmax;
        ok = 1'b1;
        for (int ax = 0; ax < 3; ax++) begin
            amin = a[ax*CW +: CW]; amax = a[(ax+3)*CW +: CW];
            bmin = b[ax*CW +: CW]; bmax = b[(ax+3)*CW +: CW];
            ok = ok & (amin <= bmax) & (bmin <= amax);
        end
        return ok;
    endfunction

    logic [NA*NB-1:0] ov;                    // ov[i*NB + j]
    for (genvar i = 0; i < NA; i++) begin : ra
        for (genvar j = 0; j < NB; j++) begin : rb
            always_ff @(posedge clk) ov[i*NB + j] <= overlap(boxa[i*BW +: BW], boxb[j*BW +: BW]);
        end
        always_ff @(posedge clk) a_hit[i] <= |ov[i*NB +: NB];
    end

    always_ff @(posedge clk) begin
        any_hit <= |ov;
        rd_row  <= ov[rd_idx*NB +: NB];
    end
endmodule
