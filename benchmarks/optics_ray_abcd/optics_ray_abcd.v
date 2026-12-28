// Multi-surface paraxial ABCD + 3rd-order Seidel aberration optical ray-tracing
// cascade (pure Verilog-2005).
//
// Traces N_LANES parallel ray bundles of (y, u) coordinates through a 4-surface
// optical lens stack with shared lens prescription registers, spherical aberration,
// coma, and per-surface aperture vignetting.
//
// Number format (default W = 12, FRAC = 9):
//   - Signed Q2.9 fixed-point: range [-2048, +2047] representing [-4.0, +3.998]
//   - Unit 1.0 = 512 (1 << 9), rounding bias = 256 (1 << 8)
//
// Lens prescription parameter encoding (lens_param [2:0] per lens_surf [1:0]):
//   3'd0 : A      (reset: +1.0 = 512)
//   3'd1 : B      (reset:  0.0 = 0)
//   3'd2 : C      (reset:  0.0 = 0)
//   3'd3 : D      (reset: +1.0 = 512)
//   3'd4 : c_sph  (reset:  0.0 = 0)
//   3'd5 : c_coma (reset:  0.0 = 0)
//   3'd6 : y_aper (reset: +2047, max aperture)
//
// Interface behavior:
//   - Load lens parameters via (lens_we, lens_surf, lens_param, lens_data) when !busy.
//   - Load input rays via (ray_we, ray_lane, ray_addr, ray_y_in, ray_u_in) when !busy.
//   - Pulse start with n_rays (0 means full RAY_DEPTH) to trace rays 0 .. n_rays-1
//     across all N_LANES lanes simultaneously at 1 ray/cycle/lane.
//   - Read results after !busy via (rd_lane, rd_addr) -> (rd_y, rd_u, rd_vig)
//     with 1-cycle synchronous read latency.

module optics_ray_surf #(
    parameter W    = 12,
    parameter FRAC = 9
) (
    input  wire signed [W-1:0] y,
    input  wire signed [W-1:0] u,
    input  wire                vig,
    input  wire signed [W-1:0] a,
    input  wire signed [W-1:0] b,
    input  wire signed [W-1:0] c,
    input  wire signed [W-1:0] d,
    input  wire signed [W-1:0] c_sph,
    input  wire signed [W-1:0] c_coma,
    input  wire signed [W-1:0] y_aper,
    output wire signed [W-1:0] y_next,
    output wire signed [W-1:0] u_next,
    output wire                vig_next
);
    localparam PW  = 2 * W;          // 24-bit signed product width
    localparam SW  = PW + 2;         // 26-bit accumulator width (4 products + round)
    localparam PSH = PW - FRAC + 1;  // 16-bit shifted single product
    localparam SSH = SW - FRAC;      // 17-bit shifted multi-product sum

    localparam signed [W-1:0]  MAX_VAL = {1'b0, {(W-1){1'b1}}};
    localparam signed [W-1:0]  MIN_VAL = {1'b1, {(W-1){1'b0}}};
    localparam signed [PW:0]   RND_P   = (1 << (FRAC - 1));
    localparam signed [SW-1:0] RND_S   = (1 << (FRAC - 1));

    // Nonlinear Seidel monomials: y2 = sat((y*y)>>>9), y3 = sat((y2*y)>>>9), y2u = sat((y2*u)>>>9)
    wire signed [PW-1:0]  p_yy     = y * y;
    wire signed [PW:0]    p_yy_rnd = p_yy + RND_P;
    wire signed [PSH-1:0] y2_sh    = $signed(p_yy_rnd[PW:FRAC]);
    wire                  y2_ovf   = ~y2_sh[PSH-1] & (|y2_sh[PSH-2:W-1]);
    wire                  y2_unf   =  y2_sh[PSH-1] & ~(&y2_sh[PSH-2:W-1]);
    wire signed [W-1:0]   y2       = y2_ovf ? MAX_VAL : (y2_unf ? MIN_VAL : $signed(y2_sh[W-1:0]));

    wire signed [PW-1:0]  p_y3     = y2 * y;
    wire signed [PW:0]    p_y3_rnd = p_y3 + RND_P;
    wire signed [PSH-1:0] y3_sh    = $signed(p_y3_rnd[PW:FRAC]);
    wire                  y3_ovf   = ~y3_sh[PSH-1] & (|y3_sh[PSH-2:W-1]);
    wire                  y3_unf   =  y3_sh[PSH-1] & ~(&y3_sh[PSH-2:W-1]);
    wire signed [W-1:0]   y3       = y3_ovf ? MAX_VAL : (y3_unf ? MIN_VAL : $signed(y3_sh[W-1:0]));

    wire signed [PW-1:0]  p_y2u     = y2 * u;
    wire signed [PW:0]    p_y2u_rnd = p_y2u + RND_P;
    wire signed [PSH-1:0] y2u_sh    = $signed(p_y2u_rnd[PW:FRAC]);
    wire                  y2u_ovf   = ~y2u_sh[PSH-1] & (|y2u_sh[PSH-2:W-1]);
    wire                  y2u_unf   =  y2u_sh[PSH-1] & ~(&y2u_sh[PSH-2:W-1]);
    wire signed [W-1:0]   y2u       = y2u_ovf ? MAX_VAL : (y2u_unf ? MIN_VAL : $signed(y2u_sh[W-1:0]));

    // Ray height update: y_next = sat12(((A*y + B*u + c_sph*y3 + c_coma*y2u + 256) >>> 9))
    wire signed [PW-1:0]  p_ay   = a * y;
    wire signed [PW-1:0]  p_bu   = b * u;
    wire signed [PW-1:0]  p_sy3  = c_sph * y3;
    wire signed [PW-1:0]  p_cy2u = c_coma * y2u;

    wire signed [PW:0]    y_lin  = p_ay + p_bu;
    wire signed [PW:0]    y_ab   = p_sy3 + p_cy2u;
    wire signed [SW-1:0]  y_sum  = y_lin + y_ab + RND_S;
    wire signed [SSH-1:0] y_sh   = $signed(y_sum[SW-1:FRAC]);
    wire                  y_ovf  = ~y_sh[SSH-1] & (|y_sh[SSH-2:W-1]);
    wire                  y_unf  =  y_sh[SSH-1] & ~(&y_sh[SSH-2:W-1]);
    assign y_next = y_ovf ? MAX_VAL : (y_unf ? MIN_VAL : $signed(y_sh[W-1:0]));

    // Ray slope update: u_next = sat12(((C*y + D*u + c_sph*y3 + c_coma*y2u + 256) >>> 9))
    // Physically, 3rd-order spherical aberration deflects slope as c_sph * y^3
    // (non-zero for collimated rays u=0) and coma as c_coma * y^2 * u.
    wire signed [PW-1:0]  p_cy   = c * y;
    wire signed [PW-1:0]  p_du   = d * u;

    wire signed [PW:0]    u_lin  = p_cy + p_du;
    wire signed [SW-1:0]  u_sum  = u_lin + y_ab + RND_S;
    wire signed [SSH-1:0] u_sh   = $signed(u_sum[SW-1:FRAC]);
    wire                  u_ovf  = ~u_sh[SSH-1] & (|u_sh[SSH-2:W-1]);
    wire                  u_unf  =  u_sh[SSH-1] & ~(&u_sh[SSH-2:W-1]);
    assign u_next = u_ovf ? MAX_VAL : (u_unf ? MIN_VAL : $signed(u_sh[W-1:0]));

    // Aperture vignetting check: vig_next = vig | (abs(y_next) > y_aper)
    wire [W-1:0]      abs_y_next = y_next[W-1] ? (~y_next + {{(W-1){1'b0}}, 1'b1}) : y_next;
    wire signed [W:0] abs_y_ext  = $signed({1'b0, abs_y_next});
    wire signed [W:0] aper_ext   = $signed({y_aper[W-1], y_aper});
    assign vig_next = vig | (abs_y_ext > aper_ext);
endmodule


module optics_ray_lane #(
    parameter RAY_DEPTH = 4096,
    parameter ADDR_W    = 12,
    parameter W         = 12,
    parameter FRAC      = 9
) (
    input  wire                clk,
    // Input BRAM ports
    input  wire                in_we,
    input  wire [ADDR_W-1:0]   in_waddr,
    input  wire [2*W-1:0]      in_wdata,
    input  wire [ADDR_W-1:0]   in_raddr,
    // Output BRAM ports
    input  wire                out_we,
    input  wire [ADDR_W-1:0]   out_waddr,
    input  wire [ADDR_W-1:0]   out_raddr,
    output reg  [2*W:0]        out_rdata,
    // Shared 4-surface lens prescription
    input  wire signed [W-1:0] s0_a, s0_b, s0_c, s0_d, s0_sph, s0_coma, s0_aper,
    input  wire signed [W-1:0] s1_a, s1_b, s1_c, s1_d, s1_sph, s1_coma, s1_aper,
    input  wire signed [W-1:0] s2_a, s2_b, s2_c, s2_d, s2_sph, s2_coma, s2_aper,
    input  wire signed [W-1:0] s3_a, s3_b, s3_c, s3_d, s3_sph, s3_coma, s3_aper
);
    // Input ray BRAM: RAY_DEPTH x (2*W) bits ({y_in, u_in})
    reg [2*W-1:0] in_mem [0:RAY_DEPTH-1];
    reg [2*W-1:0] in_rdata;

    always @(posedge clk) begin
        if (in_we)
            in_mem[in_waddr] <= in_wdata;
        in_rdata <= in_mem[in_raddr];
    end

    // 4-stage pipeline: 1 optical surface per clock cycle
    wire signed [W-1:0] y0 = $signed(in_rdata[2*W-1:W]);
    wire signed [W-1:0] u0 = $signed(in_rdata[W-1:0]);

    wire signed [W-1:0] y1, u1;
    wire                vig1;
    optics_ray_surf #(.W(W), .FRAC(FRAC)) u_surf0 (
        .y(y0), .u(u0), .vig(1'b0),
        .a(s0_a), .b(s0_b), .c(s0_c), .d(s0_d),
        .c_sph(s0_sph), .c_coma(s0_coma), .y_aper(s0_aper),
        .y_next(y1), .u_next(u1), .vig_next(vig1)
    );

    reg signed [W-1:0] s0_y, s0_u;
    reg                s0_vig;
    always @(posedge clk) begin
        s0_y   <= y1;
        s0_u   <= u1;
        s0_vig <= vig1;
    end

    wire signed [W-1:0] y2, u2;
    wire                vig2;
    optics_ray_surf #(.W(W), .FRAC(FRAC)) u_surf1 (
        .y(s0_y), .u(s0_u), .vig(s0_vig),
        .a(s1_a), .b(s1_b), .c(s1_c), .d(s1_d),
        .c_sph(s1_sph), .c_coma(s1_coma), .y_aper(s1_aper),
        .y_next(y2), .u_next(u2), .vig_next(vig2)
    );

    reg signed [W-1:0] s1_y, s1_u;
    reg                s1_vig;
    always @(posedge clk) begin
        s1_y   <= y2;
        s1_u   <= u2;
        s1_vig <= vig2;
    end

    wire signed [W-1:0] y3, u3;
    wire                vig3;
    optics_ray_surf #(.W(W), .FRAC(FRAC)) u_surf2 (
        .y(s1_y), .u(s1_u), .vig(s1_vig),
        .a(s2_a), .b(s2_b), .c(s2_c), .d(s2_d),
        .c_sph(s2_sph), .c_coma(s2_coma), .y_aper(s2_aper),
        .y_next(y3), .u_next(u3), .vig_next(vig3)
    );

    reg signed [W-1:0] s2_y, s2_u;
    reg                s2_vig;
    always @(posedge clk) begin
        s2_y   <= y3;
        s2_u   <= u3;
        s2_vig <= vig3;
    end

    wire signed [W-1:0] y4, u4;
    wire                vig4;
    optics_ray_surf #(.W(W), .FRAC(FRAC)) u_surf3 (
        .y(s2_y), .u(s2_u), .vig(s2_vig),
        .a(s3_a), .b(s3_b), .c(s3_c), .d(s3_d),
        .c_sph(s3_sph), .c_coma(s3_coma), .y_aper(s3_aper),
        .y_next(y4), .u_next(u4), .vig_next(vig4)
    );

    reg signed [W-1:0] s3_y, s3_u;
    reg                s3_vig;
    always @(posedge clk) begin
        s3_y   <= y4;
        s3_u   <= u4;
        s3_vig <= vig4;
    end

    // Output ray BRAM: RAY_DEPTH x (2*W+1) bits ({vig, y_out, u_out})
    reg [2*W:0] out_mem [0:RAY_DEPTH-1];

    always @(posedge clk) begin
        if (out_we)
            out_mem[out_waddr] <= {s3_vig, s3_y, s3_u};
        out_rdata <= out_mem[out_raddr];
    end
endmodule


module optics_ray_abcd #(
    parameter N_LANES   = 32,
    parameter RAY_DEPTH = 4096,
    parameter W         = 12,
    parameter LANE_W    = $clog2(N_LANES),
    parameter ADDR_W    = $clog2(RAY_DEPTH)
) (
    input  wire                clk,
    input  wire                rst,
    // Shared lens prescription load port
    input  wire                lens_we,
    input  wire [1:0]          lens_surf,
    input  wire [2:0]          lens_param,
    input  wire signed [W-1:0] lens_data,
    // Input ray bundle load port
    input  wire                ray_we,
    input  wire [LANE_W-1:0]   ray_lane,
    input  wire [ADDR_W-1:0]   ray_addr,
    input  wire signed [W-1:0] ray_y_in,
    input  wire signed [W-1:0] ray_u_in,
    // Execution control
    input  wire                start,
    input  wire [ADDR_W-1:0]   n_rays,
    output wire                busy,
    // Output ray bundle read port (1-cycle latency)
    input  wire [LANE_W-1:0]   rd_lane,
    input  wire [ADDR_W-1:0]   rd_addr,
    output wire signed [W-1:0] rd_y,
    output wire signed [W-1:0] rd_u,
    output wire                rd_vig
);
    localparam FRAC  = 9;
    localparam OUT_W = 2 * W + 1;
    localparam signed [W-1:0] ONE_Q    = (1 << FRAC);
    localparam signed [W-1:0] MAX_APER = {1'b0, {(W-1){1'b1}}};

    // Shared 4-surface lens prescription registers (broadcast to all lanes)
    reg signed [W-1:0] s0_a, s0_b, s0_c, s0_d, s0_sph, s0_coma, s0_aper;
    reg signed [W-1:0] s1_a, s1_b, s1_c, s1_d, s1_sph, s1_coma, s1_aper;
    reg signed [W-1:0] s2_a, s2_b, s2_c, s2_d, s2_sph, s2_coma, s2_aper;
    reg signed [W-1:0] s3_a, s3_b, s3_c, s3_d, s3_sph, s3_coma, s3_aper;

    // Global ray-tracing pipeline controller (1 BRAM read + 4 surface stages = 5 cycles)
    reg              running;
    reg [ADDR_W-1:0] issue_addr;
    reg [ADDR_W-1:0] last_addr;
    reg              v1, v2, v3, v4, v5;
    reg [ADDR_W-1:0] a1, a2, a3, a4, a5;

    assign busy = running | v1 | v2 | v3 | v4 | v5;

    always @(posedge clk) begin
        if (rst) begin
            s0_a <= ONE_Q; s0_b <= 0; s0_c <= 0; s0_d <= ONE_Q;
            s0_sph <= 0; s0_coma <= 0; s0_aper <= MAX_APER;
            s1_a <= ONE_Q; s1_b <= 0; s1_c <= 0; s1_d <= ONE_Q;
            s1_sph <= 0; s1_coma <= 0; s1_aper <= MAX_APER;
            s2_a <= ONE_Q; s2_b <= 0; s2_c <= 0; s2_d <= ONE_Q;
            s2_sph <= 0; s2_coma <= 0; s2_aper <= MAX_APER;
            s3_a <= ONE_Q; s3_b <= 0; s3_c <= 0; s3_d <= ONE_Q;
            s3_sph <= 0; s3_coma <= 0; s3_aper <= MAX_APER;
        end else if (lens_we && !busy) begin
            case (lens_surf)
                2'd0: case (lens_param)
                    3'd0: s0_a    <= lens_data;
                    3'd1: s0_b    <= lens_data;
                    3'd2: s0_c    <= lens_data;
                    3'd3: s0_d    <= lens_data;
                    3'd4: s0_sph  <= lens_data;
                    3'd5: s0_coma <= lens_data;
                    3'd6: s0_aper <= lens_data;
                    default: ;
                endcase
                2'd1: case (lens_param)
                    3'd0: s1_a    <= lens_data;
                    3'd1: s1_b    <= lens_data;
                    3'd2: s1_c    <= lens_data;
                    3'd3: s1_d    <= lens_data;
                    3'd4: s1_sph  <= lens_data;
                    3'd5: s1_coma <= lens_data;
                    3'd6: s1_aper <= lens_data;
                    default: ;
                endcase
                2'd2: case (lens_param)
                    3'd0: s2_a    <= lens_data;
                    3'd1: s2_b    <= lens_data;
                    3'd2: s2_c    <= lens_data;
                    3'd3: s2_d    <= lens_data;
                    3'd4: s2_sph  <= lens_data;
                    3'd5: s2_coma <= lens_data;
                    3'd6: s2_aper <= lens_data;
                    default: ;
                endcase
                2'd3: case (lens_param)
                    3'd0: s3_a    <= lens_data;
                    3'd1: s3_b    <= lens_data;
                    3'd2: s3_c    <= lens_data;
                    3'd3: s3_d    <= lens_data;
                    3'd4: s3_sph  <= lens_data;
                    3'd5: s3_coma <= lens_data;
                    3'd6: s3_aper <= lens_data;
                    default: ;
                endcase
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            running    <= 1'b0;
            issue_addr <= {ADDR_W{1'b0}};
            last_addr  <= {ADDR_W{1'b0}};
            v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0;
            a1 <= {ADDR_W{1'b0}};
            a2 <= {ADDR_W{1'b0}};
            a3 <= {ADDR_W{1'b0}};
            a4 <= {ADDR_W{1'b0}};
            a5 <= {ADDR_W{1'b0}};
        end else begin
            v1 <= running;
            a1 <= issue_addr;
            v2 <= v1;
            a2 <= a1;
            v3 <= v2;
            a3 <= a2;
            v4 <= v3;
            a4 <= a3;
            v5 <= v4;
            a5 <= a4;

            if (running) begin
                if (issue_addr == last_addr)
                    running <= 1'b0;
                else
                    issue_addr <= issue_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end else if (start && !busy) begin
                running    <= 1'b1;
                issue_addr <= {ADDR_W{1'b0}};
                last_addr  <= n_rays - {{(ADDR_W-1){1'b0}}, 1'b1};
            end
        end
    end

    // Parallel ray-tracing lanes
    wire [N_LANES*OUT_W-1:0] lane_rd_flat;
    wire [2*W-1:0]           ray_wdata = {ray_y_in, ray_u_in};

    genvar g;
    generate
        for (g = 0; g < N_LANES; g = g + 1) begin : gen_lane
            localparam [LANE_W-1:0] LANE_ID = g;
            wire             lane_in_we = ray_we && !busy && (ray_lane == LANE_ID);
            wire [OUT_W-1:0] lane_rdata;

            optics_ray_lane #(
                .RAY_DEPTH(RAY_DEPTH),
                .ADDR_W(ADDR_W),
                .W(W),
                .FRAC(FRAC)
            ) u_lane (
                .clk(clk),
                .in_we(lane_in_we),
                .in_waddr(ray_addr),
                .in_wdata(ray_wdata),
                .in_raddr(issue_addr),
                .out_we(v5),
                .out_waddr(a5),
                .out_raddr(rd_addr),
                .out_rdata(lane_rdata),
                .s0_a(s0_a), .s0_b(s0_b), .s0_c(s0_c), .s0_d(s0_d),
                .s0_sph(s0_sph), .s0_coma(s0_coma), .s0_aper(s0_aper),
                .s1_a(s1_a), .s1_b(s1_b), .s1_c(s1_c), .s1_d(s1_d),
                .s1_sph(s1_sph), .s1_coma(s1_coma), .s1_aper(s1_aper),
                .s2_a(s2_a), .s2_b(s2_b), .s2_c(s2_c), .s2_d(s2_d),
                .s2_sph(s2_sph), .s2_coma(s2_coma), .s2_aper(s2_aper),
                .s3_a(s3_a), .s3_b(s3_b), .s3_c(s3_c), .s3_d(s3_d),
                .s3_sph(s3_sph), .s3_coma(s3_coma), .s3_aper(s3_aper)
            );

            assign lane_rd_flat[g*OUT_W +: OUT_W] = lane_rdata;
        end
    endgenerate

    // Registered lane select aligned with 1-cycle synchronous BRAM read
    reg [LANE_W-1:0] rd_lane_q;
    always @(posedge clk) begin
        if (rst)
            rd_lane_q <= {LANE_W{1'b0}};
        else
            rd_lane_q <= rd_lane;
    end

    integer k;
    reg [OUT_W-1:0] rd_mux;
    always @(*) begin
        rd_mux = {OUT_W{1'b0}};
        for (k = 0; k < N_LANES; k = k + 1) begin
            if (rd_lane_q == k[LANE_W-1:0])
                rd_mux = lane_rd_flat[k*OUT_W +: OUT_W];
        end
    end

    assign rd_vig = rd_mux[2*W];
    assign rd_y   = $signed(rd_mux[2*W-1:W]);
    assign rd_u   = $signed(rd_mux[W-1:0]);
endmodule
