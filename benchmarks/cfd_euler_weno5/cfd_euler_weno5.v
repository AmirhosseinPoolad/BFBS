// ============================================================================
// cfd_euler_weno5.v
// 2D Compressible Euler Shock-Capturing Hydrodynamics Solver
//   - 5th-order WENO5-JS (Jiang-Shu) interface reconstruction (X & Y faces)
//   - HLL (Harten-Lax-van Leer) approximate Riemann flux solver (ideal gas gamma=1.4)
//   - 3-stage SSP-RK3 (Shu-Osher) time integrator
//   - Signed 24-bit Q8.16 fixed-point arithmetic (DATA_W=24, FRAC_W=16)
//   - Parallel row-streaming 2D 5x5 cross-stencil pipeline (PAR_X lanes/cycle)
//   - Banked synchronous BRAM 2D grid storage + periodic/transmissive BCs
// Pure Verilog-2005.
// ============================================================================

`timescale 1ns/1ps

// ----------------------------------------------------------------------------
// Simple Dual-Port Synchronous BRAM (1 sync write port, 1 sync read port)
// ----------------------------------------------------------------------------
module cfd_sdp_bram #(
    parameter DEPTH  = 128,
    parameter ADDR_W = 7,
    parameter DATA_W = 24
) (
    input  wire              clk,
    input  wire              we,
    input  wire [ADDR_W-1:0] waddr,
    input  wire [DATA_W-1:0] wdata,
    input  wire [ADDR_W-1:0] raddr,
    output reg  [DATA_W-1:0] rdata
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// ----------------------------------------------------------------------------
// 64-entry 1-LUT-deep PWL ROM: f(t) = 1/t^2 for t in [1, 2), UQ1.15
// y(t) = y0 - ((slope * frac) >> 12), max relative error 0.021%
// ----------------------------------------------------------------------------
module cfd_pwl_inv_sq_64 (
    input  wire [5:0]  idx,
    output reg  [15:0] y0,
    output reg  [9:0]  slope
);
    always @* begin
        case (idx)
            6'd 0: begin y0 = 16'd32768; slope = 10'd1000; end
            6'd 1: begin y0 = 16'd31768; slope = 10'd956; end
            6'd 2: begin y0 = 16'd30812; slope = 10'd913; end
            6'd 3: begin y0 = 16'd29899; slope = 10'd873; end
            6'd 4: begin y0 = 16'd29026; slope = 10'd835; end
            6'd 5: begin y0 = 16'd28191; slope = 10'd800; end
            6'd 6: begin y0 = 16'd27391; slope = 10'd766; end
            6'd 7: begin y0 = 16'd26625; slope = 10'd734; end
            6'd 8: begin y0 = 16'd25891; slope = 10'd705; end
            6'd 9: begin y0 = 16'd25186; slope = 10'd676; end
            6'd10: begin y0 = 16'd24510; slope = 10'd649; end
            6'd11: begin y0 = 16'd23861; slope = 10'd624; end
            6'd12: begin y0 = 16'd23237; slope = 10'd600; end
            6'd13: begin y0 = 16'd22637; slope = 10'd576; end
            6'd14: begin y0 = 16'd22061; slope = 10'd555; end
            6'd15: begin y0 = 16'd21506; slope = 10'd534; end
            6'd16: begin y0 = 16'd20972; slope = 10'd515; end
            6'd17: begin y0 = 16'd20457; slope = 10'd496; end
            6'd18: begin y0 = 16'd19961; slope = 10'd478; end
            6'd19: begin y0 = 16'd19483; slope = 10'd461; end
            6'd20: begin y0 = 16'd19022; slope = 10'd445; end
            6'd21: begin y0 = 16'd18577; slope = 10'd430; end
            6'd22: begin y0 = 16'd18147; slope = 10'd414; end
            6'd23: begin y0 = 16'd17733; slope = 10'd401; end
            6'd24: begin y0 = 16'd17332; slope = 10'd387; end
            6'd25: begin y0 = 16'd16945; slope = 10'd375; end
            6'd26: begin y0 = 16'd16570; slope = 10'd362; end
            6'd27: begin y0 = 16'd16208; slope = 10'd351; end
            6'd28: begin y0 = 16'd15857; slope = 10'd339; end
            6'd29: begin y0 = 16'd15518; slope = 10'd328; end
            6'd30: begin y0 = 16'd15190; slope = 10'd318; end
            6'd31: begin y0 = 16'd14872; slope = 10'd308; end
            6'd32: begin y0 = 16'd14564; slope = 10'd299; end
            6'd33: begin y0 = 16'd14265; slope = 10'd290; end
            6'd34: begin y0 = 16'd13975; slope = 10'd281; end
            6'd35: begin y0 = 16'd13694; slope = 10'd272; end
            6'd36: begin y0 = 16'd13422; slope = 10'd265; end
            6'd37: begin y0 = 16'd13157; slope = 10'd256; end
            6'd38: begin y0 = 16'd12901; slope = 10'd250; end
            6'd39: begin y0 = 16'd12651; slope = 10'd242; end
            6'd40: begin y0 = 16'd12409; slope = 10'd235; end
            6'd41: begin y0 = 16'd12174; slope = 10'd229; end
            6'd42: begin y0 = 16'd11945; slope = 10'd222; end
            6'd43: begin y0 = 16'd11723; slope = 10'd216; end
            6'd44: begin y0 = 16'd11507; slope = 10'd210; end
            6'd45: begin y0 = 16'd11297; slope = 10'd205; end
            6'd46: begin y0 = 16'd11092; slope = 10'd199; end
            6'd47: begin y0 = 16'd10893; slope = 10'd193; end
            6'd48: begin y0 = 16'd10700; slope = 10'd189; end
            6'd49: begin y0 = 16'd10511; slope = 10'd183; end
            6'd50: begin y0 = 16'd10328; slope = 10'd179; end
            6'd51: begin y0 = 16'd10149; slope = 10'd174; end
            6'd52: begin y0 = 16'd9975;  slope = 10'd170; end
            6'd53: begin y0 = 16'd9805;  slope = 10'd166; end
            6'd54: begin y0 = 16'd9639;  slope = 10'd161; end
            6'd55: begin y0 = 16'd9478;  slope = 10'd157; end
            6'd56: begin y0 = 16'd9321;  slope = 10'd154; end
            6'd57: begin y0 = 16'd9167;  slope = 10'd149; end
            6'd58: begin y0 = 16'd9018;  slope = 10'd146; end
            6'd59: begin y0 = 16'd8872;  slope = 10'd143; end
            6'd60: begin y0 = 16'd8729;  slope = 10'd139; end
            6'd61: begin y0 = 16'd8590;  slope = 10'd136; end
            6'd62: begin y0 = 16'd8454;  slope = 10'd132; end
            6'd63: begin y0 = 16'd8322;  slope = 10'd130; end
        endcase
    end
endmodule

// ----------------------------------------------------------------------------
// 64-entry 1-LUT-deep PWL ROM: f(t) = 1/t for t in [1, 2), UQ1.16
// y(t) = y0 - ((slope * frac) >> 12), max relative error 0.0074%
// ----------------------------------------------------------------------------
module cfd_pwl_recip_64 (
    input  wire [5:0]  idx,
    output reg  [16:0] y0,
    output reg  [9:0]  slope
);
    always @* begin
        case (idx)
            6'd 0: begin y0 = 17'd65536; slope = 10'd1008; end
            6'd 1: begin y0 = 17'd64528; slope = 10'd978; end
            6'd 2: begin y0 = 17'd63550; slope = 10'd948; end
            6'd 3: begin y0 = 17'd62602; slope = 10'd921; end
            6'd 4: begin y0 = 17'd61681; slope = 10'd894; end
            6'd 5: begin y0 = 17'd60787; slope = 10'd868; end
            6'd 6: begin y0 = 17'd59919; slope = 10'd844; end
            6'd 7: begin y0 = 17'd59075; slope = 10'd821; end
            6'd 8: begin y0 = 17'd58254; slope = 10'd798; end
            6'd 9: begin y0 = 17'd57456; slope = 10'd776; end
            6'd10: begin y0 = 17'd56680; slope = 10'd756; end
            6'd11: begin y0 = 17'd55924; slope = 10'd736; end
            6'd12: begin y0 = 17'd55188; slope = 10'd717; end
            6'd13: begin y0 = 17'd54471; slope = 10'd698; end
            6'd14: begin y0 = 17'd53773; slope = 10'd681; end
            6'd15: begin y0 = 17'd53092; slope = 10'd663; end
            6'd16: begin y0 = 17'd52429; slope = 10'd647; end
            6'd17: begin y0 = 17'd51782; slope = 10'd632; end
            6'd18: begin y0 = 17'd51150; slope = 10'd616; end
            6'd19: begin y0 = 17'd50534; slope = 10'd602; end
            6'd20: begin y0 = 17'd49932; slope = 10'd587; end
            6'd21: begin y0 = 17'd49345; slope = 10'd574; end
            6'd22: begin y0 = 17'd48771; slope = 10'd561; end
            6'd23: begin y0 = 17'd48210; slope = 10'd547; end
            6'd24: begin y0 = 17'd47663; slope = 10'd536; end
            6'd25: begin y0 = 17'd47127; slope = 10'd524; end
            6'd26: begin y0 = 17'd46603; slope = 10'd512; end
            6'd27: begin y0 = 17'd46091; slope = 10'd501; end
            6'd28: begin y0 = 17'd45590; slope = 10'd490; end
            6'd29: begin y0 = 17'd45100; slope = 10'd480; end
            6'd30: begin y0 = 17'd44620; slope = 10'd469; end
            6'd31: begin y0 = 17'd44151; slope = 10'd460; end
            6'd32: begin y0 = 17'd43691; slope = 10'd451; end
            6'd33: begin y0 = 17'd43240; slope = 10'd441; end
            6'd34: begin y0 = 17'd42799; slope = 10'd432; end
            6'd35: begin y0 = 17'd42367; slope = 10'd424; end
            6'd36: begin y0 = 17'd41943; slope = 10'd415; end
            6'd37: begin y0 = 17'd41528; slope = 10'd407; end
            6'd38: begin y0 = 17'd41121; slope = 10'd400; end
            6'd39: begin y0 = 17'd40721; slope = 10'd391; end
            6'd40: begin y0 = 17'd40330; slope = 10'd384; end
            6'd41: begin y0 = 17'd39946; slope = 10'd377; end
            6'd42: begin y0 = 17'd39569; slope = 10'd370; end
            6'd43: begin y0 = 17'd39199; slope = 10'd363; end
            6'd44: begin y0 = 17'd38836; slope = 10'd356; end
            6'd45: begin y0 = 17'd38480; slope = 10'd350; end
            6'd46: begin y0 = 17'd38130; slope = 10'd343; end
            6'd47: begin y0 = 17'd37787; slope = 10'd338; end
            6'd48: begin y0 = 17'd37449; slope = 10'd331; end
            6'd49: begin y0 = 17'd37118; slope = 10'd326; end
            6'd50: begin y0 = 17'd36792; slope = 10'd320; end
            6'd51: begin y0 = 17'd36472; slope = 10'd314; end
            6'd52: begin y0 = 17'd36158; slope = 10'd309; end
            6'd53: begin y0 = 17'd35849; slope = 10'd304; end
            6'd54: begin y0 = 17'd35545; slope = 10'd299; end
            6'd55: begin y0 = 17'd35246; slope = 10'd293; end
            6'd56: begin y0 = 17'd34953; slope = 10'd289; end
            6'd57: begin y0 = 17'd34664; slope = 10'd284; end
            6'd58: begin y0 = 17'd34380; slope = 10'd280; end
            6'd59: begin y0 = 17'd34100; slope = 10'd275; end
            6'd60: begin y0 = 17'd33825; slope = 10'd271; end
            6'd61: begin y0 = 17'd33554; slope = 10'd266; end
            6'd62: begin y0 = 17'd33288; slope = 10'd262; end
            6'd63: begin y0 = 17'd33026; slope = 10'd258; end
        endcase
    end
endmodule

// ----------------------------------------------------------------------------
// 64-entry 1-LUT-deep PWL ROM: f(t) = sqrt(t) for t in [1, 4), UQ2.15
// idx[5]=0: t in [1,2), idx[5]=1: t in [2,4)
// y(t) = y0 + ((slope * frac) >> 12), max relative error 0.0063%
// ----------------------------------------------------------------------------
module cfd_pwl_sqrt_64 (
    input  wire [5:0]  idx,
    output reg  [16:0] y0,
    output reg  [9:0]  slope
);
    always @* begin
        case (idx)
            6'd 0: begin y0 = 17'd32768; slope = 10'd508; end
            6'd 1: begin y0 = 17'd33276; slope = 10'd500; end
            6'd 2: begin y0 = 17'd33776; slope = 10'd494; end
            6'd 3: begin y0 = 17'd34270; slope = 10'd486; end
            6'd 4: begin y0 = 17'd34756; slope = 10'd479; end
            6'd 5: begin y0 = 17'd35235; slope = 10'd473; end
            6'd 6: begin y0 = 17'd35708; slope = 10'd467; end
            6'd 7: begin y0 = 17'd36175; slope = 10'd461; end
            6'd 8: begin y0 = 17'd36636; slope = 10'd455; end
            6'd 9: begin y0 = 17'd37091; slope = 10'd449; end
            6'd10: begin y0 = 17'd37540; slope = 10'd445; end
            6'd11: begin y0 = 17'd37985; slope = 10'd439; end
            6'd12: begin y0 = 17'd38424; slope = 10'd434; end
            6'd13: begin y0 = 17'd38858; slope = 10'd429; end
            6'd14: begin y0 = 17'd39287; slope = 10'd425; end
            6'd15: begin y0 = 17'd39712; slope = 10'd420; end
            6'd16: begin y0 = 17'd40132; slope = 10'd416; end
            6'd17: begin y0 = 17'd40548; slope = 10'd412; end
            6'd18: begin y0 = 17'd40960; slope = 10'd408; end
            6'd19: begin y0 = 17'd41368; slope = 10'd403; end
            6'd20: begin y0 = 17'd41771; slope = 10'd400; end
            6'd21: begin y0 = 17'd42171; slope = 10'd396; end
            6'd22: begin y0 = 17'd42567; slope = 10'd392; end
            6'd23: begin y0 = 17'd42959; slope = 10'd389; end
            6'd24: begin y0 = 17'd43348; slope = 10'd385; end
            6'd25: begin y0 = 17'd43733; slope = 10'd382; end
            6'd26: begin y0 = 17'd44115; slope = 10'd379; end
            6'd27: begin y0 = 17'd44494; slope = 10'd375; end
            6'd28: begin y0 = 17'd44869; slope = 10'd373; end
            6'd29: begin y0 = 17'd45242; slope = 10'd369; end
            6'd30: begin y0 = 17'd45611; slope = 10'd366; end
            6'd31: begin y0 = 17'd45977; slope = 10'd364; end
            6'd32: begin y0 = 17'd46341; slope = 10'd718; end
            6'd33: begin y0 = 17'd47059; slope = 10'd708; end
            6'd34: begin y0 = 17'd47767; slope = 10'd698; end
            6'd35: begin y0 = 17'd48465; slope = 10'd687; end
            6'd36: begin y0 = 17'd49152; slope = 10'd678; end
            6'd37: begin y0 = 17'd49830; slope = 10'd669; end
            6'd38: begin y0 = 17'd50499; slope = 10'd660; end
            6'd39: begin y0 = 17'd51159; slope = 10'd652; end
            6'd40: begin y0 = 17'd51811; slope = 10'd643; end
            6'd41: begin y0 = 17'd52454; slope = 10'd636; end
            6'd42: begin y0 = 17'd53090; slope = 10'd629; end
            6'd43: begin y0 = 17'd53719; slope = 10'd621; end
            6'd44: begin y0 = 17'd54340; slope = 10'd614; end
            6'd45: begin y0 = 17'd54954; slope = 10'd607; end
            6'd46: begin y0 = 17'd55561; slope = 10'd601; end
            6'd47: begin y0 = 17'd56162; slope = 10'd594; end
            6'd48: begin y0 = 17'd56756; slope = 10'd588; end
            6'd49: begin y0 = 17'd57344; slope = 10'd582; end
            6'd50: begin y0 = 17'd57926; slope = 10'd577; end
            6'd51: begin y0 = 17'd58503; slope = 10'd570; end
            6'd52: begin y0 = 17'd59073; slope = 10'd566; end
            6'd53: begin y0 = 17'd59639; slope = 10'd560; end
            6'd54: begin y0 = 17'd60199; slope = 10'd554; end
            6'd55: begin y0 = 17'd60753; slope = 10'd550; end
            6'd56: begin y0 = 17'd61303; slope = 10'd545; end
            6'd57: begin y0 = 17'd61848; slope = 10'd540; end
            6'd58: begin y0 = 17'd62388; slope = 10'd536; end
            6'd59: begin y0 = 17'd62924; slope = 10'd531; end
            6'd60: begin y0 = 17'd63455; slope = 10'd527; end
            6'd61: begin y0 = 17'd63982; slope = 10'd522; end
            6'd62: begin y0 = 17'd64504; slope = 10'd518; end
            6'd63: begin y0 = 17'd65022; slope = 10'd514; end
        endcase
    end
endmodule

// ----------------------------------------------------------------------------
// Shallow 2-level 32-bit MSB priority encoder (depth <= 3 LUTs)
// ----------------------------------------------------------------------------
module cfd_msb32 (
    input  wire [31:0] x,
    output wire [4:0]  pos
);
    wire [7:0]  any_g;
    wire [15:0] lo_g;
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : gen_nib
            assign any_g[g]           = |x[4*g + 3 : 4*g];
            assign lo_g[2*g +: 2]     = x[4*g + 3] ? 2'd3 :
                                        x[4*g + 2] ? 2'd2 :
                                        x[4*g + 1] ? 2'd1 : 2'd0;
        end
    endgenerate

    wire [2:0] hi = any_g[7] ? 3'd7 :
                    any_g[6] ? 3'd6 :
                    any_g[5] ? 3'd5 :
                    any_g[4] ? 3'd4 :
                    any_g[3] ? 3'd3 :
                    any_g[2] ? 3'd2 :
                    any_g[1] ? 3'd1 : 3'd0;

    wire [1:0] lo = lo_g[hi*2 +: 2];
    assign pos = {hi, lo};
endmodule

// ----------------------------------------------------------------------------
// Shallow 2-level 25-bit MSB priority encoder (depth <= 3 LUTs)
// ----------------------------------------------------------------------------
module cfd_msb25 (
    input  wire [24:0] x,
    output wire [4:0]  pos
);
    wire [31:0] x_ext = {7'd0, x};
    cfd_msb32 u_msb (.x(x_ext), .pos(pos));
endmodule

// ----------------------------------------------------------------------------
// 5th-order WENO5-JS Dual-Face Scalar Reconstructor (11-cycle pipeline)
// Computes BOTH q_left = q^L_{i+1/2} and q_right = q^R_{i-1/2} from 5-pt
// stencil (q0..q4) = (q_{i-2}, q_{i-1}, q_i, q_{i+1}, q_{i+2}).
// Shares exact Jiang-Shu smoothness indicators beta_0, beta_1, beta_2 and
// 1/(eps+beta_k)^2 across both faces. Total: 21 signed/unsigned $mul.
// ----------------------------------------------------------------------------
module cfd_weno5_scalar_dual #(
    parameter DATA_W = 24
) (
    input  wire                     clk,
    input  wire signed [DATA_W-1:0] q0,
    input  wire signed [DATA_W-1:0] q1,
    input  wire signed [DATA_W-1:0] q2,
    input  wire signed [DATA_W-1:0] q3,
    input  wire signed [DATA_W-1:0] q4,
    output reg  signed [DATA_W-1:0] q_left,
    output reg  signed [DATA_W-1:0] q_right
);
    // Exact bit-accurate divide-by-6 for signed 28-bit input (0 $mul)
    // 0xAAAAAB / 2^26 = 11184811 / 67108864 => exact on all 6*C for 24-bit C
    function signed [DATA_W-1:0] div6_sat24;
        input signed [27:0] x;
        reg signed [53:0] ex;
        reg signed [53:0] s1, s2, s3, s4, s5;
        reg signed [28:0] q;
        begin
            ex = {{26{x[27]}}, x};
            s1 = ex + (ex <<< 2);          // * 0x5
            s2 = s1 + (s1 <<< 4);          // * 0x55
            s3 = s2 + (s2 <<< 8);          // * 0x5555
            s4 = (s3 <<< 8) + s2;          // * 0x555555
            s5 = (s4 <<< 1) + ex;          // * 0xAAAAAB
            q  = (s5 + 54'sd33554432) >>> 26;
            if (q > 29'sd8388607)
                div6_sat24 = 24'sd8388607;
            else if (q < -29'sd8388608)
                div6_sat24 = -24'sd8388608;
            else
                div6_sat24 = q[23:0];
        end
    endfunction

    // Unsigned multiply by 13/12 = 1 + 1/12 (0 $mul, UQ8.24 input)
    function [32:0] mul_13_12_u;
        input [31:0] x;
        reg [49:0] ex, s1, s2, s3, s4;
        reg [31:0] d12;
        begin
            ex  = {18'd0, x};
            s1  = ex + (ex << 2);          // * 0x5
            s2  = s1 + (s1 << 4);          // * 0x55
            s3  = s2 + (s2 << 8);          // * 0x5555
            s4  = (s3 << 1) + ex;          // * 0xAAAB (1/6 * 2^18)
            d12 = s4[49:19];               // / 12
            mul_13_12_u = {1'b0, x} + {1'b0, d12};
        end
    endfunction

    // Saturate signed 27-bit Q11.16 difference to signed 26-bit Q10.16
    function signed [25:0] sat26;
        input signed [27:0] x;
        begin
            if (x > 28'sd33554431)
                sat26 = 26'sd33554431;
            else if (x < -28'sd33554432)
                sat26 = -26'sd33554432;
            else
                sat26 = x[25:0];
        end
    endfunction

    // Saturate signed 26-bit to signed 24-bit Q8.16
    function signed [23:0] sat24;
        input signed [25:0] x;
        begin
            if (x > 26'sd8388607)
                sat24 = 24'sd8388607;
            else if (x < -26'sd8388608)
                sat24 = -24'sd8388608;
            else
                sat24 = x[23:0];
        end
    endfunction

    // Sign-extended inputs (28-bit)
    wire signed [27:0] e0 = {{4{q0[23]}}, q0};
    wire signed [27:0] e1 = {{4{q1[23]}}, q1};
    wire signed [27:0] e2 = {{4{q2[23]}}, q2};
    wire signed [27:0] e3 = {{4{q3[23]}}, q3};
    wire signed [27:0] e4 = {{4{q4[23]}}, q4};

    // ------------------------------------------------------------------------
    // Stage 0: Smoothness difference terms & 6 candidate polynomials (0 $mul)
    // ------------------------------------------------------------------------
    reg signed [25:0] s0_d2_0, s0_d1_0, s0_d2_1, s0_d1_1, s0_d2_2, s0_d1_2;
    reg signed [23:0] qhp0 [0:9];
    reg signed [23:0] qhp1 [0:9];
    reg signed [23:0] qhp2 [0:9];
    reg signed [23:0] qhm0 [0:9];
    reg signed [23:0] qhm1 [0:9];
    reg signed [23:0] qhm2 [0:9];

    wire signed [27:0] w_d2_0 = e0 - (e1 <<< 1) + e2;
    wire signed [27:0] w_d1_0 = e0 - (e1 <<< 2) + ((e2 <<< 1) + e2);
    wire signed [27:0] w_d2_1 = e1 - (e2 <<< 1) + e3;
    wire signed [27:0] w_d1_1 = e1 - e3;
    wire signed [27:0] w_d2_2 = e2 - (e3 <<< 1) + e4;
    wire signed [27:0] w_d1_2 = ((e2 <<< 1) + e2) - (e3 <<< 2) + e4;

    // Candidate polynomials (multiplied by 6, then exact div6)
    wire signed [27:0] num_p0 = (e0 <<< 1) - ((e1 <<< 3) - e1) + ((e2 <<< 3) + (e2 <<< 1) + e2);
    wire signed [27:0] num_p1 = -e1 + ((e2 <<< 2) + e2) + (e3 <<< 1);
    wire signed [27:0] num_p2 = (e2 <<< 1) + ((e3 <<< 2) + e3) - e4;
    wire signed [27:0] num_m0 = (e4 <<< 1) - ((e3 <<< 3) - e3) + ((e2 <<< 3) + (e2 <<< 1) + e2);
    wire signed [27:0] num_m1 = -e3 + ((e2 <<< 2) + e2) + (e1 <<< 1);
    wire signed [27:0] num_m2 = (e2 <<< 1) + ((e1 <<< 2) + e1) - e0;

    integer st;
    always @(posedge clk) begin
        s0_d2_0 <= sat26(w_d2_0);
        s0_d1_0 <= sat26(w_d1_0);
        s0_d2_1 <= sat26(w_d2_1);
        s0_d1_1 <= sat26(w_d1_1);
        s0_d2_2 <= sat26(w_d2_2);
        s0_d1_2 <= sat26(w_d1_2);

        qhp0[0] <= div6_sat24(num_p0);
        qhp1[0] <= div6_sat24(num_p1);
        qhp2[0] <= div6_sat24(num_p2);
        qhm0[0] <= div6_sat24(num_m0);
        qhm1[0] <= div6_sat24(num_m1);
        qhm2[0] <= div6_sat24(num_m2);
        for (st = 1; st < 10; st = st + 1) begin
            qhp0[st] <= qhp0[st-1];
            qhp1[st] <= qhp1[st-1];
            qhp2[st] <= qhp2[st-1];
            qhm0[st] <= qhm0[st-1];
            qhm1[st] <= qhm1[st-1];
            qhm2[st] <= qhm2[st-1];
        end
    end

    // ------------------------------------------------------------------------
    // Stage 1: Squaring for beta_0, beta_1, beta_2 (6 signed $mul)
    // Products are non-negative 52-bit UQ20.32; shift >> 8 -> clamp UQ8.24
    // ------------------------------------------------------------------------
    wire signed [51:0] sq2_0_raw = s0_d2_0 * s0_d2_0;
    wire signed [51:0] sq1_0_raw = s0_d1_0 * s0_d1_0;
    wire signed [51:0] sq2_1_raw = s0_d2_1 * s0_d2_1;
    wire signed [51:0] sq1_1_raw = s0_d1_1 * s0_d1_1;
    wire signed [51:0] sq2_2_raw = s0_d2_2 * s0_d2_2;
    wire signed [51:0] sq1_2_raw = s0_d1_2 * s0_d1_2;

    function [31:0] sq_to_uq8_24;
        input signed [51:0] p;
        begin
            if (|p[51:40])
                sq_to_uq8_24 = 32'hFFFF_FF00;
            else
                sq_to_uq8_24 = p[39:8];
        end
    endfunction

    reg [31:0] s1_sq2_0, s1_sq1_0, s1_sq2_1, s1_sq1_1, s1_sq2_2, s1_sq1_2;
    always @(posedge clk) begin
        s1_sq2_0 <= sq_to_uq8_24(sq2_0_raw);
        s1_sq1_0 <= sq_to_uq8_24(sq1_0_raw);
        s1_sq2_1 <= sq_to_uq8_24(sq2_1_raw);
        s1_sq1_1 <= sq_to_uq8_24(sq1_1_raw);
        s1_sq2_2 <= sq_to_uq8_24(sq2_2_raw);
        s1_sq1_2 <= sq_to_uq8_24(sq1_2_raw);
    end

    // ------------------------------------------------------------------------
    // Stage 2: Combine beta_k = (13/12)*sq2_k + (1/4)*sq1_k + eps (eps=16 => ~1e-6)
    // ------------------------------------------------------------------------
    wire [33:0] b0_sum = {1'b0, mul_13_12_u(s1_sq2_0)} + {4'd0, s1_sq1_0[31:2]} + 34'd16;
    wire [33:0] b1_sum = {1'b0, mul_13_12_u(s1_sq2_1)} + {4'd0, s1_sq1_1[31:2]} + 34'd16;
    wire [33:0] b2_sum = {1'b0, mul_13_12_u(s1_sq2_2)} + {4'd0, s1_sq1_2[31:2]} + 34'd16;

    reg [31:0] s2_x0, s2_x1, s2_x2;
    always @(posedge clk) begin
        s2_x0 <= (|b0_sum[33:32]) ? 32'hFFFF_FFFF : b0_sum[31:0];
        s2_x1 <= (|b1_sum[33:32]) ? 32'hFFFF_FFFF : b1_sum[31:0];
        s2_x2 <= (|b2_sum[33:32]) ? 32'hFFFF_FFFF : b2_sum[31:0];
    end

    // ------------------------------------------------------------------------
    // Stage 3: Priority encoders (32-bit -> 5-bit exp) & min exponent
    // ------------------------------------------------------------------------
    wire [4:0] w_p0, w_p1, w_p2;
    cfd_msb32 u_msb_b0 (.x(s2_x0), .pos(w_p0));
    cfd_msb32 u_msb_b1 (.x(s2_x1), .pos(w_p1));
    cfd_msb32 u_msb_b2 (.x(s2_x2), .pos(w_p2));

    wire [4:0] w_p01  = (w_p0 < w_p1) ? w_p0 : w_p1;
    wire [4:0] w_pmin = (w_p01 < w_p2) ? w_p01 : w_p2;

    reg [31:0] s3_x0, s3_x1, s3_x2;
    reg [4:0]  s3_p0, s3_p1, s3_p2, s3_pmin;
    always @(posedge clk) begin
        s3_x0   <= s2_x0;
        s3_x1   <= s2_x1;
        s3_x2   <= s2_x2;
        s3_p0   <= w_p0;
        s3_p1   <= w_p1;
        s3_p2   <= w_p2;
        s3_pmin <= w_pmin;
    end

    // ------------------------------------------------------------------------
    // Stage 4: Normalize mantissas + 64-entry PWL ROM lookup for 1/t^2
    // ------------------------------------------------------------------------
    wire [31:0] norm0 = s3_x0 << (5'd31 - s3_p0);
    wire [31:0] norm1 = s3_x1 << (5'd31 - s3_p1);
    wire [31:0] norm2 = s3_x2 << (5'd31 - s3_p2);

    wire [15:0] rom_y0_0, rom_y0_1, rom_y0_2;
    wire [9:0]  rom_sl_0, rom_sl_1, rom_sl_2;
    cfd_pwl_inv_sq_64 u_isq0 (.idx(norm0[30:25]), .y0(rom_y0_0), .slope(rom_sl_0));
    cfd_pwl_inv_sq_64 u_isq1 (.idx(norm1[30:25]), .y0(rom_y0_1), .slope(rom_sl_1));
    cfd_pwl_inv_sq_64 u_isq2 (.idx(norm2[30:25]), .y0(rom_y0_2), .slope(rom_sl_2));

    reg [15:0] s4_y0_0, s4_y0_1, s4_y0_2;
    reg [9:0]  s4_sl_0, s4_sl_1, s4_sl_2;
    reg [11:0] s4_fr_0, s4_fr_1, s4_fr_2;
    reg [4:0]  s4_dp0, s4_dp1, s4_dp2;
    always @(posedge clk) begin
        s4_y0_0 <= rom_y0_0; s4_sl_0 <= rom_sl_0; s4_fr_0 <= norm0[24:13];
        s4_y0_1 <= rom_y0_1; s4_sl_1 <= rom_sl_1; s4_fr_1 <= norm1[24:13];
        s4_y0_2 <= rom_y0_2; s4_sl_2 <= rom_sl_2; s4_fr_2 <= norm2[24:13];
        s4_dp0  <= s3_p0 - s3_pmin;
        s4_dp1  <= s3_p1 - s3_pmin;
        s4_dp2  <= s3_p2 - s3_pmin;
    end

    // ------------------------------------------------------------------------
    // Stage 5: PWL linear interpolation for 1/t^2 (3 unsigned $mul)
    // ------------------------------------------------------------------------
    wire [21:0] interp0 = s4_sl_0 * s4_fr_0;
    wire [21:0] interp1 = s4_sl_1 * s4_fr_1;
    wire [21:0] interp2 = s4_sl_2 * s4_fr_2;

    reg [15:0] s5_y0, s5_y1, s5_y2;
    reg [4:0]  s5_dp0, s5_dp1, s5_dp2;
    always @(posedge clk) begin
        s5_y0  <= s4_y0_0 - {6'd0, interp0[21:12]};
        s5_y1  <= s4_y0_1 - {6'd0, interp1[21:12]};
        s5_y2  <= s4_y0_2 - {6'd0, interp2[21:12]};
        s5_dp0 <= s4_dp0;
        s5_dp1 <= s4_dp1;
        s5_dp2 <= s4_dp2;
    end

    // ------------------------------------------------------------------------
    // Stage 6: Exponent alignment (>> 2*dp), unnormalized alphas (d={1,6,3}),
    //          and sums Sp, Sm (0 $mul)
    // ------------------------------------------------------------------------
    wire [15:0] r0 = (|s5_dp0[4:3]) ? 16'd0 : (s5_y0 >> {s5_dp0[2:0], 1'b0});
    wire [15:0] r1 = (|s5_dp1[4:3]) ? 16'd0 : (s5_y1 >> {s5_dp1[2:0], 1'b0});
    wire [15:0] r2 = (|s5_dp2[4:3]) ? 16'd0 : (s5_y2 >> {s5_dp2[2:0], 1'b0});

    wire [18:0] w_ap0 = {3'd0, r0};
    wire [18:0] w_ap1 = {1'b0, r1, 2'b00} + {2'b00, r1, 1'b0}; // 6 * r1
    wire [18:0] w_ap2 = {2'b00, r2, 1'b0} + {3'd0, r2};        // 3 * r2
    wire [18:0] w_sp  = w_ap0 + w_ap1 + w_ap2;

    wire [18:0] w_am0 = {3'd0, r2};
    wire [18:0] w_am1 = w_ap1;                                  // 6 * r1
    wire [18:0] w_am2 = {2'b00, r0, 1'b0} + {3'd0, r0};        // 3 * r0
    wire [18:0] w_sm  = w_am0 + w_am1 + w_am2;

    reg [18:0] s6_ap0, s6_ap1, s6_sp;
    reg [18:0] s6_am0, s6_am1, s6_sm;
    always @(posedge clk) begin
        s6_ap0 <= w_ap0; s6_ap1 <= w_ap1; s6_sp <= w_sp;
        s6_am0 <= w_am0; s6_am1 <= w_am1; s6_sm <= w_sm;
    end

    // ------------------------------------------------------------------------
    // Stage 7: Normalize Sp & Sm (MSB guaranteed in [13..18]) + 1/t ROM lookup
    // ------------------------------------------------------------------------
    wire [4:0] w_psp = s6_sp[18] ? 5'd18 :
                       s6_sp[17] ? 5'd17 :
                       s6_sp[16] ? 5'd16 :
                       s6_sp[15] ? 5'd15 :
                       s6_sp[14] ? 5'd14 : 5'd13;
    wire [4:0] w_psm = s6_sm[18] ? 5'd18 :
                       s6_sm[17] ? 5'd17 :
                       s6_sm[16] ? 5'd16 :
                       s6_sm[15] ? 5'd15 :
                       s6_sm[14] ? 5'd14 : 5'd13;

    wire [18:0] norm_sp = s6_sp << (5'd18 - w_psp);
    wire [18:0] norm_sm = s6_sm << (5'd18 - w_psm);

    wire [16:0] rom_sp_y0, rom_sm_y0;
    wire [9:0]  rom_sp_sl, rom_sm_sl;
    cfd_pwl_recip_64 u_rcp_sp (.idx(norm_sp[17:12]), .y0(rom_sp_y0), .slope(rom_sp_sl));
    cfd_pwl_recip_64 u_rcp_sm (.idx(norm_sm[17:12]), .y0(rom_sm_y0), .slope(rom_sm_sl));

    reg [16:0] s7_sp_y0, s7_sm_y0;
    reg [9:0]  s7_sp_sl, s7_sm_sl;
    reg [11:0] s7_sp_fr, s7_sm_fr;
    reg [4:0]  s7_psp, s7_psm;
    reg [18:0] s7_ap0, s7_ap1, s7_am0, s7_am1;
    always @(posedge clk) begin
        s7_sp_y0 <= rom_sp_y0; s7_sp_sl <= rom_sp_sl; s7_sp_fr <= norm_sp[11:0];
        s7_sm_y0 <= rom_sm_y0; s7_sm_sl <= rom_sm_sl; s7_sm_fr <= norm_sm[11:0];
        s7_psp   <= w_psp;     s7_psm   <= w_psm;
        s7_ap0   <= s6_ap0;    s7_ap1   <= s6_ap1;
        s7_am0   <= s6_am0;    s7_am1   <= s6_am1;
    end

    // ------------------------------------------------------------------------
    // Stage 8: Interpolate 1/Sp and 1/Sm (2 unsigned $mul)
    // ------------------------------------------------------------------------
    wire [21:0] isp_mul = s7_sp_sl * s7_sp_fr;
    wire [21:0] ism_mul = s7_sm_sl * s7_sm_fr;

    reg [16:0] s8_inv_sp, s8_inv_sm;
    reg [4:0]  s8_psp, s8_psm;
    reg [18:0] s8_ap0, s8_ap1, s8_am0, s8_am1;
    always @(posedge clk) begin
        s8_inv_sp <= s7_sp_y0 - {7'd0, isp_mul[21:12]};
        s8_inv_sm <= s7_sm_y0 - {7'd0, ism_mul[21:12]};
        s8_psp    <= s7_psp;
        s8_psm    <= s7_psm;
        s8_ap0    <= s7_ap0;
        s8_ap1    <= s7_ap1;
        s8_am0    <= s7_am0;
        s8_am1    <= s7_am1;
    end

    // ------------------------------------------------------------------------
    // Stage 9: Normalized weights omega_k in UQ1.16 (exact sum = 65536) (4 $mul)
    // ------------------------------------------------------------------------
    wire [35:0] wp0_p = s8_ap0 * s8_inv_sp;
    wire [35:0] wp1_p = s8_ap1 * s8_inv_sp;
    wire [35:0] wm0_p = s8_am0 * s8_inv_sm;
    wire [35:0] wm1_p = s8_am1 * s8_inv_sm;

    function [16:0] sh_ps;
        input [35:0] prod;
        input [4:0]  ps;
        reg [22:0] shifted;
        begin
            case (ps)
                5'd13:   shifted = (prod + 36'd4096)   >> 13;
                5'd14:   shifted = (prod + 36'd8192)   >> 14;
                5'd15:   shifted = (prod + 36'd16384)  >> 15;
                5'd16:   shifted = (prod + 36'd32768)  >> 16;
                5'd17:   shifted = (prod + 36'd65536)  >> 17;
                default: shifted = (prod + 36'd131072) >> 18;
            endcase
            if (shifted > 23'd65536)
                sh_ps = 17'd65536;
            else
                sh_ps = shifted[16:0];
        end
    endfunction

    wire [16:0] wp0_c = sh_ps(wp0_p, s8_psp);
    wire [16:0] wp1_r = sh_ps(wp1_p, s8_psp);
    wire [16:0] wp_rem = 17'd65536 - wp0_c;
    wire [16:0] wp1_c = (wp1_r > wp_rem) ? wp_rem : wp1_r;
    wire [16:0] wp2_c = wp_rem - wp1_c;

    wire [16:0] wm0_c = sh_ps(wm0_p, s8_psm);
    wire [16:0] wm1_r = sh_ps(wm1_p, s8_psm);
    wire [16:0] wm_rem = 17'd65536 - wm0_c;
    wire [16:0] wm1_c = (wm1_r > wm_rem) ? wm_rem : wm1_r;
    wire [16:0] wm2_c = wm_rem - wm1_c;

    reg [16:0] s9_wp0, s9_wp1, s9_wp2;
    reg [16:0] s9_wm0, s9_wm1, s9_wm2;
    always @(posedge clk) begin
        s9_wp0 <= wp0_c; s9_wp1 <= wp1_c; s9_wp2 <= wp2_c;
        s9_wm0 <= wm0_c; s9_wm1 <= wm1_c; s9_wm2 <= wm2_c;
    end

    // ------------------------------------------------------------------------
    // Stage 10: Weighted combination sum(omega_k * qhat_k) (6 signed $mul)
    // Exact bit-for-bit preservation of uniform flow: sum(wp)*C >>> 16 == C
    // ------------------------------------------------------------------------
    wire signed [41:0] tp0 = $signed({1'b0, s9_wp0}) * qhp0[9];
    wire signed [41:0] tp1 = $signed({1'b0, s9_wp1}) * qhp1[9];
    wire signed [41:0] tp2 = $signed({1'b0, s9_wp2}) * qhp2[9];
    wire signed [41:0] sp_all = tp0 + tp1 + tp2 + 42'sd32768;

    wire signed [41:0] tm0 = $signed({1'b0, s9_wm0}) * qhm0[9];
    wire signed [41:0] tm1 = $signed({1'b0, s9_wm1}) * qhm1[9];
    wire signed [41:0] tm2 = $signed({1'b0, s9_wm2}) * qhm2[9];
    wire signed [41:0] sm_all = tm0 + tm1 + tm2 + 42'sd32768;

    always @(posedge clk) begin
        q_left  <= sat24(sp_all[41:16]);
        q_right <= sat24(sm_all[41:16]);
    end
endmodule

// ----------------------------------------------------------------------------
// 1D HLL Approximate Riemann Flux Solver (15-cycle pipeline, gamma = 1.4)
// Works identically for X-faces (mn=rhou, mt=rhov) and Y-faces (mn=rhov, mt=rhou).
// Exact HLL flux: F_HLL = F_R + a_L*(F_L - F_R) + a_U*(U_R - U_L) for S_L<0<S_R,
// F_L for S_L>=0, F_R for S_R<=0. Total: 29 $mul.
// ----------------------------------------------------------------------------
module cfd_hll_flux_1d #(
    parameter DATA_W = 24
) (
    input  wire                     clk,
    input  wire signed [DATA_W-1:0] rho_l,
    input  wire signed [DATA_W-1:0] mn_l,
    input  wire signed [DATA_W-1:0] mt_l,
    input  wire signed [DATA_W-1:0] e_l,
    input  wire signed [DATA_W-1:0] rho_r,
    input  wire signed [DATA_W-1:0] mn_r,
    input  wire signed [DATA_W-1:0] mt_r,
    input  wire signed [DATA_W-1:0] e_r,
    output reg  signed [DATA_W-1:0] f_rho,
    output reg  signed [DATA_W-1:0] f_mn,
    output reg  signed [DATA_W-1:0] f_mt,
    output reg  signed [DATA_W-1:0] f_e
);
    // Exact shift-add multiply by 0.4 = 0x666666 / 2^24 (0 $mul)
    function signed [25:0] mul_0p4;
        input signed [25:0] x;
        reg signed [50:0] ex, s1, s2, s3, s4;
        begin
            ex = {{25{x[25]}}, x};
            s1 = (ex <<< 2) + (ex <<< 1);   // * 0x6
            s2 = s1 + (s1 <<< 4);           // * 0x66
            s3 = s2 + (s2 <<< 8);           // * 0x6666
            s4 = (s3 <<< 8) + s2;           // * 0x666666
            mul_0p4 = (s4 + 51'sd8388608) >>> 24;
        end
    endfunction

    function signed [23:0] sat24_from32;
        input signed [31:0] x;
        begin
            if (x > 32'sd8388607)
                sat24_from32 = 24'sd8388607;
            else if (x < -32'sd8388608)
                sat24_from32 = -24'sd8388608;
            else
                sat24_from32 = x[23:0];
        end
    endfunction

    // Shift UQ1.16 reciprocal (y in [32768..65536]) by (16 - p) -> UQ10.16
    function [25:0] shift_recip_q10_16;
        input [16:0] y;
        input [4:0]  p;
        reg [26:0] ext;
        begin
            ext = {10'd0, y};
            case (p)
                5'd 6:   shift_recip_q10_16 = 26'h3FF_FFFF; // saturate (>= 1024)
                5'd 7:   shift_recip_q10_16 = {y[16:0], 9'd0};
                5'd 8:   shift_recip_q10_16 = {1'd0, y[16:0], 8'd0};
                5'd 9:   shift_recip_q10_16 = {2'd0, y[16:0], 7'd0};
                5'd10:   shift_recip_q10_16 = {3'd0, y[16:0], 6'd0};
                5'd11:   shift_recip_q10_16 = {4'd0, y[16:0], 5'd0};
                5'd12:   shift_recip_q10_16 = {5'd0, y[16:0], 4'd0};
                5'd13:   shift_recip_q10_16 = {6'd0, y[16:0], 3'd0};
                5'd14:   shift_recip_q10_16 = {7'd0, y[16:0], 2'd0};
                5'd15:   shift_recip_q10_16 = {8'd0, y[16:0], 1'd0};
                5'd16:   shift_recip_q10_16 = {9'd0, y[16:0]};
                5'd17:   shift_recip_q10_16 = {10'd0, (y + 17'd1) >> 1};
                5'd18:   shift_recip_q10_16 = {11'd0, (y + 17'd2) >> 2};
                5'd19:   shift_recip_q10_16 = {12'd0, (y + 17'd4) >> 3};
                5'd20:   shift_recip_q10_16 = {13'd0, (y + 17'd8) >> 4};
                5'd21:   shift_recip_q10_16 = {14'd0, (y + 17'd16) >> 5};
                5'd22:   shift_recip_q10_16 = {15'd0, (y + 17'd32) >> 6};
                5'd23:   shift_recip_q10_16 = {16'd0, (y + 17'd64) >> 7};
                default: shift_recip_q10_16 = {17'd0, (y + 17'd128) >> 8};
            endcase
        end
    endfunction

    // Shift UQ2.15 sqrt (y in [32768..65536]) by (k - 7) -> signed 24-bit Q8.16
    function signed [23:0] shift_sqrt_q8_16;
        input [16:0] y;
        input [3:0]  k;
        begin
            case (k)
                4'd3:    shift_sqrt_q8_16 = {11'd0, (y + 17'd8) >> 4};
                4'd4:    shift_sqrt_q8_16 = {10'd0, (y + 17'd4) >> 3};
                4'd5:    shift_sqrt_q8_16 = {9'd0,  (y + 17'd2) >> 2};
                4'd6:    shift_sqrt_q8_16 = {8'd0,  (y + 17'd1) >> 1};
                4'd7:    shift_sqrt_q8_16 = {7'd0,  y};
                4'd8:    shift_sqrt_q8_16 = {6'd0,  y, 1'b0};
                4'd9:    shift_sqrt_q8_16 = {5'd0,  y, 2'b00};
                4'd10:   shift_sqrt_q8_16 = {4'd0,  y, 3'b000};
                4'd11:   shift_sqrt_q8_16 = {3'd0,  y, 4'b0000};
                default: shift_sqrt_q8_16 = 24'sd1048576;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // Delay pipelines for U_L, U_R (stages 0..13) and F_L, F_R (stages 5..13)
    // ------------------------------------------------------------------------
    reg signed [23:0] ul_r [0:13], ul_mn [0:13], ul_mt [0:13], ul_e [0:13];
    reg signed [23:0] ur_r [0:13], ur_mn [0:13], ur_mt [0:13], ur_e [0:13];
    integer i;
    always @(posedge clk) begin
        ul_r[0]  <= rho_l; ul_mn[0] <= mn_l; ul_mt[0] <= mt_l; ul_e[0] <= e_l;
        ur_r[0]  <= rho_r; ur_mn[0] <= mn_r; ur_mt[0] <= mt_r; ur_e[0] <= e_r;
        for (i = 1; i < 14; i = i + 1) begin
            ul_r[i]  <= ul_r[i-1];  ul_mn[i] <= ul_mn[i-1];
            ul_mt[i] <= ul_mt[i-1]; ul_e[i]  <= ul_e[i-1];
            ur_r[i]  <= ur_r[i-1];  ur_mn[i] <= ur_mn[i-1];
            ur_mt[i] <= ur_mt[i-1]; ur_e[i]  <= ur_e[i-1];
        end
    end

    // ------------------------------------------------------------------------
    // Stage 0: Floor density >= 2^-10 (64) + 24-bit MSB priority encoder
    // ------------------------------------------------------------------------
    wire [23:0] rho_l_c = (rho_l < 24'sd64) ? 24'd64 : rho_l[23:0];
    wire [23:0] rho_r_c = (rho_r < 24'sd64) ? 24'd64 : rho_r[23:0];
    wire [4:0]  w_prl, w_prr;
    cfd_msb25 u_msb_rl (.x({1'b0, rho_l_c}), .pos(w_prl));
    cfd_msb25 u_msb_rr (.x({1'b0, rho_r_c}), .pos(w_prr));

    reg [23:0] s0_rl, s0_rr;
    reg [4:0]  s0_prl, s0_prr;
    always @(posedge clk) begin
        s0_rl  <= rho_l_c; s0_rr  <= rho_r_c;
        s0_prl <= w_prl;   s0_prr <= w_prr;
    end

    // ------------------------------------------------------------------------
    // Stage 1: Normalize rho + 64-entry PWL recip ROM
    // ------------------------------------------------------------------------
    wire [23:0] norm_rl = s0_rl << (5'd23 - s0_prl);
    wire [23:0] norm_rr = s0_rr << (5'd23 - s0_prr);
    wire [16:0] rcp_rl_y0, rcp_rr_y0;
    wire [9:0]  rcp_rl_sl, rcp_rr_sl;
    cfd_pwl_recip_64 u_rcp_rl (.idx(norm_rl[22:17]), .y0(rcp_rl_y0), .slope(rcp_rl_sl));
    cfd_pwl_recip_64 u_rcp_rr (.idx(norm_rr[22:17]), .y0(rcp_rr_y0), .slope(rcp_rr_sl));

    reg [16:0] s1_rl_y0, s1_rr_y0;
    reg [9:0]  s1_rl_sl, s1_rr_sl;
    reg [11:0] s1_rl_fr, s1_rr_fr;
    reg [4:0]  s1_prl, s1_prr;
    always @(posedge clk) begin
        s1_rl_y0 <= rcp_rl_y0; s1_rl_sl <= rcp_rl_sl; s1_rl_fr <= norm_rl[16:5]; s1_prl <= s0_prl;
        s1_rr_y0 <= rcp_rr_y0; s1_rr_sl <= rcp_rr_sl; s1_rr_fr <= norm_rr[16:5]; s1_prr <= s0_prr;
    end

    // ------------------------------------------------------------------------
    // Stage 2: Interpolate 1/rho (2 unsigned $mul) + scale to UQ10.16
    // ------------------------------------------------------------------------
    wire [21:0] irl_m = s1_rl_sl * s1_rl_fr;
    wire [21:0] irr_m = s1_rr_sl * s1_rr_fr;
    wire [16:0] irl_y = s1_rl_y0 - {7'd0, irl_m[21:12]};
    wire [16:0] irr_y = s1_rr_y0 - {7'd0, irr_m[21:12]};

    reg [25:0] s2_inv_rl, s2_inv_rr;
    reg [25:0] s3_inv_rl, s3_inv_rr;
    reg [25:0] s4_inv_rl, s4_inv_rr;
    always @(posedge clk) begin
        s2_inv_rl <= shift_recip_q10_16(irl_y, s1_prl);
        s2_inv_rr <= shift_recip_q10_16(irr_y, s1_prr);
        s3_inv_rl <= s2_inv_rl; s3_inv_rr <= s2_inv_rr;
        s4_inv_rl <= s3_inv_rl; s4_inv_rr <= s3_inv_rr;
    end

    // ------------------------------------------------------------------------
    // Stage 3: Recover primitive velocities un, ut (4 signed $mul)
    // ------------------------------------------------------------------------
    wire signed [50:0] p_unl = ul_mn[2] * $signed({1'b0, s2_inv_rl});
    wire signed [50:0] p_utl = ul_mt[2] * $signed({1'b0, s2_inv_rl});
    wire signed [50:0] p_unr = ur_mn[2] * $signed({1'b0, s2_inv_rr});
    wire signed [50:0] p_utr = ur_mt[2] * $signed({1'b0, s2_inv_rr});

    reg signed [23:0] s3_unl, s3_utl, s3_unr, s3_utr;
    reg signed [23:0] s4_unl, s4_unr;
    reg signed [23:0] s5_unl, s5_unr, s6_unl, s6_unr, s7_unl, s7_unr;
    always @(posedge clk) begin
        s3_unl <= sat24_from32((p_unl + 51'sd32768) >>> 16);
        s3_utl <= sat24_from32((p_utl + 51'sd32768) >>> 16);
        s3_unr <= sat24_from32((p_unr + 51'sd32768) >>> 16);
        s3_utr <= sat24_from32((p_utr + 51'sd32768) >>> 16);
        s4_unl <= s3_unl; s4_unr <= s3_unr;
        s5_unl <= s4_unl; s5_unr <= s4_unr;
        s6_unl <= s5_unl; s6_unr <= s5_unr;
        s7_unl <= s6_unl; s7_unr <= s6_unr;
    end

    // ------------------------------------------------------------------------
    // Stage 4: Momentum-velocity products for KE and physical fluxes (6 $mul)
    // ------------------------------------------------------------------------
    wire signed [47:0] p_mn_unl = ul_mn[3] * s3_unl;
    wire signed [47:0] p_mt_utl = ul_mt[3] * s3_utl;
    wire signed [47:0] p_mt_unl = ul_mt[3] * s3_unl;
    wire signed [47:0] p_mn_unr = ur_mn[3] * s3_unr;
    wire signed [47:0] p_mt_utr = ur_mt[3] * s3_utr;
    wire signed [47:0] p_mt_unr = ur_mt[3] * s3_unr;

    reg signed [23:0] s4_mn_unl, s4_mt_utl, s4_mt_unl;
    reg signed [23:0] s4_mn_unr, s4_mt_utr, s4_mt_unr;
    always @(posedge clk) begin
        s4_mn_unl <= sat24_from32((p_mn_unl + 48'sd32768) >>> 16);
        s4_mt_utl <= sat24_from32((p_mt_utl + 48'sd32768) >>> 16);
        s4_mt_unl <= sat24_from32((p_mt_unl + 48'sd32768) >>> 16);
        s4_mn_unr <= sat24_from32((p_mn_unr + 48'sd32768) >>> 16);
        s4_mt_utr <= sat24_from32((p_mt_utr + 48'sd32768) >>> 16);
        s4_mt_unr <= sat24_from32((p_mt_unr + 48'sd32768) >>> 16);
    end

    // ------------------------------------------------------------------------
    // Stage 5: Pressure p = 0.4*(E - KE), physical fluxes F_L/F_R, c^2 (4 $mul)
    // ------------------------------------------------------------------------
    wire signed [25:0] ke_l_sum = $signed({{2{s4_mn_unl[23]}}, s4_mn_unl}) + $signed({{2{s4_mt_utl[23]}}, s4_mt_utl});
    wire signed [25:0] ke_r_sum = $signed({{2{s4_mn_unr[23]}}, s4_mn_unr}) + $signed({{2{s4_mt_utr[23]}}, s4_mt_utr});
    wire signed [25:0] ke_l = ke_l_sum >>> 1;
    wire signed [25:0] ke_r = ke_r_sum >>> 1;
    wire signed [25:0] eint_l = $signed({{2{ul_e[4][23]}}, ul_e[4]}) - ke_l;
    wire signed [25:0] eint_r = $signed({{2{ur_e[4][23]}}, ur_e[4]}) - ke_r;
    wire signed [25:0] pl_raw = mul_0p4(eint_l);
    wire signed [25:0] pr_raw = mul_0p4(eint_r);
    wire signed [23:0] pl_c = (pl_raw < 26'sd64) ? 24'sd64 :
                              (pl_raw > 26'sd8388607) ? 24'sd8388607 : pl_raw[23:0];
    wire signed [23:0] pr_c = (pr_raw < 26'sd64) ? 24'sd64 :
                              (pr_raw > 26'sd8388607) ? 24'sd8388607 : pr_raw[23:0];

    wire signed [25:0] ep_l = $signed({{2{ul_e[4][23]}}, ul_e[4]}) + $signed({{2{pl_c[23]}}, pl_c});
    wire signed [25:0] ep_r = $signed({{2{ur_e[4][23]}}, ur_e[4]}) + $signed({{2{pr_c[23]}}, pr_c});
    wire signed [49:0] fe_l_raw = s4_unl * ep_l;
    wire signed [49:0] fe_r_raw = s4_unr * ep_r;

    // gamma * p = 1.4 * p = p + 0.4 * p (non-negative)
    wire signed [25:0] gp_l = $signed({{2{pl_c[23]}}, pl_c}) + mul_0p4($signed({{2{pl_c[23]}}, pl_c}));
    wire signed [25:0] gp_r = $signed({{2{pr_c[23]}}, pr_c}) + mul_0p4($signed({{2{pr_c[23]}}, pr_c}));
    wire [50:0] c2_l_raw = gp_l[24:0] * s4_inv_rl;
    wire [50:0] c2_r_raw = gp_r[24:0] * s4_inv_rr;

    wire [34:0] c2_l_sh = c2_l_raw[50:16];
    wire [34:0] c2_r_sh = c2_r_raw[50:16];
    wire [23:0] c2_l_c  = (|c2_l_sh[34:24]) ? 24'hFF_FFFF :
                          (c2_l_sh[23:0] < 24'd64) ? 24'd64 : c2_l_sh[23:0];
    wire [23:0] c2_r_c  = (|c2_r_sh[34:24]) ? 24'hFF_FFFF :
                          (c2_r_sh[23:0] < 24'd64) ? 24'd64 : c2_r_sh[23:0];

    reg [23:0] s5_c2l, s5_c2r;
    reg signed [23:0] fl_r [0:8], fl_mn [0:8], fl_mt [0:8], fl_e [0:8];
    reg signed [23:0] fr_r [0:8], fr_mn [0:8], fr_mt [0:8], fr_e [0:8];

    integer j;
    always @(posedge clk) begin
        s5_c2l <= c2_l_c;
        s5_c2r <= c2_r_c;

        fl_r[0]  <= ul_mn[4];
        fl_mn[0] <= sat24_from32({{8{s4_mn_unl[23]}}, s4_mn_unl} + {{8{pl_c[23]}}, pl_c});
        fl_mt[0] <= s4_mt_unl;
        fl_e[0]  <= sat24_from32((fe_l_raw + 50'sd32768) >>> 16);

        fr_r[0]  <= ur_mn[4];
        fr_mn[0] <= sat24_from32({{8{s4_mn_unr[23]}}, s4_mn_unr} + {{8{pr_c[23]}}, pr_c});
        fr_mt[0] <= s4_mt_unr;
        fr_e[0]  <= sat24_from32((fe_r_raw + 50'sd32768) >>> 16);

        for (j = 1; j < 9; j = j + 1) begin
            fl_r[j]  <= fl_r[j-1];  fl_mn[j] <= fl_mn[j-1];
            fl_mt[j] <= fl_mt[j-1]; fl_e[j]  <= fl_e[j-1];
            fr_r[j]  <= fr_r[j-1];  fr_mn[j] <= fr_mn[j-1];
            fr_mt[j] <= fr_mt[j-1]; fr_e[j]  <= fr_e[j-1];
        end
    end

    // ------------------------------------------------------------------------
    // Stage 6: Priority encoders for c2_l, c2_r
    // ------------------------------------------------------------------------
    wire [4:0] w_pcl, w_pcr;
    cfd_msb25 u_msb_cl (.x({1'b0, s5_c2l}), .pos(w_pcl));
    cfd_msb25 u_msb_cr (.x({1'b0, s5_c2r}), .pos(w_pcr));

    reg [23:0] s6_c2l, s6_c2r;
    reg [4:0]  s6_pcl, s6_pcr;
    always @(posedge clk) begin
        s6_c2l <= s5_c2l; s6_c2r <= s5_c2r;
        s6_pcl <= w_pcl;  s6_pcr <= w_pcr;
    end

    // ------------------------------------------------------------------------
    // Stage 7: Normalize c^2 for even exponent 2k + 64-entry PWL sqrt ROM
    // ------------------------------------------------------------------------
    // If p = 2k + b: shift left by (23 - p) so bit 23 is always 1;
    // idx = {b, norm[22:18]}, frac = norm[17:6].
    wire [23:0] norm_cl = s6_c2l << (5'd23 - s6_pcl);
    wire [23:0] norm_cr = s6_c2r << (5'd23 - s6_pcr);
    wire [16:0] sq_cl_y0, sq_cr_y0;
    wire [9:0]  sq_cl_sl, sq_cr_sl;
    cfd_pwl_sqrt_64 u_sq_cl (.idx({s6_pcl[0], norm_cl[22:18]}), .y0(sq_cl_y0), .slope(sq_cl_sl));
    cfd_pwl_sqrt_64 u_sq_cr (.idx({s6_pcr[0], norm_cr[22:18]}), .y0(sq_cr_y0), .slope(sq_cr_sl));

    reg [16:0] s7_cl_y0, s7_cr_y0;
    reg [9:0]  s7_cl_sl, s7_cr_sl;
    reg [11:0] s7_cl_fr, s7_cr_fr;
    reg [3:0]  s7_kcl, s7_kcr;
    always @(posedge clk) begin
        s7_cl_y0 <= sq_cl_y0; s7_cl_sl <= sq_cl_sl; s7_cl_fr <= norm_cl[17:6]; s7_kcl <= s6_pcl[4:1];
        s7_cr_y0 <= sq_cr_y0; s7_cr_sl <= sq_cr_sl; s7_cr_fr <= norm_cr[17:6]; s7_kcr <= s6_pcr[4:1];
    end

    // ------------------------------------------------------------------------
    // Stage 8: Interpolate sound speeds c_L, c_R (2 $mul) + wave speeds S_L, S_R
    // ------------------------------------------------------------------------
    wire [21:0] scl_m = s7_cl_sl * s7_cl_fr;
    wire [21:0] scr_m = s7_cr_sl * s7_cr_fr;
    wire [16:0] scl_y = s7_cl_y0 + {7'd0, scl_m[21:12]};
    wire [16:0] scr_y = s7_cr_y0 + {7'd0, scr_m[21:12]};

    wire signed [23:0] c_l = shift_sqrt_q8_16(scl_y, s7_kcl);
    wire signed [23:0] c_r = shift_sqrt_q8_16(scr_y, s7_kcr);

    wire signed [24:0] sl_l = {s7_unl[23], s7_unl} - {c_l[23], c_l};
    wire signed [24:0] sl_r = {s7_unr[23], s7_unr} - {c_r[23], c_r};
    wire signed [24:0] sr_l = {s7_unl[23], s7_unl} + {c_l[23], c_l};
    wire signed [24:0] sr_r = {s7_unr[23], s7_unr} + {c_r[23], c_r};

    wire signed [24:0] w_sl = (sl_l < sl_r) ? sl_l : sl_r;
    wire signed [24:0] w_sr = (sr_l > sr_r) ? sr_l : sr_r;
    wire signed [25:0] w_ds = {w_sr[24], w_sr} - {w_sl[24], w_sl};
    wire [24:0] w_ds_u = (w_ds < 26'sd64) ? 25'd64 :
                         (w_ds > 26'sd33554431) ? 25'd33554431 : w_ds[24:0];

    reg signed [24:0] s8_sl, s8_sr;
    reg [24:0]        s8_ds;
    reg signed [24:0] s9_sl, s9_sr, s10_sl, s10_sr, s11_sl, s11_sr;
    reg signed [24:0] s12_sl, s12_sr, s13_sl, s13_sr;
    always @(posedge clk) begin
        s8_sl  <= w_sl;   s8_sr  <= w_sr;   s8_ds <= w_ds_u;
        s9_sl  <= s8_sl;  s9_sr  <= s8_sr;
        s10_sl <= s9_sl;  s10_sr <= s9_sr;
        s11_sl <= s10_sl; s11_sr <= s10_sr;
        s12_sl <= s11_sl; s12_sr <= s11_sr;
        s13_sl <= s12_sl; s13_sr <= s12_sr;
    end

    // ------------------------------------------------------------------------
    // Stage 9: Priority encoder for dS = S_R - S_L
    // ------------------------------------------------------------------------
    wire [4:0] w_pds;
    cfd_msb25 u_msb_ds (.x(s8_ds), .pos(w_pds));

    reg [24:0] s9_ds;
    reg [4:0]  s9_pds;
    always @(posedge clk) begin
        s9_ds  <= s8_ds;
        s9_pds <= w_pds;
    end

    // ------------------------------------------------------------------------
    // Stage 10: Normalize dS + 64-entry PWL recip ROM
    // ------------------------------------------------------------------------
    wire [24:0] norm_ds = s9_ds << (5'd24 - s9_pds);
    wire [16:0] rcp_ds_y0;
    wire [9:0]  rcp_ds_sl;
    cfd_pwl_recip_64 u_rcp_ds (.idx(norm_ds[23:18]), .y0(rcp_ds_y0), .slope(rcp_ds_sl));

    reg [16:0] s10_ds_y0;
    reg [9:0]  s10_ds_sl;
    reg [11:0] s10_ds_fr;
    reg [4:0]  s10_pds;
    always @(posedge clk) begin
        s10_ds_y0 <= rcp_ds_y0; s10_ds_sl <= rcp_ds_sl;
        s10_ds_fr <= norm_ds[17:6]; s10_pds <= s9_pds;
    end

    // ------------------------------------------------------------------------
    // Stage 11: Interpolate 1/dS (1 unsigned $mul) + scale to UQ10.16
    // ------------------------------------------------------------------------
    wire [21:0] ids_m = s10_ds_sl * s10_ds_fr;
    wire [16:0] ids_y = s10_ds_y0 - {7'd0, ids_m[21:12]};

    reg [25:0] s11_inv_ds;
    always @(posedge clk) begin
        s11_inv_ds <= shift_recip_q10_16(ids_y, s10_pds);
    end

    // ------------------------------------------------------------------------
    // Stage 12: Compute a_L = S_R / (S_R - S_L) in Q8.16 (1 signed $mul)
    // ------------------------------------------------------------------------
    wire signed [51:0] al_raw = s11_sr * $signed({1'b0, s11_inv_ds});
    wire signed [35:0] al_sh  = (al_raw + 52'sd32768) >>> 16;
    wire [16:0] al_c = (al_sh < 36'sd0)     ? 17'd0 :
                       (al_sh > 36'sd65536) ? 17'd65536 : al_sh[16:0];

    reg [16:0] s12_al;
    always @(posedge clk) begin
        s12_al <= al_c;
    end

    // ------------------------------------------------------------------------
    // Stage 13: Compute a_U = S_L * a_L in Q8.16 (1 signed $mul)
    // ------------------------------------------------------------------------
    wire signed [42:0] au_raw = s12_sl * $signed({1'b0, s12_al});

    reg [16:0]        s13_al;
    reg signed [24:0] s13_au;
    always @(posedge clk) begin
        s13_al <= s12_al;
        s13_au <= (au_raw + 43'sd32768) >>> 16;
    end

    // ------------------------------------------------------------------------
    // Stage 14: Exact HLL flux mix (8 signed $mul)
    // F_HLL = F_R + a_L*(F_L - F_R) + a_U*(U_R - U_L)  when S_L < 0 < S_R
    // ------------------------------------------------------------------------
    wire signed [24:0] df_r  = {fl_r[8][23],  fl_r[8]}  - {fr_r[8][23],  fr_r[8]};
    wire signed [24:0] df_mn = {fl_mn[8][23], fl_mn[8]} - {fr_mn[8][23], fr_mn[8]};
    wire signed [24:0] df_mt = {fl_mt[8][23], fl_mt[8]} - {fr_mt[8][23], fr_mt[8]};
    wire signed [24:0] df_e  = {fl_e[8][23],  fl_e[8]}  - {fr_e[8][23],  fr_e[8]};

    wire signed [24:0] du_r  = {ur_r[13][23],  ur_r[13]}  - {ul_r[13][23],  ul_r[13]};
    wire signed [24:0] du_mn = {ur_mn[13][23], ur_mn[13]} - {ul_mn[13][23], ul_mn[13]};
    wire signed [24:0] du_mt = {ur_mt[13][23], ur_mt[13]} - {ul_mt[13][23], ul_mt[13]};
    wire signed [24:0] du_e  = {ur_e[13][23],  ur_e[13]}  - {ul_e[13][23],  ul_e[13]};

    wire signed [49:0] m_r  = $signed({1'b0, s13_al}) * df_r  + s13_au * du_r;
    wire signed [49:0] m_mn = $signed({1'b0, s13_al}) * df_mn + s13_au * du_mn;
    wire signed [49:0] m_mt = $signed({1'b0, s13_al}) * df_mt + s13_au * du_mt;
    wire signed [49:0] m_e  = $signed({1'b0, s13_al}) * df_e  + s13_au * du_e;

    wire signed [33:0] dm_r  = (m_r  + 50'sd32768) >>> 16;
    wire signed [33:0] dm_mn = (m_mn + 50'sd32768) >>> 16;
    wire signed [33:0] dm_mt = (m_mt + 50'sd32768) >>> 16;
    wire signed [33:0] dm_e  = (m_e  + 50'sd32768) >>> 16;

    wire signed [31:0] hll_r  = $signed({{8{fr_r[8][23]}},  fr_r[8]})  + dm_r[31:0];
    wire signed [31:0] hll_mn = $signed({{8{fr_mn[8][23]}}, fr_mn[8]}) + dm_mn[31:0];
    wire signed [31:0] hll_mt = $signed({{8{fr_mt[8][23]}}, fr_mt[8]}) + dm_mt[31:0];
    wire signed [31:0] hll_e  = $signed({{8{fr_e[8][23]}},  fr_e[8]})  + dm_e[31:0];

    wire sel_l = (s13_sl >= 25'sd0);
    wire sel_r = (s13_sr <= 25'sd0);

    always @(posedge clk) begin
        f_rho <= sel_l ? fl_r[8]  : (sel_r ? fr_r[8]  : sat24_from32(hll_r));
        f_mn  <= sel_l ? fl_mn[8] : (sel_r ? fr_mn[8] : sat24_from32(hll_mn));
        f_mt  <= sel_l ? fl_mt[8] : (sel_r ? fr_mt[8] : sat24_from32(hll_mt));
        f_e   <= sel_l ? fl_e[8]  : (sel_r ? fr_e[8]  : sat24_from32(hll_e));
    end
endmodule

// ----------------------------------------------------------------------------
// 2D Flux Divergence + 3-Stage SSP-RK3 Integrator (2-cycle pipeline, 8 $mul)
//   Stage 0: U1 = U^n + dt*L(U^n)
//   Stage 1: U2 = U^n + (1/4)*((U1 + dt*L(U1)) - U^n)
//   Stage 2: U^{n+1} = U^n + (2/3)*((U2 + dt*L(U2)) - U^n)
// ----------------------------------------------------------------------------
module cfd_rk3_cell_update #(
    parameter DATA_W = 24
) (
    input  wire                     clk,
    input  wire [1:0]               rk_stage,
    input  wire [15:0]              dt_dx,
    input  wire [15:0]              dt_dy,
    input  wire signed [DATA_W-1:0] uc_r, uc_u, uc_v, uc_e,
    input  wire signed [DATA_W-1:0] un_r, un_u, un_v, un_e,
    input  wire signed [DATA_W:0]   dfx_r, dfx_u, dfx_v, dfx_e,
    input  wire signed [DATA_W:0]   dgy_r, dgy_u, dgy_v, dgy_e,
    output reg  signed [DATA_W-1:0] uo_r, uo_u, uo_v, uo_e
);
    // Exact multiply by 2/3 = 4 * (1/6) = 0xAAAAAB / 2^24 (0 $mul)
    function signed [25:0] mul_2_3;
        input signed [25:0] x;
        reg signed [51:0] ex, s1, s2, s3, s4, s5;
        begin
            ex = {{26{x[25]}}, x};
            s1 = ex + (ex <<< 2);          // * 0x5
            s2 = s1 + (s1 <<< 4);          // * 0x55
            s3 = s2 + (s2 <<< 8);          // * 0x5555
            s4 = (s3 <<< 8) + s2;          // * 0x555555
            s5 = (s4 <<< 1) + ex;          // * 0xAAAAAB
            mul_2_3 = (s5 + 52'sd8388608) >>> 24;
        end
    endfunction

    function signed [23:0] sat24_pos;
        input signed [26:0] x;
        begin
            if (x < 27'sd64)
                sat24_pos = 24'sd64;
            else if (x > 27'sd8388607)
                sat24_pos = 24'sd8388607;
            else
                sat24_pos = x[23:0];
        end
    endfunction

    function signed [23:0] sat24_s;
        input signed [26:0] x;
        begin
            if (x < -27'sd8388608)
                sat24_s = -24'sd8388608;
            else if (x > 27'sd8388607)
                sat24_s = 24'sd8388607;
            else
                sat24_s = x[23:0];
        end
    endfunction

    // Stage 0: Scale flux divergences by -dt/dx and -dt/dy (8 signed $mul)
    wire signed [16:0] lx = $signed({1'b0, dt_dx});
    wire signed [16:0] ly = $signed({1'b0, dt_dy});

    wire signed [42:0] dl_r_raw = -(dfx_r * lx + dgy_r * ly);
    wire signed [42:0] dl_u_raw = -(dfx_u * lx + dgy_u * ly);
    wire signed [42:0] dl_v_raw = -(dfx_v * lx + dgy_v * ly);
    wire signed [42:0] dl_e_raw = -(dfx_e * lx + dgy_e * ly);

    reg [1:0]         s0_stage;
    reg signed [23:0] s0_uc_r, s0_uc_u, s0_uc_v, s0_uc_e;
    reg signed [23:0] s0_un_r, s0_un_u, s0_un_v, s0_un_e;
    reg signed [24:0] s0_dl_r, s0_dl_u, s0_dl_v, s0_dl_e;

    always @(posedge clk) begin
        s0_stage <= rk_stage;
        s0_uc_r  <= uc_r; s0_uc_u <= uc_u; s0_uc_v <= uc_v; s0_uc_e <= uc_e;
        s0_un_r  <= un_r; s0_un_u <= un_u; s0_un_v <= un_v; s0_un_e <= un_e;
        s0_dl_r  <= (dl_r_raw + 43'sd32768) >>> 16;
        s0_dl_u  <= (dl_u_raw + 43'sd32768) >>> 16;
        s0_dl_v  <= (dl_v_raw + 43'sd32768) >>> 16;
        s0_dl_e  <= (dl_e_raw + 43'sd32768) >>> 16;
    end

    // Stage 1: Exact Shu-Osher SSP-RK3 convex combination (0 $mul)
    wire signed [25:0] eul_r = $signed({{2{s0_uc_r[23]}}, s0_uc_r}) + $signed({s0_dl_r[24], s0_dl_r});
    wire signed [25:0] eul_u = $signed({{2{s0_uc_u[23]}}, s0_uc_u}) + $signed({s0_dl_u[24], s0_dl_u});
    wire signed [25:0] eul_v = $signed({{2{s0_uc_v[23]}}, s0_uc_v}) + $signed({s0_dl_v[24], s0_dl_v});
    wire signed [25:0] eul_e = $signed({{2{s0_uc_e[23]}}, s0_uc_e}) + $signed({s0_dl_e[24], s0_dl_e});

    wire signed [25:0] dif_r = eul_r - $signed({{2{s0_un_r[23]}}, s0_un_r});
    wire signed [25:0] dif_u = eul_u - $signed({{2{s0_un_u[23]}}, s0_un_u});
    wire signed [25:0] dif_v = eul_v - $signed({{2{s0_un_v[23]}}, s0_un_v});
    wire signed [25:0] dif_e = eul_e - $signed({{2{s0_un_e[23]}}, s0_un_e});

    wire signed [25:0] qtr_r = (dif_r + 26'sd2) >>> 2;
    wire signed [25:0] qtr_u = (dif_u + 26'sd2) >>> 2;
    wire signed [25:0] qtr_v = (dif_v + 26'sd2) >>> 2;
    wire signed [25:0] qtr_e = (dif_e + 26'sd2) >>> 2;

    wire signed [25:0] t23_r = mul_2_3(dif_r);
    wire signed [25:0] t23_u = mul_2_3(dif_u);
    wire signed [25:0] t23_v = mul_2_3(dif_v);
    wire signed [25:0] t23_e = mul_2_3(dif_e);

    wire signed [26:0] s1_r = $signed({{3{s0_un_r[23]}}, s0_un_r}) + $signed({qtr_r[25], qtr_r});
    wire signed [26:0] s1_u = $signed({{3{s0_un_u[23]}}, s0_un_u}) + $signed({qtr_u[25], qtr_u});
    wire signed [26:0] s1_v = $signed({{3{s0_un_v[23]}}, s0_un_v}) + $signed({qtr_v[25], qtr_v});
    wire signed [26:0] s1_e = $signed({{3{s0_un_e[23]}}, s0_un_e}) + $signed({qtr_e[25], qtr_e});

    wire signed [26:0] s2_r = $signed({{3{s0_un_r[23]}}, s0_un_r}) + $signed({t23_r[25], t23_r});
    wire signed [26:0] s2_u = $signed({{3{s0_un_u[23]}}, s0_un_u}) + $signed({t23_u[25], t23_u});
    wire signed [26:0] s2_v = $signed({{3{s0_un_v[23]}}, s0_un_v}) + $signed({t23_v[25], t23_v});
    wire signed [26:0] s2_e = $signed({{3{s0_un_e[23]}}, s0_un_e}) + $signed({t23_e[25], t23_e});

    wire signed [26:0] sel_r = (s0_stage == 2'd0) ? $signed({eul_r[25], eul_r}) :
                               (s0_stage == 2'd1) ? s1_r : s2_r;
    wire signed [26:0] sel_u = (s0_stage == 2'd0) ? $signed({eul_u[25], eul_u}) :
                               (s0_stage == 2'd1) ? s1_u : s2_u;
    wire signed [26:0] sel_v = (s0_stage == 2'd0) ? $signed({eul_v[25], eul_v}) :
                               (s0_stage == 2'd1) ? s1_v : s2_v;
    wire signed [26:0] sel_e = (s0_stage == 2'd0) ? $signed({eul_e[25], eul_e}) :
                               (s0_stage == 2'd1) ? s1_e : s2_e;

    always @(posedge clk) begin
        uo_r <= sat24_pos(sel_r);
        uo_u <= sat24_s(sel_u);
        uo_v <= sat24_s(sel_v);
        uo_e <= sat24_pos(sel_e);
    end
endmodule

// ============================================================================
// Top-Level Module: cfd_euler_weno5
// Default NX=64, NY=64, PAR_X=32, DATA_W=24, FRAC_W=16 -> 138 I/O pins (<140)
// ============================================================================
module cfd_euler_weno5 #(
    parameter NX     = 64,
    parameter NY     = 64,
    parameter PAR_X  = 32,
    parameter DATA_W = 24,
    parameter FRAC_W = 16
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // Narrow host load / readout interface (active when busy == 0)
    input  wire                   wr_en,
    input  wire                   rd_en,
    input  wire [$clog2(NY)-1:0]  addr_y,
    input  wire [$clog2(NX)-1:0]  addr_x,
    input  wire [1:0]             addr_var,
    input  wire [DATA_W-1:0]      wr_data,
    output reg                    rd_valid,
    output reg  [DATA_W-1:0]      rd_data,

    // Solver configuration & control
    input  wire [15:0]            cfg_dt_dx,      // UQ0.16: dt/dx
    input  wire [15:0]            cfg_dt_dy,      // UQ0.16: dt/dy
    input  wire [7:0]             cfg_n_steps,    // RK3 time steps to execute
    input  wire                   cfg_bc_periodic,// 1: periodic, 0: transmissive
    input  wire                   start,

    // Status & conservation telemetry (40-bit total_mass & total_energy via 16-bit mux)
    output wire                   busy,
    output reg                    done,
    output reg  [7:0]             steps_done,
    input  wire [2:0]             telem_sel,
    output reg  [15:0]            telem_data
);
    localparam BEATS     = NX / PAR_X;
    localparam X_W       = $clog2(NX);
    localparam Y_W       = $clog2(NY);
    localparam LANE_W    = $clog2(PAR_X);
    localparam BEAT_W    = (BEATS > 1) ? $clog2(BEATS) : 1;
    localparam MEM_D     = NY * BEATS;
    localparam MEM_AW    = $clog2(MEM_D);
    localparam CELL_W    = 4 * DATA_W;
    localparam BEAT_BITS = PAR_X * CELL_W;
    localparam ROW_W     = NX * CELL_W;
    localparam FIFO_AW   = 6;
    localparam FIFO_D    = 64;
    localparam WENO_LAT  = 11;
    localparam HLL_LAT   = 15;
    localparam RK_LAT    = 2;

    // ------------------------------------------------------------------------
    // Latched configuration & top-level FSM
    // ------------------------------------------------------------------------
    localparam [2:0] ST_IDLE        = 3'd0,
                     ST_PREFILL_REQ = 3'd1,
                     ST_PREFILL     = 3'd2,
                     ST_STREAM      = 3'd3,
                     ST_DRAIN       = 3'd4,
                     ST_STAGE_END   = 3'd5;

    reg [2:0]  state;
    reg [1:0]  rk_stage;
    reg [15:0] dt_dx_r, dt_dy_r;
    reg [7:0]  n_steps_r;
    reg        bc_per_r;

    assign busy = (state != ST_IDLE);

    // Row/beat counters
    reg signed [Y_W+1:0] ld_row;
    reg [BEAT_W-1:0]     ld_beat;
    reg [5:0]            pf_cnt;       // 0 .. 5*BEATS - 1
    reg signed [Y_W+1:0] st_row;       // -1 .. NY
    reg [BEAT_W-1:0]     st_beat;      // 0 .. BEATS - 1
    reg [2:0]            end_cnt;

    // Map signed row index to [0 .. NY-1] under periodic or transmissive BC
    function [Y_W-1:0] map_y;
        input signed [Y_W+1:0] r;
        input                  periodic;
        begin
            if (periodic) begin
                map_y = r[Y_W-1:0];
            end else begin
                if (r < 0)
                    map_y = {Y_W{1'b0}};
                else if (r >= NY)
                    map_y = NY - 1;
                else
                    map_y = r[Y_W-1:0];
            end
        end
    endfunction

    // Combine (y, beat) into MEM_AW-bit BRAM address
    wire [Y_W-1:0]    ld_y_mapped = map_y(ld_row, bc_per_r);
    wire [MEM_AW-1:0] ld_mem_addr;
    wire [MEM_AW-1:0] host_mem_addr;
    wire [LANE_W-1:0] host_lane = addr_x[LANE_W-1:0];

    generate
        if (BEATS == 1) begin : gen_addr_b1
            assign ld_mem_addr   = ld_y_mapped;
            assign host_mem_addr = addr_y;
        end else begin : gen_addr_bn
            assign ld_mem_addr   = {ld_y_mapped, ld_beat};
            assign host_mem_addr = {addr_y, addr_x[X_W-1:LANE_W]};
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Signals from RK3 stage (declared ahead for BRAM wiring)
    // ------------------------------------------------------------------------
    reg                  rk_active;
    reg  [Y_W-1:0]       rk_y_wr;
    reg  [BEAT_W-1:0]    rk_beat;
    wire [MEM_AW-1:0]    rk_rd_addr;
    generate
        if (BEATS == 1) begin : gen_rkaddr_b1
            assign rk_rd_addr = rk_y_wr;
        end else begin : gen_rkaddr_bn
            assign rk_rd_addr = {rk_y_wr, rk_beat};
        end
    endgenerate

    reg                  rk_d0_valid;
    reg  [Y_W-1:0]       rk_d0_y;
    reg  [BEAT_W-1:0]    rk_d0_beat;
    reg  [1:0]           rk_d0_stage;

    reg                  rk_p_valid [0:RK_LAT-1];
    reg  [Y_W-1:0]       rk_p_y     [0:RK_LAT-1];
    reg  [BEAT_W-1:0]    rk_p_beat  [0:RK_LAT-1];
    reg  [1:0]           rk_p_stage [0:RK_LAT-1];

    wire                 rk_out_valid = rk_p_valid[RK_LAT-1];
    wire [Y_W-1:0]       rk_out_y     = rk_p_y[RK_LAT-1];
    wire [BEAT_W-1:0]    rk_out_beat  = rk_p_beat[RK_LAT-1];
    wire [1:0]           rk_out_stage = rk_p_stage[RK_LAT-1];
    wire [MEM_AW-1:0]    rk_out_addr;
    generate
        if (BEATS == 1) begin : gen_rkoaddr_b1
            assign rk_out_addr = rk_out_y;
        end else begin : gen_rkoaddr_bn
            assign rk_out_addr = {rk_out_y, rk_out_beat};
        end
    endgenerate

    // FIFO pointers for U_curr delay matching
    reg [FIFO_AW-1:0] fifo_wr_ptr, fifo_rd_ptr;
    wire fifo_push = (state == ST_STREAM) && (st_row >= 0) && (st_row < NY);
    wire fifo_pop  = rk_active;

    // Flat packed buses for BRAM banks
    wire [BEAT_BITS-1:0] un_rdata_bus;
    wire [BEAT_BITS-1:0] u1_rdata_bus;
    wire [BEAT_BITS-1:0] u2_rdata_bus;
    wire [BEAT_BITS-1:0] fifo_rdata_bus;
    wire [BEAT_BITS-1:0] rk_out_bus;
    wire [BEAT_BITS-1:0] lb2_beat_bus;

    // Source BRAM data selected by current rk_stage
    wire [BEAT_BITS-1:0] src_bram_rdata =
        (rk_stage == 2'd0) ? un_rdata_bus :
        (rk_stage == 2'd1) ? u1_rdata_bus : u2_rdata_bus;

    // ------------------------------------------------------------------------
    // 3 Banked Synchronous BRAM Arrays (mem_un, mem_u1, mem_u2) + ucurr_fifo
    // Each lane x 4 variables has its own 1R1W synchronous BRAM (zero hazards)
    // ------------------------------------------------------------------------
    wire [MEM_AW-1:0] un_raddr =
        (state == ST_IDLE) ? host_mem_addr :
        (rk_stage == 2'd0) ? ld_mem_addr : rk_rd_addr;

    genvar gl, gv;
    generate
        for (gl = 0; gl < PAR_X; gl = gl + 1) begin : gen_bank_lane
            for (gv = 0; gv < 4; gv = gv + 1) begin : gen_bank_var
                localparam BIT_LO = gl * CELL_W + gv * DATA_W;

                wire host_we_this = (state == ST_IDLE) && wr_en &&
                                    (host_lane == gl[LANE_W-1:0]) && (addr_var == gv[1:0]);
                wire rk_un_we     = rk_out_valid && (rk_out_stage == 2'd2);
                wire un_we        = host_we_this || rk_un_we;
                wire [MEM_AW-1:0] un_waddr = host_we_this ? host_mem_addr : rk_out_addr;
                wire [DATA_W-1:0] un_wdata = host_we_this ? wr_data : rk_out_bus[BIT_LO +: DATA_W];

                cfd_sdp_bram #(.DEPTH(MEM_D), .ADDR_W(MEM_AW), .DATA_W(DATA_W)) u_mem_un (
                    .clk(clk), .we(un_we), .waddr(un_waddr), .wdata(un_wdata),
                    .raddr(un_raddr), .rdata(un_rdata_bus[BIT_LO +: DATA_W])
                );

                cfd_sdp_bram #(.DEPTH(MEM_D), .ADDR_W(MEM_AW), .DATA_W(DATA_W)) u_mem_u1 (
                    .clk(clk),
                    .we(rk_out_valid && (rk_out_stage == 2'd0)),
                    .waddr(rk_out_addr),
                    .wdata(rk_out_bus[BIT_LO +: DATA_W]),
                    .raddr(ld_mem_addr),
                    .rdata(u1_rdata_bus[BIT_LO +: DATA_W])
                );

                cfd_sdp_bram #(.DEPTH(MEM_D), .ADDR_W(MEM_AW), .DATA_W(DATA_W)) u_mem_u2 (
                    .clk(clk),
                    .we(rk_out_valid && (rk_out_stage == 2'd1)),
                    .waddr(rk_out_addr),
                    .wdata(rk_out_bus[BIT_LO +: DATA_W]),
                    .raddr(ld_mem_addr),
                    .rdata(u2_rdata_bus[BIT_LO +: DATA_W])
                );

                cfd_sdp_bram #(.DEPTH(FIFO_D), .ADDR_W(FIFO_AW), .DATA_W(DATA_W)) u_fifo_ucurr (
                    .clk(clk),
                    .we(fifo_push),
                    .waddr(fifo_wr_ptr),
                    .wdata(lb2_beat_bus[BIT_LO +: DATA_W]),
                    .raddr(fifo_rd_ptr),
                    .rdata(fifo_rdata_bus[BIT_LO +: DATA_W])
                );
            end
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Pipelined Host Readout Mux (3-cycle latency: 1 BRAM + 2 mux stages)
    // ------------------------------------------------------------------------
    reg              rd_v1, rd_v2;
    reg [LANE_W-1:0] rd_lane1, rd_lane2;
    reg [1:0]        rd_var1, rd_var2;

    localparam N_QUADS = PAR_X / 4;
    reg [DATA_W-1:0] rd_quad [0:N_QUADS-1];

    wire [DATA_W-1:0] lane_var_word [0:PAR_X-1];
    generate
        for (gl = 0; gl < PAR_X; gl = gl + 1) begin : gen_rd_var_sel
            wire [CELL_W-1:0] cell_w = un_rdata_bus[gl*CELL_W +: CELL_W];
            assign lane_var_word[gl] =
                (rd_var1 == 2'd0) ? cell_w[0*DATA_W +: DATA_W] :
                (rd_var1 == 2'd1) ? cell_w[1*DATA_W +: DATA_W] :
                (rd_var1 == 2'd2) ? cell_w[2*DATA_W +: DATA_W] :
                                    cell_w[3*DATA_W +: DATA_W];
        end
    endgenerate

    integer q_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            rd_v1    <= 1'b0;
            rd_v2    <= 1'b0;
            rd_valid <= 1'b0;
            rd_data  <= {DATA_W{1'b0}};
            rd_lane1 <= {LANE_W{1'b0}};
            rd_lane2 <= {LANE_W{1'b0}};
            rd_var1  <= 2'd0;
            rd_var2  <= 2'd0;
        end else begin
            rd_v1    <= (state == ST_IDLE) && rd_en;
            rd_lane1 <= host_lane;
            rd_var1  <= addr_var;

            rd_v2    <= rd_v1;
            rd_lane2 <= rd_lane1;
            rd_var2  <= rd_var1;
            for (q_i = 0; q_i < N_QUADS; q_i = q_i + 1) begin
                case (rd_lane1[1:0])
                    2'd0: rd_quad[q_i] <= lane_var_word[4*q_i + 0];
                    2'd1: rd_quad[q_i] <= lane_var_word[4*q_i + 1];
                    2'd2: rd_quad[q_i] <= lane_var_word[4*q_i + 2];
                    2'd3: rd_quad[q_i] <= lane_var_word[4*q_i + 3];
                endcase
            end

            rd_valid <= rd_v2;
            if (N_QUADS == 1)
                rd_data <= rd_quad[0];
            else
                rd_data <= rd_quad[rd_lane2[LANE_W-1:2]];
        end
    end

    // ------------------------------------------------------------------------
    // 5-Row Shift-Register Line Buffer (lb[0..4], each NX cells = ROW_W bits)
    // ------------------------------------------------------------------------
    reg [ROW_W-1:0] lb0, lb1, lb2, lb3, lb4;
    reg [ROW_W-1:0] lb_next;

    wire [BEAT_W-1:0] pf_beat = (BEATS == 1) ? 1'b0 : pf_cnt[BEAT_W-1:0];
    wire              lb_shift_en =
        ((state == ST_PREFILL) && (pf_beat == BEATS - 1)) ||
        ((state == ST_STREAM)  && (st_beat == BEATS - 1));
    wire              lb_stg_en =
        ((state == ST_PREFILL) && (pf_beat != BEATS - 1)) ||
        ((state == ST_STREAM)  && (st_beat != BEATS - 1));
    wire [BEAT_W-1:0] lb_stg_beat = (state == ST_PREFILL) ? pf_beat : st_beat;

    wire [ROW_W-1:0] lb_new_row;
    generate
        if (BEATS == 1) begin : gen_lb_b1
            assign lb_new_row = src_bram_rdata;
        end else begin : gen_lb_bn
            assign lb_new_row = {src_bram_rdata, lb_next[0 +: (BEATS-1)*BEAT_BITS]};
        end
    endgenerate

    integer b_i;
    always @(posedge clk) begin
        if (lb_stg_en) begin
            for (b_i = 0; b_i < BEATS; b_i = b_i + 1) begin
                if (lb_stg_beat == b_i[BEAT_W-1:0])
                    lb_next[b_i*BEAT_BITS +: BEAT_BITS] <= src_bram_rdata;
            end
        end
        if (lb_shift_en) begin
            lb0 <= lb1;
            lb1 <= lb2;
            lb2 <= lb3;
            lb3 <= lb4;
            lb4 <= lb_new_row;
        end
    end

    // Extract current beat of lb2 for ucurr_fifo push
    reg [BEAT_BITS-1:0] lb2_beat_mux;
    integer bm_i;
    always @* begin
        lb2_beat_mux = lb2[0 +: BEAT_BITS];
        for (bm_i = 0; bm_i < BEATS; bm_i = bm_i + 1) begin
            if (st_beat == bm_i[BEAT_W-1:0])
                lb2_beat_mux = lb2[bm_i*BEAT_BITS +: BEAT_BITS];
        end
    end
    assign lb2_beat_bus = lb2_beat_mux;

    // ------------------------------------------------------------------------
    // 5x5 Cross-Stencil Selection for PAR_X Parallel Lanes -> WENO5-JS
    // ------------------------------------------------------------------------
    wire [BEAT_BITS-1:0] w_ux_l, w_ux_r, w_uy_b, w_uy_t;

    // Build flat packed halo-extended horizontal row of length NX+4:
    // indices 0..NX+3 map to x = -2..NX+1
    wire [(NX+4)*CELL_W-1:0] hx_flat;
    assign hx_flat[0*CELL_W +: CELL_W]      = bc_per_r ? lb2[(NX-2)*CELL_W +: CELL_W] : lb2[0*CELL_W +: CELL_W];
    assign hx_flat[1*CELL_W +: CELL_W]      = bc_per_r ? lb2[(NX-1)*CELL_W +: CELL_W] : lb2[0*CELL_W +: CELL_W];
    assign hx_flat[2*CELL_W +: NX*CELL_W]   = lb2;
    assign hx_flat[(NX+2)*CELL_W +: CELL_W] = bc_per_r ? lb2[0*CELL_W +: CELL_W]      : lb2[(NX-1)*CELL_W +: CELL_W];
    assign hx_flat[(NX+3)*CELL_W +: CELL_W] = bc_per_r ? lb2[1*CELL_W +: CELL_W]      : lb2[(NX-1)*CELL_W +: CELL_W];

    genvar gx;
    // Instantiate PAR_X parallel lanes x 4 variables x 2 directions WENO5-JS
    generate
        for (gl = 0; gl < PAR_X; gl = gl + 1) begin : gen_weno_lane
            // Select beat for horizontal & vertical 5-point stencils
            reg [CELL_W-1:0] xq0, xq1, xq2, xq3, xq4;
            reg [CELL_W-1:0] yq0, yq1, yq2, yq3, yq4;
            integer wb;
            always @* begin
                xq0 = hx_flat[(gl + 0)*CELL_W +: CELL_W];
                xq1 = hx_flat[(gl + 1)*CELL_W +: CELL_W];
                xq2 = hx_flat[(gl + 2)*CELL_W +: CELL_W];
                xq3 = hx_flat[(gl + 3)*CELL_W +: CELL_W];
                xq4 = hx_flat[(gl + 4)*CELL_W +: CELL_W];
                yq0 = lb0[gl*CELL_W +: CELL_W];
                yq1 = lb1[gl*CELL_W +: CELL_W];
                yq2 = lb2[gl*CELL_W +: CELL_W];
                yq3 = lb3[gl*CELL_W +: CELL_W];
                yq4 = lb4[gl*CELL_W +: CELL_W];
                for (wb = 0; wb < BEATS; wb = wb + 1) begin
                    if (st_beat == wb[BEAT_W-1:0]) begin
                        xq0 = hx_flat[(wb*PAR_X + gl + 0)*CELL_W +: CELL_W];
                        xq1 = hx_flat[(wb*PAR_X + gl + 1)*CELL_W +: CELL_W];
                        xq2 = hx_flat[(wb*PAR_X + gl + 2)*CELL_W +: CELL_W];
                        xq3 = hx_flat[(wb*PAR_X + gl + 3)*CELL_W +: CELL_W];
                        xq4 = hx_flat[(wb*PAR_X + gl + 4)*CELL_W +: CELL_W];
                        yq0 = lb0[(wb*PAR_X + gl)*CELL_W +: CELL_W];
                        yq1 = lb1[(wb*PAR_X + gl)*CELL_W +: CELL_W];
                        yq2 = lb2[(wb*PAR_X + gl)*CELL_W +: CELL_W];
                        yq3 = lb3[(wb*PAR_X + gl)*CELL_W +: CELL_W];
                        yq4 = lb4[(wb*PAR_X + gl)*CELL_W +: CELL_W];
                    end
                end
            end

            for (gv = 0; gv < 4; gv = gv + 1) begin : gen_weno_var
                localparam BIT_LO = gl * CELL_W + gv * DATA_W;

                cfd_weno5_scalar_dual #(.DATA_W(DATA_W)) u_weno_x (
                    .clk     (clk),
                    .q0      (xq0[gv*DATA_W +: DATA_W]),
                    .q1      (xq1[gv*DATA_W +: DATA_W]),
                    .q2      (xq2[gv*DATA_W +: DATA_W]),
                    .q3      (xq3[gv*DATA_W +: DATA_W]),
                    .q4      (xq4[gv*DATA_W +: DATA_W]),
                    .q_left  (w_ux_l[BIT_LO +: DATA_W]),
                    .q_right (w_ux_r[BIT_LO +: DATA_W])
                );

                cfd_weno5_scalar_dual #(.DATA_W(DATA_W)) u_weno_y (
                    .clk     (clk),
                    .q0      (yq0[gv*DATA_W +: DATA_W]),
                    .q1      (yq1[gv*DATA_W +: DATA_W]),
                    .q2      (yq2[gv*DATA_W +: DATA_W]),
                    .q3      (yq3[gv*DATA_W +: DATA_W]),
                    .q4      (yq4[gv*DATA_W +: DATA_W]),
                    .q_left  (w_uy_b[BIT_LO +: DATA_W]),
                    .q_right (w_uy_t[BIT_LO +: DATA_W])
                );
            end
        end
    endgenerate

    // WENO5 metadata delay pipeline (WENO_LAT cycles)
    reg                  wp_valid [0:WENO_LAT-1];
    reg signed [Y_W+1:0] wp_row   [0:WENO_LAT-1];
    reg [BEAT_W-1:0]     wp_beat  [0:WENO_LAT-1];

    integer wi;
    always @(posedge clk) begin
        if (!rst_n || state == ST_IDLE || state == ST_PREFILL_REQ) begin
            for (wi = 0; wi < WENO_LAT; wi = wi + 1) begin
                wp_valid[wi] <= 1'b0;
                wp_row[wi]   <= {(Y_W+2){1'b0}};
                wp_beat[wi]  <= {BEAT_W{1'b0}};
            end
        end else begin
            wp_valid[0] <= (state == ST_STREAM);
            wp_row[0]   <= st_row;
            wp_beat[0]  <= st_beat;
            for (wi = 1; wi < WENO_LAT; wi = wi + 1) begin
                wp_valid[wi] <= wp_valid[wi-1];
                wp_row[wi]   <= wp_row[wi-1];
                wp_beat[wi]  <= wp_beat[wi-1];
            end
        end
    end

    wire                  w_out_valid = wp_valid[WENO_LAT-1];
    wire signed [Y_W+1:0] w_out_row   = wp_row[WENO_LAT-1];
    wire [BEAT_W-1:0]     w_out_beat  = wp_beat[WENO_LAT-1];

    // ------------------------------------------------------------------------
    // Boundary 1: WENO5 -> HLL Full-Row Ping-Pong Latch
    // ------------------------------------------------------------------------
    reg [ROW_W-1:0] stg_ux_l, stg_ux_r, stg_uy_b, stg_uy_t;
    reg [ROW_W-1:0] hll_ux_l, hll_ux_r, hll_uy_b, hll_uy_t, prev_uy_b;
    reg                  hll_active;
    reg signed [Y_W+1:0] hll_row;
    reg [BEAT_W-1:0]     hll_beat;

    wire [ROW_W-1:0] full_ux_l, full_ux_r, full_uy_b, full_uy_t;
    generate
        if (BEATS == 1) begin : gen_b1_w1
            assign full_ux_l = w_ux_l;
            assign full_ux_r = w_ux_r;
            assign full_uy_b = w_uy_b;
            assign full_uy_t = w_uy_t;
        end else begin : gen_b1_wn
            assign full_ux_l = {w_ux_l, stg_ux_l[0 +: (BEATS-1)*BEAT_BITS]};
            assign full_ux_r = {w_ux_r, stg_ux_r[0 +: (BEATS-1)*BEAT_BITS]};
            assign full_uy_b = {w_uy_b, stg_uy_b[0 +: (BEATS-1)*BEAT_BITS]};
            assign full_uy_t = {w_uy_t, stg_uy_t[0 +: (BEATS-1)*BEAT_BITS]};
        end
    endgenerate

    integer sb;
    always @(posedge clk) begin
        if (!rst_n || state == ST_IDLE || state == ST_PREFILL_REQ) begin
            hll_active <= 1'b0;
            hll_row    <= {(Y_W+2){1'b0}};
            hll_beat   <= {BEAT_W{1'b0}};
        end else begin
            // Stage non-final beats
            if (w_out_valid && (w_out_beat != BEATS - 1)) begin
                for (sb = 0; sb < BEATS; sb = sb + 1) begin
                    if (w_out_beat == sb[BEAT_W-1:0]) begin
                        stg_ux_l[sb*BEAT_BITS +: BEAT_BITS] <= w_ux_l;
                        stg_ux_r[sb*BEAT_BITS +: BEAT_BITS] <= w_ux_r;
                        stg_uy_b[sb*BEAT_BITS +: BEAT_BITS] <= w_uy_b;
                        stg_uy_t[sb*BEAT_BITS +: BEAT_BITS] <= w_uy_t;
                    end
                end
            end

            // Latch complete row on final beat
            if (w_out_valid && (w_out_beat == BEATS - 1)) begin
                hll_ux_l   <= full_ux_l;
                hll_ux_r   <= full_ux_r;
                prev_uy_b  <= hll_uy_b;
                hll_uy_b   <= full_uy_b;
                hll_uy_t   <= full_uy_t;
                hll_row    <= w_out_row;
                hll_active <= (w_out_row >= 0);
                hll_beat   <= {BEAT_W{1'b0}};
            end else if (hll_active) begin
                if (hll_beat == BEATS - 1)
                    hll_active <= 1'b0;
                else
                    hll_beat <= hll_beat + 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // PAR_X Parallel X-HLL & Y-HLL Riemann Flux Solvers + 1 Left-Wall X-HLL
    // ------------------------------------------------------------------------
    wire [BEAT_BITS-1:0] h_fx_out, h_gy_out;
    wire [CELL_W-1:0]    h_fx_wall_out;

    // 1 dedicated HLL unit for transmissive left-wall flux F(Ux_R[0])
    cfd_hll_flux_1d #(.DATA_W(DATA_W)) u_hll_x_wall (
        .clk   (clk),
        .rho_l (hll_ux_r[0*DATA_W +: DATA_W]),
        .mn_l  (hll_ux_r[1*DATA_W +: DATA_W]),
        .mt_l  (hll_ux_r[2*DATA_W +: DATA_W]),
        .e_l   (hll_ux_r[3*DATA_W +: DATA_W]),
        .rho_r (hll_ux_r[0*DATA_W +: DATA_W]),
        .mn_r  (hll_ux_r[1*DATA_W +: DATA_W]),
        .mt_r  (hll_ux_r[2*DATA_W +: DATA_W]),
        .e_r   (hll_ux_r[3*DATA_W +: DATA_W]),
        .f_rho (h_fx_wall_out[0*DATA_W +: DATA_W]),
        .f_mn  (h_fx_wall_out[1*DATA_W +: DATA_W]),
        .f_mt  (h_fx_wall_out[2*DATA_W +: DATA_W]),
        .f_e   (h_fx_wall_out[3*DATA_W +: DATA_W])
    );

    wire y_bot_ghost = (!bc_per_r) && (hll_row == 0);
    wire y_top_ghost = (!bc_per_r) && (hll_row == NY);

    generate
        for (gl = 0; gl < PAR_X; gl = gl + 1) begin : gen_hll_lane
            localparam BIT_LO = gl * CELL_W;

            reg [CELL_W-1:0] x_ul, x_ur;
            reg [CELL_W-1:0] y_ub, y_ut;
            integer hb;
            always @* begin
                x_ul = hll_ux_l[gl*CELL_W +: CELL_W];
                x_ur = ((gl == NX - 1) && !bc_per_r) ? hll_ux_l[(NX-1)*CELL_W +: CELL_W]
                                                     : hll_ux_r[((gl + 1) % NX)*CELL_W +: CELL_W];
                y_ub = y_bot_ghost ? hll_uy_t[gl*CELL_W +: CELL_W] : prev_uy_b[gl*CELL_W +: CELL_W];
                y_ut = y_top_ghost ? prev_uy_b[gl*CELL_W +: CELL_W] : hll_uy_t[gl*CELL_W +: CELL_W];
                for (hb = 0; hb < BEATS; hb = hb + 1) begin
                    if (hll_beat == hb[BEAT_W-1:0]) begin
                        x_ul = hll_ux_l[(hb*PAR_X + gl)*CELL_W +: CELL_W];
                        if ((hb*PAR_X + gl == NX - 1) && !bc_per_r)
                            x_ur = hll_ux_l[(NX-1)*CELL_W +: CELL_W];
                        else
                            x_ur = hll_ux_r[((hb*PAR_X + gl + 1) % NX)*CELL_W +: CELL_W];
                        y_ub = y_bot_ghost ? hll_uy_t[(hb*PAR_X + gl)*CELL_W +: CELL_W]
                                           : prev_uy_b[(hb*PAR_X + gl)*CELL_W +: CELL_W];
                        y_ut = y_top_ghost ? prev_uy_b[(hb*PAR_X + gl)*CELL_W +: CELL_W]
                                           : hll_uy_t[(hb*PAR_X + gl)*CELL_W +: CELL_W];
                    end
                end
            end

            // X-face HLL flux: normal = rho_u (var 1), tangential = rho_v (var 2)
            cfd_hll_flux_1d #(.DATA_W(DATA_W)) u_hll_x (
                .clk   (clk),
                .rho_l (x_ul[0*DATA_W +: DATA_W]),
                .mn_l  (x_ul[1*DATA_W +: DATA_W]),
                .mt_l  (x_ul[2*DATA_W +: DATA_W]),
                .e_l   (x_ul[3*DATA_W +: DATA_W]),
                .rho_r (x_ur[0*DATA_W +: DATA_W]),
                .mn_r  (x_ur[1*DATA_W +: DATA_W]),
                .mt_r  (x_ur[2*DATA_W +: DATA_W]),
                .e_r   (x_ur[3*DATA_W +: DATA_W]),
                .f_rho (h_fx_out[BIT_LO + 0*DATA_W +: DATA_W]),
                .f_mn  (h_fx_out[BIT_LO + 1*DATA_W +: DATA_W]),
                .f_mt  (h_fx_out[BIT_LO + 2*DATA_W +: DATA_W]),
                .f_e   (h_fx_out[BIT_LO + 3*DATA_W +: DATA_W])
            );

            // Y-face HLL flux: normal = rho_v (var 2), tangential = rho_u (var 1)
            cfd_hll_flux_1d #(.DATA_W(DATA_W)) u_hll_y (
                .clk   (clk),
                .rho_l (y_ub[0*DATA_W +: DATA_W]),
                .mn_l  (y_ub[2*DATA_W +: DATA_W]),
                .mt_l  (y_ub[1*DATA_W +: DATA_W]),
                .e_l   (y_ub[3*DATA_W +: DATA_W]),
                .rho_r (y_ut[0*DATA_W +: DATA_W]),
                .mn_r  (y_ut[2*DATA_W +: DATA_W]),
                .mt_r  (y_ut[1*DATA_W +: DATA_W]),
                .e_r   (y_ut[3*DATA_W +: DATA_W]),
                .f_rho (h_gy_out[BIT_LO + 0*DATA_W +: DATA_W]),
                .f_mn  (h_gy_out[BIT_LO + 2*DATA_W +: DATA_W]), // G_{rho_v} -> var 2
                .f_mt  (h_gy_out[BIT_LO + 1*DATA_W +: DATA_W]), // G_{rho_u} -> var 1
                .f_e   (h_gy_out[BIT_LO + 3*DATA_W +: DATA_W])
            );
        end
    endgenerate

    // HLL metadata delay pipeline (HLL_LAT cycles)
    reg                  hp_valid [0:HLL_LAT-1];
    reg signed [Y_W+1:0] hp_row   [0:HLL_LAT-1];
    reg [BEAT_W-1:0]     hp_beat  [0:HLL_LAT-1];

    integer hi;
    always @(posedge clk) begin
        if (!rst_n || state == ST_IDLE || state == ST_PREFILL_REQ) begin
            for (hi = 0; hi < HLL_LAT; hi = hi + 1) begin
                hp_valid[hi] <= 1'b0;
                hp_row[hi]   <= {(Y_W+2){1'b0}};
                hp_beat[hi]  <= {BEAT_W{1'b0}};
            end
        end else begin
            hp_valid[0] <= hll_active;
            hp_row[0]   <= hll_row;
            hp_beat[0]  <= hll_beat;
            for (hi = 1; hi < HLL_LAT; hi = hi + 1) begin
                hp_valid[hi] <= hp_valid[hi-1];
                hp_row[hi]   <= hp_row[hi-1];
                hp_beat[hi]  <= hp_beat[hi-1];
            end
        end
    end

    wire                  h_out_valid = hp_valid[HLL_LAT-1];
    wire signed [Y_W+1:0] h_out_row   = hp_row[HLL_LAT-1];
    wire [BEAT_W-1:0]     h_out_beat  = hp_beat[HLL_LAT-1];

    // ------------------------------------------------------------------------
    // Boundary 2: HLL -> RK3 Flux Divergence Computation & Row Buffer
    // ------------------------------------------------------------------------
    localparam DCELL_W = 4 * (DATA_W + 1); // 100 bits per cell (signed 25-bit diffs)
    localparam DROW_W  = NX * DCELL_W;
    localparam DBEAT_W = PAR_X * DCELL_W;

    reg [ROW_W-1:0]  stg_fx, stg_gy;
    reg [CELL_W-1:0] stg_fx_wall;
    reg [ROW_W-1:0]  prev_gy;
    reg [DROW_W-1:0] prev_dfx;
    reg [DROW_W-1:0] rk_dfx_row, rk_dgy_row;

    wire [ROW_W-1:0]  full_fx, full_gy;
    wire [CELL_W-1:0] full_fx_wall;
    generate
        if (BEATS == 1) begin : gen_b2_b1
            assign full_fx      = h_fx_out;
            assign full_gy      = h_gy_out;
            assign full_fx_wall = h_fx_wall_out;
        end else begin : gen_b2_bn
            assign full_fx      = {h_fx_out, stg_fx[0 +: (BEATS-1)*BEAT_BITS]};
            assign full_gy      = {h_gy_out, stg_gy[0 +: (BEATS-1)*BEAT_BITS]};
            assign full_fx_wall = stg_fx_wall;
        end
    endgenerate

    // Combinational row flux differences dFx[x] = Fx[x] - Fx[x-1], dGy[x] = Gy[x] - prev_gy[x]
    wire [DROW_W-1:0] full_dfx_w, full_dgy_w;
    generate
        for (gx = 0; gx < NX; gx = gx + 1) begin : gen_flux_div_x
            wire [CELL_W-1:0] fx_r_c = full_fx[gx*CELL_W +: CELL_W];
            wire [CELL_W-1:0] fx_l_c;
            if (gx == 0) begin : gen_fxl0
                assign fx_l_c = bc_per_r ? full_fx[(NX-1)*CELL_W +: CELL_W] : full_fx_wall;
            end else begin : gen_fxln
                assign fx_l_c = full_fx[(gx-1)*CELL_W +: CELL_W];
            end
            wire [CELL_W-1:0] gy_t_c = full_gy[gx*CELL_W +: CELL_W];
            wire [CELL_W-1:0] gy_b_c = prev_gy[gx*CELL_W +: CELL_W];
            for (gv = 0; gv < 4; gv = gv + 1) begin : gen_flux_div_v
                wire signed [DATA_W-1:0] fxr = fx_r_c[gv*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] fxl = fx_l_c[gv*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] gyt = gy_t_c[gv*DATA_W +: DATA_W];
                wire signed [DATA_W-1:0] gyb = gy_b_c[gv*DATA_W +: DATA_W];
                assign full_dfx_w[gx*DCELL_W + gv*(DATA_W+1) +: (DATA_W+1)] =
                    {fxr[DATA_W-1], fxr} - {fxl[DATA_W-1], fxl};
                assign full_dgy_w[gx*DCELL_W + gv*(DATA_W+1) +: (DATA_W+1)] =
                    {gyt[DATA_W-1], gyt} - {gyb[DATA_W-1], gyb};
            end
        end
    endgenerate

    integer fb;
    always @(posedge clk) begin
        if (!rst_n || state == ST_IDLE || state == ST_PREFILL_REQ) begin
            rk_active <= 1'b0;
            rk_y_wr   <= {Y_W{1'b0}};
            rk_beat   <= {BEAT_W{1'b0}};
        end else begin
            if (h_out_valid && (h_out_beat == 0))
                stg_fx_wall <= h_fx_wall_out;

            if (h_out_valid && (h_out_beat != BEATS - 1)) begin
                for (fb = 0; fb < BEATS; fb = fb + 1) begin
                    if (h_out_beat == fb[BEAT_W-1:0]) begin
                        stg_fx[fb*BEAT_BITS +: BEAT_BITS] <= h_fx_out;
                        stg_gy[fb*BEAT_BITS +: BEAT_BITS] <= h_gy_out;
                    end
                end
            end

            if (h_out_valid && (h_out_beat == BEATS - 1)) begin
                prev_dfx <= full_dfx_w;
                prev_gy  <= full_gy;
                if (h_out_row == 0) begin
                    rk_active <= 1'b0;
                end else begin
                    rk_dfx_row <= prev_dfx;
                    rk_dgy_row <= full_dgy_w;
                    rk_y_wr    <= h_out_row[Y_W-1:0] - 1'b1;
                    rk_active  <= 1'b1;
                    rk_beat    <= {BEAT_W{1'b0}};
                end
            end else if (rk_active) begin
                if (rk_beat == BEATS - 1)
                    rk_active <= 1'b0;
                else
                    rk_beat <= rk_beat + 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // RK3 Issue Register (aligns dFx/dGy with 1-cycle BRAM read of U_curr, U_n)
    // ------------------------------------------------------------------------
    reg [DBEAT_W-1:0] rk_d0_dfx, rk_d0_dgy;
    reg [DBEAT_W-1:0] rk_dfx_mux, rk_dgy_mux;
    integer rb;
    always @* begin
        rk_dfx_mux = rk_dfx_row[0 +: DBEAT_W];
        rk_dgy_mux = rk_dgy_row[0 +: DBEAT_W];
        for (rb = 0; rb < BEATS; rb = rb + 1) begin
            if (rk_beat == rb[BEAT_W-1:0]) begin
                rk_dfx_mux = rk_dfx_row[rb*DBEAT_W +: DBEAT_W];
                rk_dgy_mux = rk_dgy_row[rb*DBEAT_W +: DBEAT_W];
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n || state == ST_IDLE || state == ST_PREFILL_REQ) begin
            rk_d0_valid <= 1'b0;
            rk_d0_y     <= {Y_W{1'b0}};
            rk_d0_beat  <= {BEAT_W{1'b0}};
            rk_d0_stage <= 2'd0;
            rk_p_valid[0] <= 1'b0; rk_p_valid[1] <= 1'b0;
            rk_p_y[0]     <= {Y_W{1'b0}}; rk_p_y[1] <= {Y_W{1'b0}};
            rk_p_beat[0]  <= {BEAT_W{1'b0}}; rk_p_beat[1] <= {BEAT_W{1'b0}};
            rk_p_stage[0] <= 2'd0; rk_p_stage[1] <= 2'd0;
        end else begin
            rk_d0_valid <= rk_active;
            rk_d0_y     <= rk_y_wr;
            rk_d0_beat  <= rk_beat;
            rk_d0_stage <= rk_stage;
            rk_d0_dfx   <= rk_dfx_mux;
            rk_d0_dgy   <= rk_dgy_mux;

            rk_p_valid[0] <= rk_d0_valid;
            rk_p_y[0]     <= rk_d0_y;
            rk_p_beat[0]  <= rk_d0_beat;
            rk_p_stage[0] <= rk_d0_stage;

            rk_p_valid[1] <= rk_p_valid[0];
            rk_p_y[1]     <= rk_p_y[0];
            rk_p_beat[1]  <= rk_p_beat[0];
            rk_p_stage[1] <= rk_p_stage[0];
        end
    end

    // Instantiate PAR_X parallel SSP-RK3 cell updaters
    wire [BEAT_BITS-1:0] rk_un_in = (rk_d0_stage == 2'd0) ? fifo_rdata_bus : un_rdata_bus;
    generate
        for (gl = 0; gl < PAR_X; gl = gl + 1) begin : gen_rk3_lane
            localparam BLO  = gl * CELL_W;
            localparam DBLO = gl * DCELL_W;

            cfd_rk3_cell_update #(.DATA_W(DATA_W)) u_rk3 (
                .clk      (clk),
                .rk_stage (rk_d0_stage),
                .dt_dx    (dt_dx_r),
                .dt_dy    (dt_dy_r),
                .uc_r     (fifo_rdata_bus[BLO + 0*DATA_W +: DATA_W]),
                .uc_u     (fifo_rdata_bus[BLO + 1*DATA_W +: DATA_W]),
                .uc_v     (fifo_rdata_bus[BLO + 2*DATA_W +: DATA_W]),
                .uc_e     (fifo_rdata_bus[BLO + 3*DATA_W +: DATA_W]),
                .un_r     (rk_un_in[BLO + 0*DATA_W +: DATA_W]),
                .un_u     (rk_un_in[BLO + 1*DATA_W +: DATA_W]),
                .un_v     (rk_un_in[BLO + 2*DATA_W +: DATA_W]),
                .un_e     (rk_un_in[BLO + 3*DATA_W +: DATA_W]),
                .dfx_r    (rk_d0_dfx[DBLO + 0*(DATA_W+1) +: (DATA_W+1)]),
                .dfx_u    (rk_d0_dfx[DBLO + 1*(DATA_W+1) +: (DATA_W+1)]),
                .dfx_v    (rk_d0_dfx[DBLO + 2*(DATA_W+1) +: (DATA_W+1)]),
                .dfx_e    (rk_d0_dfx[DBLO + 3*(DATA_W+1) +: (DATA_W+1)]),
                .dgy_r    (rk_d0_dgy[DBLO + 0*(DATA_W+1) +: (DATA_W+1)]),
                .dgy_u    (rk_d0_dgy[DBLO + 1*(DATA_W+1) +: (DATA_W+1)]),
                .dgy_v    (rk_d0_dgy[DBLO + 2*(DATA_W+1) +: (DATA_W+1)]),
                .dgy_e    (rk_d0_dgy[DBLO + 3*(DATA_W+1) +: (DATA_W+1)]),
                .uo_r     (rk_out_bus[BLO + 0*DATA_W +: DATA_W]),
                .uo_u     (rk_out_bus[BLO + 1*DATA_W +: DATA_W]),
                .uo_v     (rk_out_bus[BLO + 2*DATA_W +: DATA_W]),
                .uo_e     (rk_out_bus[BLO + 3*DATA_W +: DATA_W])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Pipelined Mass & Total Energy Conservation Telemetry (Stage 2 writes)
    // ------------------------------------------------------------------------
    reg [N_QUADS*26-1:0] t0_mass_flat;
    reg [N_QUADS*26-1:0] t0_ener_flat;
    reg                  t0_valid, t1_valid;
    reg signed [31:0]    t1_mass, t1_ener;
    reg signed [39:0]    total_mass_acc, total_energy_acc;
    reg signed [39:0]    total_mass_r, total_energy_r;

    integer ti;
    reg signed [31:0] sum_m_comb, sum_e_comb;
    reg signed [25:0] tm_q, te_q;
    always @* begin
        sum_m_comb = 32'sd0;
        sum_e_comb = 32'sd0;
        for (ti = 0; ti < N_QUADS; ti = ti + 1) begin
            tm_q = t0_mass_flat[ti*26 +: 26];
            te_q = t0_ener_flat[ti*26 +: 26];
            sum_m_comb = sum_m_comb + {{6{tm_q[25]}}, tm_q};
            sum_e_comb = sum_e_comb + {{6{te_q[25]}}, te_q};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            t0_valid         <= 1'b0;
            t1_valid         <= 1'b0;
            t1_mass          <= 32'sd0;
            t1_ener          <= 32'sd0;
            total_mass_acc   <= 40'sd0;
            total_energy_acc <= 40'sd0;
            total_mass_r     <= 40'sd0;
            total_energy_r   <= 40'sd0;
            t0_mass_flat     <= {(N_QUADS*26){1'b0}};
            t0_ener_flat     <= {(N_QUADS*26){1'b0}};
        end else begin
            t0_valid <= rk_out_valid && (rk_out_stage == 2'd2);
            for (ti = 0; ti < N_QUADS; ti = ti + 1) begin
                t0_mass_flat[ti*26 +: 26] <=
                    {{2{rk_out_bus[(4*ti+0)*CELL_W + DATA_W-1]}}, rk_out_bus[(4*ti+0)*CELL_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+1)*CELL_W + DATA_W-1]}}, rk_out_bus[(4*ti+1)*CELL_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+2)*CELL_W + DATA_W-1]}}, rk_out_bus[(4*ti+2)*CELL_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+3)*CELL_W + DATA_W-1]}}, rk_out_bus[(4*ti+3)*CELL_W +: DATA_W]};
                t0_ener_flat[ti*26 +: 26] <=
                    {{2{rk_out_bus[(4*ti+0)*CELL_W + 3*DATA_W + DATA_W-1]}}, rk_out_bus[(4*ti+0)*CELL_W + 3*DATA_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+1)*CELL_W + 3*DATA_W + DATA_W-1]}}, rk_out_bus[(4*ti+1)*CELL_W + 3*DATA_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+2)*CELL_W + 3*DATA_W + DATA_W-1]}}, rk_out_bus[(4*ti+2)*CELL_W + 3*DATA_W +: DATA_W]} +
                    {{2{rk_out_bus[(4*ti+3)*CELL_W + 3*DATA_W + DATA_W-1]}}, rk_out_bus[(4*ti+3)*CELL_W + 3*DATA_W +: DATA_W]};
            end

            t1_valid <= t0_valid;
            t1_mass  <= sum_m_comb;
            t1_ener  <= sum_e_comb;

            if (state == ST_PREFILL_REQ && rk_stage == 2'd2) begin
                total_mass_acc   <= 40'sd0;
                total_energy_acc <= 40'sd0;
            end else if (t1_valid) begin
                total_mass_acc   <= total_mass_acc   + {{8{t1_mass[31]}}, t1_mass};
                total_energy_acc <= total_energy_acc + {{8{t1_ener[31]}}, t1_ener};
            end

            if (state == ST_STAGE_END && rk_stage == 2'd2 && end_cnt == 3'd3) begin
                total_mass_r   <= total_mass_acc;
                total_energy_r <= total_energy_acc;
            end
        end
    end

    always @* begin
        case (telem_sel)
            3'd0:    telem_data = total_mass_r[15:0];
            3'd1:    telem_data = total_mass_r[31:16];
            3'd2:    telem_data = {8'd0, total_mass_r[39:32]};
            3'd3:    telem_data = total_energy_r[15:0];
            3'd4:    telem_data = total_energy_r[31:16];
            3'd5:    telem_data = {8'd0, total_energy_r[39:32]};
            default: telem_data = 16'd0;
        endcase
    end

    // ------------------------------------------------------------------------
    // Main Control FSM
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            rk_stage    <= 2'd0;
            dt_dx_r     <= 16'd0;
            dt_dy_r     <= 16'd0;
            n_steps_r   <= 8'd0;
            bc_per_r    <= 1'b0;
            done        <= 1'b0;
            steps_done  <= 8'd0;
            ld_row      <= {(Y_W+2){1'b0}};
            ld_beat     <= {BEAT_W{1'b0}};
            pf_cnt      <= 6'd0;
            st_row      <= {(Y_W+2){1'b0}};
            st_beat     <= {BEAT_W{1'b0}};
            end_cnt     <= 3'd0;
            fifo_wr_ptr <= {FIFO_AW{1'b0}};
            fifo_rd_ptr <= {FIFO_AW{1'b0}};
        end else begin
            // Update FIFO pointers
            if (state == ST_PREFILL_REQ) begin
                fifo_wr_ptr <= {FIFO_AW{1'b0}};
                fifo_rd_ptr <= {FIFO_AW{1'b0}};
            end else begin
                if (fifo_push)
                    fifo_wr_ptr <= fifo_wr_ptr + 1'b1;
                if (fifo_pop)
                    fifo_rd_ptr <= fifo_rd_ptr + 1'b1;
            end

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        done       <= 1'b0;
                        steps_done <= 8'd0;
                        dt_dx_r    <= cfg_dt_dx;
                        dt_dy_r    <= cfg_dt_dy;
                        n_steps_r  <= cfg_n_steps;
                        bc_per_r   <= cfg_bc_periodic;
                        rk_stage   <= 2'd0;
                        if (cfg_n_steps == 8'd0) begin
                            done <= 1'b1;
                        end else begin
                            ld_row  <= -3;
                            ld_beat <= {BEAT_W{1'b0}};
                            state   <= ST_PREFILL_REQ;
                        end
                    end
                end

                ST_PREFILL_REQ: begin
                    // First BRAM read (-3, 0) is issued on this cycle; advance ld cursor
                    if (ld_beat == BEATS - 1) begin
                        ld_beat <= {BEAT_W{1'b0}};
                        ld_row  <= ld_row + 2'sd1;
                    end else begin
                        ld_beat <= ld_beat + 1'b1;
                    end
                    pf_cnt <= 6'd0;
                    state  <= ST_PREFILL;
                end

                ST_PREFILL: begin
                    if (ld_beat == BEATS - 1) begin
                        ld_beat <= {BEAT_W{1'b0}};
                        ld_row  <= ld_row + 2'sd1;
                    end else begin
                        ld_beat <= ld_beat + 1'b1;
                    end

                    if (pf_cnt == (5 * BEATS - 1)) begin
                        st_row  <= -1;
                        st_beat <= {BEAT_W{1'b0}};
                        state   <= ST_STREAM;
                    end else begin
                        pf_cnt <= pf_cnt + 1'b1;
                    end
                end

                ST_STREAM: begin
                    if (ld_beat == BEATS - 1) begin
                        ld_beat <= {BEAT_W{1'b0}};
                        ld_row  <= ld_row + 2'sd1;
                    end else begin
                        ld_beat <= ld_beat + 1'b1;
                    end

                    if (st_beat == BEATS - 1) begin
                        st_beat <= {BEAT_W{1'b0}};
                        if (st_row == NY) begin
                            state <= ST_DRAIN;
                        end else begin
                            st_row <= st_row + 2'sd1;
                        end
                    end else begin
                        st_beat <= st_beat + 1'b1;
                    end
                end

                ST_DRAIN: begin
                    if (rk_out_valid && (rk_out_y == NY - 1) && (rk_out_beat == BEATS - 1)) begin
                        end_cnt <= 3'd0;
                        state   <= ST_STAGE_END;
                    end
                end

                ST_STAGE_END: begin
                    if (end_cnt == 3'd4) begin
                        if (rk_stage < 2'd2) begin
                            rk_stage <= rk_stage + 2'd1;
                            ld_row   <= -3;
                            ld_beat  <= {BEAT_W{1'b0}};
                            state    <= ST_PREFILL_REQ;
                        end else begin
                            steps_done <= steps_done + 8'd1;
                            if (steps_done + 8'd1 == n_steps_r) begin
                                done  <= 1'b1;
                                state <= ST_IDLE;
                            end else begin
                                rk_stage <= 2'd0;
                                ld_row   <= -3;
                                ld_beat  <= {BEAT_W{1'b0}};
                                state    <= ST_PREFILL_REQ;
                            end
                        end
                    end else begin
                        end_cnt <= end_cnt + 3'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
