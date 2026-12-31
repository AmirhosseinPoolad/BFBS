// =============================================================================
// tb_demo_shader.sv
// Self-contained RTL 3D ray-tracing shader demo for simt_gpu.
//
// Instantiates the unmodified `simt_gpu` RTL (CORES=1, LANES=8, WARPS=16,
// IDEPTH=512, SLINES=16, SDEPTH=16, GBANKS=4, GLINES=128 -> 4096-word global
// memory) and executes an authentic 280-instruction FP32 3D ray-tracing kernel
// in simt_gpu's real 64-bit ISA:
//   - Analytic ray-sphere intersection with FRSQ + Newton-Raphson refinement
//   - True SIMT divergent control flow (SSY / BRA / SYNC) for sphere hit vs
//     perspective checkerboard floor vs sunset sky + sun disk
//   - Real chrome reflection of both the checkerboard floor and sky gradient
//     on the orbiting metallic sphere, Fresnel rim lighting, and Blinn-Phong
//     16th-power specular highlight
//   - Real ray-traced cast shadow of the sphere onto the checkerboard floor
//     and atmospheric horizon distance fog (FRCP + Newton-Raphson)
//   - Dynamic sphere & directional sun orbit passed via kernel arguments
//     (h_sel=2, h_addr=4..7 -> S2R special registers 8..15)
//   - Rendered 64x64 RGB pixels written via STG into GPU global memory and
//     read back through the host port (h_sel=1) to write 24-bit BMPs.
//
// Writes native 64x64 24-bit BMPs into cwd: simt_frame_00.bmp .. simt_frame_07.bmp.
// Supports parallel single-frame execution via +FRAME=<k> +N_FRAMES=<N>
// (default FRAME=0, N_FRAMES=8; pass +ALL=1 to render all frames sequentially).
//
// Usage (from repo root):
//   iverilog -g2012 -I benchmarks/simt_gpu -o /tmp/demo_simt.vvp \
//     benchmarks/simt_gpu/tb_demo_shader.sv \
//     benchmarks/simt_gpu/simt_gpu.sv
//   mkdir -p demos/simt_gpu
//   (cd demos/simt_gpu && seq 0 7 | xargs -P 8 -I{} vvp -n /tmp/demo_simt.vvp +FRAME={} +N_FRAMES=8)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_shader;
    localparam int  CORES  = 1;
    localparam int  LANES  = 8;
    localparam int  WARPS  = 16;
    localparam int  IDEPTH = 512;
    localparam int  SLINES = 16;
    localparam int  SDEPTH = 16;
    localparam int  GBANKS = 4;
    localparam int  GLINES = 128; // 4 * 128 * 8 = 4096 words (64x64 packed RGB)

    localparam int  IMG_W  = 64;
    localparam int  IMG_H  = 64;
    localparam int  NPIX   = IMG_W * IMG_H;
    localparam real PI     = 3.14159265358979323846;

    // simt_gpu ISA opcodes
    localparam logic [5:0]
        OP_NOP   = 6'd0,  OP_EXIT = 6'd1,  OP_BRA  = 6'd2,  OP_SSY  = 6'd3,
        OP_SYNC  = 6'd4,  OP_BAR  = 6'd5,  OP_MOV  = 6'd8,  OP_S2R  = 6'd9,
        OP_SEL   = 6'd10, OP_ADD  = 6'd16, OP_SUB  = 6'd17, OP_AND  = 6'd18,
        OP_OR    = 6'd19, OP_XOR  = 6'd20, OP_SHL  = 6'd21, OP_SHR  = 6'd22,
        OP_ISET  = 6'd27, OP_FMA  = 6'd32, OP_FADD = 6'd33, OP_FMUL = 6'd34,
        OP_FMIN  = 6'd35, OP_FMAX = 6'd36, OP_FSET = 6'd37, OP_I2F  = 6'd38,
        OP_F2I   = 6'd39, OP_FRCP = 6'd40, OP_FRSQ = 6'd41, OP_STG  = 6'd49;

    // Relation codes for ISET / FSET
    localparam logic [2:0]
        REL_EQ = 3'd0, REL_NE = 3'd1, REL_LT = 3'd2, REL_LE = 3'd3;

    logic        clk = 1'b0;
    logic        rst = 1'b1;
    logic        h_valid = 1'b0;
    logic        h_ready;
    logic        h_write = 1'b0;
    logic [1:0]  h_sel   = 2'd0;
    logic [31:0] h_addr  = 32'd0;
    logic [63:0] h_wdata = 64'd0;
    logic        r_valid;
    logic [63:0] r_data;
    logic        busy;
    logic [2:0]  err;

    simt_gpu #(
        .CORES (CORES),
        .LANES (LANES),
        .WARPS (WARPS),
        .IDEPTH(IDEPTH),
        .SLINES(SLINES),
        .SDEPTH(SDEPTH),
        .GBANKS(GBANKS),
        .GLINES(GLINES)
    ) dut (
        .clk    (clk),
        .rst    (rst),
        .h_valid(h_valid),
        .h_ready(h_ready),
        .h_write(h_write),
        .h_sel  (h_sel),
        .h_addr (h_addr),
        .h_wdata(h_wdata),
        .r_valid(r_valid),
        .r_data (r_data),
        .busy   (busy),
        .err    (err)
    );

    always #5 clk = ~clk;

    // Portable IEEE-754 binary64 -> binary32 bit encoder (round-to-nearest-even)
    function automatic logic [31:0] f32(input real val);
        logic [63:0] b64;
        logic        sgn;
        int          exp64, exp32;
        logic [51:0] f64;
        logic [23:0] mant;
        logic        round_up;
        begin
            b64   = $realtobits(val);
            sgn   = b64[63];
            exp64 = int'(b64[62:52]);
            f64   = b64[51:0];
            if (exp64 == 0) begin
                f32 = {sgn, 31'd0};
            end else begin
                exp32 = exp64 - 1023 + 127;
                if (exp32 <= 0) begin
                    f32 = {sgn, 31'd0};
                end else if (exp32 >= 255) begin
                    f32 = {sgn, 8'hFF, 23'd0};
                end else begin
                    round_up = f64[28] && ((f64[27:0] != 28'd0) || f64[29]);
                    mant     = {1'b0, f64[51:29]} + {23'd0, round_up};
                    if (mant[23]) begin
                        exp32 = exp32 + 1;
                        mant  = 24'd0;
                    end
                    f32 = {sgn, exp32[7:0], mant[22:0]};
                end
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Mini-assembler for simt_gpu 64-bit ISA
    //   [63:58] op [57] gd [56] gi [55:54] gp [53:49] rd [48:44] ra [43:39] rb
    //   [38:34] rc [33] b_is_imm [32] 0 [31:0] imm
    // -------------------------------------------------------------------------
    logic [63:0] prog [0:IDEPTH-1];
    int          pc_len;

    function automatic logic [63:0] enc_raw(
        input logic [5:0]  op,
        input logic        gd, gi,
        input logic [1:0]  gp,
        input int          rd, ra, rb, rc,
        input logic        bi,
        input logic [31:0] im
    );
        enc_raw = {op, gd, gi, gp, 5'(rd), 5'(ra), 5'(rb), 5'(rc), bi, 1'b0, im};
    endfunction

    task automatic emit_word(input logic [63:0] w);
        begin
            prog[pc_len] = w;
            pc_len = pc_len + 1;
        end
    endtask

    task automatic e_s2r(input int rd, input int sr);
        emit_word(enc_raw(OP_S2R, 0,0,0, rd, 0, 0, 0, 0, 32'(sr)));
    endtask
    task automatic e_mov_i(input int rd, input logic [31:0] im);
        emit_word(enc_raw(OP_MOV, 0,0,0, rd, 0, 0, 0, 1, im));
    endtask
    task automatic e_alu_r(input logic [5:0] op, input int rd, input int ra, input int rb);
        emit_word(enc_raw(op, 0,0,0, rd, ra, rb, 0, 0, 32'd0));
    endtask
    task automatic e_alu_i(input logic [5:0] op, input int rd, input int ra, input logic [31:0] im);
        emit_word(enc_raw(op, 0,0,0, rd, ra, 0, 0, 1, im));
    endtask
    task automatic e_un(input logic [5:0] op, input int rd, input int ra);
        emit_word(enc_raw(op, 0,0,0, rd, ra, 0, 0, 0, 32'd0));
    endtask
    task automatic e_fma_r(input int rd, input int ra, input int rb, input int rc);
        emit_word(enc_raw(OP_FMA, 0,0,0, rd, ra, rb, rc, 0, 32'd0));
    endtask
    task automatic e_fma_i(input int rd, input int ra, input logic [31:0] imb, input int rc);
        emit_word(enc_raw(OP_FMA, 0,0,0, rd, ra, 0, rc, 1, imb));
    endtask
    task automatic e_fset_i(input int pd, input int ra, input logic [2:0] rel, input logic [31:0] im);
        emit_word(enc_raw(OP_FSET, 0,0,0, pd, ra, 0, int'(rel), 1, im));
    endtask
    task automatic e_iset_i(input int pd, input int ra, input logic [2:0] rel, input logic [31:0] im);
        emit_word(enc_raw(OP_ISET, 0,0,0, pd, ra, 0, int'(rel), 1, im));
    endtask
    task automatic e_sel_r(input int rd, input int p, input int ra, input int rb);
        emit_word(enc_raw(OP_SEL, 0,0,0, rd, ra, rb, p, 0, 32'd0));
    endtask
    task automatic e_sel_i(input int rd, input int p, input int ra, input logic [31:0] imb);
        emit_word(enc_raw(OP_SEL, 0,0,0, rd, ra, 0, p, 1, imb));
    endtask
    task automatic e_sel_rg(input int rd, input int p, input int ra, input int rb, input logic gi, input logic [1:0] gp);
        emit_word(enc_raw(OP_SEL, 1,gi,gp, rd, ra, rb, p, 0, 32'd0));
    endtask
    task automatic e_ssy_slot(output int slot);
        begin
            slot = pc_len;
            emit_word(enc_raw(OP_SSY, 0,0,0, 0, 0, 0, 0, 0, 32'd0));
        end
    endtask
    task automatic e_bra_slot(output int slot, input logic gi, input logic [1:0] gp);
        begin
            slot = pc_len;
            emit_word(enc_raw(OP_BRA, 1,gi,gp, 0, 0, 0, 0, 0, 32'd0));
        end
    endtask
    task automatic patch_target(input int slot, input int target_pc);
        prog[slot][31:0] = 32'(target_pc);
    endtask
    task automatic e_sync;
        emit_word(enc_raw(OP_SYNC, 0,0,0, 0, 0, 0, 0, 0, 32'd0));
    endtask
    task automatic e_stg(input int ra, input int rb);
        emit_word(enc_raw(OP_STG, 0,0,0, 0, ra, rb, 0, 0, 32'd0));
    endtask
    task automatic e_exit;
        emit_word(enc_raw(OP_EXIT, 0,0,0, 0, 0, 0, 0, 0, 32'd0));
    endtask

    // Assemble the 3D ray-traced chrome-sphere + checkerboard-horizon shader
    task automatic build_shader;
        int s_ssy_done, s_bra_miss, s_ssy_mdone, s_bra_sky;
        int l_miss, l_sky, l_miss_done, l_done;
        begin
            pc_len = 0;

            // --- Pixel (x, y) & camera ray direction D = normalize(u, v - 0.14, 1.50) ---
            e_s2r(31, 3);                                // r31 = tid = y*64 + x
            e_alu_i(OP_AND, 1, 31, 32'd63);              // x = tid & 63
            e_alu_i(OP_SHR, 2, 31, 32'd6);               // y = tid >> 6
            e_un(OP_I2F, 1, 1);
            e_un(OP_I2F, 2, 2);
            e_s2r(3, 15);                                // inv_half = 2.0 / 64.0
            e_alu_i(OP_XOR, 13, 3, 32'h80000000);        // -inv_half
            e_mov_i(14, f32(-0.984375)); e_fma_r(4, 1, 3, 14);   // dx = u
            e_mov_i(14, f32( 0.844375)); e_fma_r(5, 2, 13, 14);  // dy = v - 0.14
            e_mov_i(6,  f32( 1.50));                             // dz = 1.50

            // Normalize D with FRSQ + 1 Newton-Raphson step
            e_alu_r(OP_FMUL, 14, 4, 4); e_fma_r(14, 5, 5, 14); e_fma_r(14, 6, 6, 14);
            e_un(OP_FRSQ, 15, 14);
            e_alu_i(OP_FMUL, 16, 14, f32(-0.5)); e_alu_r(OP_FMUL, 17, 15, 15); e_mov_i(18, f32(1.5));
            e_fma_r(17, 17, 16, 18); e_alu_r(OP_FMUL, 15, 15, 17);
            e_alu_r(OP_FMUL, 4, 4, 15); e_alu_r(OP_FMUL, 5, 5, 15); e_alu_r(OP_FMUL, 6, 6, 15);

            // Load orbiting sphere center C (r7..r9) & directional sun L (r10..r12)
            e_s2r(7,  8);  e_s2r(8,  9);  e_s2r(9,  10);
            e_s2r(10, 11); e_s2r(11, 12); e_s2r(12, 13);

            // Analytic ray-sphere intersection: O = (0, 1.15, -3.20), R = 0.90 (R^2 = 0.81)
            e_alu_i(OP_XOR,  13, 7, 32'h80000000);
            e_alu_i(OP_XOR,  14, 8, 32'h80000000); e_alu_i(OP_FADD, 14, 14, f32( 1.15));
            e_alu_i(OP_XOR,  15, 9, 32'h80000000); e_alu_i(OP_FADD, 15, 15, f32(-3.20));
            e_alu_r(OP_FMUL, 16, 13, 4); e_fma_r(16, 14, 5, 16); e_fma_r(16, 15, 6, 16); // b
            e_alu_r(OP_FMUL, 17, 13, 13); e_fma_r(17, 14, 14, 17); e_fma_r(17, 15, 15, 17);
            e_alu_i(OP_FADD, 17, 17, f32(-0.81)); e_alu_i(OP_XOR, 17, 17, 32'h80000000); // -c
            e_fma_r(18, 16, 16, 17);                                                     // disc = b^2 - c

            e_fset_i(0, 18, REL_LE, f32(0.0));           // P0 = miss (disc <= 0)
            e_ssy_slot(s_ssy_done);
            e_bra_slot(s_bra_miss, 1'b0, 2'd0);          // if P0 goto miss

            // ======================== SPHERE HIT PATH ========================
            // sqrt(disc) = disc * rsqrt(disc) with 1 Newton step
            e_un(OP_FRSQ, 19, 18);
            e_alu_i(OP_FMUL, 20, 18, f32(-0.5)); e_alu_r(OP_FMUL, 21, 19, 19); e_mov_i(22, f32(1.5));
            e_fma_r(21, 21, 20, 22); e_alu_r(OP_FMUL, 19, 19, 21);
            e_alu_r(OP_FMUL, 19, 18, 19);                // sqrt(disc)
            e_alu_r(OP_FADD, 19, 16, 19);
            e_alu_i(OP_XOR,  19, 19, 32'h80000000);      // t_s = -b - sqrt(disc)

            // Hit point P = O + t_s * D -> r13..r15
            e_alu_r(OP_FMUL, 13, 19, 4);
            e_mov_i(20, f32( 1.15)); e_fma_r(14, 19, 5, 20);
            e_mov_i(20, f32(-3.20)); e_fma_r(15, 19, 6, 20);

            // Unit normal N = (P - C) / R -> r16..r18
            e_alu_i(OP_XOR, 20, 7, 32'h80000000); e_alu_r(OP_FADD, 16, 13, 20); e_alu_i(OP_FMUL, 16, 16, f32(1.1111111));
            e_alu_i(OP_XOR, 20, 8, 32'h80000000); e_alu_r(OP_FADD, 17, 14, 20); e_alu_i(OP_FMUL, 17, 17, f32(1.1111111));
            e_alu_i(OP_XOR, 20, 9, 32'h80000000); e_alu_r(OP_FADD, 18, 15, 20); e_alu_i(OP_FMUL, 18, 18, f32(1.1111111));

            // Diffuse ndotl = max(0, dot(N, L)) -> r19
            e_alu_r(OP_FMUL, 19, 16, 10); e_fma_r(19, 17, 11, 19); e_fma_r(19, 18, 12, 19);
            e_alu_i(OP_FMAX, 19, 19, f32(0.0));

            // Reflection vector Ref = D - 2*dot(D,N)*N -> r20..r22
            e_alu_r(OP_FMUL, 23, 4, 16); e_fma_r(23, 5, 17, 23); e_fma_r(23, 6, 18, 23);
            e_alu_i(OP_FMUL, 24, 23, f32(-2.0));
            e_fma_r(20, 24, 16, 4); e_fma_r(21, 24, 17, 5); e_fma_r(22, 24, 18, 6);

            // Fresnel rim = (1 + dot(D,N))^2 -> r23
            e_alu_i(OP_FADD, 23, 23, f32(1.0)); e_alu_i(OP_FMAX, 23, 23, f32(0.0)); e_alu_r(OP_FMUL, 23, 23, 23);

            // Specular = max(0, dot(Ref, L))^16 -> r24
            e_alu_r(OP_FMUL, 24, 20, 10); e_fma_r(24, 21, 11, 24); e_fma_r(24, 22, 12, 24);
            e_alu_i(OP_FMAX, 24, 24, f32(0.0));
            e_alu_r(OP_FMUL, 24, 24, 24); e_alu_r(OP_FMUL, 24, 24, 24);
            e_alu_r(OP_FMUL, 24, 24, 24); e_alu_r(OP_FMUL, 24, 24, 24);

            // Reflected checkerboard floor on lower hemisphere of chrome sphere
            e_alu_i(OP_FMIN, 28, 21, f32(-0.02));
            e_alu_i(OP_XOR,  28, 28, 32'h80000000);
            e_un(OP_FRCP, 29, 28);
            e_alu_i(OP_XOR, 30, 28, 32'h80000000); e_mov_i(1, f32(2.0)); e_fma_r(1, 29, 30, 1); e_alu_r(OP_FMUL, 29, 29, 1);
            e_alu_r(OP_FMUL, 29, 14, 29); e_alu_i(OP_FMIN, 29, 29, f32(18.0));
            e_fma_r(1, 29, 20, 13); e_fma_r(2, 29, 22, 15);
            e_mov_i(3, f32(100.0));
            e_fma_i(1, 1, f32(1.1), 3); e_un(OP_F2I, 1, 1);
            e_fma_i(2, 2, f32(1.1), 3); e_un(OP_F2I, 2, 2);
            e_alu_r(OP_XOR, 1, 1, 2); e_alu_i(OP_AND, 1, 1, 32'd1); e_iset_i(2, 1, REL_NE, 32'd0);
            e_mov_i(3, f32(1.0)); e_alu_r(OP_FMUL, 2, 29, 29); e_fma_i(2, 2, f32(0.015), 3); e_un(OP_FRCP, 2, 2);
            e_mov_i(25, f32(0.88)); e_sel_i(25, 2, 25, f32(0.16));
            e_mov_i(26, f32(0.82)); e_sel_i(26, 2, 26, f32(0.26));
            e_mov_i(27, f32(0.72)); e_sel_i(27, 2, 27, f32(0.38));
            e_mov_i(3, f32(0.90)); e_alu_i(OP_FADD, 25, 25, f32(-0.90)); e_fma_r(25, 25, 2, 3);
            e_mov_i(3, f32(0.56)); e_alu_i(OP_FADD, 26, 26, f32(-0.56)); e_fma_r(26, 26, 2, 3);
            e_mov_i(3, f32(0.38)); e_alu_i(OP_FADD, 27, 27, f32(-0.38)); e_fma_r(27, 27, 2, 3);

            // Reflected sky gradient on upper hemisphere of chrome sphere
            e_alu_i(OP_FMUL, 1, 21, f32(1.5)); e_alu_i(OP_FMAX, 1, 1, f32(0.0)); e_alu_i(OP_FMIN, 1, 1, f32(1.0));
            e_mov_i(3, f32(0.92)); e_fma_i(28, 1, f32(-0.84), 3);
            e_mov_i(3, f32(0.58)); e_fma_i(29, 1, f32(-0.38), 3);
            e_mov_i(3, f32(0.42)); e_fma_i(30, 1, f32( 0.24), 3);

            // Blend reflected floor vs sky via SEL on P1 = (ry < -0.02)
            e_fset_i(1, 21, REL_LT, f32(-0.02));
            e_sel_r(25, 1, 25, 28); e_sel_r(26, 1, 26, 29); e_sel_r(27, 1, 27, 30);

            // Copper-gold metallic chrome shading + Fresnel + specular
            e_mov_i(3, f32(0.14)); e_fma_i(1, 19, f32(0.52), 3);
            e_mov_i(3, f32(0.58)); e_fma_i(2, 23, f32(0.28), 3);
            e_alu_r(OP_FMUL, 25, 25, 2); e_alu_i(OP_FMUL, 25, 25, f32(1.05)); e_fma_i(25, 1, f32(0.95), 25);
            e_fma_i(25, 23, f32(0.22), 25); e_fma_i(25, 24, f32(1.25), 25);
            e_alu_r(OP_FMUL, 26, 26, 2); e_alu_i(OP_FMUL, 26, 26, f32(0.92)); e_fma_i(26, 1, f32(0.72), 26);
            e_fma_i(26, 23, f32(0.30), 26); e_fma_i(26, 24, f32(1.20), 26);
            e_alu_r(OP_FMUL, 27, 27, 2); e_alu_i(OP_FMUL, 27, 27, f32(0.78)); e_fma_i(27, 1, f32(0.40), 27);
            e_fma_i(27, 23, f32(0.42), 27); e_fma_i(27, 24, f32(1.10), 27);
            e_sync();

            // ================= SPHERE MISS: FLOOR vs SKY =====================
            l_miss = pc_len;
            e_fset_i(1, 5, REL_LT, f32(-0.004));         // P1 = hits ground (dy < -0.004)
            e_ssy_slot(s_ssy_mdone);
            e_bra_slot(s_bra_sky, 1'b1, 2'd1);           // if !P1 goto sky

            // --- GROUND PLANE (y = 0) ---
            e_alu_i(OP_XOR, 13, 5, 32'h80000000);
            e_un(OP_FRCP, 14, 13);
            e_alu_i(OP_XOR, 15, 13, 32'h80000000); e_mov_i(16, f32(2.0)); e_fma_r(16, 14, 15, 16); e_alu_r(OP_FMUL, 14, 14, 16);
            e_alu_i(OP_FMUL, 14, 14, f32(1.15));         // t_g = 1.15 / (-dy)
            e_alu_r(OP_FMUL, 15, 14, 4);                 // gx
            e_mov_i(16, f32(-3.20)); e_fma_r(16, 14, 6, 16); // gz

            e_mov_i(3, f32(100.0));
            e_fma_i(17, 15, f32(1.1), 3); e_un(OP_F2I, 17, 17);
            e_fma_i(18, 16, f32(1.1), 3); e_un(OP_F2I, 18, 18);
            e_alu_r(OP_XOR, 17, 17, 18); e_alu_i(OP_AND, 17, 17, 32'd1); e_iset_i(2, 17, REL_NE, 32'd0);

            // Real shadow ray from ground point G toward sun L
            e_alu_i(OP_XOR, 18, 7, 32'h80000000); e_alu_r(OP_FADD, 18, 15, 18);
            e_alu_i(OP_XOR, 19, 8, 32'h80000000);
            e_alu_i(OP_XOR, 20, 9, 32'h80000000); e_alu_r(OP_FADD, 20, 16, 20);
            e_alu_r(OP_FMUL, 21, 18, 10); e_fma_r(21, 19, 11, 21); e_fma_r(21, 20, 12, 21);
            e_alu_r(OP_FMUL, 22, 18, 18); e_fma_r(22, 19, 19, 22); e_fma_r(22, 20, 20, 22);
            e_alu_i(OP_FADD, 22, 22, f32(-0.81)); e_alu_i(OP_XOR, 22, 22, 32'h80000000);
            e_fma_r(22, 21, 21, 22);
            e_fset_i(3, 22, REL_LE, f32(0.0));           // P3 = no shadow
            e_fset_i(1, 21, REL_LT, f32(0.0));           // P1 = sphere ahead along L
            e_mov_i(23, f32(1.0)); e_mov_i(24, f32(0.28));
            e_sel_rg(23, 1, 24, 23, 1'b1, 2'd3);         // guarded by !P3: if P1 -> 0.28

            e_mov_i(3, f32(0.35)); e_fma_i(24, 11, f32(0.65), 3); e_alu_r(OP_FMUL, 23, 23, 24);
            e_mov_i(25, f32(0.90)); e_sel_i(25, 2, 25, f32(0.14)); e_alu_r(OP_FMUL, 25, 25, 23);
            e_mov_i(26, f32(0.84)); e_sel_i(26, 2, 26, f32(0.22)); e_alu_r(OP_FMUL, 26, 26, 23);
            e_mov_i(27, f32(0.74)); e_sel_i(27, 2, 27, f32(0.34)); e_alu_r(OP_FMUL, 27, 27, 23);

            // Atmospheric horizon fog = 1 / (1 + 0.010 * t_g^2)
            e_mov_i(3, f32(1.0)); e_alu_r(OP_FMUL, 14, 14, 14); e_fma_i(14, 14, f32(0.010), 3);
            e_un(OP_FRCP, 13, 14);
            e_alu_i(OP_XOR, 14, 14, 32'h80000000); e_mov_i(15, f32(2.0)); e_fma_r(15, 13, 14, 15); e_alu_r(OP_FMUL, 13, 13, 15);
            e_mov_i(3, f32(0.94)); e_alu_i(OP_FADD, 25, 25, f32(-0.94)); e_fma_r(25, 25, 13, 3);
            e_mov_i(3, f32(0.56)); e_alu_i(OP_FADD, 26, 26, f32(-0.56)); e_fma_r(26, 26, 13, 3);
            e_mov_i(3, f32(0.36)); e_alu_i(OP_FADD, 27, 27, f32(-0.36)); e_fma_r(27, 27, 13, 3);
            e_sync();

            // --- SKY + GLOWING SUN ---
            l_sky = pc_len;
            e_alu_i(OP_FMUL, 13, 5, f32(2.0)); e_alu_i(OP_FMAX, 13, 13, f32(0.0)); e_alu_i(OP_FMIN, 13, 13, f32(1.0));
            e_mov_i(3, f32(0.94)); e_fma_i(25, 13, f32(-0.88), 3);
            e_mov_i(3, f32(0.56)); e_fma_i(26, 13, f32(-0.42), 3);
            e_mov_i(3, f32(0.36)); e_fma_i(27, 13, f32( 0.06), 3);
            e_alu_r(OP_FMUL, 14, 4, 10); e_fma_r(14, 5, 11, 14); e_fma_r(14, 6, 12, 14);
            e_alu_i(OP_FMAX, 14, 14, f32(0.0));
            e_alu_r(OP_FMUL, 15, 14, 14); e_alu_r(OP_FMUL, 15, 15, 15); e_alu_r(OP_FMUL, 15, 15, 15);
            e_alu_r(OP_FMUL, 16, 15, 15); e_alu_r(OP_FMUL, 16, 16, 16); e_alu_r(OP_FMUL, 16, 16, 16);
            e_fma_i(25, 15, f32(0.45), 25); e_fma_i(25, 16, f32(1.30), 25);
            e_fma_i(26, 15, f32(0.32), 26); e_fma_i(26, 16, f32(1.20), 26);
            e_fma_i(27, 15, f32(0.14), 27); e_fma_i(27, 16, f32(0.95), 27);
            e_sync();

            l_miss_done = pc_len;
            e_sync();

            // ======================== PACK RGB & STG =========================
            l_done = pc_len;
            e_alu_i(OP_FMAX, 25, 25, f32(0.0)); e_alu_i(OP_FMIN, 25, 25, f32(1.0));
            e_alu_i(OP_FMUL, 25, 25, f32(255.0)); e_un(OP_F2I, 1, 25);
            e_alu_i(OP_FMAX, 26, 26, f32(0.0)); e_alu_i(OP_FMIN, 26, 26, f32(1.0));
            e_alu_i(OP_FMUL, 26, 26, f32(255.0)); e_un(OP_F2I, 2, 26);
            e_alu_i(OP_FMAX, 27, 27, f32(0.0)); e_alu_i(OP_FMIN, 27, 27, f32(1.0));
            e_alu_i(OP_FMUL, 27, 27, f32(255.0)); e_un(OP_F2I, 3, 27);
            e_alu_i(OP_SHL, 1, 1, 32'd16);
            e_alu_i(OP_SHL, 2, 2, 32'd8);
            e_alu_r(OP_OR,  1, 1, 2);
            e_alu_r(OP_OR,  1, 1, 3);
            e_s2r(2, 14);                                // fb_base
            e_alu_r(OP_ADD, 2, 2, 31);                   // fb_base + tid
            e_stg(2, 1);
            e_exit();

            // Patch branch & reconvergence targets
            patch_target(s_ssy_done,  l_done);
            patch_target(s_bra_miss,  l_miss);
            patch_target(s_ssy_mdone, l_miss_done);
            patch_target(s_bra_sky,   l_sky);
        end
    endtask

    // -------------------------------------------------------------------------
    // Host port helpers (h_sel=0 insn, h_sel=1 global mem, h_sel=2 args/launch)
    // -------------------------------------------------------------------------
    task automatic host_req(input logic wr, input logic [1:0] sel, input logic [31:0] addr, input logic [63:0] data);
        int wait_c;
        begin
            @(negedge clk);
            h_valid = 1'b1;
            h_write = wr;
            h_sel   = sel;
            h_addr  = addr;
            h_wdata = data;
            wait_c  = 0;
            @(posedge clk);
            while (!h_ready && wait_c < 100000) begin
                @(posedge clk);
                wait_c = wait_c + 1;
            end
            if (!h_ready) begin
                $display("FAIL: host_req timeout");
                $finish;
            end
            @(negedge clk);
            h_valid = 1'b0;
        end
    endtask

    task automatic host_read_pair(input int pair_addr, output logic [63:0] val);
        int wait_c;
        begin
            host_req(1'b0, 2'd1, 32'(pair_addr), 64'd0);
            wait_c = 0;
            while (!r_valid && wait_c < 1000) begin
                @(posedge clk);
                wait_c = wait_c + 1;
            end
            if (!r_valid) begin
                $display("FAIL: host_read_pair timeout at %0d", pair_addr);
                $finish;
            end
            val = r_data;
        end
    endtask

    task automatic write_le16(input int fd_h, input logic [15:0] val);
        $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
    endtask

    task automatic write_le32(input int fd_h, input logic [31:0] val);
        $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
    endtask

    logic [31:0] fb [0:NPIX-1];

    task automatic write_bmp(input string fname);
        int fd, y, x, img_bytes;
        logic [31:0] px;
        begin
            img_bytes = IMG_W * IMG_H * 3;
            fd = $fopen(fname, "wb");
            if (fd == 0) begin
                $display("FAIL: cannot open %0s", fname);
                $finish;
            end
            $fwrite(fd, "BM");
            write_le32(fd, 32'd54 + 32'(img_bytes));
            write_le16(fd, 16'd0);
            write_le16(fd, 16'd0);
            write_le32(fd, 32'd54);
            write_le32(fd, 32'd40);
            write_le32(fd, 32'(IMG_W));
            write_le32(fd, 32'(IMG_H));
            write_le16(fd, 16'd1);
            write_le16(fd, 16'd24);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'(img_bytes));
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd2835);
            write_le32(fd, 32'd0);
            write_le32(fd, 32'd0);
            for (y = IMG_H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < IMG_W; x = x + 1) begin
                    px = fb[y * IMG_W + x];
                    $fwrite(fd, "%c%c%c", px[7:0], px[15:8], px[23:16]);
                end
            end
            $fclose(fd);
        end
    endtask

    int    single_frame, n_frames, render_all, f_start, f_end, f;
    int    i, kcyc, groups;
    real   th, sx, sy, sz, lx, ly, lz, ln;
    logic [63:0] pair_d;
    string fname;

    initial begin
        if (!$value$plusargs("N_FRAMES=%d", n_frames)) n_frames = 8;
        if (!$value$plusargs("ALL=%d", render_all))    render_all = 0;
        if ($value$plusargs("FRAME=%d", single_frame)) begin
            f_start = single_frame;
            f_end   = single_frame;
        end else if (render_all) begin
            f_start = 0;
            f_end   = n_frames - 1;
        end else begin
            f_start = 0;
            f_end   = 0;
        end

        build_shader();

        // Reset GPU
        rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        // Upload shader instructions to instruction memory (h_sel = 0)
        for (i = 0; i < pc_len; i = i + 1) begin
            host_req(1'b1, 2'd0, 32'(i), prog[i]);
        end

        groups = NPIX / LANES; // wlog = 0 -> 1 warp (LANES threads) per group

        for (f = f_start; f <= f_end; f = f + 1) begin
            th = 2.0 * PI * $itor(f) / $itor(n_frames);
            sx = 0.55 * $sin(th);
            sy = 1.00 + 0.16 * $cos(2.0 * th);
            sz = 0.15 + 0.35 * $cos(th);
            lx = 0.72 * $cos(th + 0.4);
            ly = 0.34 + 0.08 * $sin(th);
            lz = 0.65 + 0.30 * $sin(th + 0.4);
            ln = $sqrt(lx * lx + ly * ly + lz * lz);
            lx = lx / ln; ly = ly / ln; lz = lz / ln;

            // Upload kernel arguments (h_sel = 2, h_addr = 4..7)
            host_req(1'b1, 2'd2, 32'd4, {f32(sy), f32(sx)});
            host_req(1'b1, 2'd2, 32'd5, {f32(lx), f32(sz)});
            host_req(1'b1, 2'd2, 32'd6, {f32(lz), f32(ly)});
            host_req(1'b1, 2'd2, 32'd7, {f32(2.0 / $itor(IMG_W)), 32'd0});

            // Launch kernel: entry=0, wg_log=0, groups=512 (4096 threads)
            host_req(1'b1, 2'd2, 32'd0, {6'd0, 10'd0, 13'd0, 3'd0, 16'd0, 16'(groups)});

            kcyc = 0;
            while (busy && kcyc < 2000000) begin
                @(posedge clk);
                kcyc = kcyc + 1;
            end
            if (busy) begin
                $display("FAIL frame %0d: GPU kernel timeout", f);
                $finish;
            end
            if (err !== 3'd0) begin
                $display("FAIL frame %0d: GPU err=%b", f, err);
                $finish;
            end

            // Read back 64x64 packed RGB framebuffer via host port (h_sel = 1)
            for (i = 0; i < NPIX / 2; i = i + 1) begin
                host_read_pair(i, pair_d);
                fb[2 * i + 0] = pair_d[31:0];
                fb[2 * i + 1] = pair_d[63:32];
            end

            fname = $sformatf("simt_frame_%02d.bmp", f);
            write_bmp(fname);
            $display("SIMT GPU frame %02d/%02d: %0d insns, %0d groups (%0d thr), GPU cycles=%0d, err=%b -> %0s",
                     f, n_frames, pc_len, groups, NPIX, kcyc, err, fname);
        end

        $display("PASS: SIMT GPU 3D ray-tracing shader demo complete");
        $finish;
    end
endmodule
