`timescale 1ns/1ps

module tb_color_matrix_lut;

    localparam N_PROF = 6;
    localparam W_PIX  = 8;
    localparam W_COEF = 8;
    localparam LATENCY = 5;

    reg               clk;
    reg               rst;
    reg               coef_we;
    reg  [2:0]        coef_prof;
    reg  [1:0]        coef_ch;
    reg  [3:0]        coef_term;
    reg  [W_COEF-1:0] coef_data;
    reg               in_valid;
    reg  [W_PIX-1:0]  r_in, g_in, b_in;
    reg  [2:0]        rd_prof;
    wire              out_valid;
    wire [W_PIX-1:0]  r_out, g_out, b_out;
    wire [N_PROF-1:0] gamut_clip;

    color_matrix_lut #(
        .N_PROF(N_PROF),
        .W_PIX(W_PIX),
        .W_COEF(W_COEF)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .coef_we   (coef_we),
        .coef_prof (coef_prof),
        .coef_ch   (coef_ch),
        .coef_term (coef_term),
        .coef_data (coef_data),
        .in_valid  (in_valid),
        .r_in      (r_in),
        .g_in      (g_in),
        .b_in      (b_in),
        .rd_prof   (rd_prof),
        .out_valid (out_valid),
        .r_out     (r_out),
        .g_out     (g_out),
        .b_out     (b_out),
        .gamut_clip(gamut_clip)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference coefficient tables
    integer ref_coef [0:N_PROF-1][0:2][0:8];
    integer ref_bias [0:N_PROF-1][0:2];

    // Expected pipeline shift register (depth = LATENCY)
    reg               exp_v    [0:LATENCY-1];
    reg  [W_PIX-1:0]  exp_r    [0:LATENCY-1];
    reg  [W_PIX-1:0]  exp_g    [0:LATENCY-1];
    reg  [W_PIX-1:0]  exp_b    [0:LATENCY-1];
    reg  [N_PROF-1:0] exp_clip [0:LATENCY-1];

    integer errors;
    integer checks;
    integer seed;

    task init_ref_defaults;
        integer p, c, k;
        begin
            for (p = 0; p < N_PROF; p = p + 1) begin
                for (c = 0; c < 3; c = c + 1) begin
                    ref_bias[p][c] = 0;
                    for (k = 0; k < 9; k = k + 1)
                        ref_coef[p][c][k] = 0;
                end
            end
            // Profile 0: Rec.709 Identity
            ref_coef[0][0][0] = 64;
            ref_coef[0][1][1] = 64;
            ref_coef[0][2][2] = 64;

            // Profile 1: Rec.709 -> Rec.2020
            ref_coef[1][0][0] = 40; ref_coef[1][0][1] = 21; ref_coef[1][0][2] = 3;
            ref_coef[1][1][0] = 4;  ref_coef[1][1][1] = 59; ref_coef[1][1][2] = 1;
            ref_coef[1][2][0] = 1;  ref_coef[1][2][1] = 6;  ref_coef[1][2][2] = 57;

            // Profile 2: Rec.709 -> DCI-P3
            ref_coef[2][0][0] = 53; ref_coef[2][0][1] = 11;
            ref_coef[2][1][0] = 2;  ref_coef[2][1][1] = 62;
            ref_coef[2][2][0] = 1;  ref_coef[2][2][1] = 5;  ref_coef[2][2][2] = 58;

            // Profile 3: Log-C shoulder
            ref_coef[3][0][0] = 80; ref_coef[3][0][3] = -16; ref_bias[3][0] = 4;
            ref_coef[3][1][1] = 78; ref_coef[3][1][4] = -14; ref_bias[3][1] = 4;
            ref_coef[3][2][2] = 74; ref_coef[3][2][5] = -10; ref_bias[3][2] = 6;

            // Profile 4: HLG OOTF
            ref_coef[4][0][0] = 44; ref_coef[4][0][3] = 20;
            ref_coef[4][1][1] = 44; ref_coef[4][1][4] = 20;
            ref_coef[4][2][2] = 44; ref_coef[4][2][5] = 20;

            // Profile 5: Custom camera look
            ref_coef[5][0][0] = 68; ref_coef[5][0][1] = 4;  ref_coef[5][0][2] = -4;
            ref_coef[5][0][3] = -4; ref_coef[5][0][6] = 2;  ref_bias[5][0] = 2;
            ref_coef[5][1][0] = -2; ref_coef[5][1][1] = 66; ref_coef[5][1][2] = 2;
            ref_coef[5][1][4] = -2;
            ref_coef[5][2][0] = -4; ref_coef[5][2][1] = 2;  ref_coef[5][2][2] = 64;
            ref_coef[5][2][7] = 2;  ref_coef[5][2][8] = -2; ref_bias[5][2] = -2;
        end
    endtask

    // Exact integer golden reference evaluation for one pixel across all 6 profiles
    task compute_golden;
        input  [7:0]        r_val, g_val, b_val;
        input  [2:0]        prof_sel;
        output [7:0]        r_exp, g_exp, b_exp;
        output [N_PROF-1:0] clip_exp;
        integer feat [0:8];
        integer p, c, k;
        integer acc;
        integer shifted;
        integer pix_c [0:2];
        reg     clip_c;
        begin
            feat[0] = r_val;
            feat[1] = g_val;
            feat[2] = b_val;
            feat[3] = (r_val * r_val) >> 8;
            feat[4] = (g_val * g_val) >> 8;
            feat[5] = (b_val * b_val) >> 8;
            feat[6] = (r_val * g_val) >> 8;
            feat[7] = (g_val * b_val) >> 8;
            feat[8] = (r_val * b_val) >> 8;

            r_exp    = 8'd0;
            g_exp    = 8'd0;
            b_exp    = 8'd0;
            clip_exp = {N_PROF{1'b0}};

            for (p = 0; p < N_PROF; p = p + 1) begin
                clip_c = 1'b0;
                for (c = 0; c < 3; c = c + 1) begin
                    acc = ref_bias[p][c] * 64;
                    for (k = 0; k < 9; k = k + 1) begin
                        acc = acc + feat[k] * ref_coef[p][c][k];
                    end
                    // Exact arithmetic right shift by 6 (floor division by 64)
                    shifted = $signed(acc) >>> 6;
                    if (shifted < 0) begin
                        pix_c[c] = 0;
                        clip_c   = 1'b1;
                    end else if (shifted > 255) begin
                        pix_c[c] = 255;
                        clip_c   = 1'b1;
                    end else begin
                        pix_c[c] = shifted;
                    end
                end
                clip_exp[p] = clip_c;
                if (p == prof_sel) begin
                    r_exp = pix_c[0][7:0];
                    g_exp = pix_c[1][7:0];
                    b_exp = pix_c[2][7:0];
                end
            end
        end
    endtask

    task clear_exp_pipe;
        integer i;
        begin
            for (i = 0; i < LATENCY; i = i + 1) begin
                exp_v[i]    = 1'b0;
                exp_r[i]    = 8'd0;
                exp_g[i]    = 8'd0;
                exp_b[i]    = 8'd0;
                exp_clip[i] = {N_PROF{1'b0}};
            end
        end
    endtask

    // Advance one cycle with pixel input (valid or bubble) and verify output
    task step_pixel;
        input        v;
        input [7:0]  rv, gv, bv;
        input [2:0]  pf;
        reg [7:0]        re, ge, be;
        reg [N_PROF-1:0] ce;
        integer i;
        begin
            @(negedge clk);
            coef_we  = 1'b0;
            in_valid = v;
            r_in     = rv;
            g_in     = gv;
            b_in     = bv;
            rd_prof  = pf;

            compute_golden(rv, gv, bv, pf, re, ge, be, ce);

            @(posedge clk);
            #1;
            // Shift expected pipeline
            for (i = LATENCY - 1; i > 0; i = i - 1) begin
                exp_v[i]    = exp_v[i-1];
                exp_r[i]    = exp_r[i-1];
                exp_g[i]    = exp_g[i-1];
                exp_b[i]    = exp_b[i-1];
                exp_clip[i] = exp_clip[i-1];
            end
            exp_v[0]    = v;
            exp_r[0]    = re;
            exp_g[0]    = ge;
            exp_b[0]    = be;
            exp_clip[0] = ce;

            // Check DUT output against stage LATENCY-1
            if (out_valid !== exp_v[LATENCY-1]) begin
                $display("FAIL valid mismatch at %0t: got %b expected %b",
                         $time, out_valid, exp_v[LATENCY-1]);
                errors = errors + 1;
            end
            if (exp_v[LATENCY-1]) begin
                checks = checks + 1;
                if (r_out !== exp_r[LATENCY-1] ||
                    g_out !== exp_g[LATENCY-1] ||
                    b_out !== exp_b[LATENCY-1] ||
                    gamut_clip !== exp_clip[LATENCY-1]) begin
                    $display("FAIL output mismatch at %0t: got RGB=(%0d,%0d,%0d) clip=%b | exp RGB=(%0d,%0d,%0d) clip=%b",
                             $time, r_out, g_out, b_out, gamut_clip,
                             exp_r[LATENCY-1], exp_g[LATENCY-1], exp_b[LATENCY-1], exp_clip[LATENCY-1]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    task flush_pipe;
        integer i;
        begin
            for (i = 0; i < LATENCY + 1; i = i + 1)
                step_pixel(1'b0, 8'd0, 8'd0, 8'd0, 3'd0);
        end
    endtask

    task write_coef;
        input [2:0]  pf;
        input [1:0]  ch;
        input [3:0]  tm;
        input integer val;
        reg signed [7:0] s8;
        begin
            s8 = val[7:0];
            @(negedge clk);
            in_valid  = 1'b0;
            coef_we   = 1'b1;
            coef_prof = pf;
            coef_ch   = ch;
            coef_term = tm;
            coef_data = s8;
            @(posedge clk);
            #1;
            if (tm < 4'd9)
                ref_coef[pf][ch][tm] = s8;
            else if (tm == 4'd9)
                ref_bias[pf][ch] = s8;
            @(negedge clk);
            coef_we = 1'b0;
        end
    endtask

    task clear_profile;
        input [2:0] pf;
        integer c, k;
        begin
            for (c = 0; c < 3; c = c + 1) begin
                for (k = 0; k < 9; k = k + 1)
                    write_coef(pf, c[1:0], k[3:0], 0);
                write_coef(pf, c[1:0], 4'd9, 0);
            end
        end
    endtask

    integer idx, p, c, k;
    reg [7:0] rr, gg, bb;
    reg [2:0] rp;
    integer rval;

    initial begin
        errors    = 0;
        checks    = 0;
        seed      = 32'h13579BDF;
        rst       = 1'b1;
        coef_we   = 1'b0;
        coef_prof = 3'd0;
        coef_ch   = 2'd0;
        coef_term = 4'd0;
        coef_data = 8'd0;
        in_valid  = 1'b0;
        r_in      = 8'd0;
        g_in      = 8'd0;
        b_in      = 8'd0;
        rd_prof   = 3'd0;

        init_ref_defaults();
        clear_exp_pipe();

        // Reset for 4 cycles
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);
        #1;

        // ---------------------------------------------------------------------
        // Test 1: Reset default profiles (Profile 0 identity + Profiles 1..5)
        // ---------------------------------------------------------------------
        step_pixel(1'b1, 8'd0,   8'd0,   8'd0,   3'd0);
        step_pixel(1'b1, 8'd255, 8'd255, 8'd255, 3'd0);
        step_pixel(1'b1, 8'd255, 8'd0,   8'd0,   3'd0);
        step_pixel(1'b1, 8'd0,   8'd255, 8'd0,   3'd0);
        step_pixel(1'b1, 8'd0,   8'd0,   8'd255, 3'd0);
        step_pixel(1'b1, 8'd123, 8'd45,  8'd200, 3'd0);
        // Exercise all 6 default broadcast profiles on SMPTE-like color bars
        for (p = 0; p < N_PROF; p = p + 1) begin
            step_pixel(1'b1, 8'd191, 8'd191, 8'd191, p[2:0]);
            step_pixel(1'b1, 8'd191, 8'd191, 8'd0,   p[2:0]);
            step_pixel(1'b1, 8'd0,   8'd191, 8'd191, p[2:0]);
            step_pixel(1'b1, 8'd191, 8'd0,   8'd191, p[2:0]);
        end
        flush_pipe();

        // ---------------------------------------------------------------------
        // Test 2: Channel swap on Profile 1 (R'=G, G'=B, B'=R)
        // ---------------------------------------------------------------------
        clear_profile(3'd1);
        write_coef(3'd1, 2'd0, 4'd1, 64); // R' = 1.0 * G
        write_coef(3'd1, 2'd1, 4'd2, 64); // G' = 1.0 * B
        write_coef(3'd1, 2'd2, 4'd0, 64); // B' = 1.0 * R

        step_pixel(1'b1, 8'd10,  8'd20,  8'd30,  3'd1);
        step_pixel(1'b1, 8'd255, 8'd128, 8'd1,   3'd1);
        step_pixel(1'b1, 8'd77,  8'd200, 8'd144, 3'd1);
        flush_pipe();

        // ---------------------------------------------------------------------
        // Test 3: Quadratic gamma & cross-talk terms on Profile 2
        // ---------------------------------------------------------------------
        clear_profile(3'd2);
        // R' = 0.5*R + 0.5*R^2 - 0.25*RG + 0.125*RB + 8
        write_coef(3'd2, 2'd0, 4'd0,  32);
        write_coef(3'd2, 2'd0, 4'd3,  32);
        write_coef(3'd2, 2'd0, 4'd6, -16);
        write_coef(3'd2, 2'd0, 4'd8,   8);
        write_coef(3'd2, 2'd0, 4'd9,   8);
        // G' = 0.75*G - 0.375*G^2 + 0.5*GB - 4
        write_coef(3'd2, 2'd1, 4'd1,  48);
        write_coef(3'd2, 2'd1, 4'd4, -24);
        write_coef(3'd2, 2'd1, 4'd7,  32);
        write_coef(3'd2, 2'd1, 4'd9,  -4);
        // B' = 1.0*B + 0.25*B^2 - 0.5*RG - 0.25*GB + 0.5*RB
        write_coef(3'd2, 2'd2, 4'd2,  64);
        write_coef(3'd2, 2'd2, 4'd5,  16);
        write_coef(3'd2, 2'd2, 4'd6, -32);
        write_coef(3'd2, 2'd2, 4'd7, -16);
        write_coef(3'd2, 2'd2, 4'd8,  32);

        step_pixel(1'b1, 8'd0,   8'd0,   8'd0,   3'd2);
        step_pixel(1'b1, 8'd64,  8'd128, 8'd192, 3'd2);
        step_pixel(1'b1, 8'd200, 8'd150, 8'd100, 3'd2);
        step_pixel(1'b1, 8'd255, 8'd255, 8'd255, 3'd2);
        step_pixel(1'b1, 8'd240, 8'd16,  8'd220, 3'd2);
        flush_pipe();

        // ---------------------------------------------------------------------
        // Test 4: Gamut clipping — underflow (< 0) and overflow (> 255)
        // ---------------------------------------------------------------------
        // Profile 3: Underflow tests (negative gain & negative bias)
        clear_profile(3'd3);
        write_coef(3'd3, 2'd0, 4'd0,  64);
        write_coef(3'd3, 2'd0, 4'd9, -20);  // R underflows when R < 20
        write_coef(3'd3, 2'd1, 4'd1, -64);  // G underflows when G > 0
        write_coef(3'd3, 2'd2, 4'd2,  64);
        write_coef(3'd3, 2'd2, 4'd8, -64);  // B underflows when RB/256 > B

        // Profile 4: Overflow tests (high positive gain & positive bias)
        clear_profile(3'd4);
        write_coef(3'd4, 2'd0, 4'd0, 127);  // ~1.984 * R -> overflows when R >= 129
        write_coef(3'd4, 2'd1, 4'd1,  64);
        write_coef(3'd4, 2'd1, 4'd9,  10);  // G + 10 -> exact 255 at G=245, clip at G=246
        write_coef(3'd4, 2'd2, 4'd2,  64);
        write_coef(3'd4, 2'd2, 4'd5,  64);  // B + B^2/256 -> overflows for bright B

        // Underflow cases on Profile 3
        step_pixel(1'b1, 8'd19,  8'd0,   8'd50,  3'd3); // R=-1 (underflow)
        step_pixel(1'b1, 8'd20,  8'd0,   8'd50,  3'd3); // R=0, G=0, B=46 (no clip)
        step_pixel(1'b1, 8'd50,  8'd1,   8'd50,  3'd3); // G=-1 (underflow)
        step_pixel(1'b1, 8'd255, 8'd0,   8'd10,  3'd3); // B=10 - 9 = 1 (no clip)
        step_pixel(1'b1, 8'd0,   8'd255, 8'd0,   3'd3); // R=-20, G=-255 (strong underflow)

        // Overflow cases on Profile 4 (including exact 255 vs 256 boundary)
        step_pixel(1'b1, 8'd128, 8'd245, 8'd100, 3'd4); // R=254, G=255, B=139 (no clip!)
        step_pixel(1'b1, 8'd128, 8'd246, 8'd100, 3'd4); // G=256 (overflow!)
        step_pixel(1'b1, 8'd129, 8'd100, 8'd100, 3'd4); // R=256 (overflow!)
        step_pixel(1'b1, 8'd50,  8'd50,  8'd200, 3'd4); // B=200+156=356 (overflow!)
        step_pixel(1'b1, 8'd255, 8'd255, 8'd255, 3'd4); // max overflow on all 3 channels
        // Read Profile 0 while Profiles 3 and 4 clip simultaneously
        step_pixel(1'b1, 8'd255, 8'd255, 8'd255, 3'd0);
        flush_pipe();

        // ---------------------------------------------------------------------
        // Test 5: 60 random pixels across all 6 profiles with randomized coefs
        // ---------------------------------------------------------------------
        for (p = 0; p < N_PROF; p = p + 1) begin
            for (c = 0; c < 3; c = c + 1) begin
                for (k = 0; k < 9; k = k + 1) begin
                    // Keep linear diagonal near +1.0 and cross/quad moderate to exercise
                    // both in-gamut and clipping cases across all 6 profiles
                    rval = ($random(seed) % 96);
                    if (k == c)
                        rval = 48 + ($random(seed) % 48);
                    write_coef(p[2:0], c[1:0], k[3:0], rval);
                end
                rval = ($random(seed) % 64);
                write_coef(p[2:0], c[1:0], 4'd9, rval);
            end
        end

        for (idx = 0; idx < 60; idx = idx + 1) begin
            rr = $random(seed);
            gg = $random(seed);
            bb = $random(seed);
            rp = idx % N_PROF;
            step_pixel(1'b1, rr, gg, bb, rp);
        end
        flush_pipe();

        if (errors == 0 && checks > 80) begin
            $display("PASS (%0d pixel checks verified)", checks);
        end else begin
            $display("FAIL (errors=%0d, checks=%0d)", errors, checks);
        end
        $finish;
    end

endmodule
