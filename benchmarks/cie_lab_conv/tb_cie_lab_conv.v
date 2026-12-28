`timescale 1ns/1ps

module tb_cie_lab_conv;
    reg               clk;
    reg               rst;
    reg               cfg_we;
    reg  [3:0]        cfg_addr;
    reg  [15:0]       cfg_data;
    reg               in_valid;
    reg  [7:0]        r_in;
    reg  [7:0]        g_in;
    reg  [7:0]        b_in;
    wire              out_valid;
    wire signed [11:0] l_out;
    wire signed [11:0] a_out;
    wire signed [11:0] b_out;
    wire [23:0]       delta_e2_out;
    wire              out_of_gamut;

    cie_lab_conv dut (
        .clk          (clk),
        .rst          (rst),
        .cfg_we       (cfg_we),
        .cfg_addr     (cfg_addr),
        .cfg_data     (cfg_data),
        .in_valid     (in_valid),
        .r_in         (r_in),
        .g_in         (g_in),
        .b_in         (b_in),
        .out_valid    (out_valid),
        .l_out        (l_out),
        .a_out        (a_out),
        .b_out        (b_out),
        .delta_e2_out (delta_e2_out),
        .out_of_gamut (out_of_gamut)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer gm [0:8];
    integer g_wp [0:2];
    integer g_ref [0:2];
    integer g_srgb_en;

    integer errors;
    integer total_checks;
    reg [31:0] lfsr;

    // Independent IEC 61966-2-1 sRGB EOTF in IEEE-754 double precision
    function real srgb_to_lin_real;
        input integer u8;
        real u;
        begin
            u = u8 / 255.0;
            if (u <= 0.04045)
                srgb_to_lin_real = u / 12.92;
            else
                srgb_to_lin_real = $pow((u + 0.055) / 1.055, 2.4);
        end
    endfunction

    function real cie_f_real;
        input real t;
        real eps;
        begin
            eps = (6.0 / 29.0) * (6.0 / 29.0) * (6.0 / 29.0);
            if (t > eps)
                cie_f_real = $pow(t, 1.0 / 3.0);
            else
                cie_f_real = (t * (29.0 / 6.0) * (29.0 / 6.0)) / 3.0 + (4.0 / 29.0);
        end
    endfunction

    // Independent floating-point CIE 1976 sRGB -> L*a*b* verification
    task check_float_srgb_lab;
        input [7:0] r8, g8, b8;
        input signed [11:0] got_l, got_a, got_b;
        input [23:0] got_de2;
        input [127:0] tag;
        real rl, gl, bl, X, Y, Z, fx, fy, fz;
        real ref_L, ref_a, ref_b, dut_L, dut_a, dut_b, dE;
        real dl, da, db, ref_de2, dut_de2, de2_err;
        begin
            rl = srgb_to_lin_real(r8);
            gl = srgb_to_lin_real(g8);
            bl = srgb_to_lin_real(b8);
            X  = 0.4124564 * rl + 0.3575761 * gl + 0.1804375 * bl;
            Y  = 0.2126729 * rl + 0.7151522 * gl + 0.0721750 * bl;
            Z  = 0.0193339 * rl + 0.1191920 * gl + 0.9503041 * bl;
            fx = cie_f_real(X / 0.95047);
            fy = cie_f_real(Y / 1.00000);
            fz = cie_f_real(Z / 1.08883);
            ref_L = 116.0 * fy - 16.0;
            ref_a = 500.0 * (fx - fy);
            ref_b = 200.0 * (fy - fz);

            dut_L = got_l / 4.0;
            dut_a = got_a / 4.0;
            dut_b = got_b / 4.0;
            dE = $sqrt((dut_L - ref_L)*(dut_L - ref_L) +
                       (dut_a - ref_a)*(dut_a - ref_a) +
                       (dut_b - ref_b)*(dut_b - ref_b));
            if (dE > 1.5) begin
                $display("FAIL [%0s] float sRGB->Lab RGB=(%0d,%0d,%0d): DUT=(%0.2f,%0.2f,%0.2f) REF=(%0.2f,%0.2f,%0.2f) dE=%0.3f",
                         tag, r8, g8, b8, dut_L, dut_a, dut_b, ref_L, ref_a, ref_b, dE);
                errors = errors + 1;
            end
            // Also verify Delta-E^2 consistency with DUT's own L*a*b* and g_ref
            dl = got_l - g_ref[0];
            da = got_a - g_ref[1];
            db = got_b - g_ref[2];
            ref_de2 = dl*dl + da*da + db*db;
            dut_de2 = got_de2;
            de2_err = ref_de2 - dut_de2;
            if (de2_err < 0.0) de2_err = -de2_err;
            if (ref_de2 < 16777215.0 && de2_err > 0.5) begin
                $display("FAIL [%0s] dE2 mismatch: got=%0d exp=%0.0f", tag, got_de2, ref_de2);
                errors = errors + 1;
            end
        end
    endtask

    // Independent floating-point check for arbitrary programmed matrix / WP / linear mode
    task check_float_general;
        input [7:0] r8, g8, b8;
        input signed [11:0] got_l, got_a, got_b;
        input [23:0] got_de2;
        input got_oog;
        input [127:0] tag;
        real rl, gl, bl, X, Y, Z, tx, ty, tz, fx, fy, fz;
        real ref_L, ref_a, ref_b, dut_L, dut_a, dut_b, dE;
        integer oog_exp;
        begin
            rl = g_srgb_en ? srgb_to_lin_real(r8) : (r8 / 256.0);
            gl = g_srgb_en ? srgb_to_lin_real(g8) : (g8 / 256.0);
            bl = g_srgb_en ? srgb_to_lin_real(b8) : (b8 / 256.0);
            X  = (rl * gm[0] + gl * gm[1] + bl * gm[2]) / 1024.0;
            Y  = (rl * gm[3] + gl * gm[4] + bl * gm[5]) / 1024.0;
            Z  = (rl * gm[6] + gl * gm[7] + bl * gm[8]) / 1024.0;
            oog_exp = 0;
            if (X < 0.0 || Y < 0.0 || Z < 0.0 || X > 3.99 || Y > 3.99 || Z > 3.99) oog_exp = 1;
            if (X < 0.0) X = 0.0; if (X > 3.999) X = 3.999;
            if (Y < 0.0) Y = 0.0; if (Y > 3.999) Y = 3.999;
            if (Z < 0.0) Z = 0.0; if (Z > 3.999) Z = 3.999;
            tx = X * (g_wp[0] / 1024.0);
            ty = Y * (g_wp[1] / 1024.0);
            tz = Z * (g_wp[2] / 1024.0);
            if (tx > 3.99 || ty > 3.99 || tz > 3.99) oog_exp = 1;
            if (tx > 3.999) tx = 3.999;
            if (ty > 3.999) ty = 3.999;
            if (tz > 3.999) tz = 3.999;
            fx = cie_f_real(tx);
            fy = cie_f_real(ty);
            fz = cie_f_real(tz);
            ref_L = 116.0 * fy - 16.0;
            ref_a = 500.0 * (fx - fy);
            ref_b = 200.0 * (fy - fz);

            dut_L = got_l / 4.0;
            dut_a = got_a / 4.0;
            dut_b = got_b / 4.0;
            if (ref_a > -500.0 && ref_a < 500.0 && ref_b > -500.0 && ref_b < 500.0) begin
                dE = $sqrt((dut_L - ref_L)*(dut_L - ref_L) +
                           (dut_a - ref_a)*(dut_a - ref_a) +
                           (dut_b - ref_b)*(dut_b - ref_b));
                if (dE > 2.5) begin
                    $display("FAIL [%0s] float general RGB=(%0d,%0d,%0d): DUT=(%0.2f,%0.2f,%0.2f) REF=(%0.2f,%0.2f,%0.2f) dE=%0.3f",
                             tag, r8, g8, b8, dut_L, dut_a, dut_b, ref_L, ref_a, ref_b, dE);
                    errors = errors + 1;
                end
            end
        end
    endtask

    task write_cfg;
        input [3:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_addr = addr;
            cfg_data = data;
            @(posedge clk);
            #1;
            cfg_we   = 1'b0;
            case (addr)
                4'h0: gm[0]     = $signed(data[11:0]);
                4'h1: gm[1]     = $signed(data[11:0]);
                4'h2: gm[2]     = $signed(data[11:0]);
                4'h3: gm[3]     = $signed(data[11:0]);
                4'h4: gm[4]     = $signed(data[11:0]);
                4'h5: gm[5]     = $signed(data[11:0]);
                4'h6: gm[6]     = $signed(data[11:0]);
                4'h7: gm[7]     = $signed(data[11:0]);
                4'h8: gm[8]     = $signed(data[11:0]);
                4'h9: g_wp[0]   = data[11:0];
                4'hA: g_wp[1]   = data[11:0];
                4'hB: g_wp[2]   = data[11:0];
                4'hC: g_ref[0]  = $signed(data[11:0]);
                4'hD: g_ref[1]  = $signed(data[11:0]);
                4'hE: g_ref[2]  = $signed(data[11:0]);
                4'hF: g_srgb_en = data[0];
                default: ;
            endcase
        end
    endtask

    task reset_dut;
        begin
            cfg_we   = 1'b0;
            cfg_addr = 4'd0;
            cfg_data = 16'd0;
            in_valid = 1'b0;
            r_in     = 8'd0;
            g_in     = 8'd0;
            b_in     = 8'd0;
            rst      = 1'b1;
            @(posedge clk);
            @(posedge clk);
            #1;
            rst      = 1'b0;
            gm[0] = 422; gm[1] = 366; gm[2] = 185;
            gm[3] = 218; gm[4] = 732; gm[5] = 74;
            gm[6] = 20;  gm[7] = 122; gm[8] = 973;
            g_wp[0] = 1077; g_wp[1] = 1024; g_wp[2] = 940;
            g_ref[0] = 0; g_ref[1] = 0; g_ref[2] = 0;
            g_srgb_en = 1;
        end
    endtask

    task send_pixel;
        input [7:0] r, g, b;
        input integer is_default_srgb;
        input [127:0] tag;
        begin
            @(negedge clk);
            in_valid = 1'b1;
            r_in     = r;
            g_in     = g;
            b_in     = b;
            @(posedge clk); // Stage 0
            @(negedge clk);
            in_valid = 1'b0;
            @(posedge clk); // Stage 1
            @(posedge clk); // Stage 2 (output regs)
            #1;

            total_checks = total_checks + 1;
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: expected out_valid=1", tag);
                errors = errors + 1;
            end
            if (is_default_srgb)
                check_float_srgb_lab(r, g, b, l_out, a_out, b_out, delta_e2_out, tag);
            else
                check_float_general(r, g, b, l_out, a_out, b_out, delta_e2_out, out_of_gamut, tag);
        end
    endtask

    function [31:0] next_rand;
        input [31:0] s;
        begin
            next_rand = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    integer i;
    reg [7:0] rr, gg, bb;
    reg [7:0] stream_r [0:5], stream_g [0:5], stream_b [0:5];

    initial begin
        errors       = 0;
        total_checks = 0;
        lfsr         = 32'hC1E1_AB76;

        // 1. Standard IEC 61966-2-1 D65 sRGB -> CIE L*a*b* primaries & colors
        reset_dut();
        send_pixel(8'd0,   8'd0,   8'd0,   1, "D65_BLACK");
        if (l_out !== 12'sd0 || a_out !== 12'sd0 || b_out !== 12'sd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_BLACK: L=%0d a=%0d b=%0d oog=%b", l_out, a_out, b_out, out_of_gamut);
            errors = errors + 1;
        end

        send_pixel(8'd255, 8'd255, 8'd255, 1, "D65_WHITE");
        if (l_out !== 12'sd400 || a_out !== 12'sd0 || b_out !== 12'sd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_WHITE: L=%0d a=%0d b=%0d oog=%b", l_out, a_out, b_out, out_of_gamut);
            errors = errors + 1;
        end

        send_pixel(8'd255, 8'd0,   8'd0,   1, "D65_RED");
        send_pixel(8'd0,   8'd255, 8'd0,   1, "D65_GREEN");
        send_pixel(8'd0,   8'd0,   8'd255, 1, "D65_BLUE");
        send_pixel(8'd0,   8'd255, 8'd255, 1, "D65_CYAN");
        send_pixel(8'd255, 8'd0,   8'd255, 1, "D65_MAGENTA");
        send_pixel(8'd255, 8'd255, 8'd0,   1, "D65_YELLOW");
        send_pixel(8'd128, 8'd128, 8'd128, 1, "D65_MIDGRAY");
        send_pixel(8'd16,  8'd32,  8'd48,  1, "D65_DARK");
        send_pixel(8'd210, 8'd165, 8'd140, 1, "D65_SKIN");

        // 2. Delta-E^2 reference checks
        write_cfg(4'hC, 16'd400);
        write_cfg(4'hD, 16'd0);
        write_cfg(4'hE, 16'd0);
        send_pixel(8'd255, 8'd255, 8'd255, 1, "DE2_ZERO_WHITE");
        if (delta_e2_out !== 24'd0) begin
            $display("FAIL DE2_ZERO_WHITE got %0d", delta_e2_out);
            errors = errors + 1;
        end
        send_pixel(8'd0, 8'd0, 8'd0, 1, "DE2_BLACK_VS_WHT");
        if (delta_e2_out !== 24'd160000) begin
            $display("FAIL DE2_BLACK_VS_WHT got %0d", delta_e2_out);
            errors = errors + 1;
        end

        // 3. Linear mode + identity matrix straddling linear/cbrt threshold t=9
        write_cfg(4'hF, 16'd0); // linear RGB bypass
        write_cfg(4'h0, 16'd1024); write_cfg(4'h1, 16'd0);    write_cfg(4'h2, 16'd0);
        write_cfg(4'h3, 16'd0);    write_cfg(4'h4, 16'd1024); write_cfg(4'h5, 16'd0);
        write_cfg(4'h6, 16'd0);    write_cfg(4'h7, 16'd0);    write_cfg(4'h8, 16'd1024);
        write_cfg(4'h9, 16'd1024); write_cfg(4'hA, 16'd1024); write_cfg(4'hB, 16'd1024);
        send_pixel(8'd0, 8'd0, 8'd0, 0, "LIN_ZERO");
        send_pixel(8'd1, 8'd2, 8'd3, 0, "LIN_THRESH");
        send_pixel(8'd2, 8'd2, 8'd2, 0, "LIN_8");
        send_pixel(8'd3, 8'd3, 8'd3, 0, "LIN_12");

        // 4. Out-of-gamut / negative matrix / overflow / 24-bit Delta-E^2 saturation
        write_cfg(4'h0, 16'hFC00); // -1024
        send_pixel(8'd100, 8'd100, 8'd100, 0, "NEG_XYZ_OOG");
        if (out_of_gamut !== 1'b1) begin
            $display("FAIL NEG_XYZ_OOG expected oog=1");
            errors = errors + 1;
        end

        write_cfg(4'h0, 16'd2047); write_cfg(4'h1, 16'd2047); write_cfg(4'h2, 16'd2047);
        write_cfg(4'h3, 16'd2047); write_cfg(4'h4, 16'd2047); write_cfg(4'h5, 16'd2047);
        write_cfg(4'h6, 16'd2047); write_cfg(4'h7, 16'd2047); write_cfg(4'h8, 16'd2047);
        write_cfg(4'h9, 16'd4095); write_cfg(4'hA, 16'd4095); write_cfg(4'hB, 16'd4095);
        send_pixel(8'd255, 8'd255, 8'd255, 0, "MAX_OVF_OOG");
        if (out_of_gamut !== 1'b1) begin
            $display("FAIL MAX_OVF_OOG expected oog=1");
            errors = errors + 1;
        end

        // 5. Back-to-back 1-pixel/cycle streaming pipeline check (3-cycle latency)
        reset_dut();
        stream_r[0] = 8'd0;   stream_g[0] = 8'd0;   stream_b[0] = 8'd0;
        stream_r[1] = 8'd255; stream_g[1] = 8'd0;   stream_b[1] = 8'd0;
        stream_r[2] = 8'd0;   stream_g[2] = 8'd255; stream_b[2] = 8'd0;
        stream_r[3] = 8'd0;   stream_g[3] = 8'd0;   stream_b[3] = 8'd255;
        stream_r[4] = 8'd180; stream_g[4] = 8'd90;  stream_b[4] = 8'd45;
        stream_r[5] = 8'd255; stream_g[5] = 8'd255; stream_b[5] = 8'd255;

        for (i = 0; i < 9; i = i + 1) begin
            @(negedge clk);
            if (i < 6) begin
                in_valid = 1'b1;
                r_in = stream_r[i]; g_in = stream_g[i]; b_in = stream_b[i];
            end else begin
                in_valid = 1'b0;
                r_in = 8'd0; g_in = 8'd0; b_in = 8'd0;
            end
            @(posedge clk);
            #1;
            if (i >= 2 && i <= 7) begin
                total_checks = total_checks + 1;
                if (out_valid !== 1'b1) begin
                    $display("FAIL STREAM[%0d] out_valid=0", i-2);
                    errors = errors + 1;
                end
                check_float_srgb_lab(stream_r[i-2], stream_g[i-2], stream_b[i-2],
                                     l_out, a_out, b_out, delta_e2_out, "STREAM");
            end else if (i == 8 && out_valid !== 1'b0) begin
                $display("FAIL STREAM trailing out_valid=1");
                errors = errors + 1;
            end
        end

        // 6. 40 random sRGB colors verified against independent IEEE-754 CIE L*a*b*
        for (i = 0; i < 40; i = i + 1) begin
            lfsr = next_rand(lfsr);
            rr = lfsr[7:0]; gg = lfsr[15:8]; bb = lfsr[23:16];
            send_pixel(rr, gg, bb, 1, "RAND_SRGB");
        end

        if (errors == 0)
            $display("PASS (%0d vectors verified against IEEE-754 CIE 1976 sRGB->L*a*b*)", total_checks);
        else
            $display("FAIL (%0d errors out of %0d checks)", errors, total_checks);
        $finish;
    end
endmodule
