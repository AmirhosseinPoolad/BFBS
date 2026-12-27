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

    // Shadow copies of programmed configuration for the golden model
    integer gm [0:8];
    integer g_wp [0:2];
    integer g_ref [0:2];

    integer errors;
    integer total_checks;
    integer lfsr;

    // Golden CIE 1976 cube-root function matching hardware algorithm
    function [10:0] golden_cbrt;
        input [11:0] t;
        integer msb, t_norm, t_m, idx, y0_m, y0_sq, denom;
        integer num, rem, q_m, s, bit_val, rem_s, diff;
        integer q_m_q10, nr_sum, t1, t2, t3, y1_m;
        integer sc, rsh, prod, res;
        begin
            if (t <= 12'd9) begin
                res = ((t * 125 + 8) >> 4) + 141;
                golden_cbrt = res[10:0];
            end else begin
                if      (t[11]) msb = 11;
                else if (t[10]) msb = 10;
                else if (t[9])  msb = 9;
                else if (t[8])  msb = 8;
                else if (t[7])  msb = 7;
                else if (t[6])  msb = 6;
                else if (t[5])  msb = 5;
                else if (t[4])  msb = 4;
                else            msb = 3;

                t_norm = (t << (11 - msb)) & 12'hFFF;
                t_m    = t_norm >> 2;
                idx    = (t_norm >> 7) & 4'hF;

                case (idx)
                    0:  y0_m = 129;
                    1:  y0_m = 132;
                    2:  y0_m = 134;
                    3:  y0_m = 137;
                    4:  y0_m = 139;
                    5:  y0_m = 141;
                    6:  y0_m = 143;
                    7:  y0_m = 145;
                    8:  y0_m = 148;
                    9:  y0_m = 150;
                    10: y0_m = 151;
                    11: y0_m = 153;
                    12: y0_m = 155;
                    13: y0_m = 157;
                    14: y0_m = 159;
                    default: y0_m = 160;
                endcase

                y0_sq = y0_m * y0_m;
                denom = (y0_sq + 64) >> 7;
                num   = t_m << 9;
                rem   = num >> 12;
                q_m   = 0;

                for (s = 0; s < 12; s = s + 1) begin
                    bit_val = (num >> (11 - s)) & 1;
                    rem_s   = (rem << 1) | bit_val;
                    diff    = rem_s - denom;
                    if (diff >= 0) begin
                        rem = diff;
                        q_m = (q_m << 1) | 1;
                    end else begin
                        rem = rem_s;
                        q_m = (q_m << 1);
                    end
                end

                q_m_q10 = (q_m + 1) >> 1;
                nr_sum  = (y0_m << 4) + q_m_q10;
                t1      = nr_sum + (nr_sum >> 2);
                t2      = t1 + (t1 >> 4);
                t3      = t2 + (t2 >> 8) + 2;
                y1_m    = t3 >> 2;

                case (msb)
                    11: begin sc = 645; rsh = 0; end
                    10: begin sc = 512; rsh = 0; end
                    9:  begin sc = 813; rsh = 1; end
                    8:  begin sc = 645; rsh = 1; end
                    7:  begin sc = 512; rsh = 1; end
                    6:  begin sc = 813; rsh = 2; end
                    5:  begin sc = 645; rsh = 2; end
                    4:  begin sc = 512; rsh = 2; end
                    default: begin sc = 813; rsh = 3; end
                endcase

                prod = y1_m * sc;
                res  = ((prod + 256) >> 9) >> rsh;
                golden_cbrt = res[10:0];
            end
        end
    endfunction

    // Compute exact golden outputs for a single pixel
    task golden_eval;
        input  [7:0]         r;
        input  [7:0]         g;
        input  [7:0]         b;
        output signed [11:0] exp_l;
        output signed [11:0] exp_a;
        output signed [11:0] exp_b;
        output [23:0]        exp_de2;
        output               exp_oog;
        integer x_acc, y_acc, z_acc;
        integer x_sh, y_sh, z_sh;
        integer x_u, y_u, z_u;
        integer xn, yn, zn;
        integer tx, ty, tz;
        integer fx, fy, fz;
        integer l_raw, a_raw, b_raw;
        integer l_s, a_s, b_s;
        integer dl, da, db;
        integer de2_s;
        integer oog_i;
        reg signed [17:0] xs18, ys18, zs18;
        reg signed [19:0] am20;
        reg signed [17:0] bm18;
        begin
            oog_i = 0;

            x_acc = r * gm[0] + g * gm[1] + b * gm[2];
            y_acc = r * gm[3] + g * gm[4] + b * gm[5];
            z_acc = r * gm[6] + g * gm[7] + b * gm[8];

            xs18 = x_acc[17:0];
            ys18 = y_acc[17:0];
            zs18 = z_acc[17:0];
            x_sh = $signed(xs18[17:4]);
            y_sh = $signed(ys18[17:4]);
            z_sh = $signed(zs18[17:4]);

            if (x_sh < 0) begin x_u = 0; oog_i = 1; end
            else if (x_sh > 4095) begin x_u = 4095; oog_i = 1; end
            else x_u = x_sh;

            if (y_sh < 0) begin y_u = 0; oog_i = 1; end
            else if (y_sh > 4095) begin y_u = 4095; oog_i = 1; end
            else y_u = y_sh;

            if (z_sh < 0) begin z_u = 0; oog_i = 1; end
            else if (z_sh > 4095) begin z_u = 4095; oog_i = 1; end
            else z_u = z_sh;

            xn = x_u * g_wp[0];
            yn = y_u * g_wp[1];
            zn = z_u * g_wp[2];

            if ((xn >> 20) != 0) begin tx = 4095; oog_i = 1; end else tx = (xn >> 8) & 12'hFFF;
            if ((yn >> 20) != 0) begin ty = 4095; oog_i = 1; end else ty = (yn >> 8) & 12'hFFF;
            if ((zn >> 20) != 0) begin tz = 4095; oog_i = 1; end else tz = (zn >> 8) & 12'hFFF;

            fx = golden_cbrt(tx[11:0]);
            fy = golden_cbrt(ty[11:0]);
            fz = golden_cbrt(tz[11:0]);

            l_raw = ((29 * fy + 32) >> 6) - 64;
            am20  = 125 * (fx - fy);
            a_raw = $signed(am20[19:6]);
            bm18  = 25 * (fy - fz);
            b_raw = $signed(bm18[17:5]);

            if (l_raw < 0 || l_raw > 400) oog_i = 1;
            l_s = l_raw;

            if (a_raw > 2047)       begin a_s =  2047; oog_i = 1; end
            else if (a_raw < -2048) begin a_s = -2048; oog_i = 1; end
            else                    a_s = a_raw;

            if (b_raw > 2047)       begin b_s =  2047; oog_i = 1; end
            else if (b_raw < -2048) begin b_s = -2048; oog_i = 1; end
            else                    b_s = b_raw;

            dl = l_s - g_ref[0];
            da = a_s - g_ref[1];
            db = b_s - g_ref[2];
            de2_s = dl * dl + da * da + db * db;

            if (de2_s > 16777215) begin
                exp_de2 = 24'hFFFFFF;
                oog_i   = 1;
            end else begin
                exp_de2 = de2_s[23:0];
            end

            exp_l   = l_s[11:0];
            exp_a   = a_s[11:0];
            exp_b   = b_s[11:0];
            exp_oog = oog_i[0];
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
                4'h0: gm[0]    = $signed(data[7:0]);
                4'h1: gm[1]    = $signed(data[7:0]);
                4'h2: gm[2]    = $signed(data[7:0]);
                4'h3: gm[3]    = $signed(data[7:0]);
                4'h4: gm[4]    = $signed(data[7:0]);
                4'h5: gm[5]    = $signed(data[7:0]);
                4'h6: gm[6]    = $signed(data[7:0]);
                4'h7: gm[7]    = $signed(data[7:0]);
                4'h8: gm[8]    = $signed(data[7:0]);
                4'h9: g_wp[0]  = data[9:0];
                4'hA: g_wp[1]  = data[9:0];
                4'hB: g_wp[2]  = data[9:0];
                4'hC: g_ref[0] = $signed(data[11:0]);
                4'hD: g_ref[1] = $signed(data[11:0]);
                4'hE: g_ref[2] = $signed(data[11:0]);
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
            // Sync shadow config to reset defaults (D65 sRGB->XYZ)
            gm[0] = 26; gm[1] = 23; gm[2] = 12;
            gm[3] = 14; gm[4] = 45; gm[5] = 5;
            gm[6] = 1;  gm[7] = 8;  gm[8] = 61;
            g_wp[0] = 270; g_wp[1] = 257; g_wp[2] = 235;
            g_ref[0] = 0;  g_ref[1] = 0;  g_ref[2] = 0;
        end
    endtask

    task send_and_check;
        input [7:0] r;
        input [7:0] g;
        input [7:0] b;
        input [127:0] tag;
        reg signed [11:0] exp_l, exp_a, exp_b;
        reg [23:0]        exp_de2;
        reg               exp_oog;
        begin
            golden_eval(r, g, b, exp_l, exp_a, exp_b, exp_de2, exp_oog);

            @(negedge clk);
            in_valid = 1'b1;
            r_in     = r;
            g_in     = g;
            b_in     = b;
            @(posedge clk); // latched into input regs
            @(negedge clk);
            in_valid = 1'b0;
            @(posedge clk); // latched into output regs
            #1;

            total_checks = total_checks + 1;
            if (out_valid !== 1'b1 ||
                l_out !== exp_l || a_out !== exp_a || b_out !== exp_b ||
                delta_e2_out !== exp_de2 || out_of_gamut !== exp_oog) begin
                $display("FAIL [%0s] RGB=(%0d,%0d,%0d): got valid=%b Lab=(%0d,%0d,%0d) dE2=%0d oog=%b | exp Lab=(%0d,%0d,%0d) dE2=%0d oog=%b",
                         tag, r, g, b, out_valid, l_out, a_out, b_out, delta_e2_out, out_of_gamut,
                         exp_l, exp_a, exp_b, exp_de2, exp_oog);
                errors = errors + 1;
            end
        end
    endtask

    function [31:0] next_rand;
        input [31:0] s;
        begin
            next_rand = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    integer i;
    reg [7:0]  rr, gg, bb;
    reg [7:0]  stream_r [0:5];
    reg [7:0]  stream_g [0:5];
    reg [7:0]  stream_b [0:5];
    reg signed [11:0] exp_l_s, exp_a_s, exp_b_s;
    reg [23:0]        exp_de2_s;
    reg               exp_oog_s;

    initial begin
        errors       = 0;
        total_checks = 0;
        lfsr         = 32'hC1E1_AB76;

        // ---------------------------------------------------------------------
        // 1. D65 sRGB -> XYZ reset defaults: black, white, primaries, gray
        // ---------------------------------------------------------------------
        reset_dut();
        send_and_check(8'd0,   8'd0,   8'd0,   "D65_BLACK");
        if (l_out !== 12'sd0 || a_out !== 12'sd0 || b_out !== 12'sd0 ||
            delta_e2_out !== 24'd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_BLACK physical check");
            errors = errors + 1;
        end

        send_and_check(8'd255, 8'd255, 8'd255, "D65_WHITE");
        if (l_out !== 12'sd400 || a_out !== 12'sd0 || b_out !== 12'sd0 ||
            delta_e2_out !== 24'd160000 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_WHITE physical check: L=%0d a=%0d b=%0d dE2=%0d oog=%b",
                     l_out, a_out, b_out, delta_e2_out, out_of_gamut);
            errors = errors + 1;
        end

        send_and_check(8'd255, 8'd0,   8'd0,   "D65_RED");
        if (a_out <= 12'sd0 || b_out <= 12'sd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_RED chromaticity sign check");
            errors = errors + 1;
        end

        send_and_check(8'd0,   8'd255, 8'd0,   "D65_GREEN");
        if (a_out >= 12'sd0 || b_out <= 12'sd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_GREEN chromaticity sign check");
            errors = errors + 1;
        end

        send_and_check(8'd0,   8'd0,   8'd255, "D65_BLUE");
        if (b_out >= 12'sd0 || out_of_gamut !== 1'b0) begin
            $display("FAIL D65_BLUE chromaticity sign check");
            errors = errors + 1;
        end

        send_and_check(8'd0,   8'd255, 8'd255, "D65_CYAN");
        send_and_check(8'd255, 8'd0,   8'd255, "D65_MAGENTA");
        send_and_check(8'd255, 8'd255, 8'd0,   "D65_YELLOW");
        send_and_check(8'd128, 8'd128, 8'd128, "D65_MIDGRAY");

        // ---------------------------------------------------------------------
        // 2. Delta-E = 0 and nonzero reference checks
        // ---------------------------------------------------------------------
        write_cfg(4'hC, 16'd400); // l_ref = 100.00 (white)
        write_cfg(4'hD, 16'd0);   // a_ref = 0
        write_cfg(4'hE, 16'd0);   // b_ref = 0
        send_and_check(8'd255, 8'd255, 8'd255, "DE2_ZERO_WHITE");
        if (delta_e2_out !== 24'd0) begin
            $display("FAIL DE2_ZERO_WHITE expected 0, got %0d", delta_e2_out);
            errors = errors + 1;
        end

        send_and_check(8'd0, 8'd0, 8'd0, "DE2_BLACK_VS_WHT");
        if (delta_e2_out !== 24'd160000) begin
            $display("FAIL DE2_BLACK_VS_WHT expected 160000, got %0d", delta_e2_out);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // 3. Identity matrix & unit white point: linear/cbrt threshold tests
        // ---------------------------------------------------------------------
        write_cfg(4'h0, 16'd64); write_cfg(4'h1, 16'd0);  write_cfg(4'h2, 16'd0);
        write_cfg(4'h3, 16'd0);  write_cfg(4'h4, 16'd64); write_cfg(4'h5, 16'd0);
        write_cfg(4'h6, 16'd0);  write_cfg(4'h7, 16'd0);  write_cfg(4'h8, 16'd64);
        write_cfg(4'h9, 16'd256);
        write_cfg(4'hA, 16'd256);
        write_cfg(4'hB, 16'd256);
        write_cfg(4'hC, 16'd200);
        write_cfg(4'hD, 16'hFFE0); // -32
        write_cfg(4'hE, 16'd48);

        send_and_check(8'd0,   8'd0,   8'd0,   "ID_ZERO");
        send_and_check(8'd1,   8'd2,   8'd3,   "ID_THRESH_LO");   // t = 4, 8, 12 straddling t=9
        send_and_check(8'd2,   8'd2,   8'd2,   "ID_LINEAR_8");    // t = 8 (linear)
        send_and_check(8'd3,   8'd3,   8'd3,   "ID_CBRT_12");     // t = 12 (cbrt)
        send_and_check(8'd255, 8'd0,   8'd0,   "ID_SAT_R");
        send_and_check(8'd0,   8'd255, 8'd0,   "ID_SAT_G");
        send_and_check(8'd0,   8'd0,   8'd255, "ID_SAT_B");
        send_and_check(8'd255, 8'd255, 8'd255, "ID_MAX_RGB");

        // ---------------------------------------------------------------------
        // 4. Boundary & out-of-gamut tests: zero WP, max gain overflow,
        //    negative matrix clamp, and Delta-E^2 24-bit saturation
        // ---------------------------------------------------------------------
        // Zero white-point gains -> forces t = 0
        write_cfg(4'h9, 16'd0);
        write_cfg(4'hA, 16'd0);
        write_cfg(4'hB, 16'd0);
        send_and_check(8'd255, 8'd255, 8'd255, "ZERO_WP_GAIN");

        // Max gain + max matrix -> XYZ overflow, t overflow, L* > 100 -> out_of_gamut=1
        write_cfg(4'h0, 16'd127); write_cfg(4'h1, 16'd127); write_cfg(4'h2, 16'd127);
        write_cfg(4'h3, 16'd127); write_cfg(4'h4, 16'd127); write_cfg(4'h5, 16'd127);
        write_cfg(4'h6, 16'd127); write_cfg(4'h7, 16'd127); write_cfg(4'h8, 16'd127);
        write_cfg(4'h9, 16'd1023);
        write_cfg(4'hA, 16'd1023);
        write_cfg(4'hB, 16'd1023);
        send_and_check(8'd255, 8'd255, 8'd255, "MAX_OVF_OOG");
        if (out_of_gamut !== 1'b1) begin
            $display("FAIL MAX_OVF_OOG expected out_of_gamut=1");
            errors = errors + 1;
        end

        // Negative chromatic adaptation matrix -> negative XYZ clamped to 0, out_of_gamut=1
        write_cfg(4'h0, 16'hFFC0); // -64
        write_cfg(4'h1, 16'd0);
        write_cfg(4'h2, 16'd0);
        write_cfg(4'h3, 16'd0);
        write_cfg(4'h4, 16'd64);
        write_cfg(4'h5, 16'd0);
        write_cfg(4'h6, 16'd0);
        write_cfg(4'h7, 16'd0);
        write_cfg(4'h8, 16'd64);
        write_cfg(4'h9, 16'd256);
        write_cfg(4'hA, 16'd256);
        write_cfg(4'hB, 16'd256);
        send_and_check(8'd100, 8'd100, 8'd100, "NEG_XYZ_OOG");
        if (out_of_gamut !== 1'b1) begin
            $display("FAIL NEG_XYZ_OOG expected out_of_gamut=1");
            errors = errors + 1;
        end

        // Delta-E^2 24-bit saturation test: drive extreme positive chroma against -2048 refs
        write_cfg(4'h0, 16'd127); write_cfg(4'h1, 16'd0);   write_cfg(4'h2, 16'd0);
        write_cfg(4'h3, 16'd0);   write_cfg(4'h4, 16'd0);   write_cfg(4'h5, 16'd0);
        write_cfg(4'h6, 16'd0);   write_cfg(4'h7, 16'd0);   write_cfg(4'h8, 16'd127);
        write_cfg(4'h9, 16'd1023);
        write_cfg(4'hA, 16'd256);
        write_cfg(4'hB, 16'd1023);
        write_cfg(4'hC, 16'hF800); // -2048
        write_cfg(4'hD, 16'hF800); // -2048
        write_cfg(4'hE, 16'h07FF); // +2047
        send_and_check(8'd255, 8'd0, 8'd255, "DE2_SAT_24B");
        if (delta_e2_out !== 24'hFFFFFF || out_of_gamut !== 1'b1) begin
            $display("FAIL DE2_SAT_24B expected 24'hFFFFFF & oog=1, got %h oog=%b",
                     delta_e2_out, out_of_gamut);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // 5. Back-to-back streaming pipeline check (1 pixel/cycle throughput)
        // ---------------------------------------------------------------------
        reset_dut();
        stream_r[0] = 8'd0;   stream_g[0] = 8'd0;   stream_b[0] = 8'd0;
        stream_r[1] = 8'd255; stream_g[1] = 8'd0;   stream_b[1] = 8'd0;
        stream_r[2] = 8'd0;   stream_g[2] = 8'd255; stream_b[2] = 8'd0;
        stream_r[3] = 8'd0;   stream_g[3] = 8'd0;   stream_b[3] = 8'd255;
        stream_r[4] = 8'd180; stream_g[4] = 8'd90;  stream_b[4] = 8'd45;
        stream_r[5] = 8'd255; stream_g[5] = 8'd255; stream_b[5] = 8'd255;

        for (i = 0; i < 8; i = i + 1) begin
            @(negedge clk);
            if (i < 6) begin
                in_valid = 1'b1;
                r_in     = stream_r[i];
                g_in     = stream_g[i];
                b_in     = stream_b[i];
            end else begin
                in_valid = 1'b0;
                r_in     = 8'd0;
                g_in     = 8'd0;
                b_in     = 8'd0;
            end
            @(posedge clk);
            #1;
            if (i >= 1 && i <= 6) begin
                golden_eval(stream_r[i-1], stream_g[i-1], stream_b[i-1],
                            exp_l_s, exp_a_s, exp_b_s, exp_de2_s, exp_oog_s);
                total_checks = total_checks + 1;
                if (out_valid !== 1'b1 ||
                    l_out !== exp_l_s || a_out !== exp_a_s || b_out !== exp_b_s ||
                    delta_e2_out !== exp_de2_s || out_of_gamut !== exp_oog_s) begin
                    $display("FAIL STREAM[%0d]: got Lab=(%0d,%0d,%0d) dE2=%0d oog=%b | exp Lab=(%0d,%0d,%0d) dE2=%0d oog=%b",
                             i-1, l_out, a_out, b_out, delta_e2_out, out_of_gamut,
                             exp_l_s, exp_a_s, exp_b_s, exp_de2_s, exp_oog_s);
                    errors = errors + 1;
                end
            end else if (i == 7 && out_valid !== 1'b0) begin
                $display("FAIL STREAM trailing out_valid expected 0");
                errors = errors + 1;
            end
        end

        // ---------------------------------------------------------------------
        // 6. 40 pseudo-random vectors across varying matrices, WPs, refs & RGB
        // ---------------------------------------------------------------------
        for (i = 0; i < 40; i = i + 1) begin
            // Reprogram configuration every 5 vectors to cover diverse matrices
            if ((i % 5) == 0) begin
                lfsr = next_rand(lfsr); write_cfg(4'h0, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h1, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h2, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h3, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h4, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h5, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h6, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h7, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h8, {8'd0, lfsr[7:0]});
                lfsr = next_rand(lfsr); write_cfg(4'h9, {6'd0, lfsr[9:0]});
                lfsr = next_rand(lfsr); write_cfg(4'hA, {6'd0, lfsr[9:0]});
                lfsr = next_rand(lfsr); write_cfg(4'hB, {6'd0, lfsr[9:0]});
                lfsr = next_rand(lfsr); write_cfg(4'hC, {4'd0, lfsr[11:0]});
                lfsr = next_rand(lfsr); write_cfg(4'hD, {4'd0, lfsr[11:0]});
                lfsr = next_rand(lfsr); write_cfg(4'hE, {4'd0, lfsr[11:0]});
            end
            lfsr = next_rand(lfsr);
            rr = lfsr[7:0];
            gg = lfsr[15:8];
            bb = lfsr[23:16];
            send_and_check(rr, gg, bb, "RANDOM_VEC");
        end

        if (errors == 0) begin
            $display("PASS (%0d vectors verified)", total_checks);
        end else begin
            $display("FAIL (%0d errors out of %0d checks)", errors, total_checks);
        end
        $finish;
    end
endmodule
