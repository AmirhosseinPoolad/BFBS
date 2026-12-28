// Self-checking testbench for optics_ray_abcd (pure Verilog-2005).
// Uses N_LANES = 4, RAY_DEPTH = 16, W = 12 (Q2.9 fixed-point).
`timescale 1ns/1ps

module tb_optics_ray_abcd;
    localparam N_LANES   = 4;
    localparam N_SURF    = 4;
    localparam RAY_DEPTH = 16;
    localparam W         = 12;
    localparam LANE_W    = 2;
    localparam ADDR_W    = 4;

    reg                clk;
    reg                rst;
    reg                lens_we;
    reg  [1:0]         lens_surf;
    reg  [2:0]         lens_param;
    reg  signed [W-1:0] lens_data;
    reg                ray_we;
    reg  [LANE_W-1:0]  ray_lane;
    reg  [ADDR_W-1:0]  ray_addr;
    reg  signed [W-1:0] ray_y_in;
    reg  signed [W-1:0] ray_u_in;
    reg                start;
    reg  [ADDR_W-1:0]  n_rays;
    wire               busy;
    reg  [LANE_W-1:0]  rd_lane;
    reg  [ADDR_W-1:0]  rd_addr;
    wire signed [W-1:0] rd_y;
    wire signed [W-1:0] rd_u;
    wire               rd_vig;

    optics_ray_abcd #(
        .N_LANES(N_LANES),
        .RAY_DEPTH(RAY_DEPTH),
        .W(W)
    ) dut (
        .clk(clk),
        .rst(rst),
        .lens_we(lens_we),
        .lens_surf(lens_surf),
        .lens_param(lens_param),
        .lens_data(lens_data),
        .ray_we(ray_we),
        .ray_lane(ray_lane),
        .ray_addr(ray_addr),
        .ray_y_in(ray_y_in),
        .ray_u_in(ray_u_in),
        .start(start),
        .n_rays(n_rays),
        .busy(busy),
        .rd_lane(rd_lane),
        .rd_addr(rd_addr),
        .rd_y(rd_y),
        .rd_u(rd_u),
        .rd_vig(rd_vig)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Shadow state for golden integer reference
    integer ref_a    [0:3];
    integer ref_b    [0:3];
    integer ref_c    [0:3];
    integer ref_d    [0:3];
    integer ref_sph  [0:3];
    integer ref_coma [0:3];
    integer ref_aper [0:3];

    integer in_y_mem [0:N_LANES-1][0:RAY_DEPTH-1];
    integer in_u_mem [0:N_LANES-1][0:RAY_DEPTH-1];

    integer errors;
    integer total_checks;
    integer seed;

    // Floor division by 512 (exact match to 2's complement >>> 9)
    function integer asr9;
        input integer val;
        begin
            if (val >= 0)
                asr9 = val / 512;
            else
                asr9 = -((-val + 511) / 512);
        end
    endfunction

    function integer sat12;
        input integer val;
        begin
            if (val > 2047)
                sat12 = 2047;
            else if (val < -2048)
                sat12 = -2048;
            else
                sat12 = val;
        end
    endfunction

    function integer iabs;
        input integer val;
        begin
            iabs = (val < 0) ? -val : val;
        end
    endfunction

    task ref_trace_ray;
        input  integer y_init;
        input  integer u_init;
        output integer y_out;
        output integer u_out;
        output integer vig_out;
        integer s, y_cur, u_cur, v_cur;
        integer y2, y3, y2u, y_nxt, u_nxt;
        begin
            y_cur = y_init;
            u_cur = u_init;
            v_cur = 0;
            for (s = 0; s < 4; s = s + 1) begin
                y2    = sat12(asr9(y_cur * y_cur + 256));
                y3    = sat12(asr9(y2 * y_cur + 256));
                y2u   = sat12(asr9(y2 * u_cur + 256));
                y_nxt = sat12(asr9(ref_a[s]*y_cur + ref_b[s]*u_cur +
                                   ref_sph[s]*y3 + ref_coma[s]*y2u + 256));
                u_nxt = sat12(asr9(ref_c[s]*y_cur + ref_d[s]*u_cur +
                                   ref_sph[s]*y3 + ref_coma[s]*y2u + 256));
                if (iabs(y_nxt) > ref_aper[s])
                    v_cur = 1;
                y_cur = y_nxt;
                u_cur = u_nxt;
            end
            y_out   = y_cur;
            u_out   = u_cur;
            vig_out = v_cur;
        end
    endtask

    task write_lens_param;
        input [1:0]         surf;
        input [2:0]         param;
        input signed [W-1:0] val;
        integer sval;
        begin
            @(negedge clk);
            lens_we    = 1'b1;
            lens_surf  = surf;
            lens_param = param;
            lens_data  = val;
            @(posedge clk);
            @(negedge clk);
            lens_we    = 1'b0;
            sval = val;
            case (param)
                3'd0: ref_a[surf]    = sval;
                3'd1: ref_b[surf]    = sval;
                3'd2: ref_c[surf]    = sval;
                3'd3: ref_d[surf]    = sval;
                3'd4: ref_sph[surf]  = sval;
                3'd5: ref_coma[surf] = sval;
                3'd6: ref_aper[surf] = sval;
                default: ;
            endcase
        end
    endtask

    task load_surface;
        input [1:0]         surf;
        input signed [W-1:0] a, b, c, d, sph, coma, aper;
        begin
            write_lens_param(surf, 3'd0, a);
            write_lens_param(surf, 3'd1, b);
            write_lens_param(surf, 3'd2, c);
            write_lens_param(surf, 3'd3, d);
            write_lens_param(surf, 3'd4, sph);
            write_lens_param(surf, 3'd5, coma);
            write_lens_param(surf, 3'd6, aper);
        end
    endtask

    task write_ray;
        input [LANE_W-1:0]  lane;
        input [ADDR_W-1:0]  addr;
        input signed [W-1:0] yv;
        input signed [W-1:0] uv;
        begin
            @(negedge clk);
            ray_we   = 1'b1;
            ray_lane = lane;
            ray_addr = addr;
            ray_y_in = yv;
            ray_u_in = uv;
            @(posedge clk);
            @(negedge clk);
            ray_we   = 1'b0;
            in_y_mem[lane][addr] = yv;
            in_u_mem[lane][addr] = uv;
        end
    endtask

    task run_trace;
        input [ADDR_W-1:0] count;
        integer timeout;
        begin
            @(negedge clk);
            start  = 1'b1;
            n_rays = count;
            @(posedge clk);
            @(negedge clk);
            start  = 1'b0;
            timeout = 0;
            while (!busy && timeout < 10) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            timeout = 0;
            while (busy && timeout < 1000) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            if (busy) begin
                $display("FAIL: timeout waiting for busy to clear");
                $finish;
            end
        end
    endtask

    task check_rays;
        input integer count;
        input [8*24-1:0] tag;
        integer l, r;
        integer exp_y, exp_u, exp_v;
        integer got_y, got_u, got_v;
        begin
            for (l = 0; l < N_LANES; l = l + 1) begin
                for (r = 0; r < count; r = r + 1) begin
                    @(negedge clk);
                    rd_lane = l[LANE_W-1:0];
                    rd_addr = r[ADDR_W-1:0];
                    @(posedge clk);
                    #1;
                    got_y = rd_y;
                    got_u = rd_u;
                    got_v = rd_vig;
                    ref_trace_ray(in_y_mem[l][r], in_u_mem[l][r], exp_y, exp_u, exp_v);
                    total_checks = total_checks + 1;
                    if (got_y !== exp_y || got_u !== exp_u || got_v !== exp_v) begin
                        $display("FAIL [%0s] lane=%0d addr=%0d in=(%0d,%0d) got=(%0d,%0d,v=%0d) exp=(%0d,%0d,v=%0d)",
                                 tag, l, r, in_y_mem[l][r], in_u_mem[l][r],
                                 got_y, got_u, got_v, exp_y, exp_u, exp_v);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    function signed [W-1:0] rand_range;
        input integer lo;
        input integer hi;
        integer r, span;
        begin
            r = $random(seed);
            if (r < 0) r = -r;
            span = hi - lo + 1;
            rand_range = lo + (r % span);
        end
    endfunction

    integer s, l, r, t;
    integer exp_y, exp_u, exp_v;
    reg signed [W-1:0] ry, ru;
    reg signed [W-1:0] pa, pb, pc, pd, psph, pcoma, paper;

    initial begin
        rst        = 1'b1;
        lens_we    = 1'b0;
        lens_surf  = 2'd0;
        lens_param = 3'd0;
        lens_data  = 0;
        ray_we     = 1'b0;
        ray_lane   = 0;
        ray_addr   = 0;
        ray_y_in   = 0;
        ray_u_in   = 0;
        start      = 1'b0;
        n_rays     = 0;
        rd_lane    = 0;
        rd_addr    = 0;
        errors     = 0;
        total_checks = 0;
        seed       = 32'h13579BDF;

        for (s = 0; s < 4; s = s + 1) begin
            ref_a[s]    = 512;
            ref_b[s]    = 0;
            ref_c[s]    = 0;
            ref_d[s]    = 512;
            ref_sph[s]  = 0;
            ref_coma[s] = 0;
            ref_aper[s] = 2047;
        end

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // ------------------------------------------------------------------
        // Test 1: Reset identity stack (full depth via n_rays = 0)
        // ------------------------------------------------------------------
        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RAY_DEPTH; r = r + 1) begin
                ry = (l - 1) * 200 + (r - 8) * 60;
                ru = (r - 7) * 50 - l * 40;
                write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], ry, ru);
            end
        end
        run_trace(4'd0); // 0 => full RAY_DEPTH (16)
        check_rays(RAY_DEPTH, "identity");

        // ------------------------------------------------------------------
        // Test 2: Free-space propagation (A=1, B=d, C=0, D=1), total d = 1.5
        //   d0=0.25 (128), d1=0.50 (256), d2=0.25 (128), d3=0.50 (256)
        // ------------------------------------------------------------------
        load_surface(2'd0, 12'sd512, 12'sd128, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd1, 12'sd512, 12'sd256, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd2, 12'sd512, 12'sd128, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd3, 12'sd512, 12'sd256, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);

        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < 10; r = r + 1) begin
                ry = (r - 5) * 64 + l * 32;
                ru = (l - 2) * 128 + (r - 4) * 32;
                write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], ry, ru);
            end
        end
        run_trace(4'd10);
        check_rays(10, "free_space");

        // Analytic check for lane 0, ray 5: y_in=0, u_in=-224 (-7/16) -> y_out = 1.5*(-224) = -336
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd5;
        @(posedge clk); #1;
        if (rd_y !== -12'sd336 || rd_u !== -12'sd224 || rd_vig !== 1'b0) begin
            $display("FAIL [free_space_analytic] got=(%0d,%0d,v=%0d) exp=(-336,-224,v=0)",
                     rd_y, rd_u, rd_vig);
            errors = errors + 1;
        end

        // ------------------------------------------------------------------
        // Test 3: Thin-lens focusing
        //   Surf 0: Thin lens f = 1.0  (A=1, B=0, C=-1.0, D=1)
        //   Surf 1: Drift d = 1.0      (A=1, B=1.0, C=0, D=1) -> collimated rays focus at y=0!
        //   Surf 2: Identity           (A=1, B=0, C=0, D=1)
        //   Surf 3: Thin lens f = 2.0  (A=1, B=0, C=-0.5, D=1) -> at y=0, u unchanged!
        // ------------------------------------------------------------------
        load_surface(2'd0, 12'sd512, 12'sd0,  -12'sd512, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd1, 12'sd512, 12'sd512, 12'sd0,   12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd2, 12'sd512, 12'sd0,   12'sd0,   12'sd512, 12'sd0, 12'sd0, 12'sd2047);
        load_surface(2'd3, 12'sd512, 12'sd0,  -12'sd256, 12'sd512, 12'sd0, 12'sd0, 12'sd2047);

        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RAY_DEPTH; r = r + 1) begin
                // Collimated input rays (u=0) on lanes 0..1; skewed rays on lanes 2..3
                ry = (r - 8) * 100;
                ru = (l < 2) ? 12'sd0 : ((r - 8) * 40);
                write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], ry, ru);
            end
        end
        run_trace(4'd0);
        check_rays(RAY_DEPTH, "thin_lens");

        // Verify collimated rays on lane 0 all focus to y=0 with u=-y_in
        for (r = 0; r < RAY_DEPTH; r = r + 1) begin
            @(negedge clk); rd_lane = 2'd0; rd_addr = r[ADDR_W-1:0];
            @(posedge clk); #1;
            if (rd_y !== 12'sd0 || rd_u !== -in_y_mem[0][r]) begin
                $display("FAIL [thin_lens_focus] r=%0d got=(%0d,%0d) exp=(0,%0d)",
                         r, rd_y, rd_u, -in_y_mem[0][r]);
                errors = errors + 1;
            end
        end

        // ------------------------------------------------------------------
        // Test 4: Non-zero Seidel 3rd-order spherical & coma aberrations
        // ------------------------------------------------------------------
        load_surface(2'd0, 12'sd512, 12'sd128, -12'sd384, 12'sd512, -12'sd64,  12'sd48, 12'sd1500);
        load_surface(2'd1, 12'sd512, 12'sd256,  12'sd192, 12'sd512,  12'sd96, -12'sd80, 12'sd1500);
        load_surface(2'd2, 12'sd480, 12'sd192, -12'sd320, 12'sd496, -12'sd112, 12'sd64, 12'sd1500);
        load_surface(2'd3, 12'sd512, 12'sd320, -12'sd128, 12'sd512,  12'sd48,  12'sd32, 12'sd1500);

        for (l = 0; l < N_LANES; l = l + 1) begin
            for (r = 0; r < RAY_DEPTH; r = r + 1) begin
                ry = (r - 8) * 140 + (l - 2) * 35;
                ru = (l - 1) * 160 + (r - 7) * 45;
                write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], ry, ru);
            end
        end
        run_trace(4'd0);
        check_rays(RAY_DEPTH, "seidel_aberr");

        // Explicit collimated spherical-aberration physics check (u_in = 0, c_sph != 0 => u_out != 0)
        load_surface(2'd0, 12'sd512, 12'sd0, 12'sd0, 12'sd512, -12'sd128, 12'sd0, 12'sd2047);
        load_surface(2'd1, 12'sd512, 12'sd0, 12'sd0, 12'sd512,  12'sd0,   12'sd0, 12'sd2047);
        load_surface(2'd2, 12'sd512, 12'sd0, 12'sd0, 12'sd512,  12'sd0,   12'sd0, 12'sd2047);
        load_surface(2'd3, 12'sd512, 12'sd0, 12'sd0, 12'sd512,  12'sd0,   12'sd0, 12'sd2047);
        write_ray(2'd0, 4'd0, 12'sd512, 12'sd0); // y = 1.0, u = 0 -> y3 = 1.0 -> u_out = -0.25 (-128)
        run_trace(4'd1);
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd0; @(posedge clk); #1;
        if (rd_u !== -12'sd128) begin
            $display("FAIL [collimated_sph] got u=%0d exp=-128", rd_u);
            errors = errors + 1;
        end

        // ------------------------------------------------------------------
        // Test 5: Aperture vignetting (surface-specific clipping & sticky flag)
        //   Surf 0: Identity with tight aperture y_aper = 400
        //   Surf 1: Scaling y' = 0.5*y (brings y back inside aperture!) with y_aper = 1000
        //   Surf 2: Identity with y_aper = 300
        //   Surf 3: Identity with y_aper = 250
        // ------------------------------------------------------------------
        load_surface(2'd0, 12'sd512, 12'sd0, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd400);
        load_surface(2'd1, 12'sd256, 12'sd0, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd1000);
        load_surface(2'd2, 12'sd512, 12'sd0, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd300);
        load_surface(2'd3, 12'sd512, 12'sd0, 12'sd0, 12'sd512, 12'sd0, 12'sd0, 12'sd250);

        // Specific boundary rays on lane 0:
        write_ray(2'd0, 4'd0,  12'sd400, 12'sd0); // |y0|=400 <= 400, |y1..3|=200 <= 250 -> vig=0
        write_ray(2'd0, 4'd1,  12'sd401, 12'sd0); // |y0|=401 > 400 (sticky!), |y1..3|=201 -> vig=1
        write_ray(2'd0, 4'd2, -12'sd400, 12'sd0); // |-400|=400 <= 400 -> vig=0
        write_ray(2'd0, 4'd3, -12'sd401, 12'sd0); // |-401|=401 > 400 -> vig=1
        write_ray(2'd0, 4'd4, -12'sd2048, 12'sd0);// extreme -2048 corner case -> vig=1
        // Fill remaining lanes
        for (l = 1; l < N_LANES; l = l + 1) begin
            for (r = 0; r < 5; r = r + 1) begin
                write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], (r - 2) * 300, l * 50);
            end
        end
        run_trace(4'd5);
        check_rays(5, "vignetting");

        // Verify explicit sticky vignetting flags on lane 0
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd0; @(posedge clk); #1;
        if (rd_vig !== 1'b0) begin $display("FAIL [vig_exact_ok]"); errors = errors + 1; end
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd1; @(posedge clk); #1;
        if (rd_vig !== 1'b1) begin $display("FAIL [vig_sticky_pos]"); errors = errors + 1; end
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd2; @(posedge clk); #1;
        if (rd_vig !== 1'b0) begin $display("FAIL [vig_exact_neg_ok]"); errors = errors + 1; end
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd3; @(posedge clk); #1;
        if (rd_vig !== 1'b1) begin $display("FAIL [vig_sticky_neg]"); errors = errors + 1; end
        @(negedge clk); rd_lane = 2'd0; rd_addr = 4'd4; @(posedge clk); #1;
        if (rd_vig !== 1'b1) begin $display("FAIL [vig_min_val]"); errors = errors + 1; end

        // ------------------------------------------------------------------
        // Test 6: Randomized prescriptions & ray bundles (including saturation)
        // ------------------------------------------------------------------
        for (t = 0; t < 8; t = t + 1) begin
            for (s = 0; s < 4; s = s + 1) begin
                pa    = rand_range(-700, 700);
                pb    = rand_range(-600, 600);
                pc    = rand_range(-600, 600);
                pd    = rand_range(-700, 700);
                psph  = rand_range(-400, 400);
                pcoma = rand_range(-400, 400);
                paper = rand_range(200, 1900);
                load_surface(s[1:0], pa, pb, pc, pd, psph, pcoma, paper);
            end
            for (l = 0; l < N_LANES; l = l + 1) begin
                for (r = 0; r < RAY_DEPTH; r = r + 1) begin
                    ry = rand_range(-2048, 2047);
                    ru = rand_range(-2048, 2047);
                    write_ray(l[LANE_W-1:0], r[ADDR_W-1:0], ry, ru);
                end
            end
            if (t == 0) begin
                run_trace(4'd1);
                check_rays(1, "rand_1ray");
            end else if (t == 1) begin
                run_trace(4'd7);
                check_rays(7, "rand_7ray");
            end else begin
                run_trace(4'd0);
                check_rays(RAY_DEPTH, "rand_full");
            end
        end

        if (errors == 0) begin
            $display("PASS (%0d ray checks verified)", total_checks);
        end else begin
            $display("FAIL (%0d errors out of %0d checks)", errors, total_checks);
        end
        $finish;
    end
endmodule
