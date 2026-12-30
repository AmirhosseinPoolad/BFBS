module tb_winograd_conv2d;

    // -------------------------------------------------------------------------
    // Independent clocks so full default DUT isn't clocked during small tests
    // -------------------------------------------------------------------------
    reg s_clk, d_clk;
    reg s_clk_en, d_clk_en;

    initial begin
        s_clk    = 1'b0;
        d_clk    = 1'b0;
        s_clk_en = 1'b0;
        d_clk_en = 1'b0;
    end

    always #5 if (s_clk_en) s_clk = ~s_clk;
    always #5 if (d_clk_en) d_clk = ~d_clk;

    // -------------------------------------------------------------------------
    // Helper functions for independent golden reference (NO Winograd math!)
    // -------------------------------------------------------------------------
    function signed [11:0] golden_postproc;
        input signed [63:0] conv_val;
        input signed [23:0] bias_val;
        input [4:0]         shift_val;
        input [1:0]         act_mode;
        reg signed [63:0]   sum_val;
        reg signed [63:0]   rnd_off;
        reg signed [63:0]   shifted;
        reg signed [11:0]   sat_v;
        begin
            rnd_off = (shift_val == 5'd0) ? 64'sd0 : (64'sd1 <<< (shift_val - 5'd1));
            sum_val = conv_val + {{40{bias_val[23]}}, bias_val} + rnd_off;
            shifted = sum_val >>> shift_val;
            if (shifted > 64'sd2047)
                sat_v = 12'sd2047;
            else if (shifted < -64'sd2048)
                sat_v = -12'sd2048;
            else
                sat_v = shifted[11:0];

            case (act_mode)
                2'd1:    golden_postproc = (sat_v < 12'sd0) ? 12'sd0 : sat_v;
                2'd2:    golden_postproc = (sat_v < 12'sd0) ? (sat_v >>> 3) : sat_v;
                default: golden_postproc = sat_v;
            endcase
        end
    endfunction

    function signed [11:0] smax4;
        input signed [11:0] a, b, c, d;
        reg signed [11:0] m0, m1;
        begin
            m0    = (a >= b) ? a : b;
            m1    = (c >= d) ? c : d;
            smax4 = (m0 >= m1) ? m0 : m1;
        end
    endfunction

    // Deterministic LCG for reproducible signed test stimuli
    reg [31:0] rng_state;
    function [31:0] next_rng;
        input [31:0] s;
        begin
            next_rng = s * 32'd1664525 + 32'd1013904223;
        end
    endfunction

    integer total_errors;
    integer total_checks;

    // =========================================================================
    // DUT 1: Small parameterized instance (CIN=4, COUT=4, IMG_W=8, IMG_H=8)
    // =========================================================================
    localparam S_CIN = 4, S_COUT = 4, S_W = 8, S_H = 8;

    reg                 s_rst_n, s_start, s_pool_en;
    wire                s_busy, s_done;
    reg  [4:0]          s_shift;
    reg  [1:0]          s_act_mode;
    reg                 s_ifm_we;
    reg  [1:0]          s_ifm_ch;
    reg  [2:0]          s_ifm_y, s_ifm_x;
    reg  [11:0]         s_ifm_data;
    reg                 s_wt_we;
    reg  [1:0]          s_wt_oc, s_wt_ic, s_wt_ky, s_wt_kx;
    reg  [11:0]         s_wt_data;
    reg                 s_bias_we;
    reg  [1:0]          s_bias_oc;
    reg  [23:0]         s_bias_data;
    reg                 s_ofm_re;
    reg  [1:0]          s_ofm_oc;
    reg  [2:0]          s_ofm_y, s_ofm_x;
    wire [11:0]         s_ofm_data;
    wire                s_ofm_valid;

    winograd_conv2d #(
        .CIN    (S_CIN),
        .COUT   (S_COUT),
        .IMG_W  (S_W),
        .IMG_H  (S_H),
        .DATA_W (12),
        .WT_W   (12),
        .BIAS_W (24)
    ) dut_small (
        .clk          (s_clk),
        .rst_n        (s_rst_n),
        .start        (s_start),
        .busy         (s_busy),
        .done         (s_done),
        .cfg_shift    (s_shift),
        .cfg_act_mode (s_act_mode),
        .cfg_pool_en  (s_pool_en),
        .ifm_we       (s_ifm_we),
        .ifm_ch       (s_ifm_ch),
        .ifm_y        (s_ifm_y),
        .ifm_x        (s_ifm_x),
        .ifm_data     (s_ifm_data),
        .wt_we        (s_wt_we),
        .wt_oc        (s_wt_oc),
        .wt_ic        (s_wt_ic),
        .wt_ky        (s_wt_ky),
        .wt_kx        (s_wt_kx),
        .wt_data      (s_wt_data),
        .bias_we      (s_bias_we),
        .bias_oc      (s_bias_oc),
        .bias_data    (s_bias_data),
        .ofm_re       (s_ofm_re),
        .ofm_oc       (s_ofm_oc),
        .ofm_y        (s_ofm_y),
        .ofm_x        (s_ofm_x),
        .ofm_data     (s_ofm_data),
        .ofm_valid    (s_ofm_valid)
    );

    reg signed [11:0] s_ifm_ref  [0:S_CIN-1][0:S_H-1][0:S_W-1];
    reg signed [11:0] s_wt_ref   [0:S_COUT-1][0:S_CIN-1][0:2][0:2];
    reg signed [23:0] s_bias_ref [0:S_COUT-1];
    reg signed [11:0] s_ofm_exp  [0:S_COUT-1][0:S_H-1][0:S_W-1];

    task s_load_and_run;
        input [4:0]  t_shift;
        input [1:0]  t_act;
        input        t_pool;
        input        load_mem;
        input [63:0] tag;
        integer ic, oc, y, x, ky, kx, iy, ix, cyc;
        integer out_h, out_w;
        reg signed [63:0] acc;
        reg signed [11:0] px, got, exp_v;
        integer rd_idx, total_rd;
        integer p0_oc, p0_y, p0_x;
        integer p1_oc, p1_y, p1_x;
        reg     p1_v;
        begin
            if (load_mem) begin
                // Write IFM
                for (ic = 0; ic < S_CIN; ic = ic + 1)
                    for (y = 0; y < S_H; y = y + 1)
                        for (x = 0; x < S_W; x = x + 1) begin
                            @(negedge s_clk);
                            s_ifm_we   = 1'b1;
                            s_ifm_ch   = ic[1:0];
                            s_ifm_y    = y[2:0];
                            s_ifm_x    = x[2:0];
                            s_ifm_data = s_ifm_ref[ic][y][x];
                        end
                @(negedge s_clk);
                s_ifm_we = 1'b0;

                // Write 3x3 weights
                for (oc = 0; oc < S_COUT; oc = oc + 1)
                    for (ic = 0; ic < S_CIN; ic = ic + 1)
                        for (ky = 0; ky < 3; ky = ky + 1)
                            for (kx = 0; kx < 3; kx = kx + 1) begin
                                @(negedge s_clk);
                                s_wt_we   = 1'b1;
                                s_wt_oc   = oc[1:0];
                                s_wt_ic   = ic[1:0];
                                s_wt_ky   = ky[1:0];
                                s_wt_kx   = kx[1:0];
                                s_wt_data = s_wt_ref[oc][ic][ky][kx];
                            end
                @(negedge s_clk);
                s_wt_we = 1'b0;

                // Write biases
                for (oc = 0; oc < S_COUT; oc = oc + 1) begin
                    @(negedge s_clk);
                    s_bias_we   = 1'b1;
                    s_bias_oc   = oc[1:0];
                    s_bias_data = s_bias_ref[oc];
                end
                @(negedge s_clk);
                s_bias_we = 1'b0;
            end

            // Independent direct spatial 3x3 2D convolution golden reference
            for (oc = 0; oc < S_COUT; oc = oc + 1) begin
                for (y = 0; y < S_H; y = y + 1) begin
                    for (x = 0; x < S_W; x = x + 1) begin
                        acc = 64'sd0;
                        for (ic = 0; ic < S_CIN; ic = ic + 1) begin
                            for (ky = 0; ky < 3; ky = ky + 1) begin
                                for (kx = 0; kx < 3; kx = kx + 1) begin
                                    iy = y + ky - 1;
                                    ix = x + kx - 1;
                                    if (iy < 0 || iy >= S_H || ix < 0 || ix >= S_W)
                                        px = 12'sd0;
                                    else
                                        px = s_ifm_ref[ic][iy][ix];
                                    acc = acc + ({{52{px[11]}}, px} *
                                                 {{52{s_wt_ref[oc][ic][ky][kx][11]}}, s_wt_ref[oc][ic][ky][kx]});
                                end
                            end
                        end
                        s_ofm_exp[oc][y][x] = golden_postproc(acc, s_bias_ref[oc], t_shift, t_act);
                    end
                end
            end

            // Trigger accelerator
            @(negedge s_clk);
            s_shift    = t_shift;
            s_act_mode = t_act;
            s_pool_en  = t_pool;
            s_start    = 1'b1;
            @(negedge s_clk);
            s_start    = 1'b0;

            cyc = 0;
            while (!s_done && cyc < 5000) begin
                @(posedge s_clk);
                cyc = cyc + 1;
            end
            if (!s_done) begin
                $display("FAIL [%0s]: small DUT timeout waiting for done", tag);
                total_errors = total_errors + 1;
            end

            // Pipelined 1-pixel/cycle readback across all output pixels
            out_h    = t_pool ? (S_H / 2) : S_H;
            out_w    = t_pool ? (S_W / 2) : S_W;
            total_rd = S_COUT * out_h * out_w;
            p1_v  = 1'b0;
            p0_oc = 0; p0_y = 0; p0_x = 0;
            p1_oc = 0; p1_y = 0; p1_x = 0;

            for (rd_idx = 0; rd_idx < total_rd + 1; rd_idx = rd_idx + 1) begin
                @(negedge s_clk);
                if (rd_idx < total_rd) begin
                    p0_x  = rd_idx % out_w;
                    p0_y  = (rd_idx / out_w) % out_h;
                    p0_oc = rd_idx / (out_w * out_h);
                    s_ofm_re = 1'b1;
                    s_ofm_oc = p0_oc[1:0];
                    s_ofm_y  = p0_y[2:0];
                    s_ofm_x  = p0_x[2:0];
                end else begin
                    s_ofm_re = 1'b0;
                end

                @(posedge s_clk);
                #1;
                if (p1_v) begin
                    if (!s_ofm_valid) begin
                        $display("FAIL [%0s]: s_ofm_valid=0 at oc=%0d y=%0d x=%0d", tag, p1_oc, p1_y, p1_x);
                        total_errors = total_errors + 1;
                    end
                    got = $signed(s_ofm_data);
                    if (t_pool)
                        exp_v = smax4(s_ofm_exp[p1_oc][2*p1_y][2*p1_x],   s_ofm_exp[p1_oc][2*p1_y][2*p1_x+1],
                                      s_ofm_exp[p1_oc][2*p1_y+1][2*p1_x], s_ofm_exp[p1_oc][2*p1_y+1][2*p1_x+1]);
                    else
                        exp_v = s_ofm_exp[p1_oc][p1_y][p1_x];
                    total_checks = total_checks + 1;
                    if (got !== exp_v) begin
                        if (total_errors < 20)
                            $display("FAIL [%0s]: oc=%0d y=%0d x=%0d got=%0d exp=%0d",
                                     tag, p1_oc, p1_y, p1_x, got, exp_v);
                        total_errors = total_errors + 1;
                    end
                end
                p1_v  = (rd_idx < total_rd);
                p1_oc = p0_oc; p1_y = p0_y; p1_x = p0_x;
            end
            @(negedge s_clk);
            s_ofm_re = 1'b0;
        end
    endtask

    // =========================================================================
    // DUT 2: 16-input-channel instance (CIN=16, COUT=2, IMG_W=4, IMG_H=8)
    //        Exercises the default gen_tree16 (TREE_STAGES=2) 16-input adder
    //        tree, >2^31 16-channel accumulator headroom (M_W=34, ACC_W=37),
    //        multi-channel COUT readout mux, and multi-tile border padding!
    // =========================================================================
    localparam D_CIN = 16, D_COUT = 2, D_W = 4, D_H = 8;

    reg                 d_rst_n, d_start, d_pool_en;
    wire                d_busy, d_done;
    reg  [4:0]          d_shift;
    reg  [1:0]          d_act_mode;
    reg                 d_ifm_we;
    reg  [3:0]          d_ifm_ch;
    reg  [2:0]          d_ifm_y;
    reg  [1:0]          d_ifm_x;
    reg  [11:0]         d_ifm_data;
    reg                 d_wt_we;
    reg                 d_wt_oc;
    reg  [3:0]          d_wt_ic;
    reg  [1:0]          d_wt_ky, d_wt_kx;
    reg  [11:0]         d_wt_data;
    reg                 d_bias_we;
    reg                 d_bias_oc;
    reg  [23:0]         d_bias_data;
    reg                 d_ofm_re;
    reg                 d_ofm_oc;
    reg  [2:0]          d_ofm_y;
    reg  [1:0]          d_ofm_x;
    wire [11:0]         d_ofm_data;
    wire                d_ofm_valid;

    winograd_conv2d #(
        .CIN    (D_CIN),
        .COUT   (D_COUT),
        .IMG_W  (D_W),
        .IMG_H  (D_H),
        .DATA_W (12),
        .WT_W   (12),
        .BIAS_W (24)
    ) dut_tree16 (
        .clk          (d_clk),
        .rst_n        (d_rst_n),
        .start        (d_start),
        .busy         (d_busy),
        .done         (d_done),
        .cfg_shift    (d_shift),
        .cfg_act_mode (d_act_mode),
        .cfg_pool_en  (d_pool_en),
        .ifm_we       (d_ifm_we),
        .ifm_ch       (d_ifm_ch),
        .ifm_y        (d_ifm_y),
        .ifm_x        (d_ifm_x),
        .ifm_data     (d_ifm_data),
        .wt_we        (d_wt_we),
        .wt_oc        (d_wt_oc),
        .wt_ic        (d_wt_ic),
        .wt_ky        (d_wt_ky),
        .wt_kx        (d_wt_kx),
        .wt_data      (d_wt_data),
        .bias_we      (d_bias_we),
        .bias_oc      (d_bias_oc),
        .bias_data    (d_bias_data),
        .ofm_re       (d_ofm_re),
        .ofm_oc       (d_ofm_oc),
        .ofm_y        (d_ofm_y),
        .ofm_x        (d_ofm_x),
        .ofm_data     (d_ofm_data),
        .ofm_valid    (d_ofm_valid)
    );

    reg signed [11:0] d_ifm_ref  [0:D_CIN-1][0:D_H-1][0:D_W-1];
    reg signed [11:0] d_wt_ref   [0:D_COUT-1][0:D_CIN-1][0:2][0:2];
    reg signed [23:0] d_bias_ref [0:D_COUT-1];
    reg signed [11:0] d_ofm_exp  [0:D_COUT-1][0:D_H-1][0:D_W-1];

    task d_load_and_run;
        input [4:0]  t_shift;
        input [1:0]  t_act;
        input        t_pool;
        input        load_mem;
        input [63:0] tag;
        integer ic, oc, y, x, ky, kx, iy, ix, cyc;
        integer out_h, out_w;
        reg signed [63:0] acc;
        reg signed [11:0] px, got, exp_v;
        // Pipelined readout tracking (2-cycle synchronous latency)
        integer rd_idx, total_rd;
        integer p0_oc, p0_y, p0_x;
        integer p1_oc, p1_y, p1_x;
        reg     p1_v;
        begin
            if (load_mem) begin
                // Write IFM
                for (ic = 0; ic < D_CIN; ic = ic + 1)
                    for (y = 0; y < D_H; y = y + 1)
                        for (x = 0; x < D_W; x = x + 1) begin
                            @(negedge d_clk);
                            d_ifm_we   = 1'b1;
                            d_ifm_ch   = ic[3:0];
                            d_ifm_y    = y[2:0];
                            d_ifm_x    = x[1:0];
                            d_ifm_data = d_ifm_ref[ic][y][x];
                        end
                @(negedge d_clk);
                d_ifm_we = 1'b0;

                // Write 3x3 weights
                for (oc = 0; oc < D_COUT; oc = oc + 1)
                    for (ic = 0; ic < D_CIN; ic = ic + 1)
                        for (ky = 0; ky < 3; ky = ky + 1)
                            for (kx = 0; kx < 3; kx = kx + 1) begin
                                @(negedge d_clk);
                                d_wt_we   = 1'b1;
                                d_wt_oc   = oc[0];
                                d_wt_ic   = ic[3:0];
                                d_wt_ky   = ky[1:0];
                                d_wt_kx   = kx[1:0];
                                d_wt_data = d_wt_ref[oc][ic][ky][kx];
                            end
                @(negedge d_clk);
                d_wt_we = 1'b0;

                // Write biases
                for (oc = 0; oc < D_COUT; oc = oc + 1) begin
                    @(negedge d_clk);
                    d_bias_we   = 1'b1;
                    d_bias_oc   = oc[0];
                    d_bias_data = d_bias_ref[oc];
                end
                @(negedge d_clk);
                d_bias_we = 1'b0;
            end

            // Direct spatial 3x3 2D convolution golden reference
            for (oc = 0; oc < D_COUT; oc = oc + 1) begin
                for (y = 0; y < D_H; y = y + 1) begin
                    for (x = 0; x < D_W; x = x + 1) begin
                        acc = 64'sd0;
                        for (ic = 0; ic < D_CIN; ic = ic + 1) begin
                            for (ky = 0; ky < 3; ky = ky + 1) begin
                                for (kx = 0; kx < 3; kx = kx + 1) begin
                                    iy = y + ky - 1;
                                    ix = x + kx - 1;
                                    if (iy < 0 || iy >= D_H || ix < 0 || ix >= D_W)
                                        px = 12'sd0;
                                    else
                                        px = d_ifm_ref[ic][iy][ix];
                                    acc = acc + ({{52{px[11]}}, px} *
                                                 {{52{d_wt_ref[oc][ic][ky][kx][11]}}, d_wt_ref[oc][ic][ky][kx]});
                                end
                            end
                        end
                        d_ofm_exp[oc][y][x] = golden_postproc(acc, d_bias_ref[oc], t_shift, t_act);
                    end
                end
            end

            // Trigger 16-channel accelerator
            @(negedge d_clk);
            d_shift    = t_shift;
            d_act_mode = t_act;
            d_pool_en  = t_pool;
            d_start    = 1'b1;
            @(negedge d_clk);
            d_start    = 1'b0;

            cyc = 0;
            while (!d_done && cyc < 5000) begin
                @(posedge d_clk);
                cyc = cyc + 1;
            end
            if (!d_done) begin
                $display("FAIL [%0s]: tree16 DUT timeout waiting for done", tag);
                total_errors = total_errors + 1;
            end

            // Pipelined 1-pixel/cycle readout across all output pixels
            out_h    = t_pool ? (D_H / 2) : D_H;
            out_w    = t_pool ? (D_W / 2) : D_W;
            total_rd = D_COUT * out_h * out_w;
            p1_v  = 1'b0;
            p0_oc = 0; p0_y = 0; p0_x = 0;
            p1_oc = 0; p1_y = 0; p1_x = 0;

            for (rd_idx = 0; rd_idx < total_rd + 1; rd_idx = rd_idx + 1) begin
                @(negedge d_clk);
                if (rd_idx < total_rd) begin
                    p0_x  = rd_idx % out_w;
                    p0_y  = (rd_idx / out_w) % out_h;
                    p0_oc = rd_idx / (out_w * out_h);
                    d_ofm_re = 1'b1;
                    d_ofm_oc = p0_oc[0];
                    d_ofm_y  = p0_y[2:0];
                    d_ofm_x  = p0_x[1:0];
                end else begin
                    d_ofm_re = 1'b0;
                end

                @(posedge d_clk);
                #1;
                if (p1_v) begin
                    if (!d_ofm_valid) begin
                        $display("FAIL [%0s]: d_ofm_valid=0 at oc=%0d y=%0d x=%0d", tag, p1_oc, p1_y, p1_x);
                        total_errors = total_errors + 1;
                    end
                    got = $signed(d_ofm_data);
                    if (t_pool)
                        exp_v = smax4(d_ofm_exp[p1_oc][2*p1_y][2*p1_x],   d_ofm_exp[p1_oc][2*p1_y][2*p1_x+1],
                                      d_ofm_exp[p1_oc][2*p1_y+1][2*p1_x], d_ofm_exp[p1_oc][2*p1_y+1][2*p1_x+1]);
                    else
                        exp_v = d_ofm_exp[p1_oc][p1_y][p1_x];
                    total_checks = total_checks + 1;
                    if (got !== exp_v) begin
                        if (total_errors < 20)
                            $display("FAIL [%0s]: oc=%0d y=%0d x=%0d got=%0d exp=%0d",
                                     tag, p1_oc, p1_y, p1_x, got, exp_v);
                        total_errors = total_errors + 1;
                    end
                end
                p1_v  = (rd_idx < total_rd);
                p1_oc = p0_oc; p1_y = p0_y; p1_x = p0_x;
            end
            @(negedge d_clk);
            d_ofm_re = 1'b0;
        end
    endtask

    // =========================================================================
    // Main test sequence
    // =========================================================================
    integer ic, oc, y, x, ky, kx;

    initial begin
        total_errors = 0;
        total_checks = 0;
        rng_state    = 32'h1357_2468;

        // Initialize all inputs
        s_rst_n = 1'b0; s_start = 1'b0; s_pool_en = 1'b0; s_shift = 5'd0; s_act_mode = 2'd0;
        s_ifm_we = 1'b0; s_ifm_ch = 2'd0; s_ifm_y = 3'd0; s_ifm_x = 3'd0; s_ifm_data = 12'd0;
        s_wt_we = 1'b0; s_wt_oc = 2'd0; s_wt_ic = 2'd0; s_wt_ky = 2'd0; s_wt_kx = 2'd0; s_wt_data = 12'd0;
        s_bias_we = 1'b0; s_bias_oc = 2'd0; s_bias_data = 24'd0;
        s_ofm_re = 1'b0; s_ofm_oc = 2'd0; s_ofm_y = 3'd0; s_ofm_x = 3'd0;

        d_rst_n = 1'b0; d_start = 1'b0; d_pool_en = 1'b0; d_shift = 5'd0; d_act_mode = 2'd0;
        d_ifm_we = 1'b0; d_ifm_ch = 4'd0; d_ifm_y = 3'd0; d_ifm_x = 2'd0; d_ifm_data = 12'd0;
        d_wt_we = 1'b0; d_wt_oc = 1'b0; d_wt_ic = 4'd0; d_wt_ky = 2'd0; d_wt_kx = 2'd0; d_wt_data = 12'd0;
        d_bias_we = 1'b0; d_bias_oc = 1'b0; d_bias_data = 24'd0;
        d_ofm_re = 1'b0; d_ofm_oc = 1'b0; d_ofm_y = 3'd0; d_ofm_x = 2'd0;

        // ---------------------------------------------------------------------
        // Phase 1: Small DUT (4x4, 8x8) comprehensive mode & boundary suite
        // ---------------------------------------------------------------------
        s_clk_en = 1'b1;
        repeat (4) @(posedge s_clk);
        s_rst_n = 1'b1;
        repeat (2) @(posedge s_clk);

        for (ic = 0; ic < S_CIN; ic = ic + 1)
            for (y = 0; y < S_H; y = y + 1)
                for (x = 0; x < S_W; x = x + 1) begin
                    rng_state = next_rng(rng_state);
                    s_ifm_ref[ic][y][x] = $signed(rng_state[27:16]);
                end
        for (oc = 0; oc < S_COUT; oc = oc + 1) begin
            rng_state = next_rng(rng_state);
            s_bias_ref[oc] = $signed(rng_state[31:8]);
            for (ic = 0; ic < S_CIN; ic = ic + 1)
                for (ky = 0; ky < 3; ky = ky + 1)
                    for (kx = 0; kx < 3; kx = kx + 1) begin
                        rng_state = next_rng(rng_state);
                        s_wt_ref[oc][ic][ky][kx] = $signed(rng_state[27:16]);
                    end
        end

        s_load_and_run(5'd12, 2'd0, 1'b0, 1'b1, "S_LIN");   // Linear
        s_load_and_run(5'd11, 2'd1, 1'b0, 1'b0, "S_RELU");  // ReLU
        s_load_and_run(5'd11, 2'd2, 1'b0, 1'b0, "S_LRELU"); // LeakyReLU
        s_load_and_run(5'd12, 2'd1, 1'b1, 1'b0, "S_POOLR"); // ReLU + 2x2 MaxPool
        s_load_and_run(5'd12, 2'd0, 1'b1, 1'b0, "S_POOLL"); // Linear + 2x2 MaxPool

        // Exact zero-shift integer convolution (no rounding/saturation)
        for (ic = 0; ic < S_CIN; ic = ic + 1)
            for (y = 0; y < S_H; y = y + 1)
                for (x = 0; x < S_W; x = x + 1) begin
                    rng_state = next_rng(rng_state);
                    s_ifm_ref[ic][y][x] = $signed({{8{rng_state[19]}}, rng_state[19:16]});
                end
        for (oc = 0; oc < S_COUT; oc = oc + 1) begin
            s_bias_ref[oc] = (oc == 0) ? 24'sd0 : ((oc == 1) ? -24'sd17 : 24'sd33);
            for (ic = 0; ic < S_CIN; ic = ic + 1)
                for (ky = 0; ky < 3; ky = ky + 1)
                    for (kx = 0; kx < 3; kx = kx + 1) begin
                        rng_state = next_rng(rng_state);
                        s_wt_ref[oc][ic][ky][kx] = $signed({{8{rng_state[19]}}, rng_state[19:16]});
                    end
        end
        s_load_and_run(5'd0, 2'd0, 1'b0, 1'b1, "S_EXACT0");

        // Extreme saturation & full-scale dynamic range (-2048/+2047)
        for (ic = 0; ic < S_CIN; ic = ic + 1)
            for (y = 0; y < S_H; y = y + 1)
                for (x = 0; x < S_W; x = x + 1)
                    s_ifm_ref[ic][y][x] = ((y + x + ic) & 1) ? -12'sd2048 : 12'sd2047;
        for (oc = 0; oc < S_COUT; oc = oc + 1) begin
            s_bias_ref[oc] = (oc == 0) ? 24'sd8388607 :
                             (oc == 1) ? -24'sd8388608 : 24'sd0;
            for (ic = 0; ic < S_CIN; ic = ic + 1)
                for (ky = 0; ky < 3; ky = ky + 1)
                    for (kx = 0; kx < 3; kx = kx + 1)
                        s_wt_ref[oc][ic][ky][kx] = (oc[0]) ? -12'sd2048 : 12'sd2047;
        end
        s_load_and_run(5'd4, 2'd0, 1'b0, 1'b1, "S_SAT");
        s_clk_en = 1'b0;

        // ---------------------------------------------------------------------
        // Phase 2: 16-Channel Tree DUT (CIN=16, COUT=2, IMG_W=4, IMG_H=8)
        //   Rows 0..3: random signed 12b; Rows 4..7: worst-case -2048
        //   OC 0: worst-case -2048 weights; OC 1: random + extreme +2047 weights
        //   Exercises default gen_tree16 (TREE_STAGES=2), >2^31 16-channel
        //   accumulator headroom, multi-channel COUT mux, and 2x2 max-pool!
        // ---------------------------------------------------------------------
        d_clk_en = 1'b1;
        repeat (4) @(posedge d_clk);
        d_rst_n = 1'b1;
        repeat (2) @(posedge d_clk);

        for (ic = 0; ic < D_CIN; ic = ic + 1)
            for (y = 0; y < D_H; y = y + 1)
                for (x = 0; x < D_W; x = x + 1) begin
                    if (y >= 4) begin
                        d_ifm_ref[ic][y][x] = -12'sd2048;
                    end else begin
                        rng_state = next_rng(rng_state);
                        d_ifm_ref[ic][y][x] = $signed(rng_state[27:16]);
                    end
                end
        for (oc = 0; oc < D_COUT; oc = oc + 1) begin
            rng_state = next_rng(rng_state);
            d_bias_ref[oc] = $signed(rng_state[31:8]);
            for (ic = 0; ic < D_CIN; ic = ic + 1)
                for (ky = 0; ky < 3; ky = ky + 1)
                    for (kx = 0; kx < 3; kx = kx + 1) begin
                        if (oc == 0) begin
                            d_wt_ref[oc][ic][ky][kx] = -12'sd2048;
                        end else begin
                            rng_state = next_rng(rng_state);
                            d_wt_ref[oc][ic][ky][kx] = (ic >= 12) ? 12'sd2047 : $signed(rng_state[27:16]);
                        end
                    end
        end

        d_load_and_run(5'd19, 2'd0, 1'b0, 1'b1, "D_LIN");   // Linear + >2^31 16-ch acc check
        d_load_and_run(5'd13, 2'd2, 1'b1, 1'b0, "D_LPOOL"); // LeakyReLU + 2x2 MaxPool + sat
        d_load_and_run(5'd13, 2'd1, 1'b1, 1'b0, "D_RPOOL"); // ReLU + 2x2 MaxPool + sat
        d_clk_en = 1'b0;

        if (total_errors == 0) begin
            $display("PASS (%0d bit-exact checks across CIN=4 8x8 and CIN=16 4x8 Winograd Conv2D)", total_checks);
        end else begin
            $display("FAIL (%0d errors out of %0d checks)", total_errors, total_checks);
        end
        $finish;
    end

endmodule
