module tb_trinomial_am_option;
    localparam PRICE_W    = 24;
    localparam FRAC_W     = 16;
    localparam PROB_W     = 18;
    localparam UNROLL_T   = 32;
    localparam PAR_J      = 64;
    localparam NUM_CHUNKS = 8;
    localparam MAX_NODES  = NUM_CHUNKS * PAR_J; // 512
    localparam CENTER     = MAX_NODES / 2;      // 256

    reg                clk;
    reg                rst_n;
    reg                spot_we;
    reg                cfg_we;
    reg  [8:0]         host_addr;
    reg  [PRICE_W-1:0] host_wdata;
    reg                start;
    reg  [1:0]         aux_sel;

    wire               busy;
    wire               done;
    wire [PRICE_W-1:0] opt_price;
    wire [PRICE_W-1:0] opt_delta;
    wire [15:0]        early_ex_cnt;
    wire [PRICE_W+1:0] aux_rdata;

    trinomial_am_option #(
        .PRICE_W    (PRICE_W),
        .FRAC_W     (FRAC_W),
        .PROB_W     (PROB_W),
        .UNROLL_T   (UNROLL_T),
        .PAR_J      (PAR_J),
        .NUM_CHUNKS (NUM_CHUNKS)
    ) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .spot_we      (spot_we),
        .cfg_we       (cfg_we),
        .host_addr    (host_addr),
        .host_wdata   (host_wdata),
        .start        (start),
        .aux_sel      (aux_sel),
        .busy         (busy),
        .done         (done),
        .opt_price    (opt_price),
        .opt_delta    (opt_delta),
        .early_ex_cnt (early_ex_cnt),
        .aux_rdata    (aux_rdata)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ------------------------------------------------------------------------
    // Golden double-precision Kamrad-Ritchken trinomial lattice reference
    // ------------------------------------------------------------------------
    real g_spot  [0:MAX_NODES-1];
    real g_vcur  [0:MAX_NODES-1];
    real g_vnxt  [0:MAX_NODES-1];

    real g_price, g_delta, g_theta_num, g_gamma_num;
    real g_du, g_dm, g_dd;
    integer g_early_cnt;

    real dut_price_r, dut_delta_r, dut_theta_r, dut_gamma_r, dut_rd_center_r;
    integer dut_early_i;
    integer err_cnt;

    function [PRICE_W-1:0] real_to_q8_16;
        input real x;
        real scaled;
        integer iv;
        begin
            if (x <= 0.0) begin
                real_to_q8_16 = {PRICE_W{1'b0}};
            end else begin
                scaled = x * 65536.0 + 0.5;
                if (scaled >= 16777215.0)
                    real_to_q8_16 = {PRICE_W{1'b1}};
                else begin
                    iv = scaled;
                    real_to_q8_16 = iv[PRICE_W-1:0];
                end
            end
        end
    endfunction

    function [PROB_W-1:0] real_to_q0_18;
        input real x;
        real scaled;
        integer iv;
        begin
            if (x <= 0.0) begin
                real_to_q0_18 = {PROB_W{1'b0}};
            end else begin
                scaled = x * 262144.0 + 0.5;
                if (scaled >= 262143.0)
                    real_to_q0_18 = {PROB_W{1'b1}};
                else begin
                    iv = scaled;
                    real_to_q0_18 = iv[PROB_W-1:0];
                end
            end
        end
    endfunction

    function real q8_16_u_to_real;
        input [PRICE_W-1:0] val;
        begin
            q8_16_u_to_real = val / 65536.0;
        end
    endfunction

    function real q7_16_s_to_real;
        input signed [PRICE_W-1:0] val;
        real rval;
        begin
            rval = val;
            q7_16_s_to_real = rval / 65536.0;
        end
    endfunction

    function real q_s26_to_real;
        input signed [PRICE_W+1:0] val;
        real rval;
        begin
            rval = val;
            q_s26_to_real = rval / 65536.0;
        end
    endfunction

    function real abs_real;
        input real x;
        begin
            abs_real = (x < 0.0) ? -x : x;
        end
    endfunction

    task run_golden;
        input real    s0;
        input real    strike;
        input real    rate;
        input real    sigma;
        input real    maturity;
        input integer n_steps;
        input integer is_put;
        input integer is_american;
        integer t, j;
        real dt, lam, dx, mu, disc, pu, pm, pd;
        real intr, cont;
        real v_t1_m1, v_t1_0, v_t1_p1;
        real v_t2_m2, v_t2_0, v_t2_p2;
        begin
            dt   = maturity / n_steps;
            lam  = $sqrt(1.5); // Kamrad-Ritchken stretch parameter (p_m = 1/3)
            dx   = lam * sigma * $sqrt(dt);
            mu   = rate - 0.5 * sigma * sigma;
            disc = $exp(-rate * dt);

            pu = 0.5 / (lam * lam) + (mu * $sqrt(dt)) / (2.0 * lam * sigma);
            pd = 0.5 / (lam * lam) - (mu * $sqrt(dt)) / (2.0 * lam * sigma);
            pm = 1.0 - 1.0 / (lam * lam);

            g_du = disc * pu;
            g_dm = disc * pm;
            g_dd = disc * pd;

            for (j = 0; j < MAX_NODES; j = j + 1) begin
                g_spot[j] = s0 * $exp((j - CENTER) * dx);
                if (is_put)
                    intr = (strike > g_spot[j]) ? (strike - g_spot[j]) : 0.0;
                else
                    intr = (g_spot[j] > strike) ? (g_spot[j] - strike) : 0.0;
                g_vcur[j] = intr;
            end

            v_t2_m2 = g_vcur[CENTER - 2];
            v_t2_0  = g_vcur[CENTER];
            v_t2_p2 = g_vcur[CENTER + 2];
            v_t1_m1 = 0.0;
            v_t1_0  = 0.0;
            v_t1_p1 = 0.0;
            g_early_cnt = 0;

            for (t = n_steps - 1; t >= 0; t = t - 1) begin
                for (j = CENTER - t; j <= CENTER + t; j = j + 1) begin
                    cont = g_du * g_vcur[j + 1] + g_dm * g_vcur[j] + g_dd * g_vcur[j - 1];
                    if (is_put)
                        intr = (strike > g_spot[j]) ? (strike - g_spot[j]) : 0.0;
                    else
                        intr = (g_spot[j] > strike) ? (g_spot[j] - strike) : 0.0;

                    if (is_american && (intr > cont)) begin
                        g_vnxt[j] = intr;
                        g_early_cnt = g_early_cnt + 1;
                    end else begin
                        g_vnxt[j] = cont;
                    end
                end

                for (j = CENTER - t; j <= CENTER + t; j = j + 1)
                    g_vcur[j] = g_vnxt[j];

                if (t == 2) begin
                    v_t2_m2 = g_vcur[CENTER - 2];
                    v_t2_0  = g_vcur[CENTER];
                    v_t2_p2 = g_vcur[CENTER + 2];
                end
                if (t == 1) begin
                    v_t1_m1 = g_vcur[CENTER - 1];
                    v_t1_0  = g_vcur[CENTER];
                    v_t1_p1 = g_vcur[CENTER + 1];
                end
            end

            g_price     = g_vcur[CENTER];
            g_delta     = (v_t1_p1 - v_t1_m1) / (g_spot[CENTER + 1] - g_spot[CENTER - 1]);
            g_theta_num = v_t1_0 - g_price;
            g_gamma_num = v_t2_p2 - 2.0 * v_t2_0 + v_t2_m2;
        end
    endtask

    task write_cfg;
        input [2:0]         addr;
        input [PRICE_W-1:0] data;
        begin
            @(negedge clk);
            cfg_we     = 1'b1;
            spot_we    = 1'b0;
            host_addr  = {6'd0, addr};
            host_wdata = data;
            @(posedge clk);
            #1;
            cfg_we     = 1'b0;
        end
    endtask

    task run_dut;
        input real    strike;
        input integer n_steps;
        input integer is_put;
        input integer is_american;
        input integer load_spots; // 0: reuse loaded spots; 1: load active cone [CENTER-N..CENTER+N]
        integer j, j_lo, j_hi, timeout_cnt;
        reg [PRICE_W+1:0] raw_theta, raw_gamma, raw_rd;
        begin
            // Load active trinomial cone spot prices into DUT Spot BRAMs via real spot_we
            if (load_spots) begin
                j_lo = (CENTER > n_steps) ? (CENTER - n_steps) : 0;
                j_hi = (CENTER + n_steps < MAX_NODES) ? (CENTER + n_steps) : (MAX_NODES - 1);
                for (j = j_lo; j <= j_hi; j = j + 1) begin
                    @(negedge clk);
                    spot_we    = 1'b1;
                    cfg_we     = 1'b0;
                    host_addr  = j[8:0];
                    host_wdata = real_to_q8_16(g_spot[j]);
                    @(posedge clk);
                end
                @(negedge clk);
                spot_we = 1'b0;
            end

            // Load configuration registers
            write_cfg(3'd0, real_to_q8_16(strike));
            write_cfg(3'd1, {{(PRICE_W-PROB_W){1'b0}}, real_to_q0_18(g_du)});
            write_cfg(3'd2, {{(PRICE_W-PROB_W){1'b0}}, real_to_q0_18(g_dm)});
            write_cfg(3'd3, {{(PRICE_W-PROB_W){1'b0}}, real_to_q0_18(g_dd)});
            write_cfg(3'd4, {14'd0, is_american[0], is_put[0], n_steps[7:0]});

            // Pulse start
            @(negedge clk);
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            // Wait for done
            timeout_cnt = 0;
            while (!done && timeout_cnt < 5000) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (!done) begin
                $display("FAIL: DUT timed out (n_steps=%0d)", n_steps);
                $finish;
            end

            // Capture primary outputs
            dut_price_r = q8_16_u_to_real(opt_price);
            dut_delta_r = q7_16_s_to_real(opt_delta);
            dut_early_i = early_ex_cnt;

            // Read aux_sel = 0 (theta_num), 1 (gamma_num), 2 (lattice_rdata at CENTER)
            @(negedge clk);
            aux_sel   = 2'd0;
            host_addr = CENTER[8:0];
            #1;
            raw_theta = aux_rdata;

            aux_sel   = 2'd1;
            #1;
            raw_gamma = aux_rdata;

            @(posedge clk); // synchronous BRAM read of CENTER node
            @(negedge clk);
            aux_sel   = 2'd2;
            #1;
            raw_rd    = aux_rdata;

            dut_theta_r     = q_s26_to_real(raw_theta);
            dut_gamma_r     = q_s26_to_real(raw_gamma);
            dut_rd_center_r = q8_16_u_to_real(raw_rd[PRICE_W-1:0]);
        end
    endtask

    real am_put_price, eu_put_price;
    real eu_call_pcp, eu_put_pcp, pcp_lhs, pcp_rhs;
    real eu_call_delta, eu_put_delta;

    initial begin
        err_cnt    = 0;
        rst_n      = 1'b0;
        spot_we    = 1'b0;
        cfg_we     = 1'b0;
        host_addr  = 9'd0;
        host_wdata = {PRICE_W{1'b0}};
        start      = 1'b0;
        aux_sel    = 2'd0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ====================================================================
        // Test 1 & 2: American Put vs European Put + European Put-Call Parity
        //   (N=32, S0=40, K=42, r=5%, sig=25%, T=1)
        //   All 3 runs share one spot-lattice load (0 extra spot_we cycles)
        // ====================================================================
        run_golden(40.0, 42.0, 0.05, 0.25, 1.0, 32, 1, 1);
        run_dut(42.0, 32, 1, 1, 1);
        am_put_price = dut_price_r;
        $display("[T1-AmPut N=32] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f) | Th=%.5f (G=%.5f) | Gm=%.5f (G=%.5f) | Ex=%0d (G=%0d)",
                 dut_price_r, g_price, dut_delta_r, g_delta,
                 dut_theta_r, g_theta_num, dut_gamma_r, g_gamma_num,
                 dut_early_i, g_early_cnt);

        if (abs_real(dut_price_r - g_price) >= 0.01) begin
            $display("FAIL: T1 AmPut price err %.6f >= 0.01", abs_real(dut_price_r - g_price));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_delta_r - g_delta) >= 0.005) begin
            $display("FAIL: T1 AmPut delta err %.6f >= 0.005", abs_real(dut_delta_r - g_delta));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_theta_r - g_theta_num) >= 0.005) begin
            $display("FAIL: T1 AmPut theta_num err %.6f >= 0.005", abs_real(dut_theta_r - g_theta_num));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_gamma_r - g_gamma_num) >= 0.005) begin
            $display("FAIL: T1 AmPut gamma_num err %.6f >= 0.005", abs_real(dut_gamma_r - g_gamma_num));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_rd_center_r - dut_price_r) > 1e-6) begin
            $display("FAIL: T1 lattice readout %.6f != opt_price %.6f", dut_rd_center_r, dut_price_r);
            err_cnt = err_cnt + 1;
        end
        if (dut_early_i <= 0) begin
            $display("FAIL: T1 AmPut expected early_ex_cnt > 0, got %0d", dut_early_i);
            err_cnt = err_cnt + 1;
        end

        // European Put with identical parameters (reuses spot lattice)
        run_golden(40.0, 42.0, 0.05, 0.25, 1.0, 32, 1, 0);
        run_dut(42.0, 32, 1, 0, 0);
        eu_put_price = dut_price_r;
        eu_put_pcp   = dut_price_r;
        eu_put_delta = dut_delta_r;
        $display("[T1-EuPut N=32] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f) | Ex=%0d | EarlyExPrem=%.6f",
                 dut_price_r, g_price, dut_delta_r, g_delta, dut_early_i, am_put_price - eu_put_price);

        if (abs_real(dut_price_r - g_price) >= 0.01) begin
            $display("FAIL: T1 EuPut price err %.6f >= 0.01", abs_real(dut_price_r - g_price));
            err_cnt = err_cnt + 1;
        end
        if (!(am_put_price > eu_put_price + 0.05)) begin
            $display("FAIL: T1 expected American (%.6f) > European (%.6f)", am_put_price, eu_put_price);
            err_cnt = err_cnt + 1;
        end
        if (dut_early_i != 0) begin
            $display("FAIL: T1 EuPut expected early_ex_cnt == 0, got %0d", dut_early_i);
            err_cnt = err_cnt + 1;
        end

        // European Call with identical parameters (reuses spot lattice -> Put-Call Parity)
        run_golden(40.0, 42.0, 0.05, 0.25, 1.0, 32, 0, 0);
        run_dut(42.0, 32, 0, 0, 0);
        eu_call_pcp   = dut_price_r;
        eu_call_delta = dut_delta_r;
        $display("[T2-EuCall N=32] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f)",
                 dut_price_r, g_price, dut_delta_r, g_delta);
        if (abs_real(dut_price_r - g_price) >= 0.01) begin
            $display("FAIL: T2 EuCall price err %.6f >= 0.01", abs_real(dut_price_r - g_price));
            err_cnt = err_cnt + 1;
        end

        pcp_lhs = eu_call_pcp - eu_put_pcp;
        pcp_rhs = 40.0 - 42.0 * $exp(-0.05 * 1.0);
        $display("[T2-PCP] C-P=%.6f  S0-K*exp(-rT)=%.6f  diff=%.6f  dC-dP=%.5f",
                 pcp_lhs, pcp_rhs, abs_real(pcp_lhs - pcp_rhs), eu_call_delta - eu_put_delta);
        if (abs_real(pcp_lhs - pcp_rhs) >= 0.01) begin
            $display("FAIL: T2 Put-Call Parity diff %.6f >= 0.01", abs_real(pcp_lhs - pcp_rhs));
            err_cnt = err_cnt + 1;
        end
        if (abs_real((eu_call_delta - eu_put_delta) - 1.0) >= 0.01) begin
            $display("FAIL: T2 Delta parity dC-dP=%.5f != 1.0", eu_call_delta - eu_put_delta);
            err_cnt = err_cnt + 1;
        end

        // ====================================================================
        // Test 3: Multi-Pass Ping-Pong & Non-Multiple-of-32 Stage Bypass:
        //   - N=68 (3 passes: 32+32+4 -> buf_a->buf_b->buf_a->buf_b + partial pass)
        //   - N=33 (2 passes: 32+1    -> cross-pass root capture t=2 vs t=1,0)
        //   - N=2  (1 pass:   2       -> ST_INIT terminal payoff t=2 capture)
        // ====================================================================
        run_golden(100.0, 105.0, 0.05, 0.25, 1.0, 68, 1, 1);
        run_dut(105.0, 68, 1, 1, 1);
        $display("[T3-AmPut N=68 ] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f) | Th=%.5f (G=%.5f) | Gm=%.5f (G=%.5f) | Ex=%0d (G=%0d)",
                 dut_price_r, g_price, dut_delta_r, g_delta,
                 dut_theta_r, g_theta_num, dut_gamma_r, g_gamma_num,
                 dut_early_i, g_early_cnt);
        if (abs_real(dut_price_r - g_price) >= 0.01) begin
            $display("FAIL: T3 N=68 price err %.6f >= 0.01", abs_real(dut_price_r - g_price));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_delta_r - g_delta) >= 0.005) begin
            $display("FAIL: T3 N=68 delta err %.6f >= 0.005", abs_real(dut_delta_r - g_delta));
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_theta_r - g_theta_num) >= 0.005 || abs_real(dut_gamma_r - g_gamma_num) >= 0.005) begin
            $display("FAIL: T3 N=68 theta/gamma mismatch");
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_rd_center_r - dut_price_r) > 1e-6) begin
            $display("FAIL: T3 N=68 lattice readout %.6f != opt_price %.6f", dut_rd_center_r, dut_price_r);
            err_cnt = err_cnt + 1;
        end
        if (dut_early_i <= 0) begin
            $display("FAIL: T3 N=68 expected early_ex_cnt > 0");
            err_cnt = err_cnt + 1;
        end

        run_golden(100.0, 105.0, 0.05, 0.25, 1.0, 33, 1, 1);
        run_dut(105.0, 33, 1, 1, 1);
        $display("[T3-AmPut N=33 ] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f) | Gm=%.5f (G=%.5f)",
                 dut_price_r, g_price, dut_delta_r, g_delta, dut_gamma_r, g_gamma_num);
        if (abs_real(dut_price_r - g_price) >= 0.01 || abs_real(dut_delta_r - g_delta) >= 0.005) begin
            $display("FAIL: T3 N=33 mismatch");
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_rd_center_r - dut_price_r) > 1e-6) begin
            $display("FAIL: T3 N=33 buf_a lattice readout %.6f != opt_price %.6f", dut_rd_center_r, dut_price_r);
            err_cnt = err_cnt + 1;
        end

        run_golden(100.0, 105.0, 0.05, 0.25, 1.0, 2, 1, 1);
        run_dut(105.0, 2, 1, 1, 1);
        $display("[T3-AmPut N=2  ] DUT=%.6f Gold=%.6f | Delta=%.5f (G=%.5f) | Gm=%.5f (G=%.5f)",
                 dut_price_r, g_price, dut_delta_r, g_delta, dut_gamma_r, g_gamma_num);
        if (abs_real(dut_price_r - g_price) >= 0.01 || abs_real(dut_gamma_r - g_gamma_num) >= 0.005) begin
            $display("FAIL: T3 N=2 mismatch");
            err_cnt = err_cnt + 1;
        end

        // ====================================================================
        // Test 4: Deep ITM American Put (S0=50, K=120, r=5%, sig=20%, T=1, N=16)
        //   Immediate exercise optimal => price == K - S0 = 70.0, Delta == -1.0
        // ====================================================================
        run_golden(50.0, 120.0, 0.05, 0.20, 1.0, 16, 1, 1);
        run_dut(120.0, 16, 1, 1, 1);
        $display("[T4-DeepITM Put] DUT=%.6f Gold=%.6f (K-S0=70.0) | Delta=%.6f (G=%.6f) | Ex=%0d",
                 dut_price_r, g_price, dut_delta_r, g_delta, dut_early_i);
        if (abs_real(dut_price_r - 70.0) >= 0.001) begin
            $display("FAIL: T4 Deep ITM Put price %.6f != 70.0", dut_price_r);
            err_cnt = err_cnt + 1;
        end
        if (abs_real(dut_delta_r - (-1.0)) >= 0.001) begin
            $display("FAIL: T4 Deep ITM Put delta %.6f != -1.0", dut_delta_r);
            err_cnt = err_cnt + 1;
        end
        if (dut_early_i <= 0) begin
            $display("FAIL: T4 Deep ITM Put expected early_ex_cnt > 0");
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL: %0d error(s)", err_cnt);
        $finish;
    end
endmodule
