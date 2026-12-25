`timescale 1ns/1ps

module tb_poly_eval_bank;
    localparam N_CH = 8;
    localparam DEG  = 8;
    localparam W    = 12;
    localparam FRAC = W - 1;
    localparam MAX_Q = (1 << (W - 1)) - 1;   //  2047
    localparam MIN_Q = -(1 << (W - 1));      // -2048

    reg                clk;
    reg                rst;
    reg                coef_we;
    reg        [7:0]   coef_ch;
    reg        [3:0]   coef_deg;
    reg signed [W-1:0] coef_data;
    reg                in_valid;
    reg signed [W-1:0] x_in;
    reg        [7:0]   rd_ch;

    wire               out_valid;
    wire signed [W-1:0] y_out;
    wire               sat_any;
    wire signed [W-1:0] max_y;

    poly_eval_bank #(
        .N_CH(N_CH),
        .DEG (DEG),
        .W   (W)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .coef_we   (coef_we),
        .coef_ch   (coef_ch),
        .coef_deg  (coef_deg),
        .coef_data (coef_data),
        .in_valid  (in_valid),
        .x_in      (x_in),
        .rd_ch     (rd_ch),
        .out_valid (out_valid),
        .y_out     (y_out),
        .sat_any   (sat_any),
        .max_y     (max_y)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden coefficient storage & channel state
    integer g_coef [0:N_CH-1][0:DEG];
    integer g_y_eval [0:N_CH-1];
    integer g_sat_eval [0:N_CH-1];

    // Golden pipeline model matching 3-cycle latency
    reg                m_v0, m_v1, m_v2;
    integer            m_x0;
    integer            m_y_reg [0:N_CH-1];
    integer            m_sat_reg [0:N_CH-1];
    integer            m_y_out;
    integer            m_max_y;
    integer            m_sat_any;

    integer errors;
    integer total_checks;
    integer seed;

    // Independent sign-magnitude golden Horner evaluation with round-to-nearest-even
    task eval_poly_golden;
        input  integer ch;
        input  integer xv;
        output integer y_res;
        output integer sat_res;
        integer s;
        integer acc;
        integer sat;
        integer num;
        integer abs_num;
        integer q;
        integer r;
        integer val;
        begin
            acc = g_coef[ch][DEG];
            sat = 0;
            for (s = 0; s < DEG; s = s + 1) begin
                num = acc * xv + g_coef[ch][DEG - 1 - s] * (1 << FRAC);
                if (num < 0)
                    abs_num = -num;
                else
                    abs_num = num;
                q = abs_num / (1 << FRAC);
                r = abs_num % (1 << FRAC);
                if (r > (1 << (FRAC - 1)))
                    q = q + 1;
                else if ((r == (1 << (FRAC - 1))) && ((q % 2) == 1))
                    q = q + 1;
                if (num < 0)
                    val = -q;
                else
                    val = q;

                if (val > MAX_Q) begin
                    acc = MAX_Q;
                    sat = 1;
                end else if (val < MIN_Q) begin
                    acc = MIN_Q;
                    sat = 1;
                end else begin
                    acc = val;
                end
            end
            y_res   = acc;
            sat_res = sat;
        end
    endtask

    task reset_golden;
        integer i, k;
        begin
            for (i = 0; i < N_CH; i = i + 1) begin
                for (k = 0; k <= DEG; k = k + 1)
                    g_coef[i][k] = 0;
                m_y_reg[i]   = 0;
                m_sat_reg[i] = 0;
            end
            m_v0      = 1'b0;
            m_v1      = 1'b0;
            m_v2      = 1'b0;
            m_x0      = 0;
            m_y_out   = 0;
            m_max_y   = 0;
            m_sat_any = 0;
        end
    endtask

    // Step one clock cycle, advance golden model, and verify all DUT outputs
    task step_and_check;
        input               we_i;
        input       [7:0]   cch_i;
        input       [3:0]   cdeg_i;
        input signed [W-1:0] cdata_i;
        input               iv_i;
        input signed [W-1:0] x_i;
        input       [7:0]   rch_i;
        integer i;
        integer nxt_y_reg [0:N_CH-1];
        integer nxt_sat_reg [0:N_CH-1];
        integer nxt_max;
        integer nxt_sat_any;
        integer nxt_y_out;
        integer nxt_x0;
        reg     nxt_v0, nxt_v1, nxt_v2;
        integer tmp_y, tmp_sat;
        begin
            coef_we   = we_i;
            coef_ch   = cch_i;
            coef_deg  = cdeg_i;
            coef_data = cdata_i;
            in_valid  = iv_i;
            x_in      = x_i;
            rd_ch     = rch_i;

            // Compute next golden state before posedge
            nxt_v0 = iv_i;
            nxt_x0 = iv_i ? $signed(x_i) : m_x0;
            nxt_v1 = m_v0;
            nxt_v2 = m_v1;

            for (i = 0; i < N_CH; i = i + 1) begin
                if (m_v0) begin
                    eval_poly_golden(i, m_x0, tmp_y, tmp_sat);
                    nxt_y_reg[i]   = tmp_y;
                    nxt_sat_reg[i] = tmp_sat;
                end else begin
                    nxt_y_reg[i]   = m_y_reg[i];
                    nxt_sat_reg[i] = m_sat_reg[i];
                end
            end

            nxt_max = m_y_reg[0];
            nxt_sat_any = 0;
            for (i = 0; i < N_CH; i = i + 1) begin
                if (m_y_reg[i] > nxt_max)
                    nxt_max = m_y_reg[i];
                if (m_sat_reg[i])
                    nxt_sat_any = 1;
            end
            if (rch_i < N_CH)
                nxt_y_out = m_y_reg[rch_i];
            else
                nxt_y_out = 0;

            @(posedge clk);
            #1;

            // Apply coefficient write after posedge (sampled on this posedge)
            if (we_i && (cch_i < N_CH) && (cdeg_i <= DEG))
                g_coef[cch_i][cdeg_i] = $signed(cdata_i);

            // Commit golden pipeline registers
            m_v0      = nxt_v0;
            m_x0      = nxt_x0;
            m_v1      = nxt_v1;
            m_v2      = nxt_v2;
            for (i = 0; i < N_CH; i = i + 1) begin
                m_y_reg[i]   = nxt_y_reg[i];
                m_sat_reg[i] = nxt_sat_reg[i];
            end
            m_y_out   = nxt_y_out;
            m_max_y   = nxt_max;
            m_sat_any = nxt_sat_any;

            total_checks = total_checks + 1;
            if (out_valid !== m_v2 ||
                $signed(y_out) !== m_y_out ||
                sat_any !== m_sat_any[0] ||
                $signed(max_y) !== m_max_y) begin
                $display("FAIL cycle=%0d: got valid=%b y=%0d sat=%b max=%0d | exp valid=%b y=%0d sat=%b max=%0d (rd_ch=%0d)",
                         total_checks, out_valid, $signed(y_out), sat_any, $signed(max_y),
                         m_v2, m_y_out, m_sat_any[0], m_max_y, rch_i);
                errors = errors + 1;
            end
        end
    endtask

    task write_coef;
        input [7:0] ch;
        input [3:0] deg;
        input signed [W-1:0] val;
        begin
            step_and_check(1'b1, ch, deg, val, 1'b0, 12'sd0, ch);
        end
    endtask

    // Evaluate a single x and sweep all N_CH channels to inspect every output
    task eval_and_sweep_all;
        input signed [W-1:0] xv;
        integer ch;
        begin
            // Cycle T: assert in_valid
            step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b1, xv, 8'd0);
            // Cycle T+1: bubble (x_s0 captured)
            step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, 8'd0);
            // Cycle T+2..T+2+N_CH-1: sweep rd_ch across every channel
            for (ch = 0; ch < N_CH; ch = ch + 1) begin
                step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, ch[7:0]);
            end
            // Flush last readout
            step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, 8'd0);
        end
    endtask

    function signed [W-1:0] rand_q11;
        input integer dummy;
        integer r;
        begin
            r = $random(seed);
            rand_q11 = r[W-1:0];
        end
    endfunction

    integer ch, k, cyc, trial;
    reg               r_iv;
    reg signed [W-1:0] r_x;
    reg        [7:0]   r_rch;
    reg signed [W-1:0] edge_vals [0:7];

    initial begin
        errors       = 0;
        total_checks = 0;
        seed         = 32'h1357_2468;

        edge_vals[0] = -12'sd2048; // -1.0
        edge_vals[1] = -12'sd2047;
        edge_vals[2] = -12'sd1024; // -0.5
        edge_vals[3] = -12'sd1;
        edge_vals[4] =  12'sd0;
        edge_vals[5] =  12'sd1;
        edge_vals[6] =  12'sd1024; // +0.5
        edge_vals[7] =  12'sd2047; // +0.9995

        // Apply synchronous reset
        rst       = 1'b1;
        coef_we   = 1'b0;
        coef_ch   = 8'd0;
        coef_deg  = 4'd0;
        coef_data = 12'sd0;
        in_valid  = 1'b0;
        x_in      = 12'sd0;
        rd_ch     = 8'd0;
        reset_golden();

        repeat (3) @(posedge clk);
        #1;
        if (out_valid !== 1'b0 || y_out !== 12'sd0 || sat_any !== 1'b0 || max_y !== 12'sd0) begin
            $display("FAIL reset state: valid=%b y=%0d sat=%b max=%0d",
                     out_valid, $signed(y_out), sat_any, $signed(max_y));
            errors = errors + 1;
        end
        rst = 1'b0;

        // -----------------------------------------------------------------
        // Test 1: Deterministic polynomials (identity, constant, negative
        // max_y, positive/negative saturation, and half-LSB rounding ties)
        // -----------------------------------------------------------------
        // Ch 0: P(x) = -0.5 (constant negative)
        write_coef(8'd0, 4'd0, -12'sd1024);
        // Ch 1: P(x) = -0.25 (all-negative max_y candidate)
        write_coef(8'd1, 4'd0, -12'sd512);
        // Ch 2: P(x) = -1.0 (min value)
        write_coef(8'd2, 4'd0, -12'sd2048);
        // Ch 3: P(x) = -0.75 + 0.5*x (linear)
        write_coef(8'd3, 4'd0, -12'sd1536);
        write_coef(8'd3, 4'd1,  12'sd1024);
        // Ch 4: Half-LSB tie test: c1=1, c0=0, at x=1024 (+0.5) -> +0.5 LSB ties to even 0
        //       c2=3, c1=0, c0=0, at x=1024 -> +1.5 LSB ties to even 2
        write_coef(8'd4, 4'd1,  12'sd1);
        write_coef(8'd4, 4'd2,  12'sd3);
        write_coef(8'd4, 4'd0, -12'sd1);
        // Ch 5: High-degree alternating Chebyshev-like polynomial
        write_coef(8'd5, 4'd8,  12'sd1500);
        write_coef(8'd5, 4'd7, -12'sd1200);
        write_coef(8'd5, 4'd6,  12'sd900);
        write_coef(8'd5, 4'd5, -12'sd700);
        write_coef(8'd5, 4'd4,  12'sd500);
        write_coef(8'd5, 4'd3, -12'sd400);
        write_coef(8'd5, 4'd2,  12'sd300);
        write_coef(8'd5, 4'd1, -12'sd200);
        write_coef(8'd5, 4'd0, -12'sd100);
        // Ch 6: Positive saturation stress (all large positive coefficients)
        for (k = 0; k <= DEG; k = k + 1)
            write_coef(8'd6, k[3:0], 12'sd1800);
        // Ch 7: Negative saturation stress (all large negative coefficients)
        for (k = 0; k <= DEG; k = k + 1)
            write_coef(8'd7, k[3:0], -12'sd1800);

        // Sweep all edge x values and verify every channel
        for (cyc = 0; cyc < 8; cyc = cyc + 1)
            eval_and_sweep_all(edge_vals[cyc]);

        // Test all-negative outputs specifically (override ch 4, 6 with negative constants)
        write_coef(8'd4, 4'd1, 12'sd0);
        write_coef(8'd4, 4'd2, 12'sd0);
        write_coef(8'd4, 4'd0, -12'sd777);
        for (k = 0; k <= DEG; k = k + 1)
            write_coef(8'd6, k[3:0], -12'sd1500);
        eval_and_sweep_all(12'sd0);
        eval_and_sweep_all(12'sd1024);

        // -----------------------------------------------------------------
        // Test 2: Multiple random coefficient banks + continuous streaming
        //         with bubbles, edge inputs, and random rd_ch selection
        // -----------------------------------------------------------------
        for (trial = 0; trial < 3; trial = trial + 1) begin
            for (ch = 0; ch < N_CH; ch = ch + 1) begin
                for (k = 0; k <= DEG; k = k + 1) begin
                    write_coef(ch[7:0], k[3:0], rand_q11(0));
                end
            end

            // Exhaustive sweep on edge inputs
            eval_and_sweep_all(-12'sd2048);
            eval_and_sweep_all( 12'sd2047);
            eval_and_sweep_all( 12'sd0);

            // Continuous back-to-back streaming (no bubbles) for 40 cycles
            for (cyc = 0; cyc < 40; cyc = cyc + 1) begin
                r_x   = (cyc < 8) ? edge_vals[cyc] : rand_q11(0);
                r_rch = cyc % N_CH;
                step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b1, r_x, r_rch);
            end

            // Streaming with random bubbles (~65% valid) for 80 cycles
            for (cyc = 0; cyc < 80; cyc = cyc + 1) begin
                r_iv  = (($random(seed) & 32'hFF) < 170) ? 1'b1 : 1'b0;
                r_x   = rand_q11(0);
                r_rch = ($random(seed) & 32'h7);
                step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, r_iv, r_x, r_rch);
            end

            // Flush pipeline
            repeat (5) step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, 8'd0);
        end

        // -----------------------------------------------------------------
        // Test 3: Partial dynamic coefficient update & out-of-range rd_ch
        // -----------------------------------------------------------------
        write_coef(8'd3, 4'd5, 12'sd1234);
        write_coef(8'd7, 4'd0, -12'sd999);
        eval_and_sweep_all(12'sd1500);
        step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, 8'd200);
        step_and_check(1'b0, 8'd0, 4'd0, 12'sd0, 1'b0, 12'sd0, 8'd200);

        if (errors == 0) begin
            $display("PASS (%0d cycles checked)", total_checks);
        end else begin
            $display("FAIL (%0d errors out of %0d cycles)", errors, total_checks);
        end
        $finish;
    end
endmodule
