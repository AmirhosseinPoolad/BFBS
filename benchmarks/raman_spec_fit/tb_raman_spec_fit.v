`timescale 1ns/1ps

module tb_raman_spec_fit;
    localparam N_PIX  = 4;
    localparam N_BAND = 8;
    localparam N_COMP = 4;
    localparam DEPTH  = 16;
    localparam ADDR_W = 4;

    reg               clk;
    reg               rst;
    reg               basis_we;
    reg  [1:0]        basis_comp;
    reg  [3:0]        basis_band;
    reg  [5:0]        basis_val;
    reg               step_we;
    reg  [2:0]        step_shift;
    reg               meas_shift_en;
    reg  [7:0]        meas_band_data;
    reg               meas_commit;
    reg  [4:0]        meas_pix;
    reg  [ADDR_W-1:0] meas_addr;
    reg               start;
    reg  [ADDR_W:0]   n_pts;
    wire              busy;
    wire              done;
    reg  [4:0]        rd_pix;
    reg  [ADDR_W-1:0] rd_addr;
    reg  [1:0]        rd_comp;
    reg  [3:0]        rd_band;
    wire [11:0]       rd_conc;
    wire [3:0]        rd_resid;

    raman_spec_fit #(
        .N_PIX  (N_PIX),
        .N_BAND (N_BAND),
        .N_COMP (N_COMP),
        .DEPTH  (DEPTH),
        .ADDR_W (ADDR_W)
    ) dut (
        .clk            (clk),
        .rst            (rst),
        .basis_we       (basis_we),
        .basis_comp     (basis_comp),
        .basis_band     (basis_band),
        .basis_val      (basis_val),
        .step_we        (step_we),
        .step_shift     (step_shift),
        .meas_shift_en  (meas_shift_en),
        .meas_band_data (meas_band_data),
        .meas_commit    (meas_commit),
        .meas_pix       (meas_pix),
        .meas_addr      (meas_addr),
        .start          (start),
        .n_pts          (n_pts),
        .busy           (busy),
        .done           (done),
        .rd_pix         (rd_pix),
        .rd_addr        (rd_addr),
        .rd_comp        (rd_comp),
        .rd_band        (rd_band),
        .rd_conc        (rd_conc),
        .rd_resid       (rd_resid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model state
    integer ref_A [0:N_COMP-1][0:N_BAND-1];
    integer ref_y [0:N_PIX-1][0:DEPTH-1][0:N_BAND-1];
    integer exp_x2 [0:N_PIX-1][0:DEPTH-1][0:N_COMP-1];
    integer exp_res [0:N_PIX-1][0:DEPTH-1][0:N_BAND-1];
    integer cur_step_shift;
    integer errors;
    reg [31:0] lfsr;

    function [31:0] next_rng;
        input [31:0] s;
        begin
            next_rng = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    task load_basis_entry;
        input [1:0] c;
        input [3:0] b;
        input [5:0] val;
        begin
            @(negedge clk);
            basis_we   = 1'b1;
            basis_comp = c;
            basis_band = b;
            basis_val  = val;
            ref_A[c][b] = val;
            @(posedge clk);
            @(negedge clk);
            basis_we   = 1'b0;
        end
    endtask

    task set_step_shift;
        input [2:0] sh;
        begin
            @(negedge clk);
            step_we        = 1'b1;
            step_shift     = sh;
            cur_step_shift = sh;
            @(posedge clk);
            @(negedge clk);
            step_we        = 1'b0;
        end
    endtask

    task load_spectrum;
        input [4:0]        pix;
        input [ADDR_W-1:0] addr;
        input [N_BAND*8-1:0] spec_flat;
        integer b;
        begin
            for (b = 0; b < N_BAND; b = b + 1) begin
                @(negedge clk);
                meas_shift_en  = 1'b1;
                meas_band_data = spec_flat[b*8 +: 8];
                ref_y[pix][addr][b] = spec_flat[b*8 +: 8];
                @(posedge clk);
            end
            @(negedge clk);
            meas_shift_en = 1'b0;
            meas_commit   = 1'b1;
            meas_pix      = pix;
            meas_addr     = addr;
            @(posedge clk);
            @(negedge clk);
            meas_commit   = 1'b0;
        end
    endtask

    task compute_golden;
        input integer num_pts;
        integer p, a, c, b;
        integer sum_mf, x1 [0:N_COMP-1];
        integer sum_fwd, yhat, r_full, r_cl [0:N_BAND-1], r_abs, r_q;
        integer g_sum, g_step, x_upd;
        begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                for (a = 0; a < num_pts; a = a + 1) begin
                    // Stage 1: Matched filter init
                    for (c = 0; c < N_COMP; c = c + 1) begin
                        sum_mf = 0;
                        for (b = 0; b < N_BAND; b = b + 1)
                            sum_mf = sum_mf + ref_A[c][b] * ref_y[p][a][b];
                        x1[c] = sum_mf >> 6;
                        if (x1[c] > 4095) x1[c] = 4095;
                    end

                    // Stage 2: Forward model & residual
                    for (b = 0; b < N_BAND; b = b + 1) begin
                        sum_fwd = 0;
                        for (c = 0; c < N_COMP; c = c + 1)
                            sum_fwd = sum_fwd + ref_A[c][b] * (x1[c] >> 4);
                        yhat = sum_fwd >> 6;
                        r_full = ref_y[p][a][b] - yhat;
                        if (r_full < -256)
                            r_cl[b] = -256;
                        else
                            r_cl[b] = r_full;

                        r_abs = (r_cl[b] < 0) ? -r_cl[b] : r_cl[b];
                        if (r_abs >= 256)
                            r_q = 15;
                        else
                            r_q = r_abs >> 4;
                        exp_res[p][a][b] = r_q;
                    end

                    // Stage 3: Back-projected gradient & NNLS projection
                    for (c = 0; c < N_COMP; c = c + 1) begin
                        g_sum = 0;
                        for (b = 0; b < N_BAND; b = b + 1)
                            g_sum = g_sum + ref_A[c][b] * r_cl[b];

                        // Arithmetic right shift matching 2's complement floor division
                        if (g_sum >= 0)
                            g_step = g_sum >> cur_step_shift;
                        else
                            g_step = -(((-g_sum) + (1 << cur_step_shift) - 1) >> cur_step_shift);

                        x_upd = x1[c] + g_step;
                        if (x_upd < 0)
                            exp_x2[p][a][c] = 0;
                        else if (x_upd > 4095)
                            exp_x2[p][a][c] = 4095;
                        else
                            exp_x2[p][a][c] = x_upd;
                    end
                end
            end
        end
    endtask

    task run_scan;
        input [ADDR_W:0] pts;
        integer timeout;
        begin
            @(negedge clk);
            start = 1'b1;
            n_pts = pts;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;
            timeout = 0;
            while (!done && timeout < 500) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            if (!done) begin
                $display("FAIL timeout waiting for done");
                $finish;
            end
            if (busy) begin
                $display("FAIL busy still high when done asserted");
                errors = errors + 1;
            end
        end
    endtask

    task verify_results;
        input integer num_pts;
        input [127:0] tag;
        integer p, a, c, b;
        begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                for (a = 0; a < num_pts; a = a + 1) begin
                    for (c = 0; c < N_COMP; c = c + 1) begin
                        @(negedge clk);
                        rd_pix  = p[4:0];
                        rd_addr = a[ADDR_W-1:0];
                        rd_comp = c[1:0];
                        rd_band = 4'd0;
                        @(posedge clk);
                        #1;
                        if (rd_conc !== exp_x2[p][a][c][11:0]) begin
                            $display("FAIL %0s conc p=%0d a=%0d c=%0d got=%0d exp=%0d",
                                     tag, p, a, c, rd_conc, exp_x2[p][a][c]);
                            errors = errors + 1;
                        end
                    end
                    for (b = 0; b < N_BAND; b = b + 1) begin
                        @(negedge clk);
                        rd_pix  = p[4:0];
                        rd_addr = a[ADDR_W-1:0];
                        rd_comp = 2'd0;
                        rd_band = b[3:0];
                        @(posedge clk);
                        #1;
                        if (rd_resid !== exp_res[p][a][b][3:0]) begin
                            $display("FAIL %0s resid p=%0d a=%0d b=%0d got=%0d exp=%0d",
                                     tag, p, a, b, rd_resid, exp_res[p][a][b]);
                            errors = errors + 1;
                        end
                    end
                end
            end
        end
    endtask

    integer p, a, c, b;
    reg [N_BAND*8-1:0] tmp_spec;
    integer saw_neg_clamp, saw_pos_sat;

    initial begin
        rst            = 1'b1;
        basis_we       = 1'b0;
        basis_comp     = 2'd0;
        basis_band     = 4'd0;
        basis_val      = 6'd0;
        step_we        = 1'b0;
        step_shift     = 3'd4;
        meas_shift_en  = 1'b0;
        meas_band_data = 8'd0;
        meas_commit    = 1'b0;
        meas_pix       = 5'd0;
        meas_addr      = {ADDR_W{1'b0}};
        start          = 1'b0;
        n_pts          = {(ADDR_W+1){1'b0}};
        rd_pix         = 5'd0;
        rd_addr        = {ADDR_W{1'b0}};
        rd_comp        = 2'd0;
        rd_band        = 4'd0;
        errors         = 0;
        lfsr           = 32'hCAFE_BABE;
        cur_step_shift = 4;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Pure single-component spectra, multi-component mixtures,
        //         zero spectrum, and 12+ random spectra (total 16 scan points
        //         across 4 pixels = 64 spectra) with distinct Raman peaks.
        // ---------------------------------------------------------------------
        // Component 0: strong peaks at bands 0,1; mild overlap at band 2
        load_basis_entry(2'd0, 4'd0, 6'd60); load_basis_entry(2'd0, 4'd1, 6'd48);
        load_basis_entry(2'd0, 4'd2, 6'd12); load_basis_entry(2'd0, 4'd3, 6'd0);
        load_basis_entry(2'd0, 4'd4, 6'd4);  load_basis_entry(2'd0, 4'd5, 6'd0);
        load_basis_entry(2'd0, 4'd6, 6'd0);  load_basis_entry(2'd0, 4'd7, 6'd8);

        // Component 1: peaks at bands 2,3
        load_basis_entry(2'd1, 4'd0, 6'd6);  load_basis_entry(2'd1, 4'd1, 6'd10);
        load_basis_entry(2'd1, 4'd2, 6'd58); load_basis_entry(2'd1, 4'd3, 6'd52);
        load_basis_entry(2'd1, 4'd4, 6'd14); load_basis_entry(2'd1, 4'd5, 6'd0);
        load_basis_entry(2'd1, 4'd6, 6'd0);  load_basis_entry(2'd1, 4'd7, 6'd0);

        // Component 2: peaks at bands 4,5
        load_basis_entry(2'd2, 4'd0, 6'd0);  load_basis_entry(2'd2, 4'd1, 6'd0);
        load_basis_entry(2'd2, 4'd2, 6'd8);  load_basis_entry(2'd2, 4'd3, 6'd12);
        load_basis_entry(2'd2, 4'd4, 6'd62); load_basis_entry(2'd2, 4'd5, 6'd44);
        load_basis_entry(2'd2, 4'd6, 6'd16); load_basis_entry(2'd2, 4'd7, 6'd0);

        // Component 3: peaks at bands 6,7
        load_basis_entry(2'd3, 4'd0, 6'd5);  load_basis_entry(2'd3, 4'd1, 6'd0);
        load_basis_entry(2'd3, 4'd2, 6'd0);  load_basis_entry(2'd3, 4'd3, 6'd0);
        load_basis_entry(2'd3, 4'd4, 6'd10); load_basis_entry(2'd3, 4'd5, 6'd18);
        load_basis_entry(2'd3, 4'd6, 6'd56); load_basis_entry(2'd3, 4'd7, 6'd63);

        set_step_shift(3'd3);

        // Addr 0: Pure single-component spectra (one per pixel!)
        // Pixel 0 -> pure comp 0, Pixel 1 -> pure comp 1, Pixel 2 -> pure comp 2, Pixel 3 -> pure comp 3
        for (p = 0; p < N_PIX; p = p + 1) begin
            for (b = 0; b < N_BAND; b = b + 1)
                tmp_spec[b*8 +: 8] = (ref_A[p][b] * 3) & 8'hFF;
            load_spectrum(p[4:0], 4'd0, tmp_spec);
        end

        // Addr 1: Zero spectrum across all pixels
        for (p = 0; p < N_PIX; p = p + 1) begin
            load_spectrum(p[4:0], 4'd1, {(N_BAND*8){1'b0}});
        end

        // Addr 2: Multi-component 2- and 4-component mixtures
        for (p = 0; p < N_PIX; p = p + 1) begin
            for (b = 0; b < N_BAND; b = b + 1) begin
                if (p == 0)
                    tmp_spec[b*8 +: 8] = (ref_A[0][b]*2 + ref_A[2][b]*2) > 255 ? 8'd255 : (ref_A[0][b]*2 + ref_A[2][b]*2);
                else if (p == 1)
                    tmp_spec[b*8 +: 8] = (ref_A[1][b]*2 + ref_A[3][b]*2) > 255 ? 8'd255 : (ref_A[1][b]*2 + ref_A[3][b]*2);
                else if (p == 2)
                    tmp_spec[b*8 +: 8] = (ref_A[0][b] + ref_A[1][b] + ref_A[2][b] + ref_A[3][b]) > 255 ? 8'd255 :
                                         (ref_A[0][b] + ref_A[1][b] + ref_A[2][b] + ref_A[3][b]);
                else
                    tmp_spec[b*8 +: 8] = 8'd255; // full-scale saturation check
            end
            load_spectrum(p[4:0], 4'd2, tmp_spec);
        end

        // Addr 3..15: 13 scan points x 4 pixels = 52 random spectra
        for (a = 3; a < DEPTH; a = a + 1) begin
            for (p = 0; p < N_PIX; p = p + 1) begin
                for (b = 0; b < N_BAND; b = b + 1) begin
                    lfsr = next_rng(lfsr);
                    tmp_spec[b*8 +: 8] = lfsr[7:0];
                end
                load_spectrum(p[4:0], a[ADDR_W-1:0], tmp_spec);
            end
        end

        // Verify n_pts = 0 immediate done behavior
        run_scan(5'd0);

        // Run full 16-point scan
        compute_golden(DEPTH);
        run_scan(DEPTH[ADDR_W:0]);
        verify_results(DEPTH, "main_scan");

        // Sanity check: zero spectrum yields zero concentration and zero residual
        for (p = 0; p < N_PIX; p = p + 1) begin
            for (c = 0; c < N_COMP; c = c + 1) begin
                if (exp_x2[p][1][c] !== 0) begin
                    $display("FAIL expected zero conc for zero spectrum");
                    errors = errors + 1;
                end
            end
        end

        // Sanity check: pure component p dominates at addr 0
        for (p = 0; p < N_PIX; p = p + 1) begin
            for (c = 0; c < N_COMP; c = c + 1) begin
                if (c != p && exp_x2[p][0][p] <= exp_x2[p][0][c]) begin
                    $display("FAIL pure component %0d did not dominate comp %0d", p, c);
                    errors = errors + 1;
                end
            end
        end

        // ---------------------------------------------------------------------
        // Test 2: Aggressive overshoot -> verify NNLS non-negativity clamping
        //         (x_upd < 0 -> 0) and upper clamping (x_upd > 4095 -> 4095)
        //         plus negative residual clamping (r_full < -256 -> -256)
        // ---------------------------------------------------------------------
        // Dense strongly-overlapping basis where matched filter overshoots y
        for (b = 0; b < N_BAND; b = b + 1) begin
            load_basis_entry(2'd0, b[3:0], 6'd63);
            load_basis_entry(2'd1, b[3:0], (b == 0) ? 6'd63 : 6'd0);
            load_basis_entry(2'd2, b[3:0], 6'd63);
            load_basis_entry(2'd3, b[3:0], (b == 1) ? 6'd63 : 6'd0);
        end
        set_step_shift(3'd0); // aggressive step to trigger both < 0 and > 4095

        // Load 4 test points per pixel designed to exercise clamping corners
        for (p = 0; p < N_PIX; p = p + 1) begin
            // Point 0: bands 2..7 = 255, bands 0..1 = 5 -> comp 1 & 3 have x1 > 0
            //          but yhat[0], yhat[1] >> 5 so r[0], r[1] strongly negative -> x2[1]=x2[3]=0!
            tmp_spec = {8'd255, 8'd255, 8'd255, 8'd255, 8'd255, 8'd255, 8'd5, 8'd5};
            load_spectrum(p[4:0], 4'd0, tmp_spec);

            // Point 1: all bands = 255 -> massive overshoot & negative residual clamping
            tmp_spec = {8'd255, 8'd255, 8'd255, 8'd255, 8'd255, 8'd255, 8'd255, 8'd255};
            load_spectrum(p[4:0], 4'd1, tmp_spec);

            // Point 2: band 0 = 255, rest 0 -> comp 1 has large positive gradient -> 4095 clamp
            tmp_spec = {8'd0, 8'd0, 8'd0, 8'd0, 8'd0, 8'd0, 8'd0, 8'd255};
            load_spectrum(p[4:0], 4'd2, tmp_spec);

            // Point 3: random with step_shift = 0
            for (b = 0; b < N_BAND; b = b + 1) begin
                lfsr = next_rng(lfsr);
                tmp_spec[b*8 +: 8] = lfsr[7:0];
            end
            load_spectrum(p[4:0], 4'd3, tmp_spec);
        end

        compute_golden(4);
        run_scan(5'd4);
        verify_results(4, "clamp_scan");

        // Confirm our test genuinely hit both non-negativity clamping and 4095 saturation
        saw_neg_clamp = (exp_x2[0][0][1] == 0) && (exp_x2[0][0][3] == 0);
        saw_pos_sat   = (exp_x2[0][2][1] == 4095);
        if (!saw_neg_clamp) begin
            $display("FAIL clamp test did not exercise non-negativity clamp");
            errors = errors + 1;
        end
        if (!saw_pos_sat) begin
            $display("FAIL clamp test did not exercise 4095 upper clamp");
            errors = errors + 1;
        end

        // Test 3: Max right-shift (step_shift = 7) with negative & positive gradients
        set_step_shift(3'd7);
        compute_golden(4);
        run_scan(5'd4);
        verify_results(4, "shift7_scan");

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL total errors = %0d", errors);
        $finish;
    end
endmodule
