`timescale 1ns/1ps

module tb_hyperspectral_unmix;
    localparam N_END       = 4;
    localparam END_AW      = 2;
    localparam N_BANDS     = 8;
    localparam BAND_AW     = 3;
    localparam W           = 10;
    localparam SCENE_DEPTH = 16;
    localparam SCENE_AW    = 4;
    localparam PIX_DEPTH   = 16;
    localparam PIX_AW      = 4;

    reg                 clk;
    reg                 rst;
    reg                 w_shift_en;
    reg  [W-1:0]        w_data;
    reg                 w_commit;
    reg  [END_AW-1:0]   w_end;
    reg  [SCENE_AW-1:0] w_scene;
    reg                 pix_shift_en;
    reg  [W-1:0]        pix_data;
    reg                 pix_valid;
    reg  [SCENE_AW-1:0] pix_scene;
    reg  [PIX_AW-1:0]   pix_addr;
    reg                 rd_en;
    reg  [END_AW-1:0]   rd_end;
    reg  [PIX_AW-1:0]   rd_pix;
    wire                pix_done;
    wire                rd_valid;
    wire [15:0]         rd_abund;

    hyperspectral_unmix #(
        .N_END       (N_END),
        .END_AW      (END_AW),
        .N_BANDS     (N_BANDS),
        .BAND_AW     (BAND_AW),
        .W           (W),
        .SCENE_DEPTH (SCENE_DEPTH),
        .SCENE_AW    (SCENE_AW),
        .PIX_DEPTH   (PIX_DEPTH),
        .PIX_AW      (PIX_AW)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .w_shift_en   (w_shift_en),
        .w_data       (w_data),
        .w_commit     (w_commit),
        .w_end        (w_end),
        .w_scene      (w_scene),
        .pix_shift_en (pix_shift_en),
        .pix_data     (pix_data),
        .pix_valid    (pix_valid),
        .pix_scene    (pix_scene),
        .pix_addr     (pix_addr),
        .rd_en        (rd_en),
        .rd_end       (rd_end),
        .rd_pix       (rd_pix),
        .pix_done     (pix_done),
        .rd_valid     (rd_valid),
        .rd_abund     (rd_abund)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference tables
    integer w_ref     [0:N_END-1][0:SCENE_DEPTH-1][0:N_BANDS-1];
    integer abund_ref [0:N_END-1][0:PIX_DEPTH-1];
    integer pix_vec   [0:N_BANDS-1];
    integer errors;

    task load_weight_row;
        input integer e;
        input integer s;
        integer b;
        begin
            for (b = 0; b < N_BANDS; b = b + 1) begin
                @(negedge clk);
                w_shift_en = 1'b1;
                w_data     = w_ref[e][s][b][W-1:0];
            end
            @(negedge clk);
            w_shift_en = 1'b0;
            w_commit   = 1'b1;
            w_end      = e[END_AW-1:0];
            w_scene    = s[SCENE_AW-1:0];
            @(negedge clk);
            w_commit   = 1'b0;
        end
    endtask

    task run_pixel;
        input integer s;
        input integer p;
        integer b, e, acc, exp_val;
        begin
            for (b = 0; b < N_BANDS; b = b + 1) begin
                @(negedge clk);
                pix_shift_en = 1'b1;
                pix_data     = pix_vec[b][W-1:0];
            end
            @(negedge clk);
            pix_shift_en = 1'b0;
            pix_valid    = 1'b1;
            pix_scene    = s[SCENE_AW-1:0];
            pix_addr     = p[PIX_AW-1:0];
            @(negedge clk);
            pix_valid    = 1'b0;

            // Compute exact golden reference for all endmembers
            for (e = 0; e < N_END; e = e + 1) begin
                acc = 0;
                for (b = 0; b < N_BANDS; b = b + 1)
                    acc = acc + w_ref[e][s][b] * pix_vec[b];
                if (acc < 0)
                    exp_val = 0;
                else begin
                    exp_val = (acc + 128) / 256;
                    if (exp_val > 65535)
                        exp_val = 65535;
                end
                abund_ref[e][p] = exp_val;
            end
        end
    endtask

    task check_abund;
        input integer e;
        input integer p;
        integer timeout;
        begin
            @(negedge clk);
            rd_en  = 1'b1;
            rd_end = e[END_AW-1:0];
            rd_pix = p[PIX_AW-1:0];
            @(negedge clk);
            rd_en  = 1'b0;

            timeout = 0;
            while (!rd_valid && timeout < 20) begin
                @(posedge clk);
                #1;
                timeout = timeout + 1;
            end
            if (!rd_valid) begin
                $display("FAIL timeout waiting for rd_valid e=%0d p=%0d", e, p);
                errors = errors + 1;
            end else if (rd_abund !== abund_ref[e][p][15:0]) begin
                $display("FAIL mismatch e=%0d p=%0d got=%0d exp=%0d",
                         e, p, rd_abund, abund_ref[e][p]);
                errors = errors + 1;
            end
        end
    endtask

    integer e, s, b, p, seed;
    integer done_count;

    always @(posedge clk) begin
        if (rst)
            done_count <= 0;
        else if (pix_done)
            done_count <= done_count + 1;
    end

    initial begin
        errors       = 0;
        rst          = 1'b1;
        w_shift_en   = 1'b0;
        w_data       = 0;
        w_commit     = 1'b0;
        w_end        = 0;
        w_scene      = 0;
        pix_shift_en = 1'b0;
        pix_data     = 0;
        pix_valid    = 1'b0;
        pix_scene    = 0;
        pix_addr     = 0;
        rd_en        = 1'b0;
        rd_end       = 0;
        rd_pix       = 0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // Populate 4 distinct scenes across all 4 endmembers:
        // Scene 0: positive & negative weights to exercise ANC clamp + rounding
        // Scene 1: maximum positive and minimum negative weights (corner cases)
        // Scene 2 & 3: pseudo-random signed Q1.9 weights
        seed = 32'h1357_2468;
        for (e = 0; e < N_END; e = e + 1) begin
            // Scene 0
            for (b = 0; b < N_BANDS; b = b + 1) begin
                if (e == 0)
                    w_ref[e][0][b] = 64 * (b + 1) - 100;  // mixed positive
                else if (e == 1)
                    w_ref[e][0][b] = -80 - 20 * b;        // strictly negative -> must clamp to 0
                else if (e == 2)
                    w_ref[e][0][b] = (b % 2 == 0) ? 256 : -200; // slightly positive
                else
                    w_ref[e][0][b] = (b % 2 == 0) ? 100 : -150; // slightly negative -> clamp to 0
            end
            load_weight_row(e, 0);

            // Scene 1 (extreme signed weights: +511 and -512)
            for (b = 0; b < N_BANDS; b = b + 1) begin
                if (e == 0)
                    w_ref[e][1][b] = 511;
                else if (e == 1)
                    w_ref[e][1][b] = -512;
                else if (e == 2)
                    w_ref[e][1][b] = (b < 4) ? 511 : -512;
                else
                    w_ref[e][1][b] = 1;
            end
            load_weight_row(e, 1);

            // Scenes 2 and 3 (pseudo-random signed weights in [-512, 511])
            for (s = 2; s <= 3; s = s + 1) begin
                for (b = 0; b < N_BANDS; b = b + 1) begin
                    seed = seed * 1103515245 + 12345;
                    w_ref[e][s][b] = ((seed >> 16) & 10'h3FF) - 512;
                end
                load_weight_row(e, s);
            end
        end

        // Wait 2 cycles for last weight commit to settle
        repeat (2) @(posedge clk);

        // Process 12 pixels across scenes 0..3
        for (p = 0; p < 12; p = p + 1) begin
            if (p == 0) begin
                // Uniform radiance = 512
                for (b = 0; b < N_BANDS; b = b + 1) pix_vec[b] = 512;
                run_pixel(0, p);
            end else if (p == 1) begin
                // Max radiance = 1023 against extreme weights (scene 1)
                for (b = 0; b < N_BANDS; b = b + 1) pix_vec[b] = 1023;
                run_pixel(1, p);
            end else if (p == 2) begin
                // Zero radiance = 0
                for (b = 0; b < N_BANDS; b = b + 1) pix_vec[b] = 0;
                run_pixel(1, p);
            end else begin
                // Pseudo-random radiance spectra in [0, 1023]
                for (b = 0; b < N_BANDS; b = b + 1) begin
                    seed = seed * 1103515245 + 12345;
                    pix_vec[b] = (seed >> 16) & 10'h3FF;
                end
                run_pixel(p % 4, p);
            end
        end

        // Wait for all 12 pixels to finish pipeline
        repeat (15) @(posedge clk);

        if (done_count !== 12) begin
            $display("FAIL expected 12 pix_done pulses, got %0d", done_count);
            errors = errors + 1;
        end

        // Read back and verify all 4 endmembers x 12 pixels
        for (p = 0; p < 12; p = p + 1) begin
            for (e = 0; e < N_END; e = e + 1) begin
                check_abund(e, p);
            end
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", errors);

        $finish;
    end
endmodule
