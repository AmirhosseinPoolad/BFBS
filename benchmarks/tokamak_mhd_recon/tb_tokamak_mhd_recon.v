`timescale 1ns/1ps

module tb_tokamak_mhd_recon;
    // -------------------------------------------------------------------------
    // 1. Direct unit test of tokamak_q_div at default SUM_W = 18
    // -------------------------------------------------------------------------
    reg  signed [17:0] div_pol;
    reg  signed [17:0] div_tor;
    wire signed [13:0] div_q;

    tokamak_q_div #(
        .SUM_W (18)
    ) u_div18 (
        .best_pol (div_pol),
        .best_tor (div_tor),
        .q_factor (div_q)
    );

    // -------------------------------------------------------------------------
    // 2. Main DUT: N_GRID=4, GRID_W=2, N_PROBES=8, LOG_PROBES=3,
    //              BASIS_DEPTH=16, ADDR_W=4 (SUM_W=15)
    // -------------------------------------------------------------------------
    localparam N_GRID      = 4;
    localparam GRID_W      = 2;
    localparam N_PROBES    = 8;
    localparam LOG_PROBES  = 3;
    localparam W           = 6;
    localparam BASIS_DEPTH = 16;
    localparam ADDR_W      = 4;
    localparam SUM_W       = 2 * W + LOG_PROBES; // 15

    reg                     clk;
    reg                     rst;
    reg                     kern_shift_en;
    reg  [W-1:0]            kern_data;
    reg                     kern_commit;
    reg  [GRID_W-1:0]       kern_grid;
    reg  [ADDR_W-1:0]       kern_addr;
    reg                     coil_we;
    reg                     coil_sel;
    reg  [LOG_PROBES-1:0]   coil_idx;
    reg  [W-1:0]            coil_data;
    reg                     start;
    reg  [ADDR_W:0]         n_states;
    wire                    busy;
    wire                    done;
    reg  [GRID_W-1:0]       rd_grid;
    reg  [ADDR_W-1:0]       rd_addr;
    wire [15:0]             rd_flux_mem;
    wire signed [SUM_W-1:0] rd_best_pol;
    wire signed [SUM_W-1:0] rd_best_tor;
    wire [ADDR_W-1:0]       rd_best_id;
    wire signed [13:0]      rd_q_factor;

    tokamak_mhd_recon #(
        .N_GRID      (N_GRID),
        .GRID_W      (GRID_W),
        .N_PROBES    (N_PROBES),
        .LOG_PROBES  (LOG_PROBES),
        .W           (W),
        .BASIS_DEPTH (BASIS_DEPTH),
        .ADDR_W      (ADDR_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .kern_shift_en (kern_shift_en),
        .kern_data     (kern_data),
        .kern_commit   (kern_commit),
        .kern_grid     (kern_grid),
        .kern_addr     (kern_addr),
        .coil_we       (coil_we),
        .coil_sel      (coil_sel),
        .coil_idx      (coil_idx),
        .coil_data     (coil_data),
        .start         (start),
        .n_states      (n_states),
        .busy          (busy),
        .done          (done),
        .rd_grid       (rd_grid),
        .rd_addr       (rd_addr),
        .rd_flux_mem   (rd_flux_mem),
        .rd_best_pol   (rd_best_pol),
        .rd_best_tor   (rd_best_tor),
        .rd_best_id    (rd_best_id),
        .rd_q_factor   (rd_q_factor)
    );

    // -------------------------------------------------------------------------
    // 3. Secondary DUT: 64-probe (SUM_W=18) integration check for psi_pol[17:2]
    //    truncation & 6-stage adder tree
    // -------------------------------------------------------------------------
    reg                d18_kern_shift_en;
    reg  [5:0]         d18_kern_data;
    reg                d18_kern_commit;
    reg  [0:0]         d18_kern_grid;
    reg  [1:0]         d18_kern_addr;
    reg                d18_coil_we;
    reg                d18_coil_sel;
    reg  [5:0]         d18_coil_idx;
    reg  [5:0]         d18_coil_data;
    reg                d18_start;
    reg  [2:0]         d18_n_states;
    wire               d18_busy;
    wire               d18_done;
    reg  [0:0]         d18_rd_grid;
    reg  [1:0]         d18_rd_addr;
    wire [15:0]        d18_rd_flux_mem;
    wire signed [17:0] d18_rd_best_pol;
    wire signed [17:0] d18_rd_best_tor;
    wire [1:0]         d18_rd_best_id;
    wire signed [13:0] d18_rd_q_factor;

    tokamak_mhd_recon #(
        .N_GRID      (2),
        .GRID_W      (1),
        .N_PROBES    (64),
        .LOG_PROBES  (6),
        .W           (6),
        .BASIS_DEPTH (4),
        .ADDR_W      (2)
    ) dut18 (
        .clk           (clk),
        .rst           (rst),
        .kern_shift_en (d18_kern_shift_en),
        .kern_data     (d18_kern_data),
        .kern_commit   (d18_kern_commit),
        .kern_grid     (d18_kern_grid),
        .kern_addr     (d18_kern_addr),
        .coil_we       (d18_coil_we),
        .coil_sel      (d18_coil_sel),
        .coil_idx      (d18_coil_idx),
        .coil_data     (d18_coil_data),
        .start         (d18_start),
        .n_states      (d18_n_states),
        .busy          (d18_busy),
        .done          (d18_done),
        .rd_grid       (d18_rd_grid),
        .rd_addr       (d18_rd_addr),
        .rd_flux_mem   (d18_rd_flux_mem),
        .rd_best_pol   (d18_rd_best_pol),
        .rd_best_tor   (d18_rd_best_tor),
        .rd_best_id    (d18_rd_best_id),
        .rd_q_factor   (d18_rd_q_factor)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Golden reference storage & helper functions
    // -------------------------------------------------------------------------
    integer g_kern [0:N_GRID-1][0:BASIS_DEPTH-1][0:N_PROBES-1];
    integer g_bpol [0:N_PROBES-1];
    integer g_btor [0:N_PROBES-1];
    integer g_flux_mem [0:N_GRID-1][0:BASIS_DEPTH-1];
    integer g_best_pol [0:N_GRID-1];
    integer g_best_tor [0:N_GRID-1];
    integer g_best_id  [0:N_GRID-1];
    integer g_q_factor [0:N_GRID-1];

    integer errors;
    integer seed;

    function integer golden_q;
        input integer pol_in;
        input integer tor_in;
        integer abs_p;
        integer abs_t;
        integer den;
        integer q_mag;
        integer neg;
        begin
            abs_p = (pol_in < 0) ? -pol_in : pol_in;
            abs_t = (tor_in < 0) ? -tor_in : tor_in;
            den   = (abs_p == 0) ? 1 : abs_p;
            q_mag = (abs_t * 256) / den;
            if (q_mag > 8191)
                q_mag = 8191;
            neg = ((pol_in < 0) != (tor_in < 0)) && (q_mag != 0);
            golden_q = neg ? -q_mag : q_mag;
        end
    endfunction

    // Check divider unit test case
    task check_div18;
        input integer pol_v;
        input integer tor_v;
        integer exp_q;
        begin
            div_pol = pol_v[17:0];
            div_tor = tor_v[17:0];
            #1;
            exp_q = golden_q(pol_v, tor_v);
            if ($signed(div_q) !== exp_q) begin
                $display("FAIL div18: pol=%0d tor=%0d got=%0d exp=%0d",
                         pol_v, tor_v, $signed(div_q), exp_q);
                errors = errors + 1;
            end
        end
    endtask

    // Load a kernel row into main DUT + golden array
    task load_kernel_row;
        input integer g;
        input integer s;
        integer k;
        begin
            for (k = 0; k < N_PROBES; k = k + 1) begin
                @(negedge clk);
                kern_shift_en = 1'b1;
                kern_data     = g_kern[g][s][k];
                kern_commit   = 1'b0;
            end
            @(negedge clk);
            kern_shift_en = 1'b0;
            kern_commit   = 1'b1;
            kern_grid     = g[GRID_W-1:0];
            kern_addr     = s[ADDR_W-1:0];
            @(negedge clk);
            kern_commit   = 1'b0;
        end
    endtask

    // Load poloidal or toroidal coil vector into main DUT
    task load_coils;
        integer k;
        begin
            for (k = 0; k < N_PROBES; k = k + 1) begin
                @(negedge clk);
                coil_we   = 1'b1;
                coil_sel  = 1'b0;
                coil_idx  = k[LOG_PROBES-1:0];
                coil_data = g_bpol[k];
            end
            for (k = 0; k < N_PROBES; k = k + 1) begin
                @(negedge clk);
                coil_we   = 1'b1;
                coil_sel  = 1'b1;
                coil_idx  = k[LOG_PROBES-1:0];
                coil_data = g_btor[k];
            end
            @(negedge clk);
            coil_we = 1'b0;
        end
    endtask

    // Compute golden model for a scan of n_s states
    task compute_golden;
        input integer n_s;
        integer g, s, k;
        integer lim;
        integer pp, pt;
        begin
            lim = (n_s > BASIS_DEPTH) ? BASIS_DEPTH : n_s;
            for (g = 0; g < N_GRID; g = g + 1) begin
                g_best_pol[g] = 0;
                g_best_tor[g] = 0;
                g_best_id[g]  = 0;
                for (s = 0; s < lim; s = s + 1) begin
                    pp = 0;
                    pt = 0;
                    for (k = 0; k < N_PROBES; k = k + 1) begin
                        pp = pp + g_kern[g][s][k] * g_bpol[k];
                        pt = pt + g_kern[g][s][k] * g_btor[k];
                    end
                    // For SUM_W = 15 < 16, flux_mem stores sign-extended 16-bit psi_pol
                    g_flux_mem[g][s] = pp & 16'hFFFF;
                    if (s == 0 || pp > g_best_pol[g]) begin
                        g_best_pol[g] = pp;
                        g_best_tor[g] = pt;
                        g_best_id[g]  = s;
                    end
                end
                g_q_factor[g] = golden_q(g_best_pol[g], g_best_tor[g]);
            end
        end
    endtask

    // Run scan on main DUT and wait until done
    task run_scan;
        input integer n_s;
        input integer watch_g;
        input integer watch_a;
        integer cyc;
        begin
            @(negedge clk);
            rd_grid  = watch_g[GRID_W-1:0];
            rd_addr  = watch_a[ADDR_W-1:0];
            n_states = n_s[ADDR_W:0];
            start    = 1'b1;
            @(negedge clk);
            start    = 1'b0;
            cyc = 0;
            while (!done && cyc < 500) begin
                @(posedge clk);
                #1;
                cyc = cyc + 1;
            end
            if (!done) begin
                $display("FAIL: scan timed out for n_states=%0d", n_s);
                errors = errors + 1;
            end
            if (busy !== 1'b0) begin
                $display("FAIL: busy still high when done asserted");
                errors = errors + 1;
            end
        end
    endtask

    // Verify readout of a specific (g, a) after 4-cycle pipeline latency
    task check_readout;
        input integer g;
        input integer a;
        input integer check_mem;
        input [8*24-1:0] tag;
        integer c;
        begin
            @(negedge clk);
            rd_grid = g[GRID_W-1:0];
            rd_addr = a[ADDR_W-1:0];
            for (c = 0; c < 4; c = c + 1)
                @(posedge clk);
            #1;
            if ($signed(rd_best_pol) !== g_best_pol[g]) begin
                $display("FAIL [%0s] g=%0d best_pol got=%0d exp=%0d",
                         tag, g, $signed(rd_best_pol), g_best_pol[g]);
                errors = errors + 1;
            end
            if ($signed(rd_best_tor) !== g_best_tor[g]) begin
                $display("FAIL [%0s] g=%0d best_tor got=%0d exp=%0d",
                         tag, g, $signed(rd_best_tor), g_best_tor[g]);
                errors = errors + 1;
            end
            if (rd_best_id !== g_best_id[g][ADDR_W-1:0]) begin
                $display("FAIL [%0s] g=%0d best_id got=%0d exp=%0d",
                         tag, g, rd_best_id, g_best_id[g]);
                errors = errors + 1;
            end
            if ($signed(rd_q_factor) !== g_q_factor[g]) begin
                $display("FAIL [%0s] g=%0d q_factor got=%0d exp=%0d",
                         tag, g, $signed(rd_q_factor), g_q_factor[g]);
                errors = errors + 1;
            end
            if (check_mem && (rd_flux_mem !== g_flux_mem[g][a][15:0])) begin
                $display("FAIL [%0s] g=%0d a=%0d flux_mem got=0x%04x exp=0x%04x",
                         tag, g, a, rd_flux_mem, g_flux_mem[g][a][15:0]);
                errors = errors + 1;
            end
        end
    endtask

    // Verify all grids and written flux_mem locations
    task verify_all;
        input integer n_written;
        input [8*24-1:0] tag;
        integer g, a;
        begin
            for (g = 0; g < N_GRID; g = g + 1) begin
                if (n_written == 0) begin
                    check_readout(g, 0, 0, tag);
                end else begin
                    for (a = 0; a < n_written; a = a + 1)
                        check_readout(g, a, 1, tag);
                end
            end
        end
    endtask

    integer i, g, s, k, trial, ns_rand;
    integer rpol, rtor;
    integer d18_exp_pol0, d18_exp_tor0, d18_exp_pol1, d18_exp_tor1;
    integer d18_exp_q0, d18_exp_q1;

    initial begin
        errors = 0;
        seed   = 32'h1357_9BDF;

        // Initialize all inputs
        rst           = 1'b1;
        kern_shift_en = 1'b0;
        kern_data     = 6'd0;
        kern_commit   = 1'b0;
        kern_grid     = {GRID_W{1'b0}};
        kern_addr     = {ADDR_W{1'b0}};
        coil_we       = 1'b0;
        coil_sel      = 1'b0;
        coil_idx      = {LOG_PROBES{1'b0}};
        coil_data     = 6'd0;
        start         = 1'b0;
        n_states      = {(ADDR_W+1){1'b0}};
        rd_grid       = {GRID_W{1'b0}};
        rd_addr       = {ADDR_W{1'b0}};

        d18_kern_shift_en = 1'b0;
        d18_kern_data     = 6'd0;
        d18_kern_commit   = 1'b0;
        d18_kern_grid     = 1'b0;
        d18_kern_addr     = 2'd0;
        d18_coil_we       = 1'b0;
        d18_coil_sel      = 1'b0;
        d18_coil_idx      = 6'd0;
        d18_coil_data     = 6'd0;
        d18_start         = 1'b0;
        d18_n_states      = 3'd0;
        d18_rd_grid       = 1'b0;
        d18_rd_addr       = 2'd0;

        div_pol = 18'sd0;
        div_tor = 18'sd0;

        // ---------------------------------------------------------------------
        // Phase 1: Direct unit test of tokamak_q_div at SUM_W = 18
        // ---------------------------------------------------------------------
        check_div18(0, 0);
        check_div18(0, 1);
        check_div18(0, -1);
        check_div18(0, 10);
        check_div18(0, -10);
        check_div18(0, 31);
        check_div18(0, -31);
        check_div18(0, 32);
        check_div18(0, -32);
        check_div18(0, 131071);
        check_div18(0, -131072);
        check_div18(1, 0);
        check_div18(-1, 0);
        check_div18(1, 31);
        check_div18(1, -31);
        check_div18(1, 32);
        check_div18(-1, 32);
        check_div18(-1, -32);
        check_div18(1, 256);
        check_div18(2, 511);
        check_div18(2, 512);
        check_div18(3, 95);
        check_div18(3, 96);
        check_div18(-3, 95);
        check_div18(-3, -96);
        check_div18(256, 8191);
        check_div18(-256, 8191);
        check_div18(256, -8191);
        check_div18(-256, -8191);
        check_div18(256, 8192);
        check_div18(-256, 8192);
        check_div18(1000, 1);
        check_div18(-1000, 1);
        check_div18(1000, -1);
        check_div18(-257, 1);
        check_div18(-256, 1);
        check_div18(-131072, -131072);
        check_div18(-131072, 131071);
        check_div18(131071, -131072);
        check_div18(131071, 131071);
        check_div18(-131072, 0);
        check_div18(512, 131071);
        check_div18(-512, 131071);

        for (i = 0; i < 500; i = i + 1) begin
            rpol = ($random(seed) % 131072);
            rtor = ($random(seed) % 131072);
            if (i % 17 == 0) rpol = rpol % 64;
            if (i % 23 == 0) rtor = rtor % 64;
            check_div18(rpol, rtor);
        end

        // Release reset
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Phase 2: Empty scan (n_states = 0)
        // ---------------------------------------------------------------------
        compute_golden(0);
        run_scan(0, 0, 0);
        verify_all(0, "empty_scan");

        // ---------------------------------------------------------------------
        // Phase 3: Directed full scan testing:
        //   Grid 0: distinct positive peak at state 7
        //   Grid 1: lowest-ID tie-breaking (states 3, 9, 14 tie on psi_pol)
        //   Grid 2: all-negative poloidal fluxes (peak is least negative at 11)
        //   Grid 3: zero-poloidal peak at state 5 with negative toroidal flux
        // ---------------------------------------------------------------------
        // Coils: b_pol = [1, 1, 1, 1, 0, 0, 0, 0], b_tor = [0, 0, 0, 0, 2, -1, 3, 1]
        g_bpol[0] = 1;  g_bpol[1] = 1;  g_bpol[2] = 1;  g_bpol[3] = 1;
        g_bpol[4] = 0;  g_bpol[5] = 0;  g_bpol[6] = 0;  g_bpol[7] = 0;

        g_btor[0] = 0;  g_btor[1] = 0;  g_btor[2] = 0;  g_btor[3] = 0;
        g_btor[4] = 2;  g_btor[5] = -1; g_btor[6] = 3;  g_btor[7] = 1;
        load_coils();

        for (g = 0; g < N_GRID; g = g + 1) begin
            for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
                for (k = 0; k < N_PROBES; k = k + 1)
                    g_kern[g][s][k] = 0;
            end
        end

        // Grid 0: unique peak at s=7 (psi_pol = 80, psi_tor = 35)
        for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
            g_kern[0][s][0] = s - 5;
            g_kern[0][s][1] = 3;
            g_kern[0][s][4] = s - 8;
        end
        g_kern[0][7][0] = 20; g_kern[0][7][1] = 20; g_kern[0][7][2] = 20; g_kern[0][7][3] = 20;
        g_kern[0][7][4] = 10; g_kern[0][7][5] = -5; g_kern[0][7][6] = 3;  g_kern[0][7][7] = 1;

        // Grid 1: ties at s=3, 9, 14 with psi_pol = 40, different psi_tor
        for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
            g_kern[1][s][0] = 5;
            g_kern[1][s][4] = s;
        end
        g_kern[1][3][0]  = 10; g_kern[1][3][1]  = 10; g_kern[1][3][2]  = 10; g_kern[1][3][3]  = 10;
        g_kern[1][3][6]  = 7;   // psi_tor(3) = 2*3 + 3*7 = 27
        g_kern[1][9][0]  = 10; g_kern[1][9][1]  = 10; g_kern[1][9][2]  = 10; g_kern[1][9][3]  = 10;
        g_kern[1][9][6]  = -15; // different tor, must NOT replace s=3
        g_kern[1][14][0] = 20; g_kern[1][14][1] = 20; g_kern[1][14][2] = 0;  g_kern[1][14][3] = 0;
        g_kern[1][14][6] = 30;  // different tor, must NOT replace s=3

        // Grid 2: all-negative poloidal fluxes; peak at s=11 with psi_pol = -12
        for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
            g_kern[2][s][0] = -20;
            g_kern[2][s][1] = -15;
            g_kern[2][s][2] = -s;
            g_kern[2][s][4] = -6;
            g_kern[2][s][6] = 5;
        end
        g_kern[2][11][0] = -3; g_kern[2][11][1] = -3; g_kern[2][11][2] = -3; g_kern[2][11][3] = -3;
        g_kern[2][11][4] = 9;  g_kern[2][11][6] = 4;

        // Grid 3: zero-poloidal peak at s=5, all other states negative; large neg tor -> clamps -8191
        for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
            g_kern[3][s][0] = -10;
            g_kern[3][s][1] = -10;
            g_kern[3][s][4] = 4;
        end
        g_kern[3][5][0] = 0;   g_kern[3][5][1] = 0;   g_kern[3][5][2] = 0; g_kern[3][5][3] = 0;
        g_kern[3][5][4] = -20; g_kern[3][5][6] = -10; // psi_tor = -70 -> floor(70*256/1) -> -8191

        for (g = 0; g < N_GRID; g = g + 1)
            for (s = 0; s < BASIS_DEPTH; s = s + 1)
                load_kernel_row(g, s);

        compute_golden(BASIS_DEPTH);
        // Watch grid 0, addr 15 (the very last state written) to test done-cycle alignment!
        run_scan(BASIS_DEPTH, 0, 15);
        if ($signed(rd_best_pol) !== g_best_pol[0] ||
            $signed(rd_best_tor) !== g_best_tor[0] ||
            rd_best_id !== g_best_id[0][ADDR_W-1:0] ||
            $signed(rd_q_factor) !== g_q_factor[0] ||
            rd_flux_mem !== g_flux_mem[0][15][15:0]) begin
            $display("FAIL [done_align]: g=0 a=15 pol=%0d(%0d) tor=%0d(%0d) id=%0d(%0d) q=%0d(%0d) mem=0x%04x(0x%04x)",
                     $signed(rd_best_pol), g_best_pol[0],
                     $signed(rd_best_tor), g_best_tor[0],
                     rd_best_id, g_best_id[0],
                     $signed(rd_q_factor), g_q_factor[0],
                     rd_flux_mem, g_flux_mem[0][15][15:0]);
            errors = errors + 1;
        end
        verify_all(BASIS_DEPTH, "directed_full");

        // ---------------------------------------------------------------------
        // Phase 4: Partial scan (n_states = 6), single-state scan (n_states = 1),
        //          and clamped overflow scan (n_states = 20 -> 16)
        // ---------------------------------------------------------------------
        compute_golden(6);
        run_scan(6, 2, 5);
        verify_all(6, "partial_6");

        compute_golden(1);
        run_scan(1, 3, 0);
        verify_all(1, "single_1");

        compute_golden(20);
        run_scan(20, 1, 15);
        verify_all(BASIS_DEPTH, "clamped_20");

        // ---------------------------------------------------------------------
        // Phase 5: Verify kern_commit is ignored while busy
        // ---------------------------------------------------------------------
        @(negedge clk);
        n_states = BASIS_DEPTH[ADDR_W:0];
        start    = 1'b1;
        @(negedge clk);
        start = 1'b0;
        // Attempt illegal commit while busy
        kern_commit = 1'b1;
        kern_grid   = 2'd0;
        kern_addr   = 4'd7;
        @(negedge clk);
        kern_commit = 1'b0;
        while (!done) @(posedge clk);
        #1;
        // Re-scan to confirm green_mem[0][7] was untouched
        compute_golden(BASIS_DEPTH);
        run_scan(BASIS_DEPTH, 0, 7);
        verify_all(BASIS_DEPTH, "busy_protect");

        // ---------------------------------------------------------------------
        // Phase 6: 15 randomized full/partial scan trials against golden model
        // ---------------------------------------------------------------------
        for (trial = 0; trial < 15; trial = trial + 1) begin
            for (k = 0; k < N_PROBES; k = k + 1) begin
                // Mix normal random signed 6-bit values [-32, +31] and extremes
                if (trial == 0) begin
                    g_bpol[k] = -32;
                    g_btor[k] = (k % 2 == 0) ? 31 : -32;
                end else begin
                    g_bpol[k] = ($random(seed) & 32'h3F) - 32;
                    g_btor[k] = ($random(seed) & 32'h3F) - 32;
                end
            end
            load_coils();

            for (g = 0; g < N_GRID; g = g + 1) begin
                for (s = 0; s < BASIS_DEPTH; s = s + 1) begin
                    for (k = 0; k < N_PROBES; k = k + 1) begin
                        if (trial == 0 && g == 0 && s == 0)
                            g_kern[g][s][k] = -32;
                        else
                            g_kern[g][s][k] = ($random(seed) & 32'h3F) - 32;
                    end
                    load_kernel_row(g, s);
                end
            end

            ns_rand = (trial == 0) ? BASIS_DEPTH : (1 + (($random(seed) & 32'h7FFFFFFF) % BASIS_DEPTH));
            compute_golden(ns_rand);
            run_scan(ns_rand, trial % N_GRID, ns_rand - 1);
            verify_all(ns_rand, "rand_trial");
        end

        // ---------------------------------------------------------------------
        // Phase 7: 64-probe (SUM_W=18) integration test for psi_pol[17:2]
        // ---------------------------------------------------------------------
        // Coils: b_pol = all -32, b_tor = all +31
        for (k = 0; k < 64; k = k + 1) begin
            @(negedge clk);
            d18_coil_we   = 1'b1;
            d18_coil_sel  = 1'b0;
            d18_coil_idx  = k[5:0];
            d18_coil_data = -6'sd32;
        end
        for (k = 0; k < 64; k = k + 1) begin
            @(negedge clk);
            d18_coil_we   = 1'b1;
            d18_coil_sel  = 1'b1;
            d18_coil_idx  = k[5:0];
            d18_coil_data = 6'sd31;
        end
        @(negedge clk);
        d18_coil_we = 1'b0;

        // Grid 0, state 0: all -32 -> psi_pol = 64*(-32)*(-32) = +65536 (18'h10000),
        //                             psi_tor = 64*(-32)*(+31) = -63488
        // Grid 0, state 1: all +1  -> psi_pol = -2048, psi_tor = +1984
        // Grid 1, state 0: all +31 -> psi_pol = 64*(+31)*(-32) = -63488,
        //                             psi_tor = 64*(+31)*(+31) = +61504
        // Grid 1, state 1: all +1  -> psi_pol = -2048, psi_tor = +1984 (wins over -63488!)
        for (k = 0; k < 64; k = k + 1) begin
            @(negedge clk);
            d18_kern_shift_en = 1'b1;
            d18_kern_data     = -6'sd32;
        end
        @(negedge clk);
        d18_kern_shift_en = 1'b0; d18_kern_commit = 1'b1; d18_kern_grid = 1'b0; d18_kern_addr = 2'd0;
        @(negedge clk);
        d18_kern_commit = 1'b0;

        for (k = 0; k < 64; k = k + 1) begin
            @(negedge clk);
            d18_kern_shift_en = 1'b1;
            d18_kern_data     = 6'sd31;
        end
        @(negedge clk);
        d18_kern_shift_en = 1'b0; d18_kern_commit = 1'b1; d18_kern_grid = 1'b1; d18_kern_addr = 2'd0;
        @(negedge clk);
        d18_kern_commit = 1'b0;

        for (k = 0; k < 64; k = k + 1) begin
            @(negedge clk);
            d18_kern_shift_en = 1'b1;
            d18_kern_data     = 6'sd1;
        end
        @(negedge clk);
        d18_kern_shift_en = 1'b0; d18_kern_commit = 1'b1; d18_kern_grid = 1'b0; d18_kern_addr = 2'd1;
        @(negedge clk);
        d18_kern_grid = 1'b1; d18_kern_addr = 2'd1;
        @(negedge clk);
        d18_kern_commit = 1'b0;

        @(negedge clk);
        d18_rd_grid  = 1'b0;
        d18_rd_addr  = 2'd0;
        d18_n_states = 3'd2;
        d18_start    = 1'b1;
        @(negedge clk);
        d18_start    = 1'b0;
        while (!d18_done) @(posedge clk);
        #1;

        d18_exp_pol0 = 65536;
        d18_exp_tor0 = -63488;
        d18_exp_q0   = golden_q(d18_exp_pol0, d18_exp_tor0);
        if ($signed(d18_rd_best_pol) !== d18_exp_pol0 ||
            $signed(d18_rd_best_tor) !== d18_exp_tor0 ||
            d18_rd_best_id !== 2'd0 ||
            $signed(d18_rd_q_factor) !== d18_exp_q0 ||
            d18_rd_flux_mem !== d18_exp_pol0[17:2]) begin
            $display("FAIL [dut18 g=0]: pol=%0d(%0d) tor=%0d(%0d) id=%0d q=%0d(%0d) mem=0x%04x(0x%04x)",
                     $signed(d18_rd_best_pol), d18_exp_pol0,
                     $signed(d18_rd_best_tor), d18_exp_tor0,
                     d18_rd_best_id,
                     $signed(d18_rd_q_factor), d18_exp_q0,
                     d18_rd_flux_mem, d18_exp_pol0[17:2]);
            errors = errors + 1;
        end

        @(negedge clk);
        d18_rd_grid = 1'b1;
        d18_rd_addr = 2'd0;
        repeat (4) @(posedge clk);
        #1;
        d18_exp_pol1 = -2048;
        d18_exp_tor1 = 1984;
        d18_exp_q1   = golden_q(d18_exp_pol1, d18_exp_tor1);
        if ($signed(d18_rd_best_pol) !== d18_exp_pol1 ||
            $signed(d18_rd_best_tor) !== d18_exp_tor1 ||
            d18_rd_best_id !== 2'd1 ||
            $signed(d18_rd_q_factor) !== d18_exp_q1 ||
            d18_rd_flux_mem !== ((-63488 >> 2) & 16'hFFFF)) begin
            $display("FAIL [dut18 g=1]: pol=%0d(%0d) tor=%0d(%0d) id=%0d q=%0d(%0d) mem=0x%04x",
                     $signed(d18_rd_best_pol), d18_exp_pol1,
                     $signed(d18_rd_best_tor), d18_exp_tor1,
                     d18_rd_best_id,
                     $signed(d18_rd_q_factor), d18_exp_q1,
                     d18_rd_flux_mem);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
