// =============================================================================
// tb_benes_perm_fabric.v
// Self-checking testbench for 64x64 11-stage benes_perm_fabric
//
// Independent golden reference:
//   - Implements the Opferman-Tsao-Wu Benes Looping Algorithm (bipartite
//     2-edge-coloring decomposition) iteratively across all LOG_N levels to
//     route arbitrary 64-port bijections conflict-free.
//   - Tests:
//       1. Identity, bit-reversal, cyclic shift (+17), and 3 pseudo-random
//          64-port bijections (64 packets each, full data/tag/port check).
//       2. Zero-bubble hitless double-buffered epoch swap (4 back-to-back
//          waves: 2 on Bank 0 followed immediately by 2 on Bank 1 while Bank 0
//          waves are still in flight).
//       3. Multicast / Broadcast modes:
//          - Upper Broadcast (2'b10): Port 0 -> all 64 egress ports.
//          - Lower Broadcast (2'b11): Port 63 -> all 64 egress ports.
//       4. Credit-based backpressure (filling egress to 32/32, verifying stall
//          with zero drops, draining, and confirming stalled packets deliver).
//       5. Parity error injection verifying all 11 bits of parity_err_stage
//          and exact parity_err_cnt == 11.
// =============================================================================

`timescale 1ns/1ps

module tb_benes_perm_fabric;
    localparam N_PORTS    = 64;
    localparam LOG_N      = 6;
    localparam STAGES     = 2*LOG_N - 1; // 11
    localparam N_SW       = N_PORTS / 2; // 32
    localparam DATA_W     = 64;
    localparam TAG_W      = 8;
    localparam FIFO_DEPTH = 32;
    localparam FIFO_AW    = 5;

    reg                  clk;
    reg                  rst;

    reg                  ing_we;
    reg  [LOG_N-1:0]     ing_port;
    reg  [DATA_W-1:0]    ing_data;
    reg  [TAG_W-1:0]     ing_tag;
    wire                 ing_full;

    reg                  cfg_we;
    reg                  cfg_bank;
    reg  [3:0]           cfg_stage;
    reg  [LOG_N-2:0]     cfg_sw;
    reg  [1:0]           cfg_mode;

    reg                  fabric_en;
    reg                  epoch_swap;
    reg                  inject_parity_err;
    wire [LOG_N-1:0]     eg_credits;

    reg                  eg_re;
    reg  [LOG_N-1:0]     eg_port;
    wire [DATA_W-1:0]    eg_data;
    wire [TAG_W-1:0]     eg_tag;
    wire                 eg_valid;
    wire                 eg_empty;

    wire [15:0]          parity_err_cnt;
    wire [STAGES-1:0]    parity_err_stage;
    wire [31:0]          pkt_delivered;

    benes_perm_fabric #(
        .N_PORTS    (N_PORTS),
        .LOG_N      (LOG_N),
        .STAGES     (STAGES),
        .DATA_W     (DATA_W),
        .TAG_W      (TAG_W),
        .FIFO_DEPTH (FIFO_DEPTH),
        .FIFO_AW    (FIFO_AW)
    ) dut (
        .clk               (clk),
        .rst               (rst),
        .ing_we            (ing_we),
        .ing_port          (ing_port),
        .ing_data          (ing_data),
        .ing_tag           (ing_tag),
        .ing_full          (ing_full),
        .cfg_we            (cfg_we),
        .cfg_bank          (cfg_bank),
        .cfg_stage         (cfg_stage),
        .cfg_sw            (cfg_sw),
        .cfg_mode          (cfg_mode),
        .fabric_en         (fabric_en),
        .epoch_swap        (epoch_swap),
        .inject_parity_err (inject_parity_err),
        .eg_credits        (eg_credits),
        .eg_re             (eg_re),
        .eg_port           (eg_port),
        .eg_data           (eg_data),
        .eg_tag            (eg_tag),
        .eg_valid          (eg_valid),
        .eg_empty          (eg_empty),
        .parity_err_cnt    (parity_err_cnt),
        .parity_err_stage  (parity_err_stage),
        .pkt_delivered     (pkt_delivered)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Testbench state & golden arrays
    // -------------------------------------------------------------------------
    integer perm_a [0:N_PORTS-1];
    integer perm_b [0:N_PORTS-1];
    integer cur_perm [0:N_PORTS-1];
    integer next_perm [0:N_PORTS-1];
    integer inv_perm [0:N_PORTS-1];
    integer visited [0:N_PORTS-1];
    reg [1:0] sw_table [0:STAGES-1][0:N_SW-1];

    reg [DATA_W-1:0] exp_data [0:N_PORTS-1];
    reg [TAG_W-1:0]  exp_tag  [0:N_PORTS-1];
    reg [DATA_W-1:0] exp_w_data [0:3][0:N_PORTS-1];
    reg [TAG_W-1:0]  exp_w_tag  [0:3][0:N_PORTS-1];

    reg [31:0] prng_state;
    reg [31:0] expected_delivered;
    integer    errors;

    // -------------------------------------------------------------------------
    // Helper tasks
    // -------------------------------------------------------------------------
    task tick;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task do_reset;
        begin
            rst               = 1'b1;
            ing_we            = 1'b0;
            ing_port          = 0;
            ing_data          = 0;
            ing_tag           = 0;
            cfg_we            = 1'b0;
            cfg_bank          = 1'b0;
            cfg_stage         = 0;
            cfg_sw            = 0;
            cfg_mode          = 2'b00;
            fabric_en         = 1'b0;
            epoch_swap        = 1'b0;
            inject_parity_err = 1'b0;
            eg_re             = 1'b0;
            eg_port           = 0;
            repeat (3) tick;
            rst = 1'b0;
            tick;
            expected_delivered = 32'd0;
        end
    endtask

    // Deterministic 32-bit xorshift PRNG
    task prng_step;
        begin
            prng_state = prng_state ^ (prng_state << 13);
            prng_state = prng_state ^ (prng_state >> 17);
            prng_state = prng_state ^ (prng_state << 5);
        end
    endtask

    // Generate a pseudo-random bijection into perm_a[0..N_PORTS-1]
    task make_random_perm;
        input [31:0] seed;
        integer i, j, tmp;
        begin
            prng_state = seed;
            for (i = 0; i < N_PORTS; i = i + 1)
                perm_a[i] = i;
            for (i = N_PORTS - 1; i > 0; i = i - 1) begin
                prng_step;
                j = prng_state % (i + 1);
                tmp       = perm_a[i];
                perm_a[i] = perm_a[j];
                perm_a[j] = tmp;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Independent Benes Looping Algorithm (Iterative Level-by-Level)
    // Input:  perm_a[i] = target output port for input port i (bijection)
    // Output: sw_table[0..STAGES-1][0..N_SW-1] (2'b00=Straight, 2'b01=Cross)
    // -------------------------------------------------------------------------
    task compute_benes_routing;
        integer lvl, m, h, nblk, blk, p_off, sw_off;
        integer s_in, s_out, s_mid;
        integer i, start_in, c_in, c_out, c_sub, o_sub;
        integer in_sw, in_pin, out_sw, out_pin;
        integer mate_out, next_in, in_sw2, in_pin2, out_sw2;
        begin
            for (i = 0; i < N_PORTS; i = i + 1)
                cur_perm[i] = perm_a[i];

            for (lvl = 0; lvl < LOG_N - 1; lvl = lvl + 1) begin
                m     = (1 << (LOG_N - lvl));
                h     = (m >> 1);
                nblk  = (1 << lvl);
                s_in  = lvl;
                s_out = (STAGES - 1) - lvl;

                for (blk = 0; blk < nblk; blk = blk + 1) begin
                    p_off  = blk * m;
                    sw_off = blk * h;

                    for (i = 0; i < m; i = i + 1) begin
                        visited[i] = 0;
                        inv_perm[cur_perm[p_off + i]] = i;
                    end

                    for (start_in = 0; start_in < m; start_in = start_in + 1) begin
                        if (visited[start_in] == 0) begin
                            c_in  = start_in;
                            c_sub = 0; // start cycle on upper sub-network
                            while (visited[c_in] == 0) begin
                                visited[c_in] = 1;
                                c_out   = cur_perm[p_off + c_in];
                                in_sw   = c_in >> 1;
                                in_pin  = c_in & 1;
                                out_sw  = c_out >> 1;
                                out_pin = c_out & 1;

                                sw_table[s_in][sw_off + in_sw]   = (in_pin  == c_sub) ? 2'b00 : 2'b01;
                                sw_table[s_out][sw_off + out_sw] = (out_pin == c_sub) ? 2'b00 : 2'b01;

                                if (c_sub == 0)
                                    next_perm[p_off + in_sw]     = out_sw;
                                else
                                    next_perm[p_off + h + in_sw] = out_sw;

                                // Follow output-switch mate to opposite sub-network
                                mate_out = c_out ^ 1;
                                next_in  = inv_perm[mate_out];
                                o_sub    = c_sub ^ 1;

                                if (visited[next_in] == 0) begin
                                    visited[next_in] = 1;
                                    in_sw2  = next_in >> 1;
                                    in_pin2 = next_in & 1;
                                    out_sw2 = mate_out >> 1;

                                    sw_table[s_in][sw_off + in_sw2] = (in_pin2 == o_sub) ? 2'b00 : 2'b01;

                                    if (o_sub == 0)
                                        next_perm[p_off + in_sw2]     = out_sw2;
                                    else
                                        next_perm[p_off + h + in_sw2] = out_sw2;

                                    // Follow input-switch mate back to c_sub
                                    c_in = next_in ^ 1;
                                end
                            end
                        end
                    end
                end

                for (i = 0; i < N_PORTS; i = i + 1)
                    cur_perm[i] = next_perm[i];
            end

            // Center stage (2x2 base sub-networks)
            s_mid = LOG_N - 1;
            for (i = 0; i < N_SW; i = i + 1)
                sw_table[s_mid][i] = (cur_perm[2*i] == 0) ? 2'b00 : 2'b01;
        end
    endtask

    // Load sw_table into DUT configuration bank (0 or 1)
    task program_bank;
        input bank_id;
        integer s, w;
        begin
            cfg_bank = bank_id;
            cfg_we   = 1'b1;
            for (s = 0; s < STAGES; s = s + 1) begin
                for (w = 0; w < N_SW; w = w + 1) begin
                    cfg_stage = s[3:0];
                    cfg_sw    = w[LOG_N-2:0];
                    cfg_mode  = sw_table[s][w];
                    tick;
                end
            end
            cfg_we = 1'b0;
        end
    endtask

    // Inject one packet into ingress port p
    task inject_pkt;
        input [LOG_N-1:0]  p;
        input [DATA_W-1:0] d;
        input [TAG_W-1:0]  t;
        begin
            ing_port = p;
            ing_data = d;
            ing_tag  = t;
            ing_we   = 1'b1;
            #1;
            if (ing_full) begin
                $display("FAIL: ingress port %0d unexpectedly full during inject", p);
                errors = errors + 1;
            end
            tick;
            ing_we = 1'b0;
        end
    endtask

    // Build deterministic unique payload & tag for (wave_id, src_port)
    function [DATA_W-1:0] mk_data;
        input [15:0] wave_id;
        input [7:0]  src_p;
        begin
            mk_data = {wave_id, 8'hA5, src_p, (wave_id ^ 16'h5C3A), 8'h3C, (src_p ^ 8'hFF)};
        end
    endfunction

    function [TAG_W-1:0] mk_tag;
        input [7:0] wave_id;
        input [7:0] src_p;
        begin
            mk_tag = (wave_id * 8'd17) ^ src_p ^ 8'h5A;
        end
    endfunction

    // Read all 64 egress ports using back-to-back pipelined eg_re (2-cycle latency)
    // and check against exp_data[0..63] / exp_tag[0..63]
    task verify_egress_wave;
        input [127:0] label;
        integer cyc;
        reg [LOG_N-1:0] check_p;
        begin
            for (cyc = 0; cyc < N_PORTS + 2; cyc = cyc + 1) begin
                if (cyc < N_PORTS) begin
                    eg_re   = 1'b1;
                    eg_port = cyc[LOG_N-1:0];
                    #1;
                    if (eg_empty) begin
                        $display("FAIL [%0s]: egress port %0d unexpectedly empty", label, cyc);
                        errors = errors + 1;
                    end
                end else begin
                    eg_re   = 1'b0;
                    eg_port = 0;
                end

                if (cyc >= 2) begin
                    check_p = cyc - 2;
                    if (!eg_valid) begin
                        $display("FAIL [%0s]: eg_valid=0 on port %0d", label, check_p);
                        errors = errors + 1;
                    end else if (eg_data !== exp_data[check_p] || eg_tag !== exp_tag[check_p]) begin
                        $display("FAIL [%0s]: port %0d got data=%h tag=%h, exp data=%h tag=%h",
                                 label, check_p, eg_data, eg_tag,
                                 exp_data[check_p], exp_tag[check_p]);
                        errors = errors + 1;
                    end
                end
                tick;
            end
            eg_re = 1'b0;
        end
    endtask

    // Run a single full-64-port permutation test on the currently active bank
    task run_perm_test;
        input [127:0] label;
        input [15:0]  wave_id;
        input         bank_id;
        integer p, dst;
        begin
            compute_benes_routing;
            program_bank(bank_id);

            // Inject 64 packets (1 per ingress port)
            for (p = 0; p < N_PORTS; p = p + 1) begin
                dst = perm_a[p];
                exp_data[dst] = mk_data(wave_id, p[7:0]);
                exp_tag[dst]  = mk_tag(wave_id[7:0], p[7:0]);
                inject_pkt(p[LOG_N-1:0], exp_data[dst], exp_tag[dst]);
            end

            // Launch 1 wave and let it traverse all 11 stages + egress write
            fabric_en = 1'b1;
            tick;
            fabric_en = 1'b0;
            repeat (STAGES + 6) tick;

            expected_delivered = expected_delivered + N_PORTS;
            if (pkt_delivered !== expected_delivered) begin
                $display("FAIL [%0s]: pkt_delivered=%0d, expected=%0d",
                         label, pkt_delivered, expected_delivered);
                errors = errors + 1;
            end
            if (parity_err_cnt !== 16'd0 || parity_err_stage !== {STAGES{1'b0}}) begin
                $display("FAIL [%0s]: unexpected parity error cnt=%0d stage=%b",
                         label, parity_err_cnt, parity_err_stage);
                errors = errors + 1;
            end

            verify_egress_wave(label);

            // Confirm credits returned to full FIFO_DEPTH on all ports
            for (p = 0; p < N_PORTS; p = p + 1) begin
                eg_port = p[LOG_N-1:0];
                #1;
                if (eg_credits !== FIFO_DEPTH[LOG_N-1:0] || !eg_empty) begin
                    $display("FAIL [%0s]: port %0d post-drain cred=%0d empty=%b",
                             label, p, eg_credits, eg_empty);
                    errors = errors + 1;
                end
            end
        end
    endtask

    // Bit-reverse 6-bit index
    function integer bitrev6;
        input integer x;
        integer b, r;
        begin
            r = 0;
            for (b = 0; b < LOG_N; b = b + 1)
                r = (r << 1) | ((x >> b) & 1);
            bitrev6 = r;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer p, s, w, cyc, dst_p, target_p, wait_cnt;
    reg [DATA_W-1:0] bcast_data;
    reg [TAG_W-1:0]  bcast_tag;

    // Simulation watchdog (prevents infinite hangs)
    initial begin
        #500000;
        $display("FAIL: simulation watchdog timeout at time %0t", $time);
        $finish;
    end

    initial begin
        errors = 0;
        do_reset;

        // =====================================================================
        // TEST 1: 6 Distinct 64-Port Bijections (all verified via Looping Alg)
        // =====================================================================
        // 1a. Identity
        for (p = 0; p < N_PORTS; p = p + 1) perm_a[p] = p;
        run_perm_test("IDENTITY", 16'h0001, 1'b0);

        // 1b. Bit-reversal
        for (p = 0; p < N_PORTS; p = p + 1) perm_a[p] = bitrev6(p);
        run_perm_test("BITREV", 16'h0002, 1'b0);

        // 1c. Cyclic shift by +17
        for (p = 0; p < N_PORTS; p = p + 1) perm_a[p] = (p + 17) % N_PORTS;
        run_perm_test("SHIFT17", 16'h0003, 1'b0);

        // 1d, 1e, 1f. 3 Pseudo-random 64-port bijections
        make_random_perm(32'h1357_9BDF);
        run_perm_test("RAND_1", 16'h0004, 1'b0);

        make_random_perm(32'h2468_ACE1);
        run_perm_test("RAND_2", 16'h0005, 1'b0);

        make_random_perm(32'hDEAD_BEEF);
        run_perm_test("RAND_3", 16'h0006, 1'b0);

        // =====================================================================
        // TEST 2: Zero-Bubble Hitless Double-Buffered Epoch Swap
        //   Bank 0 = Random Perm A (currently active)
        //   Bank 1 = Random Perm B (programmed in background while Bank 0 active)
        //   Stream 4 back-to-back waves:
        //     Wave 0 -> Bank 0
        //     Wave 1 -> Bank 0
        //     Wave 2 -> Bank 1 (epoch_swap pulsed on Cycle 2 -> zero bubble!)
        //     Wave 3 -> Bank 1
        // =====================================================================
        make_random_perm(32'hCAFE_1234);
        compute_benes_routing;
        program_bank(1'b0);
        for (p = 0; p < N_PORTS; p = p + 1) perm_b[p] = perm_a[p]; // save Perm A in perm_b

        make_random_perm(32'hFACE_5678);
        compute_benes_routing;
        program_bank(1'b1); // Bank 1 programmed while Bank 0 is active!
        // perm_a now holds Perm B, perm_b holds Perm A

        // Pre-load 4 waves into all 64 ingress BRAM FIFOs
        for (w = 0; w < 4; w = w + 1) begin
            for (p = 0; p < N_PORTS; p = p + 1) begin
                dst_p = (w < 2) ? perm_b[p] : perm_a[p];
                exp_w_data[w][dst_p] = mk_data(16'h0100 + w[15:0], p[7:0]);
                exp_w_tag[w][dst_p]  = mk_tag(8'h40 + w[7:0], p[7:0]);
                inject_pkt(p[LOG_N-1:0], exp_w_data[w][dst_p], exp_w_tag[w][dst_p]);
            end
        end

        // Launch 4 back-to-back waves with ZERO bubbles and mid-stream epoch_swap!
        fabric_en  = 1'b1;
        epoch_swap = 1'b0; tick; // Wave 0 on Bank 0
        epoch_swap = 1'b0; tick; // Wave 1 on Bank 0
        epoch_swap = 1'b1; tick; // Wave 2 on Bank 1 (hitless swap!)
        epoch_swap = 1'b0; tick; // Wave 3 on Bank 1
        fabric_en  = 1'b0;

        repeat (STAGES + 10) tick;
        expected_delivered = expected_delivered + 4 * N_PORTS;
        if (pkt_delivered !== expected_delivered) begin
            $display("FAIL [EPOCH_SWAP]: pkt_delivered=%0d, expected=%0d",
                     pkt_delivered, expected_delivered);
            errors = errors + 1;
        end

        // Verify all 4 waves (256 packets) in exact arrival order per egress port
        for (w = 0; w < 4; w = w + 1) begin
            for (p = 0; p < N_PORTS; p = p + 1) begin
                exp_data[p] = exp_w_data[w][p];
                exp_tag[p]  = exp_w_tag[w][p];
            end
            verify_egress_wave("EPOCH_SWAP");
        end

        // =====================================================================
        // TEST 3a: Multicast Upper Broadcast (2'b10): Port 0 -> All 64 Ports
        //   Active bank is currently Bank 1 -> program Bank 0 and swap!
        // =====================================================================
        for (s = 0; s < STAGES; s = s + 1)
            for (w = 0; w < N_SW; w = w + 1)
                sw_table[s][w] = (s < LOG_N) ? 2'b10 : 2'b00;
        program_bank(1'b0);

        bcast_data = 64'hB0AD_CA57_0000_0001;
        bcast_tag  = 8'hEE;
        inject_pkt(6'd0, bcast_data, bcast_tag);

        fabric_en  = 1'b1;
        epoch_swap = 1'b1; // swap Bank 1 -> Bank 0 on this launch
        tick;
        fabric_en  = 1'b0;
        epoch_swap = 1'b0;
        repeat (STAGES + 6) tick;

        expected_delivered = expected_delivered + N_PORTS;
        if (pkt_delivered !== expected_delivered) begin
            $display("FAIL [BCAST_UPPER]: pkt_delivered=%0d, expected=%0d",
                     pkt_delivered, expected_delivered);
            errors = errors + 1;
        end
        for (p = 0; p < N_PORTS; p = p + 1) begin
            exp_data[p] = bcast_data;
            exp_tag[p]  = bcast_tag;
        end
        verify_egress_wave("BCAST_UPPER");

        // =====================================================================
        // TEST 3b: Multicast Lower Broadcast (2'b11): Port 63 -> All 64 Ports
        // =====================================================================
        for (s = 0; s < STAGES; s = s + 1)
            for (w = 0; w < N_SW; w = w + 1)
                sw_table[s][w] = (s < LOG_N) ? 2'b11 : 2'b00;
        program_bank(1'b0);

        bcast_data = 64'h10EE_B0AD_6363_6363;
        bcast_tag  = 8'h77;
        inject_pkt(6'd63, bcast_data, bcast_tag);

        fabric_en = 1'b1;
        tick;
        fabric_en = 1'b0;
        repeat (STAGES + 6) tick;

        expected_delivered = expected_delivered + N_PORTS;
        if (pkt_delivered !== expected_delivered) begin
            $display("FAIL [BCAST_LOWER]: pkt_delivered=%0d, expected=%0d",
                     pkt_delivered, expected_delivered);
            errors = errors + 1;
        end
        for (p = 0; p < N_PORTS; p = p + 1) begin
            exp_data[p] = bcast_data;
            exp_tag[p]  = bcast_tag;
        end
        verify_egress_wave("BCAST_LOWER");

        // =====================================================================
        // TEST 4: Credit-Based Backpressure Stress (Fill Egress to 32/32 + Stall)
        //   Use cyclic shift +17 on Bank 0; send 36 packets on Port 5 -> Port 22
        //   without draining until after 32 fill egress port 22.
        // =====================================================================
        for (p = 0; p < N_PORTS; p = p + 1) perm_a[p] = (p + 17) % N_PORTS;
        compute_benes_routing;
        program_bank(1'b0);
        target_p = (5 + 17) % N_PORTS; // 22

        // Load 32 packets into ingress port 5
        for (cyc = 0; cyc < FIFO_DEPTH; cyc = cyc + 1)
            inject_pkt(6'd5, mk_data(16'h0400 + cyc[15:0], 8'd5), mk_tag(8'h90 + cyc[7:0], 8'd5));

        // Stream all 32 into fabric -> fills egress port 22 to 32/32
        fabric_en = 1'b1;
        repeat (FIFO_DEPTH + STAGES + 6) tick;

        // Verify egress port 22 has 0 credits (full) while non-target port 0 refunded to 32
        eg_port = target_p[LOG_N-1:0];
        #1;
        if (eg_credits !== 6'd0) begin
            $display("FAIL [BACKPRESSURE]: expected target port %0d credits=0, got %0d",
                     target_p, eg_credits);
            errors = errors + 1;
        end
        eg_port = 6'd0;
        #1;
        if (eg_credits !== FIFO_DEPTH[LOG_N-1:0]) begin
            $display("FAIL [BACKPRESSURE]: expected unused port 0 credits=%0d, got %0d",
                     FIFO_DEPTH, eg_credits);
            errors = errors + 1;
        end

        // Inject 4 more packets into Port 5 while fabric_en=1 and egress 22 is FULL;
        // credit controller MUST stall them in ingress (zero drops!)
        for (cyc = 0; cyc < 4; cyc = cyc + 1)
            inject_pkt(6'd5, mk_data(16'h0420 + cyc[15:0], 8'd5), mk_tag(8'hB0 + cyc[7:0], 8'd5));
        repeat (10) tick;

        expected_delivered = expected_delivered + FIFO_DEPTH;
        if (pkt_delivered !== expected_delivered) begin
            $display("FAIL [BACKPRESSURE]: stalled packets leaked/dropped! got=%0d exp=%0d",
                     pkt_delivered, expected_delivered);
            errors = errors + 1;
        end

        // Now drain all 36 packets from egress port 22 (as first 4 drain, stalled 4 launch!)
        for (cyc = 0; cyc < FIFO_DEPTH + 4; cyc = cyc + 1) begin
            // Wait if stalled packets are still traversing the 11-stage pipeline
            eg_port = target_p[LOG_N-1:0];
            #1;
            wait_cnt = 0;
            while (eg_empty && wait_cnt < 100) begin
                tick;
                #1;
                wait_cnt = wait_cnt + 1;
            end
            if (eg_empty) begin
                $display("FAIL [BACKPRESSURE]: timed out waiting for packet %0d on port %0d (cred=%0d, deliv=%0d)",
                         cyc, target_p, eg_credits, pkt_delivered);
                errors = errors + 1;
            end else begin
                eg_re = 1'b1;
                tick;
                eg_re = 1'b0;
                tick; // 2-cycle read latency
                if (!eg_valid) begin
                    $display("FAIL [BACKPRESSURE]: eg_valid=0 on packet %0d", cyc);
                    errors = errors + 1;
                end else if (eg_data !== mk_data(16'h0400 + cyc[15:0], 8'd5) ||
                             eg_tag  !== mk_tag(8'h90 + cyc[7:0], 8'd5)) begin
                    $display("FAIL [BACKPRESSURE]: pkt %0d mismatch data=%h tag=%h",
                             cyc, eg_data, eg_tag);
                    errors = errors + 1;
                end
            end
        end
        fabric_en = 1'b0;
        repeat (6) tick;
        expected_delivered = expected_delivered + 4;
        if (pkt_delivered !== expected_delivered) begin
            $display("FAIL [BACKPRESSURE]: final pkt_delivered=%0d exp=%0d",
                     pkt_delivered, expected_delivered);
            errors = errors + 1;
        end

        // =====================================================================
        // TEST 5: Parity Error Injection & Per-Stage Detection
        //   Inject 1 packet into Port 7 with inject_parity_err=1 on launch.
        //   Flit traverses all 11 stages -> parity_err_stage == 11'h7FF and
        //   parity_err_cnt == 11!
        // =====================================================================
        if (parity_err_cnt !== 16'd0 || parity_err_stage !== {STAGES{1'b0}}) begin
            $display("FAIL [PARITY_PRE]: non-zero parity errors before injection: cnt=%0d stage=%b",
                     parity_err_cnt, parity_err_stage);
            errors = errors + 1;
        end

        inject_pkt(6'd7, 64'h0123_4567_89AB_CDEF, 8'hC3);
        fabric_en         = 1'b1;
        inject_parity_err = 1'b1;
        tick;
        fabric_en         = 1'b0;
        inject_parity_err = 1'b0;

        repeat (STAGES + 12) tick;

        if (parity_err_stage !== {STAGES{1'b1}}) begin
            $display("FAIL [PARITY_INJ]: expected parity_err_stage=%b, got=%b",
                     {STAGES{1'b1}}, parity_err_stage);
            errors = errors + 1;
        end
        if (parity_err_cnt !== STAGES[15:0]) begin
            $display("FAIL [PARITY_INJ]: expected parity_err_cnt=%0d, got=%0d",
                     STAGES, parity_err_cnt);
            errors = errors + 1;
        end

        // Drain the corrupted packet and send a clean packet to ensure no false positives
        eg_port = ((7 + 17) % N_PORTS);
        eg_re   = 1'b1; tick;
        eg_re   = 1'b0; tick;

        inject_pkt(6'd9, 64'hFEDC_BA98_7654_3210, 8'h3C);
        fabric_en = 1'b1; tick;
        fabric_en = 1'b0;
        repeat (STAGES + 12) tick;

        if (parity_err_cnt !== STAGES[15:0]) begin
            $display("FAIL [PARITY_CLEAN]: false positive parity err! cnt=%0d exp=%0d",
                     parity_err_cnt, STAGES);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: benes_perm_fabric verified (6 bijections, hitless epoch swap, upper/lower broadcast, credit backpressure, 11-stage parity detection)");
        end else begin
            $display("FAIL: benes_perm_fabric had %0d errors", errors);
        end
        $finish;
    end
endmodule
