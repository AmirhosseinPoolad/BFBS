// Self-checking testbench for nvme_raid6_ctrl at default parameters
// (N_DATA=16, STRIPE_BYTES=64, CACHE_LINES=256).
// Uses completely independent bit-serial GF(2^8) (0x11D) and Castagnoli
// CRC-32C (0x82F63B78) golden reference models.
module tb_nvme_raid6_ctrl;
    localparam N_DATA        = 16;
    localparam N_DRIVES      = N_DATA + 2;
    localparam STRIPE_BYTES  = 64;
    localparam STRIPE_BITS   = STRIPE_BYTES * 8;
    localparam CACHE_LINES   = 256;
    localparam STRIPE_ADDR_W = 8;

    localparam [2:0]
        OP_WRITE_DRIVE   = 3'd0,
        OP_ENCODE_PQ     = 3'd1,
        OP_VERIFY_STRIPE = 3'd2,
        OP_RECOVER_1     = 3'd3,
        OP_RECOVER_2     = 3'd4,
        OP_READ_DRIVE    = 3'd5,
        OP_WRITE_BAD_CRC = 3'd6,
        OP_RMW_UPDATE    = 3'd7;

    reg                     clk;
    reg                     rst;
    reg                     cmd_valid;
    wire                    cmd_ready;
    reg  [2:0]              cmd_op;
    reg  [STRIPE_ADDR_W-1:0] cmd_stripe;
    reg  [4:0]              cmd_drive;
    reg  [4:0]              cmd_fail_x;
    reg  [4:0]              cmd_fail_y;
    reg  [63:0]             wdata;
    reg                     wvalid;
    reg                     wlast;

    wire [63:0]             rdata;
    wire                    rvalid;
    wire                    rlast;
    wire                    resp_valid;
    wire [N_DRIVES-1:0]     crc_err_mask;
    wire [4:0]              loc_drive_id;
    wire [7:0]              status;

    nvme_raid6_ctrl #(
        .N_DATA        (N_DATA),
        .STRIPE_BYTES  (STRIPE_BYTES),
        .CACHE_LINES   (CACHE_LINES),
        .STRIPE_ADDR_W (STRIPE_ADDR_W)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .cmd_valid    (cmd_valid),
        .cmd_ready    (cmd_ready),
        .cmd_op       (cmd_op),
        .cmd_stripe   (cmd_stripe),
        .cmd_drive    (cmd_drive),
        .cmd_fail_x   (cmd_fail_x),
        .cmd_fail_y   (cmd_fail_y),
        .wdata        (wdata),
        .wvalid       (wvalid),
        .wlast        (wlast),
        .rdata        (rdata),
        .rvalid       (rvalid),
        .rlast        (rlast),
        .resp_valid   (resp_valid),
        .crc_err_mask (crc_err_mask),
        .loc_drive_id (loc_drive_id),
        .status       (status)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -----------------------------------------------------------------------
    // Independent Bit-Serial Golden Reference: GF(2^8) mod 0x11D & CRC-32C
    // -----------------------------------------------------------------------
    function [7:0] ref_gf_mul;
        input [7:0] a;
        input [7:0] b;
        integer k;
        reg [7:0] p;
        reg [7:0] aa;
        reg [7:0] bb;
        begin
            p  = 8'h00;
            aa = a;
            bb = b;
            for (k = 0; k < 8; k = k + 1) begin
                if (bb[0]) p = p ^ aa;
                aa = aa[7] ? ({aa[6:0], 1'b0} ^ 8'h1D) : {aa[6:0], 1'b0};
                bb = {1'b0, bb[7:1]};
            end
            ref_gf_mul = p;
        end
    endfunction

    function [7:0] ref_g_pow;
        input integer exp;
        integer k;
        reg [7:0] v;
        begin
            v = 8'h01;
            for (k = 0; k < exp; k = k + 1)
                v = ref_gf_mul(v, 8'h02);
            ref_g_pow = v;
        end
    endfunction

    function [31:0] ref_crc32c_byte;
        input [31:0] c;
        input [7:0]  b;
        integer k;
        reg [31:0] r;
        begin
            r = c ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1)
                r = r[0] ? ((r >> 1) ^ 32'h82F63B78) : (r >> 1);
            ref_crc32c_byte = r;
        end
    endfunction

    // Deterministic PRNG for reproducible test vectors
    reg [63:0] prng_state;
    function [63:0] next_rand64;
        input [63:0] s;
        reg [63:0] x;
        begin
            x = s;
            x = x ^ (x << 13);
            x = x ^ (x >> 7);
            x = x ^ (x << 17);
            next_rand64 = x;
        end
    endfunction

    task gen_rand_block;
        output [STRIPE_BITS-1:0] blk;
        integer w;
        begin
            for (w = 0; w < 8; w = w + 1) begin
                prng_state = next_rand64(prng_state);
                blk[w*64 +: 64] = prng_state;
            end
        end
    endtask

    // Golden storage for 3 test stripes (indices 0, 1, 2 -> stripe IDs 0, 17, 255)
    reg [STRIPE_BITS-1:0] gold_data [0:2][0:N_DRIVES-1];
    reg [STRIPE_BITS-1:0] rd_buf;
    reg [7:0]             last_status;
    reg [N_DRIVES-1:0]    last_crc_mask;
    reg [4:0]             last_loc_drive_id;
    integer               err_cnt;

    task compute_golden_pq;
        input integer sidx;
        integer d, b;
        reg [7:0] acc_p;
        reg [7:0] acc_q;
        reg [7:0] gp;
        begin
            for (b = 0; b < STRIPE_BYTES; b = b + 1) begin
                acc_p = 8'h00;
                acc_q = 8'h00;
                for (d = 0; d < N_DATA; d = d + 1) begin
                    gp = ref_g_pow(d);
                    acc_p = acc_p ^ gold_data[sidx][d][b*8 +: 8];
                    acc_q = acc_q ^ ref_gf_mul(gp, gold_data[sidx][d][b*8 +: 8]);
                end
                gold_data[sidx][16][b*8 +: 8] = acc_p;
                gold_data[sidx][17][b*8 +: 8] = acc_q;
            end
        end
    endtask

    // -----------------------------------------------------------------------
    // Bus Driver Tasks
    // -----------------------------------------------------------------------
    task wait_resp;
        integer guard;
        begin
            guard = 0;
            while (!resp_valid && guard < 200) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (!resp_valid) begin
                $display("FAIL: timeout waiting for resp_valid");
                $finish;
            end
            last_status       = status;
            last_crc_mask     = crc_err_mask;
            last_loc_drive_id = loc_drive_id;
            @(posedge clk);
        end
    endtask

    task send_write_op;
        input [2:0]               op;
        input [STRIPE_ADDR_W-1:0] stripe;
        input [4:0]               drive;
        input [STRIPE_BITS-1:0]   blk;
        integer beat;
        begin
            while (!cmd_ready) @(posedge clk);
            cmd_valid  <= 1'b1;
            cmd_op     <= op;
            cmd_stripe <= stripe;
            cmd_drive  <= drive;
            cmd_fail_x <= 5'd0;
            cmd_fail_y <= 5'd0;
            @(posedge clk);
            cmd_valid  <= 1'b0;

            for (beat = 0; beat < 8; beat = beat + 1) begin
                wvalid <= 1'b1;
                wdata  <= blk[beat*64 +: 64];
                wlast  <= (beat == 7);
                @(posedge clk);
            end
            wvalid <= 1'b0;
            wlast  <= 1'b0;
            wdata  <= 64'd0;

            wait_resp;
        end
    endtask

    task send_simple_op;
        input [2:0]               op;
        input [STRIPE_ADDR_W-1:0] stripe;
        input [4:0]               drive;
        input [4:0]               fx;
        input [4:0]               fy;
        begin
            while (!cmd_ready) @(posedge clk);
            cmd_valid  <= 1'b1;
            cmd_op     <= op;
            cmd_stripe <= stripe;
            cmd_drive  <= drive;
            cmd_fail_x <= fx;
            cmd_fail_y <= fy;
            @(posedge clk);
            cmd_valid  <= 1'b0;

            wait_resp;
        end
    endtask

    task send_read_op;
        input [STRIPE_ADDR_W-1:0] stripe;
        input [4:0]               drive;
        integer beat;
        integer guard;
        begin
            while (!cmd_ready) @(posedge clk);
            cmd_valid  <= 1'b1;
            cmd_op     <= OP_READ_DRIVE;
            cmd_stripe <= stripe;
            cmd_drive  <= drive;
            cmd_fail_x <= 5'd0;
            cmd_fail_y <= 5'd0;
            @(posedge clk);
            cmd_valid  <= 1'b0;

            beat   = 0;
            guard  = 0;
            rd_buf = {STRIPE_BITS{1'b0}};
            while (beat < 8 && guard < 100) begin
                @(posedge clk);
                guard = guard + 1;
                if (rvalid) begin
                    rd_buf[beat*64 +: 64] = rdata;
                    if ((beat == 7) != rlast) begin
                        $display("FAIL: rlast mismatch on beat %0d (rlast=%0b)", beat, rlast);
                        err_cnt = err_cnt + 1;
                    end
                    beat = beat + 1;
                end
            end
            if (beat != 8) begin
                $display("FAIL: read timeout on stripe=%0d drive=%0d", stripe, drive);
                $finish;
            end
            wait_resp;
        end
    endtask

    // Helper: corrupt two drives, verify error detection, run OP_RECOVER_2, and check exact recovery
    task test_recover_2_pair;
        input integer             sidx;
        input [STRIPE_ADDR_W-1:0] stripe;
        input [4:0]               fx;
        input [4:0]               fy;
        reg [STRIPE_BITS-1:0]     bad_x;
        reg [STRIPE_BITS-1:0]     bad_y;
        reg [N_DRIVES-1:0]        exp_mask;
        begin
            gen_rand_block(bad_x);
            gen_rand_block(bad_y);
            // Guarantee corrupted payload differs from original
            bad_x = bad_x ^ gold_data[sidx][fx] ^ 512'hA5A5_5A5A;
            bad_y = bad_y ^ gold_data[sidx][fy] ^ 512'h3C3C_C3C3;

            send_write_op(OP_WRITE_BAD_CRC, stripe, fx, bad_x);
            send_write_op(OP_WRITE_BAD_CRC, stripe, fy, bad_y);

            exp_mask = (18'd1 << fx) | (18'd1 << fy);
            send_simple_op(OP_VERIFY_STRIPE, stripe, 5'd0, 5'd0, 5'd0);
            if (last_crc_mask !== exp_mask || last_status[2] !== 1'b1 || last_status[7] !== 1'b0) begin
                $display("FAIL: pre-recover2 verify mismatch (%0d,%0d): mask=%05x exp=%05x status=%02x",
                         fx, fy, last_crc_mask, exp_mask, last_status);
                err_cnt = err_cnt + 1;
            end

            send_simple_op(OP_RECOVER_2, stripe, 5'd0, fx, fy);
            if (last_status[7] !== 1'b1 || last_status[6] !== 1'b0) begin
                $display("FAIL: OP_RECOVER_2 (%0d,%0d) status=%02x", fx, fy, last_status);
                err_cnt = err_cnt + 1;
            end

            // Read back fx and verify 100% bit-exact recovery
            send_read_op(stripe, fx);
            if (rd_buf !== gold_data[sidx][fx] || last_crc_mask !== 18'd0 || last_status[7] !== 1'b1) begin
                $display("FAIL: recover2 drive %0d mismatch for pair (%0d,%0d) status=%02x mask=%05x",
                         fx, fx, fy, last_status, last_crc_mask);
                err_cnt = err_cnt + 1;
            end

            // Read back fy and verify 100% bit-exact recovery
            send_read_op(stripe, fy);
            if (rd_buf !== gold_data[sidx][fy] || last_crc_mask !== 18'd0 || last_status[7] !== 1'b1) begin
                $display("FAIL: recover2 drive %0d mismatch for pair (%0d,%0d) status=%02x mask=%05x",
                         fy, fx, fy, last_status, last_crc_mask);
                err_cnt = err_cnt + 1;
            end

            // Full stripe verification must now pass cleanly
            send_simple_op(OP_VERIFY_STRIPE, stripe, 5'd0, 5'd0, 5'd0);
            if (last_crc_mask !== 18'd0 || last_status[2] !== 1'b0 || last_status[7] !== 1'b1) begin
                $display("FAIL: post-recover2 verify failed (%0d,%0d): mask=%05x status=%02x",
                         fx, fy, last_crc_mask, last_status);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // -----------------------------------------------------------------------
    // Main Verification Sequence
    // -----------------------------------------------------------------------
    integer s, d;
    reg [STRIPE_ADDR_W-1:0] stripe_ids [0:2];
    reg [STRIPE_BITS-1:0]   corrupt_blk;
    reg [STRIPE_BITS-1:0]   corrupt_blk2;
    reg [STRIPE_BITS-1:0]   corrupt_blk3;
    reg [STRIPE_BITS-1:0]   rmw_blk;
    reg [31:0]              crc_check;

    initial begin
        err_cnt    = 0;
        prng_state = 64'hCAFE_BABE_1234_5678;

        // Sanity-check independent reference CRC-32C on standard vector "123456789"
        crc_check = 32'hFFFFFFFF;
        crc_check = ref_crc32c_byte(crc_check, 8'h31);
        crc_check = ref_crc32c_byte(crc_check, 8'h32);
        crc_check = ref_crc32c_byte(crc_check, 8'h33);
        crc_check = ref_crc32c_byte(crc_check, 8'h34);
        crc_check = ref_crc32c_byte(crc_check, 8'h35);
        crc_check = ref_crc32c_byte(crc_check, 8'h36);
        crc_check = ref_crc32c_byte(crc_check, 8'h37);
        crc_check = ref_crc32c_byte(crc_check, 8'h38);
        crc_check = ref_crc32c_byte(crc_check, 8'h39);
        if ((~crc_check) !== 32'hE3069283) begin
            $display("FAIL: reference CRC-32C check failed: got %08x", ~crc_check);
            $finish;
        end
        if (ref_g_pow(255) !== 8'h01) begin
            $display("FAIL: reference GF(2^8) generator check failed");
            $finish;
        end

        stripe_ids[0] = 8'd0;
        stripe_ids[1] = 8'd17;
        stripe_ids[2] = 8'd255;

        // Reset
        rst        = 1'b1;
        cmd_valid  = 1'b0;
        cmd_op     = 3'd0;
        cmd_stripe = 8'd0;
        cmd_drive  = 5'd0;
        cmd_fail_x = 5'd0;
        cmd_fail_y = 5'd0;
        wdata      = 64'd0;
        wvalid     = 1'b0;
        wlast      = 1'b0;

        repeat (5) @(posedge clk);
        rst = 1'b0;
        repeat (2) @(posedge clk);

        // -------------------------------------------------------------------
        // Test 1: Multi-stripe write (16 drives), OP_ENCODE_PQ, readback P/Q, OP_VERIFY_STRIPE
        // -------------------------------------------------------------------
        for (s = 0; s < 3; s = s + 1) begin
            for (d = 0; d < N_DATA; d = d + 1) begin
                gen_rand_block(gold_data[s][d]);
                send_write_op(OP_WRITE_DRIVE, stripe_ids[s], d[4:0], gold_data[s][d]);
                if (last_status[7] !== 1'b1 || last_status[4] !== 1'b1) begin
                    $display("FAIL: write drive failed s=%0d d=%0d status=%02x", s, d, last_status);
                    err_cnt = err_cnt + 1;
                end
            end
            compute_golden_pq(s);

            send_simple_op(OP_ENCODE_PQ, stripe_ids[s], 5'd0, 5'd0, 5'd0);
            if (last_status !== 8'b1000_0000) begin
                $display("FAIL: OP_ENCODE_PQ failed s=%0d status=%02x", s, last_status);
                err_cnt = err_cnt + 1;
            end

            // Read back P and Q and check bit-exact match
            send_read_op(stripe_ids[s], 5'd16);
            if (rd_buf !== gold_data[s][16] || last_status[7] !== 1'b1 || last_crc_mask !== 18'd0) begin
                $display("FAIL: P parity mismatch on stripe %0d status=%02x mask=%05x",
                         stripe_ids[s], last_status, last_crc_mask);
                err_cnt = err_cnt + 1;
            end
            send_read_op(stripe_ids[s], 5'd17);
            if (rd_buf !== gold_data[s][17] || last_status[7] !== 1'b1 || last_crc_mask !== 18'd0) begin
                $display("FAIL: Q parity mismatch on stripe %0d status=%02x mask=%05x",
                         stripe_ids[s], last_status, last_crc_mask);
                err_cnt = err_cnt + 1;
            end

            // Verify entire 18-drive stripe
            send_simple_op(OP_VERIFY_STRIPE, stripe_ids[s], 5'd0, 5'd0, 5'd0);
            if (last_crc_mask !== 18'd0 || last_status !== 8'b1000_0000) begin
                $display("FAIL: OP_VERIFY_STRIPE failed on clean stripe %0d mask=%05x status=%02x",
                         stripe_ids[s], last_crc_mask, last_status);
                err_cnt = err_cnt + 1;
            end
        end

        // -------------------------------------------------------------------
        // Test 2: Single-drive corruption & OP_RECOVER_1 (data drive 9, P=16, Q=17)
        // -------------------------------------------------------------------
        // 2a: Data drive 9 on stripe 17
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[1][9] ^ 512'hDEAD_BEEF;
        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[1], 5'd9, corrupt_blk);

        send_read_op(stripe_ids[1], 5'd9);
        if (last_crc_mask !== (18'd1 << 9) || last_status[3] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: OP_READ_DRIVE did not detect bad CRC on drive 9: mask=%05x status=%02x",
                     last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end

        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[1], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== (18'd1 << 9) || last_status[0] !== 1'b1 || last_status[1] !== 1'b1 ||
            last_status[2] !== 1'b1 || last_status[3] !== 1'b1 || last_status[5] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: OP_VERIFY_STRIPE single data corrupt mismatch: mask=%05x status=%02x",
                     last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end

        send_simple_op(OP_RECOVER_1, stripe_ids[1], 5'd0, 5'd9, 5'd0);
        send_read_op(stripe_ids[1], 5'd9);
        if (rd_buf !== gold_data[1][9] || last_crc_mask !== 18'd0 || last_status[7] !== 1'b1) begin
            $display("FAIL: OP_RECOVER_1 drive 9 failed");
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[1], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status !== 8'b1000_0000) begin
            $display("FAIL: post OP_RECOVER_1 drive 9 verify failed: mask=%05x status=%02x",
                     last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end

        // 2b: P drive (16) on stripe 17
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[1][16] ^ 512'h1234_5678;
        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[1], 5'd16, corrupt_blk);
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[1], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== (18'd1 << 16) || last_status[0] !== 1'b1 || last_status[1] !== 1'b0 || last_status[2] !== 1'b1) begin
            $display("FAIL: P corruption verify mismatch: mask=%05x status=%02x", last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_RECOVER_1, stripe_ids[1], 5'd0, 5'd16, 5'd0);
        send_read_op(stripe_ids[1], 5'd16);
        if (rd_buf !== gold_data[1][16] || last_crc_mask !== 18'd0) begin
            $display("FAIL: OP_RECOVER_1 P drive failed");
            err_cnt = err_cnt + 1;
        end

        // 2c: Q drive (17) on stripe 17
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[1][17] ^ 512'h8765_4321;
        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[1], 5'd17, corrupt_blk);
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[1], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== (18'd1 << 17) || last_status[0] !== 1'b0 || last_status[1] !== 1'b1 || last_status[2] !== 1'b1) begin
            $display("FAIL: Q corruption verify mismatch: mask=%05x status=%02x", last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_RECOVER_1, stripe_ids[1], 5'd0, 5'd17, 5'd0);
        send_read_op(stripe_ids[1], 5'd17);
        if (rd_buf !== gold_data[1][17] || last_crc_mask !== 18'd0) begin
            $display("FAIL: OP_RECOVER_1 Q drive failed");
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 3: Silent corruption (valid CRC on drive 6 & drive 13, stale parity)
        //         -> pq_loc_valid == 1 and loc_drive_id identifies exact corrupted drive!
        // -------------------------------------------------------------------
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[0][6] ^ 512'hFACE_FEED;
        send_write_op(OP_WRITE_DRIVE, stripe_ids[0], 5'd6, corrupt_blk);
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[0], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status[0] !== 1'b1 || last_status[1] !== 1'b1 ||
            last_status[2] !== 1'b1 || last_status[3] !== 1'b0 || last_status[5] !== 1'b1 ||
            last_status[7] !== 1'b0 || last_loc_drive_id !== 5'd6) begin
            $display("FAIL: silent corruption locator mismatch (drv 6): mask=%05x status=%02x loc=%0d",
                     last_crc_mask, last_status, last_loc_drive_id);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_RECOVER_1, stripe_ids[0], 5'd0, last_loc_drive_id, 5'd0);
        send_read_op(stripe_ids[0], 5'd6);
        if (rd_buf !== gold_data[0][6] || last_crc_mask !== 18'd0) begin
            $display("FAIL: recovery after silent corruption (drv 6) failed");
            err_cnt = err_cnt + 1;
        end
        // Clean verify must report loc_drive_id == 5'h1F (no drive located)
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[0], 5'd0, 5'd0, 5'd0);
        if (last_status[7] !== 1'b1 || last_status[5] !== 1'b0 || last_loc_drive_id !== 5'h1F) begin
            $display("FAIL: clean verify after silent recovery mismatch: status=%02x loc=%0d",
                     last_status, last_loc_drive_id);
            err_cnt = err_cnt + 1;
        end
        // Second silent-corruption localization check on drive 13
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[1][13] ^ 512'hDEAD_BEEF_1337;
        send_write_op(OP_WRITE_DRIVE, stripe_ids[1], 5'd13, corrupt_blk);
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[1], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status[5] !== 1'b1 || last_loc_drive_id !== 5'd13) begin
            $display("FAIL: silent corruption locator mismatch (drv 13): mask=%05x status=%02x loc=%0d",
                     last_crc_mask, last_status, last_loc_drive_id);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_RECOVER_1, stripe_ids[1], 5'd0, last_loc_drive_id, 5'd0);
        send_read_op(stripe_ids[1], 5'd13);
        if (rd_buf !== gold_data[1][13] || last_crc_mask !== 18'd0) begin
            $display("FAIL: recovery after silent corruption (drv 13) failed");
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 4: 2-Drive Simultaneous Degraded Reconstruction (ALL 4 Cases)
        // -------------------------------------------------------------------
        // Case 1: Both data drives
        test_recover_2_pair(0, stripe_ids[0], 5'd0,  5'd1);
        test_recover_2_pair(0, stripe_ids[0], 5'd3,  5'd11);
        test_recover_2_pair(1, stripe_ids[1], 5'd7,  5'd15);
        test_recover_2_pair(1, stripe_ids[1], 5'd0,  5'd15);
        test_recover_2_pair(2, stripe_ids[2], 5'd14, 5'd2);  // unsorted input order

        // Case 2: Data drive + P (16)
        test_recover_2_pair(0, stripe_ids[0], 5'd5,  5'd16);
        test_recover_2_pair(1, stripe_ids[1], 5'd16, 5'd0);  // unsorted input order

        // Case 3: Data drive + Q (17)
        test_recover_2_pair(1, stripe_ids[1], 5'd12, 5'd17);
        test_recover_2_pair(2, stripe_ids[2], 5'd17, 5'd15); // unsorted input order

        // Case 4: P (16) + Q (17)
        test_recover_2_pair(2, stripe_ids[2], 5'd16, 5'd17);
        test_recover_2_pair(0, stripe_ids[0], 5'd17, 5'd16); // unsorted input order

        // -------------------------------------------------------------------
        // Test 5: Partial-Stripe Read-Modify-Write (OP_RMW_UPDATE)
        // -------------------------------------------------------------------
        gen_rand_block(rmw_blk);
        send_write_op(OP_RMW_UPDATE, stripe_ids[2], 5'd4, rmw_blk);
        if (last_status !== 8'b1000_0000) begin
            $display("FAIL: OP_RMW_UPDATE drive 4 failed status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end
        gold_data[2][4] = rmw_blk;
        compute_golden_pq(2);

        gen_rand_block(rmw_blk);
        send_write_op(OP_RMW_UPDATE, stripe_ids[2], 5'd13, rmw_blk);
        if (last_status !== 8'b1000_0000) begin
            $display("FAIL: OP_RMW_UPDATE drive 13 failed status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end
        gold_data[2][13] = rmw_blk;
        compute_golden_pq(2);

        send_read_op(stripe_ids[2], 5'd4);
        if (rd_buf !== gold_data[2][4] || last_crc_mask !== 18'd0) begin
            $display("FAIL: RMW readback drive 4 mismatch");
            err_cnt = err_cnt + 1;
        end
        send_read_op(stripe_ids[2], 5'd13);
        if (rd_buf !== gold_data[2][13] || last_crc_mask !== 18'd0) begin
            $display("FAIL: RMW readback drive 13 mismatch");
            err_cnt = err_cnt + 1;
        end
        send_read_op(stripe_ids[2], 5'd16);
        if (rd_buf !== gold_data[2][16] || last_crc_mask !== 18'd0) begin
            $display("FAIL: RMW readback P mismatch");
            err_cnt = err_cnt + 1;
        end
        send_read_op(stripe_ids[2], 5'd17);
        if (rd_buf !== gold_data[2][17] || last_crc_mask !== 18'd0) begin
            $display("FAIL: RMW readback Q mismatch");
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[2], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status !== 8'b1000_0000) begin
            $display("FAIL: post-RMW OP_VERIFY_STRIPE failed: mask=%05x status=%02x",
                     last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 6: Invalid Argument Guard Checks
        // -------------------------------------------------------------------
        send_simple_op(OP_RECOVER_2, stripe_ids[0], 5'd0, 5'd5, 5'd5);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: duplicate fail_x==fail_y not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        send_simple_op(OP_READ_DRIVE, stripe_ids[0], 5'd18, 5'd0, 5'd0);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: out-of-range drive 18 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        send_simple_op(OP_RMW_UPDATE, 8'd42, 5'd3, 5'd0, 5'd0);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: RMW on unencoded stripe 42 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 7: Plain write to drive A + RMW to drive B must keep stripe dirty
        // -------------------------------------------------------------------
        gen_rand_block(corrupt_blk);
        corrupt_blk = corrupt_blk ^ gold_data[2][2] ^ 512'h55AA_AA55;
        send_write_op(OP_WRITE_DRIVE, stripe_ids[2], 5'd2, corrupt_blk);
        if (last_status[7] !== 1'b1 || last_status[4] !== 1'b1) begin
            $display("FAIL: Test 7 plain write drive 2 failed: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        gen_rand_block(rmw_blk);
        send_write_op(OP_RMW_UPDATE, stripe_ids[2], 5'd7, rmw_blk);
        if (last_status[7] !== 1'b1 || last_status[6] !== 1'b0 || last_status[4] !== 1'b1) begin
            $display("FAIL: Test 7 RMW after plain write cleared dirty flag: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        // Verify must report BOTH parity error AND stripe_dirty == 1
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[2], 5'd0, 5'd0, 5'd0);
        if (last_status[4] !== 1'b1 || last_status[2] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: Test 7 verify after plain-write+RMW wrong dirty/pq: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        // Full parity re-encode restores consistency and clears stripe_dirty
        gold_data[2][2] = corrupt_blk;
        gold_data[2][7] = rmw_blk;
        compute_golden_pq(2);
        send_simple_op(OP_ENCODE_PQ, stripe_ids[2], 5'd0, 5'd0, 5'd0);
        if (last_status !== 8'b1000_0000) begin
            $display("FAIL: Test 7 OP_ENCODE_PQ failed: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[2], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status !== 8'b1000_0000) begin
            $display("FAIL: Test 7 post-encode verify failed: mask=%05x status=%02x",
                     last_crc_mask, last_status);
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 8: OP_RECOVER_2 / OP_RECOVER_1 / OP_RMW_UPDATE must abort when a
        //         surviving input drive has a bad CRC guard (no fake CRC overwrite)
        // -------------------------------------------------------------------
        gen_rand_block(corrupt_blk);
        gen_rand_block(corrupt_blk2);
        gen_rand_block(corrupt_blk3);
        corrupt_blk  = corrupt_blk  ^ gold_data[0][1] ^ 512'h1111_2222;
        corrupt_blk2 = corrupt_blk2 ^ gold_data[0][2] ^ 512'h3333_4444;
        corrupt_blk3 = corrupt_blk3 ^ gold_data[0][5] ^ 512'h5555_6666;

        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[0], 5'd1, corrupt_blk);
        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[0], 5'd2, corrupt_blk2);
        send_write_op(OP_WRITE_BAD_CRC, stripe_ids[0], 5'd5, corrupt_blk3);

        // OP_RECOVER_2 on (1, 2) must fail because surviving drive 5 has bad CRC
        send_simple_op(OP_RECOVER_2, stripe_ids[0], 5'd0, 5'd1, 5'd2);
        if (last_status[7] !== 1'b0 || last_status[6] !== 1'b1 || last_status[3] !== 1'b1 ||
            last_crc_mask !== (18'd1 << 5)) begin
            $display("FAIL: Test 8 RECOVER_2 with bad surviving CRC did not abort: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end

        // Drives 1 and 2 must NOT have been overwritten with newly minted valid CRCs
        send_read_op(stripe_ids[0], 5'd1);
        if (rd_buf !== corrupt_blk || last_status[3] !== 1'b1 || last_crc_mask !== (18'd1 << 1)) begin
            $display("FAIL: Test 8 drive 1 was overwritten on aborted RECOVER_2: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end
        send_read_op(stripe_ids[0], 5'd2);
        if (rd_buf !== corrupt_blk2 || last_status[3] !== 1'b1 || last_crc_mask !== (18'd1 << 2)) begin
            $display("FAIL: Test 8 drive 2 was overwritten on aborted RECOVER_2: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end

        // OP_RECOVER_1 on drive 1 must also fail because surviving drives 2 and 5 have bad CRCs
        send_simple_op(OP_RECOVER_1, stripe_ids[0], 5'd0, 5'd1, 5'd0);
        if (last_status[7] !== 1'b0 || last_status[6] !== 1'b1 || last_status[3] !== 1'b1 ||
            last_crc_mask !== ((18'd1 << 2) | (18'd1 << 5))) begin
            $display("FAIL: Test 8 RECOVER_1 with bad surviving CRCs did not abort: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end
        send_read_op(stripe_ids[0], 5'd1);
        if (rd_buf !== corrupt_blk || last_status[3] !== 1'b1 || last_crc_mask !== (18'd1 << 1)) begin
            $display("FAIL: Test 8 drive 1 was overwritten on aborted RECOVER_1: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end

        // OP_RMW_UPDATE on drive 1 (currently bad CRC) must also abort without writing
        gen_rand_block(rmw_blk);
        send_write_op(OP_RMW_UPDATE, stripe_ids[0], 5'd1, rmw_blk);
        if (last_status[7] !== 1'b0 || last_status[6] !== 1'b1 || last_status[3] !== 1'b1 ||
            last_crc_mask !== (18'd1 << 1)) begin
            $display("FAIL: Test 8 RMW on bad-CRC drive did not abort: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end

        // Once surviving drive 5 is restored, OP_RECOVER_2 on (1, 2) must succeed cleanly
        send_write_op(OP_WRITE_DRIVE, stripe_ids[0], 5'd5, gold_data[0][5]);
        send_simple_op(OP_RECOVER_2, stripe_ids[0], 5'd0, 5'd1, 5'd2);
        if (last_status !== 8'b1000_0000 || last_crc_mask !== 18'd0) begin
            $display("FAIL: Test 8 RECOVER_2 after fixing drive 5 failed: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_VERIFY_STRIPE, stripe_ids[0], 5'd0, 5'd0, 5'd0);
        if (last_crc_mask !== 18'd0 || last_status !== 8'b1000_0000) begin
            $display("FAIL: Test 8 post-recovery verify failed: status=%02x mask=%05x",
                     last_status, last_crc_mask);
            err_cnt = err_cnt + 1;
        end

        // -------------------------------------------------------------------
        // Test 9: OP_RECOVER_1 and OP_RECOVER_2 on unwritten/unencoded stripes
        // -------------------------------------------------------------------
        send_simple_op(OP_RECOVER_1, 8'd99, 5'd0, 5'd3, 5'd0);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: Test 9 RECOVER_1 on unwritten stripe 99 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        send_simple_op(OP_RECOVER_2, 8'd99, 5'd0, 5'd3, 5'd7);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: Test 9 RECOVER_2 on unwritten stripe 99 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        // Partially written (never OP_ENCODE_PQ'd) stripe 100 must also be rejected
        gen_rand_block(corrupt_blk);
        send_write_op(OP_WRITE_DRIVE, 8'd100, 5'd0, corrupt_blk);
        send_simple_op(OP_RECOVER_1, 8'd100, 5'd0, 5'd3, 5'd0);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: Test 9 RECOVER_1 on unencoded stripe 100 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end
        send_simple_op(OP_RECOVER_2, 8'd100, 5'd0, 5'd3, 5'd7);
        if (last_status[6] !== 1'b1 || last_status[7] !== 1'b0) begin
            $display("FAIL: Test 9 RECOVER_2 on unencoded stripe 100 not rejected: status=%02x", last_status);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", err_cnt);
        end
        $finish;
    end
endmodule
