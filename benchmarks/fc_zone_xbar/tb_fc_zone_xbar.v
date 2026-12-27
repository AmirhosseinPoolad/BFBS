`timescale 1ns/1ps

module tb_fc_zone_xbar;
    localparam integer N_PORTS   = 8;
    localparam integer PORT_W    = 3;
    localparam integer DW        = 48;
    localparam integer BUF_DEPTH = 16;
    localparam integer BUF_W     = 4;
    localparam integer ZONE_W    = 4;
    localparam integer VIOL_W    = 8;
    localparam [15:0]  SOF_MARKER = 16'hBC95;

    reg               clk;
    reg               rst;
    reg               ing_we;
    reg  [PORT_W-1:0] ing_port;
    reg  [BUF_W-1:0]  ing_addr;
    reg  [DW-1:0]     ing_data;
    reg               map_we;
    reg               izone_we;
    reg  [PORT_W-1:0] cfg_port;
    reg  [PORT_W-1:0] cfg_src;
    reg  [ZONE_W-1:0] cfg_zone;
    reg               cfg_zen;
    reg               frame_step;
    reg  [BUF_W-1:0]  step_rd_addr;
    reg  [BUF_W-1:0]  step_wr_addr;
    reg               par_clear;
    reg  [PORT_W-1:0] rd_port;
    reg  [BUF_W-1:0]  rd_addr;

    wire [DW-1:0]     rd_eg_data;
    wire [15:0]       rd_bip16;
    wire              rd_sof_det;
    wire              rd_zone_viol;
    wire [VIOL_W-1:0] rd_viol_cnt;
    wire              any_zone_viol;
    wire [15:0]       all_bip_or;

    fc_zone_xbar #(
        .N_PORTS   (N_PORTS),
        .PORT_W    (PORT_W),
        .DW        (DW),
        .BUF_DEPTH (BUF_DEPTH),
        .BUF_W     (BUF_W),
        .ZONE_W    (ZONE_W),
        .VIOL_W    (VIOL_W)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .ing_we        (ing_we),
        .ing_port      (ing_port),
        .ing_addr      (ing_addr),
        .ing_data      (ing_data),
        .map_we        (map_we),
        .izone_we      (izone_we),
        .cfg_port      (cfg_port),
        .cfg_src       (cfg_src),
        .cfg_zone      (cfg_zone),
        .cfg_zen       (cfg_zen),
        .frame_step    (frame_step),
        .step_rd_addr  (step_rd_addr),
        .step_wr_addr  (step_wr_addr),
        .par_clear     (par_clear),
        .rd_port       (rd_port),
        .rd_addr       (rd_addr),
        .rd_eg_data    (rd_eg_data),
        .rd_bip16      (rd_bip16),
        .rd_sof_det    (rd_sof_det),
        .rd_zone_viol  (rd_zone_viol),
        .rd_viol_cnt   (rd_viol_cnt),
        .any_zone_viol (any_zone_viol),
        .all_bip_or    (all_bip_or)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state (1D arrays for strict Verilog-2005)
    reg [DW-1:0]     gold_ing_mem   [0:N_PORTS*BUF_DEPTH-1];
    reg [DW-1:0]     gold_eg_mem    [0:N_PORTS*BUF_DEPTH-1];
    reg [ZONE_W-1:0] gold_in_zone   [0:N_PORTS-1];
    reg [PORT_W-1:0] gold_route_src [0:N_PORTS-1];
    reg [ZONE_W-1:0] gold_out_zone  [0:N_PORTS-1];
    reg              gold_zone_en   [0:N_PORTS-1];
    reg              gold_eg_viol   [0:N_PORTS-1];
    reg [15:0]       gold_bip16     [0:N_PORTS-1];
    reg              gold_sof_det   [0:N_PORTS-1];
    reg [VIOL_W-1:0] gold_viol_cnt  [0:N_PORTS-1];

    integer errors;
    reg [31:0] prng;

    function [31:0] next_rand;
        input [31:0] s;
        begin
            s = s ^ (s << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            next_rand = s;
        end
    endfunction

    function [47:0] rand48;
        input [31:0] s1;
        input [31:0] s2;
        begin
            rand48 = {s1, s2[15:0]};
        end
    endfunction

    task do_reset;
        integer p, a;
        begin
            @(negedge clk);
            rst          = 1'b1;
            ing_we       = 1'b0;
            ing_port     = {PORT_W{1'b0}};
            ing_addr     = {BUF_W{1'b0}};
            ing_data     = {DW{1'b0}};
            map_we       = 1'b0;
            izone_we     = 1'b0;
            cfg_port     = {PORT_W{1'b0}};
            cfg_src      = {PORT_W{1'b0}};
            cfg_zone     = {ZONE_W{1'b0}};
            cfg_zen      = 1'b0;
            frame_step   = 1'b0;
            step_rd_addr = {BUF_W{1'b0}};
            step_wr_addr = {BUF_W{1'b0}};
            par_clear    = 1'b0;
            rd_port      = {PORT_W{1'b0}};
            rd_addr      = {BUF_W{1'b0}};
            @(posedge clk);
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            for (p = 0; p < N_PORTS; p = p + 1) begin
                gold_in_zone[p]   = {ZONE_W{1'b0}};
                gold_route_src[p] = p[PORT_W-1:0];
                gold_out_zone[p]  = {ZONE_W{1'b0}};
                gold_zone_en[p]   = 1'b0;
                gold_eg_viol[p]   = 1'b0;
                gold_bip16[p]     = 16'h0000;
                gold_sof_det[p]   = 1'b0;
                gold_viol_cnt[p]  = {VIOL_W{1'b0}};
                for (a = 0; a < BUF_DEPTH; a = a + 1) begin
                    gold_ing_mem[p*BUF_DEPTH + a] = {DW{1'b0}};
                    gold_eg_mem[p*BUF_DEPTH + a]  = {DW{1'b0}};
                end
            end
        end
    endtask

    task write_ing;
        input [PORT_W-1:0] p;
        input [BUF_W-1:0]  a;
        input [DW-1:0]     val;
        begin
            @(negedge clk);
            ing_we   = 1'b1;
            ing_port = p;
            ing_addr = a;
            ing_data = val;
            @(posedge clk);
            @(negedge clk);
            ing_we = 1'b0;
            gold_ing_mem[p*BUF_DEPTH + a] = val;
        end
    endtask

    task write_izone;
        input [PORT_W-1:0] p;
        input [ZONE_W-1:0] z;
        begin
            @(negedge clk);
            izone_we = 1'b1;
            cfg_port = p;
            cfg_zone = z;
            @(posedge clk);
            @(negedge clk);
            izone_we = 1'b0;
            gold_in_zone[p] = z;
        end
    endtask

    task write_map;
        input [PORT_W-1:0] out_p;
        input [PORT_W-1:0] src_p;
        input [ZONE_W-1:0] out_z;
        input              zen;
        begin
            @(negedge clk);
            map_we   = 1'b1;
            cfg_port = out_p;
            cfg_src  = src_p;
            cfg_zone = out_z;
            cfg_zen  = zen;
            @(posedge clk);
            @(negedge clk);
            map_we = 1'b0;
            gold_route_src[out_p] = src_p;
            gold_out_zone[out_p]  = out_z;
            gold_zone_en[out_p]   = zen;
        end
    endtask

    task golden_step_update;
        input [BUF_W-1:0] rd_a;
        input [BUF_W-1:0] wr_a;
        input             clear_p;
        integer o;
        reg [PORT_W-1:0] s_idx;
        reg [ZONE_W-1:0] s_zone;
        reg              z_ok;
        reg [DW-1:0]     sw;
        reg [DW-1:0]     eg_w;
        reg [15:0]       fold;
        begin
            for (o = 0; o < N_PORTS; o = o + 1) begin
                s_idx  = gold_route_src[o];
                s_zone = gold_in_zone[s_idx];
                z_ok   = (~gold_zone_en[o]) | (s_zone == gold_out_zone[o]);
                sw     = gold_ing_mem[s_idx*BUF_DEPTH + rd_a];
                eg_w   = z_ok ? sw : {DW{1'b0}};

                gold_eg_viol[o] = ~z_ok;
                gold_eg_mem[o*BUF_DEPTH + wr_a] = eg_w;
                gold_sof_det[o] = (eg_w[47:32] == SOF_MARKER);
                if (~z_ok) begin
                    gold_viol_cnt[o] = gold_viol_cnt[o] + 8'd1;
                end
                fold = eg_w[47:32] ^ eg_w[31:16] ^ eg_w[15:0];
                if (clear_p) begin
                    gold_bip16[o] = 16'h0000;
                end else begin
                    gold_bip16[o] = gold_bip16[o] ^ fold;
                end
            end
        end
    endtask

    task exec_frame_step;
        input [BUF_W-1:0] rd_a;
        input [BUF_W-1:0] wr_a;
        input             clear_p;
        begin
            // Cycle T: launch Stage 1 (ingress BRAM read + zone lookup)
            @(negedge clk);
            frame_step   = 1'b1;
            step_rd_addr = rd_a;
            step_wr_addr = wr_a;
            par_clear    = 1'b0;
            @(posedge clk);

            // Cycle T+1: Stage 2 (crosspoint mux + zoning ACL)
            @(negedge clk);
            frame_step = 1'b0;
            @(posedge clk);

            // Cycle T+2: Stage 3 (egress BRAM write + BIP-16 + SOF + viol_cnt)
            @(negedge clk);
            par_clear = clear_p;
            @(posedge clk);

            // Wait 2 cycles for 2-stage global OR trees (any_zone_viol, all_bip_or)
            @(negedge clk);
            par_clear = 1'b0;
            @(posedge clk);
            @(posedge clk);

            golden_step_update(rd_a, wr_a, clear_p);
        end
    endtask

    task pulse_par_clear_only;
        integer o;
        begin
            @(negedge clk);
            par_clear = 1'b1;
            @(posedge clk);
            @(negedge clk);
            par_clear = 1'b0;
            // Wait 2 cycles for 2-stage all_bip_or tree
            @(posedge clk);
            @(posedge clk);
            for (o = 0; o < N_PORTS; o = o + 1) begin
                gold_bip16[o] = 16'h0000;
            end
        end
    endtask

    task check_all;
        input [255:0]     tag;
        input [BUF_W-1:0] addr_chk;
        input             check_data;
        integer o;
        reg        exp_any_viol;
        reg [15:0] exp_bip_or;
        begin
            exp_any_viol = 1'b0;
            exp_bip_or   = 16'h0000;
            for (o = 0; o < N_PORTS; o = o + 1) begin
                exp_any_viol = exp_any_viol | gold_eg_viol[o];
                exp_bip_or   = exp_bip_or   | gold_bip16[o];
            end
            #1;
            if (any_zone_viol !== exp_any_viol) begin
                $display("FAIL [%0s] any_zone_viol got=%b exp=%b", tag, any_zone_viol, exp_any_viol);
                errors = errors + 1;
            end
            if (all_bip_or !== exp_bip_or) begin
                $display("FAIL [%0s] all_bip_or got=%h exp=%h", tag, all_bip_or, exp_bip_or);
                errors = errors + 1;
            end

            for (o = 0; o < N_PORTS; o = o + 1) begin
                @(negedge clk);
                rd_port = o[PORT_W-1:0];
                rd_addr = addr_chk;
                // 3-cycle pipelined readout latency: BRAM sync read + 2 mux stages
                @(posedge clk);
                @(posedge clk);
                @(posedge clk);
                #1;
                if (check_data && (rd_eg_data !== gold_eg_mem[o*BUF_DEPTH + addr_chk])) begin
                    $display("FAIL [%0s] port=%0d addr=%0d rd_eg_data got=%h exp=%h",
                             tag, o, addr_chk, rd_eg_data, gold_eg_mem[o*BUF_DEPTH + addr_chk]);
                    errors = errors + 1;
                end
                if (rd_bip16 !== gold_bip16[o]) begin
                    $display("FAIL [%0s] port=%0d rd_bip16 got=%h exp=%h",
                             tag, o, rd_bip16, gold_bip16[o]);
                    errors = errors + 1;
                end
                if (rd_sof_det !== gold_sof_det[o]) begin
                    $display("FAIL [%0s] port=%0d rd_sof_det got=%b exp=%b",
                             tag, o, rd_sof_det, gold_sof_det[o]);
                    errors = errors + 1;
                end
                if (rd_zone_viol !== gold_eg_viol[o]) begin
                    $display("FAIL [%0s] port=%0d rd_zone_viol got=%b exp=%b",
                             tag, o, rd_zone_viol, gold_eg_viol[o]);
                    errors = errors + 1;
                end
                if (rd_viol_cnt !== gold_viol_cnt[o]) begin
                    $display("FAIL [%0s] port=%0d rd_viol_cnt got=%0d exp=%0d",
                             tag, o, rd_viol_cnt, gold_viol_cnt[o]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer p, r, a, j, tmp;
    integer perm [0:N_PORTS-1];
    reg [31:0] r1, r2;
    reg [DW-1:0] sample;
    reg [BUF_W-1:0] r_addr, w_addr;

    initial begin
        errors = 0;
        prng   = 32'hFC64_A917;

        // 1. Reset status check (egress BRAM uninitialized until written)
        do_reset;
        check_all("reset_status", 4'd0, 1'b0);

        // 2. Identity unicast routing (default reset route map, zoning off)
        for (p = 0; p < N_PORTS; p = p + 1) begin
            sample = {16'h1100 + p[15:0], 16'h2200 ^ {12'h0, p[3:0]}, 16'h3300 + p[15:0]};
            write_ing(p[PORT_W-1:0], 4'd0, sample);
        end
        exec_frame_step(4'd0, 4'd0, 1'b0);
        check_all("identity_unicast", 4'd0, 1'b1);

        // 3. Reverse permutation across distinct ingress/egress addresses
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_map(p[PORT_W-1:0], 3'd7 - p[PORT_W-1:0], 4'd0, 1'b0);
            sample = {16'h4400 + p[15:0], 16'h55AA ^ {8'h0, p[7:0]}, 16'h6600 - p[15:0]};
            write_ing(p[PORT_W-1:0], 4'd3, sample);
        end
        exec_frame_step(4'd3, 4'd5, 1'b0);
        check_all("reverse_perm_a5", 4'd5, 1'b1);
        // Verify earlier egress address 0 is still intact in BRAM
        check_all("reverse_perm_retain_a0", 4'd0, 1'b1);

        // 4. 1-to-8 multicast from ingress port 5
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_map(p[PORT_W-1:0], 3'd5, 4'd0, 1'b0);
        end
        write_ing(3'd5, 4'd7, 48'hDEAD_BEEF_CAFE);
        exec_frame_step(4'd7, 4'd2, 1'b0);
        check_all("multicast_1_to_8", 4'd2, 1'b1);

        // 5. Hardware zoning ACL enforcement: allow, deny, and zone_en=0 bypass
        // Assign ingress zones: ports 0..3 -> zone 2, ports 4..7 -> zone 9
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_izone(p[PORT_W-1:0], (p < 4) ? 4'd2 : 4'd9);
            write_ing(p[PORT_W-1:0], 4'd4, {SOF_MARKER, 16'hA000 + p[15:0], 16'h0F00 + p[15:0]});
        end
        // Configure egress zoning policies:
        // o=0,1: src=0,1 (zone 2), out_zone=2, zen=1 -> ALLOW (SOF passes!)
        // o=2,3: src=2,3 (zone 2), out_zone=5, zen=1 -> DENY  (masked to 0, SOF blocked, viol=1!)
        // o=4,5: src=4,5 (zone 9), out_zone=9, zen=1 -> ALLOW (SOF passes!)
        // o=6,7: src=6,7 (zone 9), out_zone=1, zen=0 -> BYPASS/ALLOW (zen=0 ignores mismatch!)
        write_map(3'd0, 3'd0, 4'd2, 1'b1);
        write_map(3'd1, 3'd1, 4'd2, 1'b1);
        write_map(3'd2, 3'd2, 4'd5, 1'b1);
        write_map(3'd3, 3'd3, 4'd5, 1'b1);
        write_map(3'd4, 3'd4, 4'd9, 1'b1);
        write_map(3'd5, 3'd5, 4'd9, 1'b1);
        write_map(3'd6, 3'd6, 4'd1, 1'b0);
        write_map(3'd7, 3'd7, 4'd1, 1'b0);
        exec_frame_step(4'd4, 4'd6, 1'b0);
        check_all("zoning_acl_mix_1", 4'd6, 1'b1);

        // Second step with same violations -> viol_cnt should increment to 2 on ports 2 & 3
        exec_frame_step(4'd4, 4'd7, 1'b0);
        check_all("zoning_acl_mix_2", 4'd7, 1'b1);

        // Fix zoning on ports 2 & 3 -> any_zone_viol clears to 0, viol_cnt stays 2
        write_map(3'd2, 3'd2, 4'd2, 1'b1);
        write_map(3'd3, 3'd3, 4'd2, 1'b1);
        exec_frame_step(4'd4, 4'd8, 1'b0);
        check_all("zoning_acl_cleared", 4'd8, 1'b1);

        // 6. SOF marker detection (16'hBC95 exact vs near-misses vs lower-word 16'hBC95)
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_map(p[PORT_W-1:0], p[PORT_W-1:0], 4'd0, 1'b0);
        end
        write_ing(3'd0, 4'd1, 48'hBC95_0000_0000); // exact SOF
        write_ing(3'd1, 4'd1, 48'hBC94_1234_5678); // off by 1 bit
        write_ing(3'd2, 4'd1, 48'h3C95_1234_5678); // off by MSB
        write_ing(3'd3, 4'd1, 48'h0000_BC95_BC95); // marker in lower words only
        write_ing(3'd4, 4'd1, 48'hBC95_FFFF_5555); // exact SOF
        write_ing(3'd5, 4'd1, 48'hFFFF_FFFF_FFFF); // all ones
        write_ing(3'd6, 4'd1, 48'h0000_0000_0000); // all zeros
        write_ing(3'd7, 4'd1, 48'hBC95_BC95_BC95); // exact SOF
        exec_frame_step(4'd1, 4'd1, 1'b0);
        check_all("sof_selective", 4'd1, 1'b1);

        // Clear SOF on next frame
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_ing(p[PORT_W-1:0], 4'd1, 48'h1234_5678_9ABC ^ {45'h0, p[2:0]});
        end
        exec_frame_step(4'd1, 4'd1, 1'b0);
        check_all("sof_cleared", 4'd1, 1'b1);

        // 7. Standalone par_clear and simultaneous par_clear + Stage 3
        pulse_par_clear_only;
        check_all("par_clear_standalone", 4'd1, 1'b1);

        // Accumulate 3 frames
        for (r = 0; r < 3; r = r + 1) begin
            for (p = 0; p < N_PORTS; p = p + 1) begin
                prng = next_rand(prng); r1 = prng;
                prng = next_rand(prng); r2 = prng;
                write_ing(p[PORT_W-1:0], 4'd2, rand48(r1, r2));
            end
            exec_frame_step(4'd2, 4'd3, 1'b0);
            check_all("bip16_accum", 4'd3, 1'b1);
        end

        // Simultaneous par_clear with Stage 3 (bip16 clears, eg_mem & sof_det still update)
        write_ing(3'd3, 4'd2, 48'hBC95_CAFE_BABE);
        exec_frame_step(4'd2, 4'd4, 1'b1);
        check_all("simul_step_par_clear", 4'd4, 1'b1);

        // Resume BIP-16 accumulation after simultaneous clear
        exec_frame_step(4'd2, 4'd4, 1'b0);
        check_all("post_simul_bip_resume", 4'd4, 1'b1);

        // 8. Back-to-back pipelined 4-cycle frame_step burst across addresses 10..13
        for (a = 10; a <= 13; a = a + 1) begin
            for (p = 0; p < N_PORTS; p = p + 1) begin
                prng = next_rand(prng); r1 = prng;
                prng = next_rand(prng); r2 = prng;
                sample = (p == (a - 10)) ? {SOF_MARKER, r1[31:0]} : rand48(r1, r2);
                write_ing(p[PORT_W-1:0], a[BUF_W-1:0], sample);
            end
        end
        // Reverse map with mixed zoning
        for (p = 0; p < N_PORTS; p = p + 1) begin
            write_izone(p[PORT_W-1:0], p[0] ? 4'd3 : 4'd7);
            write_map(p[PORT_W-1:0], 3'd7 - p[PORT_W-1:0], 4'd3, (p == 0 || p == 4) ? 1'b1 : 1'b0);
        end
        // Issue 4 consecutive back-to-back frame_step pulses (1 per cycle)
        for (a = 10; a <= 13; a = a + 1) begin
            @(negedge clk);
            frame_step   = 1'b1;
            step_rd_addr = a[BUF_W-1:0];
            step_wr_addr = a[BUF_W-1:0];
            @(posedge clk);
            golden_step_update(a[BUF_W-1:0], a[BUF_W-1:0], 1'b0);
        end
        @(negedge clk);
        frame_step = 1'b0;
        // Wait 4 cycles for Stage 2, Stage 3, and 2-stage global OR trees to drain
        @(posedge clk);
        @(posedge clk);
        @(posedge clk);
        @(posedge clk);
        for (a = 10; a <= 13; a = a + 1) begin
            check_all("burst_check", a[BUF_W-1:0], 1'b1);
        end

        // 9. 15 randomized switching trials (permutations + multicast + zoning + multi-addr)
        for (r = 0; r < 15; r = r + 1) begin
            for (p = 0; p < N_PORTS; p = p + 1) begin
                perm[p] = p;
            end
            // Fisher-Yates shuffle
            for (p = N_PORTS - 1; p > 0; p = p - 1) begin
                prng = next_rand(prng);
                j = prng % (p + 1);
                tmp = perm[p];
                perm[p] = perm[j];
                perm[j] = tmp;
            end

            prng = next_rand(prng);
            r_addr = prng[BUF_W-1:0];
            w_addr = prng[BUF_W+3:4];

            for (p = 0; p < N_PORTS; p = p + 1) begin
                prng = next_rand(prng);
                write_izone(p[PORT_W-1:0], prng[1:0]); // 4 active zones for good hit/miss mix
            end

            for (p = 0; p < N_PORTS; p = p + 1) begin
                prng = next_rand(prng);
                // Mix permutations with occasional multicast on odd trials
                if ((r & 1) && (p >= 5)) begin
                    write_map(p[PORT_W-1:0], perm[0][PORT_W-1:0], prng[1:0], prng[2]);
                end else begin
                    write_map(p[PORT_W-1:0], perm[p][PORT_W-1:0], prng[1:0], prng[2]);
                end
            end

            for (p = 0; p < N_PORTS; p = p + 1) begin
                prng = next_rand(prng); r1 = prng;
                prng = next_rand(prng); r2 = prng;
                if (p == (r % N_PORTS)) begin
                    sample = {SOF_MARKER, r1[31:0]};
                end else if (p == ((r + 3) % N_PORTS)) begin
                    sample = 48'h0000_0000_0000;
                end else begin
                    sample = rand48(r1, r2);
                end
                write_ing(p[PORT_W-1:0], r_addr, sample);
            end

            exec_frame_step(r_addr, w_addr, (r == 6 || r == 12) ? 1'b1 : 1'b0);
            check_all("rand_trial", w_addr, 1'b1);
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL total_errors=%0d", errors);
        end
        $finish;
    end
endmodule
