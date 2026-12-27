`timescale 1ns/1ps

module tb_cpri_axc_xbar;
    localparam integer N_CH = 32;
    localparam integer CH_W = 5;
    localparam integer DW   = 20;
    localparam integer PW   = 10;
    localparam [DW-1:0] SYNC_WORD = 20'hABCDE;

    reg             clk;
    reg             rst;
    reg             map_we;
    reg  [CH_W-1:0] map_out_ch;
    reg  [CH_W-1:0] map_in_ch;
    reg             in_we;
    reg  [CH_W-1:0] in_ch;
    reg  [DW-1:0]   in_iq;
    reg             frame_strobe;
    reg             par_clear;
    reg  [CH_W-1:0] rd_ch;

    wire [DW-1:0]   out_iq;
    wire [PW-1:0]   out_par;
    wire            out_sync;
    wire [PW-1:0]   all_par_or;

    cpri_axc_xbar #(
        .N_CH (N_CH),
        .CH_W (CH_W),
        .DW   (DW)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .map_we       (map_we),
        .map_out_ch   (map_out_ch),
        .map_in_ch    (map_in_ch),
        .in_we        (in_we),
        .in_ch        (in_ch),
        .in_iq        (in_iq),
        .frame_strobe (frame_strobe),
        .par_clear    (par_clear),
        .rd_ch        (rd_ch),
        .out_iq       (out_iq),
        .out_par      (out_par),
        .out_sync     (out_sync),
        .all_par_or   (all_par_or)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state
    reg [DW-1:0]   gold_in   [0:N_CH-1];
    reg [CH_W-1:0] gold_map  [0:N_CH-1];
    reg [DW-1:0]   gold_out  [0:N_CH-1];
    reg            gold_sync [0:N_CH-1];
    reg [PW-1:0]   gold_par  [0:N_CH-1];

    integer errors;
    reg [31:0] prng;

    function [31:0] next_rand;
        input [31:0] s;
        begin
            // 32-bit xorshift
            s = s ^ (s << 13);
            s = s ^ (s >> 17);
            s = s ^ (s << 5);
            next_rand = s;
        end
    endfunction

    task do_reset;
        integer idx;
        begin
            @(negedge clk);
            rst          = 1'b1;
            map_we       = 1'b0;
            map_out_ch   = 5'd0;
            map_in_ch    = 5'd0;
            in_we        = 1'b0;
            in_ch        = 5'd0;
            in_iq        = 20'd0;
            frame_strobe = 1'b0;
            par_clear    = 1'b0;
            rd_ch        = 5'd0;
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                gold_in[idx]   = 20'd0;
                gold_map[idx]  = idx[CH_W-1:0];
                gold_out[idx]  = 20'd0;
                gold_sync[idx] = 1'b0;
                gold_par[idx]  = 10'd0;
            end
        end
    endtask

    task write_in;
        input [CH_W-1:0] ch;
        input [DW-1:0]   val;
        begin
            @(negedge clk);
            in_we = 1'b1;
            in_ch = ch;
            in_iq = val;
            @(posedge clk);
            @(negedge clk);
            in_we = 1'b0;
            gold_in[ch] = val;
        end
    endtask

    task write_map;
        input [CH_W-1:0] out_c;
        input [CH_W-1:0] in_c;
        begin
            @(negedge clk);
            map_we     = 1'b1;
            map_out_ch = out_c;
            map_in_ch  = in_c;
            @(posedge clk);
            @(negedge clk);
            map_we = 1'b0;
            gold_map[out_c] = in_c;
        end
    endtask

    task pulse_frame;
        input clear_p;
        integer idx;
        reg [DW-1:0] sw;
        begin
            @(negedge clk);
            frame_strobe = 1'b1;
            par_clear    = clear_p;
            @(posedge clk);
            @(negedge clk);
            frame_strobe = 1'b0;
            par_clear    = 1'b0;
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                sw = gold_in[gold_map[idx]];
                gold_out[idx]  = sw;
                gold_sync[idx] = (sw == SYNC_WORD);
                if (clear_p) begin
                    gold_par[idx] = 10'd0;
                end else begin
                    gold_par[idx] = gold_par[idx] ^ sw[19:10] ^ sw[9:0];
                end
            end
        end
    endtask

    task pulse_par_clear_only;
        integer idx;
        begin
            @(negedge clk);
            frame_strobe = 1'b0;
            par_clear    = 1'b1;
            @(posedge clk);
            @(negedge clk);
            par_clear = 1'b0;
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                gold_par[idx] = 10'd0;
            end
        end
    endtask

    task check_all;
        input [255:0] tag;
        integer idx;
        reg [PW-1:0] exp_or;
        begin
            exp_or = 10'd0;
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                exp_or = exp_or | gold_par[idx];
            end
            #1;
            if (all_par_or !== exp_or) begin
                $display("FAIL [%0s] all_par_or got=%h exp=%h", tag, all_par_or, exp_or);
                errors = errors + 1;
            end
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                @(negedge clk);
                rd_ch = idx[CH_W-1:0];
                @(posedge clk);
                #1;
                if (out_iq !== gold_out[idx]) begin
                    $display("FAIL [%0s] ch=%0d out_iq got=%h exp=%h", tag, idx, out_iq, gold_out[idx]);
                    errors = errors + 1;
                end
                if (out_par !== gold_par[idx]) begin
                    $display("FAIL [%0s] ch=%0d out_par got=%h exp=%h", tag, idx, out_par, gold_par[idx]);
                    errors = errors + 1;
                end
                if (out_sync !== gold_sync[idx]) begin
                    $display("FAIL [%0s] ch=%0d out_sync got=%b exp=%b", tag, idx, out_sync, gold_sync[idx]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    integer i, r, j, tmp;
    integer perm [0:N_CH-1];
    reg [DW-1:0] sample;

    initial begin
        errors = 0;
        prng   = 32'hC1A0_5F32;

        // 1. Reset identity check
        do_reset;
        check_all("reset_zero");

        for (i = 0; i < N_CH; i = i + 1) begin
            sample = {i[9:0] + 10'h100, i[9:0] ^ 10'h2A5};
            write_in(i[CH_W-1:0], sample);
        end
        pulse_frame(1'b0);
        check_all("reset_identity");

        // 2. Reverse permutation
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 5'd31 - i[CH_W-1:0]);
        end
        for (i = 0; i < N_CH; i = i + 1) begin
            if (i == 0)
                sample = 20'h00000;
            else
                sample = {(10'h300 - i[9:0]), (10'h155 + i[9:0])};
            write_in(i[CH_W-1:0], sample);
        end
        pulse_frame(1'b0);
        check_all("reverse_perm");

        // 3. 1-to-32 multicast
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 5'd7);
        end
        write_in(5'd7, 20'h5A3C9);
        pulse_frame(1'b0);
        check_all("multicast_1_to_32");

        // 4. Sync marker detection (20'hABCDE vs 20'h00000 vs near-misses)
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], i[CH_W-1:0]);
            if (i == 3 || i == 19 || i == 31)
                write_in(i[CH_W-1:0], SYNC_WORD);
            else if (i == 4)
                write_in(i[CH_W-1:0], 20'h00000);
            else if (i == 5)
                write_in(i[CH_W-1:0], 20'hABCDF);
            else if (i == 6)
                write_in(i[CH_W-1:0], 20'h2BCDE);
            else
                write_in(i[CH_W-1:0], {i[9:0], ~i[9:0]});
        end
        pulse_frame(1'b0);
        check_all("sync_selective");

        // Multicast sync marker to all 32 egress channels
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 5'd19);
        end
        pulse_frame(1'b0);
        check_all("sync_multicast");

        // Clear sync marker on next frame
        write_in(5'd19, 20'h12345);
        pulse_frame(1'b0);
        check_all("sync_cleared");

        // 5. Multi-frame parity accumulation and standalone par_clear
        pulse_par_clear_only;
        check_all("par_clear_standalone");

        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], i[CH_W-1:0]);
        end
        for (r = 0; r < 4; r = r + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_rand(prng);
                write_in(i[CH_W-1:0], prng[19:0]);
            end
            pulse_frame(1'b0);
            check_all("multi_frame_par");
        end

        // 6. Simultaneous frame_strobe + par_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            if (i == 12)
                write_in(i[CH_W-1:0], SYNC_WORD);
            else
                write_in(i[CH_W-1:0], {10'h246 ^ i[9:0], 10'h135 + i[9:0]});
        end
        pulse_frame(1'b1);
        check_all("simul_strobe_par_clear");

        // Verify parity resumes cleanly after simultaneous clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], {10'h0F0 + i[9:0], 10'h30A ^ i[9:0]});
        end
        pulse_frame(1'b0);
        check_all("post_simul_par_resume");

        // 7. 15 random permutations
        for (r = 0; r < 15; r = r + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                perm[i] = i;
            end
            // Fisher-Yates shuffle
            for (i = N_CH - 1; i > 0; i = i - 1) begin
                prng = next_rand(prng);
                j = prng % (i + 1);
                tmp = perm[i];
                perm[i] = perm[j];
                perm[j] = tmp;
            end
            for (i = 0; i < N_CH; i = i + 1) begin
                write_map(i[CH_W-1:0], perm[i][CH_W-1:0]);
            end
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_rand(prng);
                if (i == (r % N_CH))
                    write_in(i[CH_W-1:0], SYNC_WORD);
                else if (i == ((r + 7) % N_CH))
                    write_in(i[CH_W-1:0], 20'h00000);
                else
                    write_in(i[CH_W-1:0], prng[19:0]);
            end
            pulse_frame((r == 7) ? 1'b1 : 1'b0);
            check_all("rand_perm");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL total_errors=%0d", errors);
        end
        $finish;
    end
endmodule
