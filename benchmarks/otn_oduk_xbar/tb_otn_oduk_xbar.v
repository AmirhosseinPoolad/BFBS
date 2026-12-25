`timescale 1ns/1ps

module tb_otn_oduk_xbar;
    localparam N_CH  = 16;
    localparam CH_W  = 4;
    localparam DW    = 32;
    localparam BIP_W = 16;

    reg              clk;
    reg              rst;
    reg              map_we;
    reg  [CH_W-1:0]  map_out_ch;
    reg  [CH_W-1:0]  map_in_ch;
    reg              in_we;
    reg  [CH_W-1:0]  in_ch;
    reg  [DW-1:0]    in_word;
    reg              frame_strobe;
    reg              bip_clear;
    reg  [CH_W-1:0]  rd_ch;
    wire [DW-1:0]    out_word;
    wire [BIP_W-1:0] out_bip16;
    wire [BIP_W-1:0] all_bip_or;

    otn_oduk_xbar #(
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
        .in_word      (in_word),
        .frame_strobe (frame_strobe),
        .bip_clear    (bip_clear),
        .rd_ch        (rd_ch),
        .out_word     (out_word),
        .out_bip16    (out_bip16),
        .all_bip_or   (all_bip_or)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state
    reg [DW-1:0]    ref_in  [0:N_CH-1];
    reg [CH_W-1:0]  ref_map [0:N_CH-1];
    reg [DW-1:0]    ref_out [0:N_CH-1];
    reg [BIP_W-1:0] ref_bip [0:N_CH-1];
    reg [CH_W-1:0]  perm    [0:N_CH-1];

    integer errors;
    integer i, f, j;
    reg [31:0]      prng;
    reg [CH_W-1:0]  tmp_ch;
    reg [BIP_W-1:0] exp_or;

    function [31:0] next_prng;
        input [31:0] s;
        begin
            // 32-bit Galois LFSR (x^32 + x^22 + x^2 + x + 1)
            next_prng = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    task tick;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task do_reset;
        integer k;
        begin
            rst          = 1'b1;
            map_we       = 1'b0;
            map_out_ch   = {CH_W{1'b0}};
            map_in_ch    = {CH_W{1'b0}};
            in_we        = 1'b0;
            in_ch        = {CH_W{1'b0}};
            in_word      = {DW{1'b0}};
            frame_strobe = 1'b0;
            bip_clear    = 1'b0;
            rd_ch        = {CH_W{1'b0}};
            tick();
            tick();
            rst = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                ref_in[k]  = {DW{1'b0}};
                ref_map[k] = k[CH_W-1:0];
                ref_out[k] = {DW{1'b0}};
                ref_bip[k] = {BIP_W{1'b0}};
            end
        end
    endtask

    task write_map;
        input [CH_W-1:0] o_ch;
        input [CH_W-1:0] i_ch;
        begin
            map_we     = 1'b1;
            map_out_ch = o_ch;
            map_in_ch  = i_ch;
            tick();
            map_we     = 1'b0;
            ref_map[o_ch] = i_ch;
        end
    endtask

    task write_in;
        input [CH_W-1:0] ch;
        input [DW-1:0]   val;
        begin
            in_we   = 1'b1;
            in_ch   = ch;
            in_word = val;
            tick();
            in_we   = 1'b0;
            ref_in[ch] = val;
        end
    endtask

    task pulse_frame;
        input clr_bip;
        integer k;
        reg [DW-1:0] sw_word;
        begin
            frame_strobe = 1'b1;
            bip_clear    = clr_bip;
            tick();
            frame_strobe = 1'b0;
            bip_clear    = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                sw_word = ref_in[ref_map[k]];
                ref_out[k] = sw_word;
                if (clr_bip)
                    ref_bip[k] = {BIP_W{1'b0}};
                else
                    ref_bip[k] = ref_bip[k] ^ sw_word[31:16] ^ sw_word[15:0];
            end
        end
    endtask

    task pulse_bip_clear;
        integer k;
        begin
            frame_strobe = 1'b0;
            bip_clear    = 1'b1;
            tick();
            bip_clear    = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                ref_bip[k] = {BIP_W{1'b0}};
            end
        end
    endtask

    // Stream rd_ch = 0..N_CH-1 back-to-back and check 2-cycle pipelined readout
    // plus registered all_bip_or (1-cycle latency after frame_strobe/bip_clear).
    task verify_all;
        input [127:0] tag;
        integer k;
        begin
            exp_or = {BIP_W{1'b0}};
            for (k = 0; k < N_CH; k = k + 1) begin
                exp_or = exp_or | ref_bip[k];
            end

            for (k = 0; k < N_CH + 1; k = k + 1) begin
                if (k < N_CH)
                    rd_ch = k[CH_W-1:0];
                else
                    rd_ch = {CH_W{1'b0}};
                tick();
                if (all_bip_or !== exp_or) begin
                    $display("FAIL [%0s] k=%0d all_bip_or=%04h expected=%04h",
                             tag, k, all_bip_or, exp_or);
                    errors = errors + 1;
                end
                if (k >= 1) begin
                    if (out_word !== ref_out[k - 1]) begin
                        $display("FAIL [%0s] ch=%0d out_word=%08h expected=%08h",
                                 tag, k - 1, out_word, ref_out[k - 1]);
                        errors = errors + 1;
                    end
                    if (out_bip16 !== ref_bip[k - 1]) begin
                        $display("FAIL [%0s] ch=%0d out_bip16=%04h expected=%04h",
                                 tag, k - 1, out_bip16, ref_bip[k - 1]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    initial begin
        errors = 0;
        prng   = 32'h9C3A_71E5;

        // Test 1: Reset default identity mapping
        do_reset();
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], {16'hA500 + i[15:0], 16'h3C10 ^ (i[15:0] << 4)});
        end
        pulse_frame(1'b0);
        verify_all("rst_ident");

        // Test 2: Explicit identity mapping + multi-frame BIP-16 accumulation + standalone clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], i[CH_W-1:0]);
        end
        for (f = 0; f < 3; f = f + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_prng(prng);
                write_in(i[CH_W-1:0], prng);
            end
            pulse_frame(1'b0);
            verify_all("ident_acc");
        end
        // Standalone bip_clear must zero BIP-16 while preserving out_word
        pulse_bip_clear();
        verify_all("bip_clr_only");

        // Test 3: Reverse permutation (out[o] = in[N_CH-1-o]) + XOR cancellation check
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], (N_CH - 1 - i) & {CH_W{1'b1}});
            write_in(i[CH_W-1:0], {16'h5A0F ^ (i[15:0] * 16'h0101), 16'hF0A5 ^ i[15:0]});
        end
        pulse_frame(1'b0);
        verify_all("rev_f1");
        // Second identical frame cancels BIP-16 back to 0 across all channels
        pulse_frame(1'b0);
        verify_all("rev_f2_zero");
        // Third frame with fresh random values
        for (i = 0; i < N_CH; i = i + 1) begin
            prng = next_prng(prng);
            write_in(i[CH_W-1:0], prng);
        end
        pulse_frame(1'b0);
        verify_all("rev_f3");

        // Test 4: 1-to-N multicast + simultaneous frame_strobe & bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 4'd11);
            write_in(i[CH_W-1:0], {16'h1234 + i[15:0], 16'hBEEF ^ i[15:0]});
        end
        pulse_frame(1'b0);
        verify_all("mcast11_f1");
        // Update only ingress channel 11 and strobe again
        write_in(4'd11, 32'hCAFE_BABE);
        pulse_frame(1'b0);
        verify_all("mcast11_f2");
        // Multicast from channel 0 with simultaneous frame_strobe & bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 4'd0);
        end
        write_in(4'd0, 32'hDEAF_C0DE);
        pulse_frame(1'b1);
        verify_all("mcast0_simclr");

        // Test 5: 15 random full permutations with periodic simultaneous bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            perm[i] = i[CH_W-1:0];
        end

        for (f = 0; f < 15; f = f + 1) begin
            // Fisher-Yates shuffle
            for (i = N_CH - 1; i > 0; i = i - 1) begin
                prng = next_prng(prng);
                j = prng % (i + 1);
                tmp_ch  = perm[i];
                perm[i] = perm[j];
                perm[j] = tmp_ch;
            end
            for (i = 0; i < N_CH; i = i + 1) begin
                write_map(i[CH_W-1:0], perm[i]);
                prng = next_prng(prng);
                write_in(i[CH_W-1:0], prng);
            end
            pulse_frame((f == 5 || f == 11) ? 1'b1 : 1'b0);
            verify_all("rand_perm");
        end

        // Test 6: Random many-to-one multicast over 4 frames
        for (f = 0; f < 4; f = f + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_prng(prng);
                write_map(i[CH_W-1:0], prng[CH_W-1:0]);
                prng = next_prng(prng);
                write_in(i[CH_W-1:0], prng);
            end
            pulse_frame(1'b0);
            verify_all("rand_mcast");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL (%0d errors)", errors);
        end
        $finish;
    end
endmodule
