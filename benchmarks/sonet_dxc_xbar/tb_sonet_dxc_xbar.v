`timescale 1ns/1ps

module tb_sonet_dxc_xbar;
    localparam N_CH = 64;
    localparam CH_W = 6;
    localparam DW   = 8;

    reg             clk;
    reg             rst;
    reg             map_we;
    reg  [CH_W-1:0] map_out_ch;
    reg  [CH_W-1:0] map_in_ch;
    reg             in_we;
    reg  [CH_W-1:0] in_ch;
    reg  [DW-1:0]   in_byte;
    reg             frame_strobe;
    reg             bip_clear;
    reg  [CH_W-1:0] rd_ch;
    wire [DW-1:0]   out_byte;
    wire [DW-1:0]   out_bip8;
    wire [DW-1:0]   all_bip_or;

    sonet_dxc_xbar #(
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
        .in_byte      (in_byte),
        .frame_strobe (frame_strobe),
        .bip_clear    (bip_clear),
        .rd_ch        (rd_ch),
        .out_byte     (out_byte),
        .out_bip8     (out_bip8),
        .all_bip_or   (all_bip_or)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state
    reg [DW-1:0]   ref_in  [0:N_CH-1];
    reg [CH_W-1:0] ref_map [0:N_CH-1];
    reg [DW-1:0]   ref_out [0:N_CH-1];
    reg [DW-1:0]   ref_bip [0:N_CH-1];
    reg [CH_W-1:0] perm    [0:N_CH-1];

    integer errors;
    integer i, f, idx, j;
    reg [31:0] prng;
    reg [CH_W-1:0] tmp_ch;
    reg [DW-1:0]   exp_or;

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
            in_byte      = {DW{1'b0}};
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
                ref_bip[k] = {DW{1'b0}};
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
            in_byte = val;
            tick();
            in_we   = 1'b0;
            ref_in[ch] = val;
        end
    endtask

    task pulse_frame;
        input clr_bip;
        integer k;
        reg [DW-1:0] sw_byte;
        begin
            frame_strobe = 1'b1;
            bip_clear    = clr_bip;
            tick();
            frame_strobe = 1'b0;
            bip_clear    = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                sw_byte = ref_in[ref_map[k]];
                ref_out[k] = sw_byte;
                if (clr_bip)
                    ref_bip[k] = {DW{1'b0}};
                else
                    ref_bip[k] = ref_bip[k] ^ sw_byte;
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
                ref_bip[k] = {DW{1'b0}};
            end
        end
    endtask

    task verify_all;
        input [127:0] tag;
        integer k;
        begin
            exp_or = {DW{1'b0}};
            for (k = 0; k < N_CH; k = k + 1) begin
                exp_or = exp_or | ref_bip[k];
            end

            for (k = 0; k < N_CH; k = k + 1) begin
                rd_ch = k[CH_W-1:0];
                tick();
                if (out_byte !== ref_out[k]) begin
                    $display("FAIL [%0s] ch=%0d out_byte=%02h expected=%02h",
                             tag, k, out_byte, ref_out[k]);
                    errors = errors + 1;
                end
                if (out_bip8 !== ref_bip[k]) begin
                    $display("FAIL [%0s] ch=%0d out_bip8=%02h expected=%02h",
                             tag, k, out_bip8, ref_bip[k]);
                    errors = errors + 1;
                end
                if (all_bip_or !== exp_or) begin
                    $display("FAIL [%0s] ch=%0d all_bip_or=%02h expected=%02h",
                             tag, k, all_bip_or, exp_or);
                    errors = errors + 1;
                end
            end
        end
    endtask

    initial begin
        errors = 0;
        prng   = 32'h5A17_C39E;

        // Test 1: Reset default identity mapping
        do_reset();
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], (i * 3 + 8'h11) & 8'hFF);
        end
        pulse_frame(1'b0);
        verify_all("rst_ident");

        // Test 2: Explicit identity mapping + multi-frame BIP-8 accumulation + bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], i[CH_W-1:0]);
        end
        for (f = 0; f < 3; f = f + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_prng(prng);
                write_in(i[CH_W-1:0], prng[7:0]);
            end
            pulse_frame(1'b0);
            verify_all("ident_acc");
        end
        // Clear BIP-8 standalone; out_byte must remain intact while BIP-8 zeroes
        pulse_bip_clear();
        verify_all("bip_clr_only");

        // Test 3: Reverse permutation (out[o] = in[63 - o]) + XOR cancellation check
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], (N_CH - 1 - i) & 6'h3F);
            write_in(i[CH_W-1:0], (8'hA5 ^ i[7:0]));
        end
        pulse_frame(1'b0);
        verify_all("rev_f1");
        // Second identical frame cancels BIP-8 back to 0 across all channels
        pulse_frame(1'b0);
        verify_all("rev_f2_zero");
        // Third frame with fresh values
        for (i = 0; i < N_CH; i = i + 1) begin
            prng = next_prng(prng);
            write_in(i[CH_W-1:0], prng[15:8]);
        end
        pulse_frame(1'b0);
        verify_all("rev_f3");

        // Test 4: Multicast (1 ingress -> 64 egress) + simultaneous frame_strobe & bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 6'd27);
            write_in(i[CH_W-1:0], (i[7:0] ^ 8'h5C));
        end
        pulse_frame(1'b0);
        verify_all("mcast27_f1");
        // Change only ingress channel 27 and strobe again
        write_in(6'd27, 8'hE3);
        pulse_frame(1'b0);
        verify_all("mcast27_f2");
        // Multicast from channel 0 with simultaneous bip_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 6'd0);
        end
        write_in(6'd0, 8'h9D);
        pulse_frame(1'b1);
        verify_all("mcast0_clr");

        // Test 5: Random permutations over 10 TDM frames with periodic BIP-8 clear
        for (i = 0; i < N_CH; i = i + 1) begin
            perm[i] = i[CH_W-1:0];
        end

        for (f = 0; f < 10; f = f + 1) begin
            // Fisher-Yates shuffle for a random full permutation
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
                write_in(i[CH_W-1:0], prng[7:0]);
            end
            pulse_frame(f == 5 ? 1'b1 : 1'b0);
            verify_all("rand_perm");
        end

        // Test 6: Random many-to-one multicast over 4 TDM frames
        for (f = 0; f < 4; f = f + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                prng = next_prng(prng);
                write_map(i[CH_W-1:0], prng[5:0]);
                prng = next_prng(prng);
                write_in(i[CH_W-1:0], prng[7:0]);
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
