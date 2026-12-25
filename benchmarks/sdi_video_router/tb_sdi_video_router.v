`timescale 1ns/1ps

module tb_sdi_video_router;
    localparam N_CH = 16;
    localparam CH_W = 4;
    localparam DW   = 10;
    localparam [DW-1:0] CRC_POLY = 10'h233;

    reg             clk;
    reg             rst;
    reg             map_we;
    reg  [CH_W-1:0] map_out_ch;
    reg  [CH_W-1:0] map_in_ch;
    reg             in_we;
    reg  [CH_W-1:0] in_ch;
    reg  [DW-1:0]   in_sample;
    reg             sample_strobe;
    reg             crc_clear;
    reg  [CH_W-1:0] rd_ch;

    wire [DW-1:0]   out_sample;
    wire [DW-1:0]   out_crc10;
    wire            out_trs_flag;
    wire [DW-1:0]   all_crc_or;

    sdi_video_router #(
        .N_CH (N_CH),
        .CH_W (CH_W),
        .DW   (DW)
    ) dut (
        .clk           (clk),
        .rst           (rst),
        .map_we        (map_we),
        .map_out_ch    (map_out_ch),
        .map_in_ch     (map_in_ch),
        .in_we         (in_we),
        .in_ch         (in_ch),
        .in_sample     (in_sample),
        .sample_strobe (sample_strobe),
        .crc_clear     (crc_clear),
        .rd_ch         (rd_ch),
        .out_sample    (out_sample),
        .out_crc10     (out_crc10),
        .out_trs_flag  (out_trs_flag),
        .all_crc_or    (all_crc_or)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference state
    reg [DW-1:0]   g_in  [0:N_CH-1];
    reg [CH_W-1:0] g_map [0:N_CH-1];
    reg [DW-1:0]   g_out [0:N_CH-1];
    reg            g_trs [0:N_CH-1];
    reg [DW-1:0]   g_crc [0:N_CH-1];

    integer errors;
    reg [31:0] rng;

    function [31:0] next_rng;
        input [31:0] s;
        begin
            next_rng = (s * 32'd1664525) + 32'd1013904223;
        end
    endfunction

    task step_clk;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task do_reset;
        integer k;
        begin
            rst           = 1'b1;
            map_we        = 1'b0;
            map_out_ch    = {CH_W{1'b0}};
            map_in_ch     = {CH_W{1'b0}};
            in_we         = 1'b0;
            in_ch         = {CH_W{1'b0}};
            in_sample     = {DW{1'b0}};
            sample_strobe = 1'b0;
            crc_clear     = 1'b0;
            rd_ch         = {CH_W{1'b0}};
            step_clk;
            step_clk;
            rst = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                g_in[k]  = {DW{1'b0}};
                g_map[k] = k[CH_W-1:0];
                g_out[k] = {DW{1'b0}};
                g_trs[k] = 1'b0;
                g_crc[k] = {DW{1'b0}};
            end
        end
    endtask

    task write_in;
        input [CH_W-1:0] ch;
        input [DW-1:0]   val;
        begin
            in_we     = 1'b1;
            in_ch     = ch;
            in_sample = val;
            step_clk;
            in_we     = 1'b0;
            g_in[ch]  = val;
        end
    endtask

    task write_map;
        input [CH_W-1:0] och;
        input [CH_W-1:0] ich;
        begin
            map_we     = 1'b1;
            map_out_ch = och;
            map_in_ch  = ich;
            step_clk;
            map_we     = 1'b0;
            g_map[och] = ich;
        end
    endtask

    task do_strobe;
        input clr;
        integer k;
        reg [DW-1:0] sw;
        begin
            sample_strobe = 1'b1;
            crc_clear     = clr;
            step_clk;
            sample_strobe = 1'b0;
            crc_clear     = 1'b0;

            for (k = 0; k < N_CH; k = k + 1) begin
                sw       = g_in[g_map[k]];
                g_out[k] = sw;
                g_trs[k] = (sw == 10'h3ff) || (sw == 10'h000);
                if (clr) begin
                    g_crc[k] = {DW{1'b0}};
                end else begin
                    g_crc[k] = {g_crc[k][DW-2:0], 1'b0}
                               ^ (g_crc[k][DW-1] ? CRC_POLY : {DW{1'b0}})
                               ^ sw;
                end
            end
        end
    endtask

    task do_crc_clear_only;
        integer k;
        begin
            sample_strobe = 1'b0;
            crc_clear     = 1'b1;
            step_clk;
            crc_clear     = 1'b0;
            for (k = 0; k < N_CH; k = k + 1) begin
                g_crc[k] = {DW{1'b0}};
            end
        end
    endtask

    task verify_all;
        input [8*24-1:0] label;
        integer k;
        reg [DW-1:0] exp_or;
        begin
            exp_or = {DW{1'b0}};
            for (k = 0; k < N_CH; k = k + 1) begin
                exp_or = exp_or | g_crc[k];
            end
            if (all_crc_or !== exp_or) begin
                $display("FAIL [%0s] all_crc_or got=%03x exp=%03x", label, all_crc_or, exp_or);
                errors = errors + 1;
            end

            // Stream all N_CH channels through 2-stage readout pipeline
            for (k = 0; k < N_CH + 1; k = k + 1) begin
                if (k < N_CH) begin
                    rd_ch = k[CH_W-1:0];
                end else begin
                    rd_ch = {CH_W{1'b0}};
                end
                step_clk;
                if (k >= 1) begin
                    if (out_sample !== g_out[k-1] ||
                        out_crc10  !== g_crc[k-1] ||
                        out_trs_flag !== g_trs[k-1]) begin
                        $display("FAIL [%0s] ch=%0d sample=%03x/%03x crc=%03x/%03x trs=%b/%b",
                                 label, k-1,
                                 out_sample, g_out[k-1],
                                 out_crc10,  g_crc[k-1],
                                 out_trs_flag, g_trs[k-1]);
                        errors = errors + 1;
                    end
                end
            end
        end
    endtask

    integer i, p, s, idx;
    reg [CH_W-1:0] perm [0:N_CH-1];
    reg [CH_W-1:0] tmp_ch;
    reg [DW-1:0]   val;

    initial begin
        errors = 0;
        rng    = 32'h5D1_2924;

        // 1. Reset identity test
        do_reset;
        verify_all("post_reset");
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], 10'h040 + (i * 10'd17));
        end
        do_strobe(1'b0);
        verify_all("reset_identity");

        // 2. Reverse permutation test
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], (N_CH - 1 - i));
            write_in(i[CH_W-1:0], 10'h120 + (i * 10'd23));
        end
        do_strobe(1'b0);
        verify_all("reverse_perm");

        // 3. 1-to-16 multicast broadcast test
        for (i = 0; i < N_CH; i = i + 1) begin
            write_map(i[CH_W-1:0], 4'd7);
        end
        write_in(4'd7, 10'h2a5);
        do_strobe(1'b0);
        verify_all("multicast_1to16");

        // 4. TRS sync word flags (10'h3ff, 10'h000, and non-TRS words)
        do_reset;
        write_in(4'd0,  10'h3ff); // TRS all-1
        write_in(4'd1,  10'h000); // TRS all-0
        write_in(4'd2,  10'h3fe); // non-TRS near 3FF
        write_in(4'd3,  10'h001); // non-TRS near 000
        write_in(4'd4,  10'h200); // MSB set only
        write_in(4'd5,  10'h1ff); // all except MSB
        write_in(4'd6,  10'h3ff); // TRS all-1
        write_in(4'd7,  10'h000); // TRS all-0
        write_in(4'd8,  10'h004); // SMPTE min active
        write_in(4'd9,  10'h3fb); // SMPTE max active
        write_in(4'd10, 10'h155);
        write_in(4'd11, 10'h2aa);
        write_in(4'd12, 10'h3ff); // TRS all-1
        write_in(4'd13, 10'h000); // TRS all-0
        write_in(4'd14, 10'h233);
        write_in(4'd15, 10'h1cc);
        do_strobe(1'b0);
        verify_all("trs_sync_flags");

        // 5. Multi-sample CRC-10 accumulation and standalone crc_clear
        for (s = 0; s < 8; s = s + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                rng = next_rng(rng);
                write_in(i[CH_W-1:0], rng[25:16]);
            end
            do_strobe(1'b0);
            verify_all("crc_accum");
        end
        do_crc_clear_only;
        verify_all("crc_clear_only");

        // 6. Simultaneous sample_strobe + crc_clear
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], 10'h310 + i[DW-1:0]);
        end
        do_strobe(1'b0);
        verify_all("pre_simul_clear");

        for (i = 0; i < N_CH; i = i + 1) begin
            if (i == 0)      write_in(i[CH_W-1:0], 10'h3ff);
            else if (i == 1) write_in(i[CH_W-1:0], 10'h000);
            else             write_in(i[CH_W-1:0], 10'h105 + (i * 10'd11));
        end
        do_strobe(1'b1);
        verify_all("simul_strobe_clr");

        // Follow-up strobe after simultaneous clear verifies CRC resumes from 0
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[CH_W-1:0], 10'h080 + (i * 10'd9));
        end
        do_strobe(1'b0);
        verify_all("post_simul_clear");

        // 7. 15 random permutations vs golden reference
        for (p = 0; p < 15; p = p + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                perm[i] = i[CH_W-1:0];
            end
            for (i = N_CH - 1; i > 0; i = i - 1) begin
                rng = next_rng(rng);
                idx = rng[15:8] % (i + 1);
                tmp_ch    = perm[i];
                perm[i]   = perm[idx];
                perm[idx] = tmp_ch;
            end
            for (i = 0; i < N_CH; i = i + 1) begin
                write_map(i[CH_W-1:0], perm[i]);
                rng = next_rng(rng);
                if (rng[7:4] == 4'h0)      val = 10'h3ff;
                else if (rng[7:4] == 4'h1) val = 10'h000;
                else                       val = rng[25:16];
                write_in(i[CH_W-1:0], val);
            end
            do_strobe(1'b0);
            verify_all("random_perm");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL (%0d errors)", errors);
            $fatal(1);
        end
        $finish;
    end
endmodule
