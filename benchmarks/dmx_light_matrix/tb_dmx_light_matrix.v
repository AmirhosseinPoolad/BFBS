module tb_dmx_light_matrix;

    localparam N_CH = 16;
    localparam CH_W = 4;
    localparam W    = 6;

    reg             clk;
    reg             rst_n;

    reg             cue_we;
    reg             cue_bank;
    reg  [CH_W-1:0] cue_idx;
    reg  [W-1:0]    cue_val;

    reg             ctrl_we;
    reg  [W-1:0]    xfade_a;
    reg  [W-1:0]    xfade_b;
    reg  [W-1:0]    grand_master;
    reg             blackout;

    reg             patch_we;
    reg  [CH_W-1:0] patch_fix;
    reg  [CH_W-1:0] patch_src_a;
    reg  [CH_W-1:0] patch_src_b;
    reg  [W-1:0]    patch_dim;

    reg             frame_strobe;
    reg  [CH_W-1:0] rd_fix;
    wire            out_valid;
    wire            any_clip;
    wire [W-1:0]    rd_lvl;
    wire            rd_clip;

    dmx_light_matrix #(
        .N_CH(N_CH),
        .CH_W(CH_W),
        .W(W)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .cue_we(cue_we),
        .cue_bank(cue_bank),
        .cue_idx(cue_idx),
        .cue_val(cue_val),
        .ctrl_we(ctrl_we),
        .xfade_a(xfade_a),
        .xfade_b(xfade_b),
        .grand_master(grand_master),
        .blackout(blackout),
        .patch_we(patch_we),
        .patch_fix(patch_fix),
        .patch_src_a(patch_src_a),
        .patch_src_b(patch_src_b),
        .patch_dim(patch_dim),
        .frame_strobe(frame_strobe),
        .rd_fix(rd_fix),
        .out_valid(out_valid),
        .any_clip(any_clip),
        .rd_lvl(rd_lvl),
        .rd_clip(rd_clip)
    );

    // 10ns clock period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model state
    reg [W-1:0]    g_cue_a [0:N_CH-1];
    reg [W-1:0]    g_cue_b [0:N_CH-1];
    reg [CH_W-1:0] g_src_a [0:N_CH-1];
    reg [CH_W-1:0] g_src_b [0:N_CH-1];
    reg [W-1:0]    g_dim   [0:N_CH-1];
    reg [W-1:0]    g_xa;
    reg [W-1:0]    g_xb;
    reg [W-1:0]    g_gm;
    reg            g_bo;
    reg [W-1:0]    g_out   [0:N_CH-1];
    reg            g_clip  [0:N_CH-1];
    reg            g_any_clip;

    integer errors;
    integer i;
    integer trial;
    reg [31:0] rng;

    function [31:0] next_rng;
        input [31:0] s;
        begin
            next_rng = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
        end
    endfunction

    task golden_reset;
        integer idx;
        begin
            g_xa       = 6'd63;
            g_xb       = 6'd0;
            g_gm       = 6'd63;
            g_bo       = 1'b0;
            g_any_clip = 1'b0;
            for (idx = 0; idx < N_CH; idx = idx + 1) begin
                g_cue_a[idx] = 6'd0;
                g_cue_b[idx] = 6'd0;
                g_src_a[idx] = idx[CH_W-1:0];
                g_src_b[idx] = idx[CH_W-1:0];
                g_dim[idx]   = 6'd63;
                g_out[idx]   = 6'd0;
                g_clip[idx]  = 1'b0;
            end
        end
    endtask

    task golden_eval;
        integer f;
        integer sa_val, sb_val, sum_val, mix_val, lvl_val;
        reg clp;
        begin
            g_any_clip = 1'b0;
            for (f = 0; f < N_CH; f = f + 1) begin
                sa_val  = g_cue_a[g_src_a[f]];
                sb_val  = g_cue_b[g_src_b[f]];
                sum_val = sa_val * g_xa + sb_val * g_xb;
                mix_val = sum_val >> W;
                clp     = (mix_val > 63) ? 1'b1 : 1'b0;
                lvl_val = clp ? 63 : mix_val;
                if (lvl_val > g_dim[f])
                    lvl_val = g_dim[f];
                if (lvl_val > g_gm)
                    lvl_val = g_gm;
                if (g_bo) begin
                    g_out[f]  = 6'd0;
                    g_clip[f] = 1'b0;
                end else begin
                    g_out[f]  = lvl_val[W-1:0];
                    g_clip[f] = clp;
                    if (clp)
                        g_any_clip = 1'b1;
                end
            end
        end
    endtask

    task do_reset;
        begin
            rst_n        = 1'b0;
            cue_we       = 1'b0;
            cue_bank     = 1'b0;
            cue_idx      = 4'd0;
            cue_val      = 6'd0;
            ctrl_we      = 1'b0;
            xfade_a      = 6'd0;
            xfade_b      = 6'd0;
            grand_master = 6'd0;
            blackout     = 1'b0;
            patch_we     = 1'b0;
            patch_fix    = 4'd0;
            patch_src_a  = 4'd0;
            patch_src_b  = 4'd0;
            patch_dim    = 6'd0;
            frame_strobe = 1'b0;
            rd_fix       = 4'd0;
            golden_reset;
            repeat (3) @(posedge clk);
            #1;
            if (out_valid !== 1'b0 || any_clip !== 1'b0 || rd_lvl !== 6'd0 || rd_clip !== 1'b0) begin
                $display("FAIL: reset outputs invalid: out_valid=%b any_clip=%b rd_lvl=%0d rd_clip=%b",
                         out_valid, any_clip, rd_lvl, rd_clip);
                errors = errors + 1;
            end
            @(negedge clk);
            rst_n = 1'b1;
            @(posedge clk);
        end
    endtask

    task load_cue;
        input            bank;
        input [CH_W-1:0] idx;
        input [W-1:0]    val;
        begin
            @(negedge clk);
            cue_we   = 1'b1;
            cue_bank = bank;
            cue_idx  = idx;
            cue_val  = val;
            @(posedge clk);
            if (!bank)
                g_cue_a[idx] = val;
            else
                g_cue_b[idx] = val;
            @(negedge clk);
            cue_we = 1'b0;
        end
    endtask

    task set_ctrl;
        input [W-1:0] xa;
        input [W-1:0] xb;
        input [W-1:0] gm;
        input         bo;
        begin
            @(negedge clk);
            ctrl_we      = 1'b1;
            xfade_a      = xa;
            xfade_b      = xb;
            grand_master = gm;
            blackout     = bo;
            @(posedge clk);
            g_xa = xa;
            g_xb = xb;
            g_gm = gm;
            g_bo = bo;
            @(negedge clk);
            ctrl_we = 1'b0;
        end
    endtask

    task set_patch;
        input [CH_W-1:0] fix;
        input [CH_W-1:0] sa;
        input [CH_W-1:0] sb;
        input [W-1:0]    dim;
        begin
            @(negedge clk);
            patch_we    = 1'b1;
            patch_fix   = fix;
            patch_src_a = sa;
            patch_src_b = sb;
            patch_dim   = dim;
            @(posedge clk);
            g_src_a[fix] = sa;
            g_src_b[fix] = sb;
            g_dim[fix]   = dim;
            @(negedge clk);
            patch_we = 1'b0;
        end
    endtask

    task check_all_fixtures;
        input [8*24-1:0] tag;
        integer f;
        begin
            for (f = 0; f < N_CH; f = f + 1) begin
                @(negedge clk);
                rd_fix = f[CH_W-1:0];
                @(posedge clk);
                #1;
                if (rd_lvl !== g_out[f] || rd_clip !== g_clip[f]) begin
                    $display("FAIL [%0s] fix=%0d: got lvl=%0d clip=%b, exp lvl=%0d clip=%b",
                             tag, f, rd_lvl, rd_clip, g_out[f], g_clip[f]);
                    errors = errors + 1;
                end
            end
        end
    endtask

    task run_frame_and_check;
        input [8*24-1:0] tag;
        begin
            @(negedge clk);
            frame_strobe = 1'b1;
            golden_eval;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: out_valid not asserted after frame_strobe", tag);
                errors = errors + 1;
            end
            if (any_clip !== g_any_clip) begin
                $display("FAIL [%0s]: any_clip=%b, exp=%b", tag, any_clip, g_any_clip);
                errors = errors + 1;
            end
            @(negedge clk);
            frame_strobe = 1'b0;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: out_valid did not deassert", tag);
                errors = errors + 1;
            end
            check_all_fixtures(tag);
        end
    endtask

    initial begin
        errors = 0;
        rng    = 32'hCAFE_BABE;

        // 1. Reset verification & default identity routing / full Cue-A config
        do_reset;
        check_all_fixtures("post_reset");

        for (i = 0; i < N_CH; i = i + 1) begin
            load_cue(1'b0, i[CH_W-1:0], (i * 4) & 6'h3F);
            load_cue(1'b1, i[CH_W-1:0], (63 - i * 3) & 6'h3F);
        end
        run_frame_and_check("default_cue_a_100");

        // 2. 0% Cue-A / 100% Cue-B, then 50%/50% crossfade on identity patch
        set_ctrl(6'd0, 6'd63, 6'd63, 1'b0);
        run_frame_and_check("identity_cue_b_100");

        set_ctrl(6'd32, 6'd32, 6'd63, 1'b0);
        run_frame_and_check("identity_xfade_50_50");

        // 3. Reverse routing for Cue-A, shifted routing for Cue-B
        for (i = 0; i < N_CH; i = i + 1) begin
            set_patch(i[CH_W-1:0], (15 - i) & 4'hF, (i + 5) & 4'hF, 6'd63);
        end
        set_ctrl(6'd48, 6'd16, 6'd63, 1'b0);
        run_frame_and_check("reverse_shifted_75_25");

        // 4. Multicast routing (broadcast single Cue-A ch3 and Cue-B ch11) + per-fixture dimmer topset
        for (i = 0; i < N_CH; i = i + 1) begin
            set_patch(i[CH_W-1:0], 4'd3, 4'd11, (i * 4 + 3) & 6'h3F);
        end
        set_ctrl(6'd32, 6'd32, 6'd63, 1'b0);
        run_frame_and_check("multicast_patch_dim");

        // 5. Grand-master ceiling below per-fixture limits
        set_ctrl(6'd32, 6'd32, 6'd20, 1'b0);
        run_frame_and_check("grand_master_cap");

        // 6. Exact saturation / clip boundary tests
        // Test A: mix = (63*33 + 63*32) >> 6 = 4095 >> 6 = 63 -> NO clip
        for (i = 0; i < N_CH; i = i + 1) begin
            load_cue(1'b0, i[CH_W-1:0], 6'd63);
            load_cue(1'b1, i[CH_W-1:0], 6'd63);
            set_patch(i[CH_W-1:0], i[CH_W-1:0], i[CH_W-1:0], 6'd63);
        end
        set_ctrl(6'd33, 6'd32, 6'd63, 1'b0);
        run_frame_and_check("boundary_mix_63_noclip");
        if (any_clip !== 1'b0) begin
            $display("FAIL [boundary_mix_63_noclip]: expected any_clip=0");
            errors = errors + 1;
        end

        // Test B: mix = (63*33 + 63*33) >> 6 = 4158 >> 6 = 64 -> CLIP!
        // Keep only fixture 7 at full inputs so single-fixture clip sets any_clip=1
        for (i = 0; i < N_CH; i = i + 1) begin
            load_cue(1'b0, i[CH_W-1:0], (i == 7) ? 6'd63 : 6'd20);
            load_cue(1'b1, i[CH_W-1:0], (i == 7) ? 6'd63 : 6'd20);
        end
        // Also test fixture 7 capped by patch_dim=50 while clipping (>63)
        set_patch(4'd7, 4'd7, 4'd7, 6'd50);
        set_ctrl(6'd33, 6'd33, 6'd63, 1'b0);
        run_frame_and_check("boundary_mix_64_clip");
        if (any_clip !== 1'b1) begin
            $display("FAIL [boundary_mix_64_clip]: expected any_clip=1");
            errors = errors + 1;
        end

        // 7. Blackout override (forces outputs and clip flags to 0) and recovery
        set_ctrl(6'd33, 6'd33, 6'd63, 1'b1);
        run_frame_and_check("blackout_active");
        if (any_clip !== 1'b0) begin
            $display("FAIL [blackout_active]: expected any_clip=0 under blackout");
            errors = errors + 1;
        end

        set_ctrl(6'd33, 6'd33, 6'd63, 1'b0);
        run_frame_and_check("blackout_release");
        if (any_clip !== 1'b1) begin
            $display("FAIL [blackout_release]: expected any_clip=1 after blackout release");
            errors = errors + 1;
        end

        // 8. Back-to-back streaming frames with concurrent crossfade updates
        for (i = 0; i < N_CH; i = i + 1) begin
            load_cue(1'b0, i[CH_W-1:0], (i * 3 + 10) & 6'h3F);
            load_cue(1'b1, i[CH_W-1:0], (60 - i * 2) & 6'h3F);
            set_patch(i[CH_W-1:0], i[CH_W-1:0], (15 - i) & 4'hF, 6'd63);
        end
        set_ctrl(6'd60, 6'd4, 6'd63, 1'b0);

        for (trial = 0; trial < 6; trial = trial + 1) begin
            @(negedge clk);
            frame_strobe = 1'b1;
            ctrl_we      = 1'b1;
            xfade_a      = (60 - trial * 10) & 6'h3F;
            xfade_b      = (4  + trial * 12) & 6'h3F;
            grand_master = 6'd63;
            blackout     = 1'b0;
            // Strobe uses currently latched control regs; ctrl_we takes effect next cycle
            golden_eval;
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1 || any_clip !== g_any_clip) begin
                $display("FAIL [stream_%0d]: out_valid=%b any_clip=%b exp_clip=%b",
                         trial, out_valid, any_clip, g_any_clip);
                errors = errors + 1;
            end
            g_xa = xfade_a;
            g_xb = xfade_b;
            g_gm = grand_master;
            g_bo = blackout;
        end
        @(negedge clk);
        frame_strobe = 1'b0;
        ctrl_we      = 1'b0;
        @(posedge clk);
        #1;
        if (out_valid !== 1'b0) begin
            $display("FAIL [stream_end]: out_valid did not drop");
            errors = errors + 1;
        end
        check_all_fixtures("stream_final");

        // 9. 30 randomized trials against exact golden model
        for (trial = 0; trial < 30; trial = trial + 1) begin
            for (i = 0; i < N_CH; i = i + 1) begin
                rng = next_rng(rng);
                load_cue(1'b0, i[CH_W-1:0], rng[5:0]);
                rng = next_rng(rng);
                load_cue(1'b1, i[CH_W-1:0], rng[5:0]);
                rng = next_rng(rng);
                set_patch(i[CH_W-1:0], rng[3:0], rng[7:4], rng[13:8]);
            end
            rng = next_rng(rng);
            set_ctrl(rng[5:0], rng[11:6], rng[17:12], (rng[21:18] == 4'd0));
            run_frame_and_check("random_trial");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end

endmodule
