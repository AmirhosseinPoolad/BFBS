`timescale 1ns/1ps

module tb_midi_arp_router;
    localparam integer N_CH      = 16;
    localparam integer CH_W      = 4;
    localparam integer NOTE_W    = 7;
    localparam integer LUT_DEPTH = 2048;
    localparam integer LUT_W     = 11;

    reg                clk;
    reg                rst_n;
    reg  [CH_W-1:0]    ch_sel;

    reg                in_we;
    reg  [NOTE_W-1:0]  in_note_d;
    reg  [NOTE_W-1:0]  in_vel_d;

    reg                cfg_we;
    reg  [CH_W-1:0]    cfg_src_ch;
    reg  [4:0]         cfg_transpose;
    reg                cfg_mute;
    reg  [3:0]         cfg_curve;

    reg                lut_we;
    reg  [LUT_W-1:0]   lut_addr;
    reg  [7:0]         lut_data;

    reg                tick_strobe;
    reg                arp_advance;

    wire [NOTE_W-1:0]  rd_note;
    wire [7:0]         rd_vel;
    wire               rd_active;
    wire               any_active;
    wire               out_valid;

    midi_arp_router #(
        .N_CH      (N_CH),
        .CH_W      (CH_W),
        .NOTE_W    (NOTE_W),
        .LUT_DEPTH (LUT_DEPTH),
        .LUT_W     (LUT_W)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .ch_sel        (ch_sel),
        .in_we         (in_we),
        .in_note_d     (in_note_d),
        .in_vel_d      (in_vel_d),
        .cfg_we        (cfg_we),
        .cfg_src_ch    (cfg_src_ch),
        .cfg_transpose (cfg_transpose),
        .cfg_mute      (cfg_mute),
        .cfg_curve     (cfg_curve),
        .lut_we        (lut_we),
        .lut_addr      (lut_addr),
        .lut_data      (lut_data),
        .tick_strobe   (tick_strobe),
        .arp_advance   (arp_advance),
        .rd_note       (rd_note),
        .rd_vel        (rd_vel),
        .rd_active     (rd_active),
        .any_active    (any_active),
        .out_valid     (out_valid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden reference model state
    reg [6:0]  g_in_note    [0:N_CH-1];
    reg [6:0]  g_in_vel     [0:N_CH-1];
    reg [3:0]  g_src_ch     [0:N_CH-1];
    reg [4:0]  g_transpose  [0:N_CH-1];
    reg        g_mute       [0:N_CH-1];
    reg [3:0]  g_curve      [0:N_CH-1];
    reg [7:0]  g_curve_mem  [0:N_CH*LUT_DEPTH-1];
    reg [2:0]  g_arp_step;

    // Expected outputs for last tick
    reg [6:0]  exp_note     [0:N_CH-1];
    reg [7:0]  exp_vel      [0:N_CH-1];
    reg        exp_active   [0:N_CH-1];
    reg        exp_any_active;

    integer errors;
    integer i, j, t;
    reg [31:0] prng;

    function [31:0] next_rand;
        input [31:0] s;
        reg   [31:0] x;
        begin
            x = s ^ (s << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            next_rand = x;
        end
    endfunction

    function [3:0] arp_lut;
        input [2:0] st;
        begin
            case (st)
                3'd0: arp_lut = 4'd0;
                3'd1: arp_lut = 4'd2;
                3'd2: arp_lut = 4'd4;
                3'd3: arp_lut = 4'd5;
                3'd4: arp_lut = 4'd7;
                3'd5: arp_lut = 4'd9;
                3'd6: arp_lut = 4'd11;
                default: arp_lut = 4'd12;
            endcase
        end
    endfunction

    function [6:0] calc_note;
        input [6:0] base_note;
        input [4:0] trans;
        input [3:0] arp_off;
        integer     t_signed;
        integer     sum;
        begin
            if (trans[4])
                t_signed = -32 + trans;
            else
                t_signed = trans;
            sum = base_note + t_signed + arp_off;
            if (sum < 0)
                calc_note = 7'd0;
            else if (sum > 127)
                calc_note = 7'd127;
            else
                calc_note = sum[6:0];
        end
    endfunction

    task clear_golden_state;
        integer k;
        begin
            g_arp_step = 3'd0;
            for (k = 0; k < N_CH; k = k + 1) begin
                g_in_note[k]   = 7'd0;
                g_in_vel[k]    = 7'd0;
                g_src_ch[k]    = k[3:0];
                g_transpose[k] = 5'd0;
                g_mute[k]      = 1'b0;
                g_curve[k]     = 4'd0;
            end
        end
    endtask

    task apply_reset;
        begin
            rst_n         = 1'b0;
            ch_sel        = 4'd0;
            in_we         = 1'b0;
            in_note_d     = 7'd0;
            in_vel_d      = 7'd0;
            cfg_we        = 1'b0;
            cfg_src_ch    = 4'd0;
            cfg_transpose = 5'd0;
            cfg_mute      = 1'b0;
            cfg_curve     = 4'd0;
            lut_we        = 1'b0;
            lut_addr      = 11'd0;
            lut_data      = 8'd0;
            tick_strobe   = 1'b0;
            arp_advance   = 1'b0;
            clear_golden_state;
            repeat (3) @(posedge clk);
            #1;
            rst_n = 1'b1;
            @(posedge clk);
            #1;
        end
    endtask

    task write_in;
        input [3:0] ch;
        input [6:0] note;
        input [6:0] vel;
        begin
            @(negedge clk);
            ch_sel    = ch;
            in_note_d = note;
            in_vel_d  = vel;
            in_we     = 1'b1;
            @(posedge clk);
            #1;
            in_we     = 1'b0;
            g_in_note[ch] = note;
            g_in_vel[ch]  = vel;
        end
    endtask

    task write_cfg;
        input [3:0] ch;
        input [3:0] src;
        input [4:0] trans;
        input       mute;
        input [3:0] curve;
        begin
            @(negedge clk);
            ch_sel        = ch;
            cfg_src_ch    = src;
            cfg_transpose = trans;
            cfg_mute      = mute;
            cfg_curve     = curve;
            cfg_we        = 1'b1;
            @(posedge clk);
            #1;
            cfg_we         = 1'b0;
            g_src_ch[ch]    = src;
            g_transpose[ch] = trans;
            g_mute[ch]      = mute;
            g_curve[ch]     = curve;
        end
    endtask

    task write_lut;
        input [3:0]  ch;
        input [10:0] addr;
        input [7:0]  val;
        begin
            @(negedge clk);
            ch_sel   = ch;
            lut_addr = addr;
            lut_data = val;
            lut_we   = 1'b1;
            @(posedge clk);
            #1;
            lut_we   = 1'b0;
            g_curve_mem[ch * LUT_DEPTH + addr] = val;
        end
    endtask

    task pulse_arp_advance;
        begin
            @(negedge clk);
            arp_advance = 1'b1;
            @(posedge clk);
            #1;
            arp_advance = 1'b0;
            g_arp_step  = g_arp_step + 3'd1;
        end
    endtask

    task compute_golden_tick;
        input [2:0] step_for_tick;
        integer c;
        reg [3:0]  s_ch;
        reg [6:0]  s_vel;
        reg [10:0] l_addr;
        reg [7:0]  m_vel;
        begin
            exp_any_active = 1'b0;
            for (c = 0; c < N_CH; c = c + 1) begin
                s_ch = g_src_ch[c];
                exp_note[c] = calc_note(g_in_note[s_ch], g_transpose[c], arp_lut(step_for_tick));
                s_vel = g_mute[c] ? 7'd0 : g_in_vel[s_ch];
                l_addr = {g_curve[c], s_vel};
                m_vel = g_curve_mem[c * LUT_DEPTH + l_addr];
                if (g_mute[c]) begin
                    exp_vel[c]    = 8'd0;
                    exp_active[c] = 1'b0;
                end else begin
                    exp_vel[c]    = m_vel;
                    exp_active[c] = (m_vel != 8'd0);
                end
                if (exp_active[c]) begin
                    exp_any_active = 1'b1;
                end
            end
        end
    endtask

    task run_tick_and_check;
        input [127:0] tag;
        integer c;
        begin
            compute_golden_tick(g_arp_step);

            // Cycle 0: assert tick_strobe
            @(negedge clk);
            ch_sel      = 4'd0;
            tick_strobe = 1'b1;
            @(posedge clk);
            #1;
            tick_strobe = 1'b0;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: out_valid asserted too early at cycle 1", tag);
                errors = errors + 1;
            end

            // Cycle 1: Stage 2 executes
            @(posedge clk);
            #1;
            if (out_valid !== 1'b0) begin
                $display("FAIL [%0s]: out_valid asserted too early at cycle 2", tag);
                errors = errors + 1;
            end

            // Cycle 2: Stage 3 registers outputs (ch_sel == 0 already presented)
            @(posedge clk);
            #1;
            if (out_valid !== 1'b1) begin
                $display("FAIL [%0s]: out_valid not asserted at cycle 3 (got %b)", tag, out_valid);
                errors = errors + 1;
            end
            if (any_active !== exp_any_active) begin
                $display("FAIL [%0s]: any_active mismatch exp=%b got=%b", tag, exp_any_active, any_active);
                errors = errors + 1;
            end

            // Verify channel 0 immediately on out_valid cycle
            if (rd_note !== exp_note[0] || rd_vel !== exp_vel[0] || rd_active !== exp_active[0]) begin
                $display("FAIL [%0s] ch0: exp=(note=%0d vel=%0d act=%b) got=(note=%0d vel=%0d act=%b)",
                         tag, exp_note[0], exp_vel[0], exp_active[0], rd_note, rd_vel, rd_active);
                errors = errors + 1;
            end

            // Sweep remaining channels 1..15
            for (c = 1; c < N_CH; c = c + 1) begin
                @(negedge clk);
                ch_sel = c[3:0];
                @(posedge clk);
                #1;
                if (out_valid !== 1'b0) begin
                    $display("FAIL [%0s] ch%0d: out_valid stuck high", tag, c);
                    errors = errors + 1;
                end
                if (rd_note !== exp_note[c] || rd_vel !== exp_vel[c] || rd_active !== exp_active[c]) begin
                    $display("FAIL [%0s] ch%0d: exp=(note=%0d vel=%0d act=%b) got=(note=%0d vel=%0d act=%b)",
                             tag, c, exp_note[c], exp_vel[c], exp_active[c], rd_note, rd_vel, rd_active);
                    errors = errors + 1;
                end
                if (any_active !== exp_any_active) begin
                    $display("FAIL [%0s] ch%0d: any_active changed during readout exp=%b got=%b",
                             tag, c, exp_any_active, any_active);
                    errors = errors + 1;
                end
            end
        end
    endtask

    // Streaming test expected FIFOs (latency 3)
    reg [6:0] s_exp_note [0:7];
    reg [7:0] s_exp_vel  [0:7];
    reg       s_exp_act  [0:7];
    reg       s_exp_any  [0:7];

    // Variables for random trials
    reg [3:0] r_src;
    reg [4:0] r_trans;
    reg       r_mute;
    reg [3:0] r_curve;
    reg [6:0] r_note;
    reg [6:0] r_vel;
    reg [7:0] r_lval;
    integer   r_adv;

    initial begin
        errors = 0;
        prng   = 32'hA5C3_19F7;
        for (i = 0; i < N_CH * LUT_DEPTH; i = i + 1) begin
            g_curve_mem[i] = 8'd0;
        end

        // -----------------------------------------------------------------
        // 1. Reset test (before any BRAM init: verify clean 0, no X)
        // -----------------------------------------------------------------
        apply_reset;
        if (out_valid !== 1'b0 || any_active !== 1'b0) begin
            $display("FAIL [reset]: out_valid=%b any_active=%b", out_valid, any_active);
            errors = errors + 1;
        end
        for (i = 0; i < N_CH; i = i + 1) begin
            @(negedge clk);
            ch_sel = i[3:0];
            @(posedge clk);
            #1;
            if (rd_note !== 7'd0 || rd_vel !== 8'd0 || rd_active !== 1'b0 || any_active !== 1'b0) begin
                $display("FAIL [reset] ch%0d: note=%b vel=%b act=%b any=%b",
                         i, rd_note, rd_vel, rd_active, any_active);
                errors = errors + 1;
            end
        end

        // Initialize bank 0 of every channel with a distinct linear-scaled velocity curve:
        // vel 0 -> 0; vel v -> ((v * 2) + ch) & 8'hFF (avoiding 0 for v > 0)
        for (i = 0; i < N_CH; i = i + 1) begin
            write_lut(i[3:0], {4'd0, 7'd0}, 8'd0);
            for (j = 1; j < 128; j = j + 1) begin
                r_lval = ((j * 2 + i) % 255) + 1;
                write_lut(i[3:0], {4'd0, j[6:0]}, r_lval);
            end
        end

        // -----------------------------------------------------------------
        // 2. Identity routing (post-reset default src_ch = ch)
        // -----------------------------------------------------------------
        for (i = 0; i < N_CH; i = i + 1) begin
            write_in(i[3:0], 7'd36 + i[6:0] * 7'd3, 7'd10 + i[6:0] * 7'd7);
        end
        run_tick_and_check("identity");

        // -----------------------------------------------------------------
        // 3. Unicast reverse permutation (o -> 15 - o) & cyclic shift
        // -----------------------------------------------------------------
        for (i = 0; i < N_CH; i = i + 1) begin
            write_cfg(i[3:0], 4'd15 - i[3:0], 5'd0, 1'b0, 4'd0);
        end
        run_tick_and_check("reverse_perm");

        for (i = 0; i < N_CH; i = i + 1) begin
            write_cfg(i[3:0], (i[3:0] + 4'd5), 5'd0, 1'b0, 4'd0);
        end
        run_tick_and_check("cyclic_shift");

        // -----------------------------------------------------------------
        // 4. 1-to-16 broadcast multicast with distinct per-channel transpose
        // -----------------------------------------------------------------
        write_in(4'd7, 7'd60, 7'd100);
        for (i = 0; i < N_CH; i = i + 1) begin
            // transpose from -8 to +7 across channels 0..15
            r_trans = (i - 8);
            write_cfg(i[3:0], 4'd7, r_trans, 1'b0, 4'd0);
        end
        run_tick_and_check("multicast_1to16");

        // -----------------------------------------------------------------
        // 5. Positive & negative transpose + 0 / 127 clamping boundaries
        // -----------------------------------------------------------------
        // Setup specific boundary notes on input channels 0..15
        write_in(4'd0,  7'd0,   7'd64); // 0 + (-16) -> clamp 0
        write_in(4'd1,  7'd15,  7'd64); // 15 + (-16) -> clamp 0
        write_in(4'd2,  7'd16,  7'd64); // 16 + (-16) -> exact 0
        write_in(4'd3,  7'd17,  7'd64); // 17 + (-16) -> 1
        write_in(4'd4,  7'd1,   7'd64); // 1 + (-2) -> clamp 0
        write_in(4'd5,  7'd60,  7'd64); // 60 + (-12) -> 48
        write_in(4'd6,  7'd60,  7'd64); // 60 + (+12) -> 72
        write_in(4'd7,  7'd111, 7'd64); // 111 + (+15) -> 126
        write_in(4'd8,  7'd112, 7'd64); // 112 + (+15) -> exact 127
        write_in(4'd9,  7'd113, 7'd64); // 113 + (+15) -> clamp 127
        write_in(4'd10, 7'd126, 7'd64); // 126 + (+2) -> clamp 127
        write_in(4'd11, 7'd127, 7'd64); // 127 + (+15) -> clamp 127
        write_in(4'd12, 7'd127, 7'd64); // 127 + (-1) -> 126
        write_in(4'd13, 7'd0,   7'd64); // 0 + (0) -> 0
        write_in(4'd14, 7'd127, 7'd64); // 127 + (0) -> 127
        write_in(4'd15, 7'd50,  7'd64); // 50 + (-16) -> 34

        write_cfg(4'd0,  4'd0,  5'h10, 1'b0, 4'd0); // -16
        write_cfg(4'd1,  4'd1,  5'h10, 1'b0, 4'd0); // -16
        write_cfg(4'd2,  4'd2,  5'h10, 1'b0, 4'd0); // -16
        write_cfg(4'd3,  4'd3,  5'h10, 1'b0, 4'd0); // -16
        write_cfg(4'd4,  4'd4,  5'h1E, 1'b0, 4'd0); // -2
        write_cfg(4'd5,  4'd5,  5'h14, 1'b0, 4'd0); // -12
        write_cfg(4'd6,  4'd6,  5'h0C, 1'b0, 4'd0); // +12
        write_cfg(4'd7,  4'd7,  5'h0F, 1'b0, 4'd0); // +15
        write_cfg(4'd8,  4'd8,  5'h0F, 1'b0, 4'd0); // +15
        write_cfg(4'd9,  4'd9,  5'h0F, 1'b0, 4'd0); // +15
        write_cfg(4'd10, 4'd10, 5'h02, 1'b0, 4'd0); // +2
        write_cfg(4'd11, 4'd11, 5'h0F, 1'b0, 4'd0); // +15
        write_cfg(4'd12, 4'd12, 5'h1F, 1'b0, 4'd0); // -1
        write_cfg(4'd13, 4'd13, 5'h00, 1'b0, 4'd0); // 0
        write_cfg(4'd14, 4'd14, 5'h00, 1'b0, 4'd0); // 0
        write_cfg(4'd15, 4'd15, 5'h10, 1'b0, 4'd0); // -16
        run_tick_and_check("clamp_bounds");

        // -----------------------------------------------------------------
        // 6. Full 8-step arpeggiator sweep + wrap-around (including clamps)
        // -----------------------------------------------------------------
        for (t = 1; t <= 9; t = t + 1) begin
            pulse_arp_advance;
            run_tick_and_check("arp_step");
        end
        // Reset arp_step cleanly back to 0 via 7 more advances (9+7=16 -> 0)
        repeat (7) pulse_arp_advance;

        // -----------------------------------------------------------------
        // 7. Mute gating, non-zero LUT[0] immunity, rd_active & any_active
        // -----------------------------------------------------------------
        // Put non-zero data at vel=0 in bank 1 on all channels to prove mute overrides BRAM
        for (i = 0; i < N_CH; i = i + 1) begin
            write_lut(i[3:0], {4'd1, 7'd0},  8'hA5);
            write_lut(i[3:0], {4'd1, 7'd80}, 8'h5A + i[7:0]);
            write_in(i[3:0], 7'd60 + i[6:0], 7'd80);
            write_cfg(i[3:0], i[3:0], 5'd0, 1'b1, 4'd1); // all muted!
        end
        run_tick_and_check("all_muted");

        // Unmute single channel 11 only -> any_active must be 1, only ch11 active
        write_cfg(4'd11, 4'd11, 5'd0, 1'b0, 4'd1);
        run_tick_and_check("single_unmute");

        // Unmute channel 11 with LUT entry mapped to 0 -> active=0, any_active=0
        write_lut(4'd11, {4'd1, 7'd80}, 8'd0);
        run_tick_and_check("zero_lut_vel");

        // -----------------------------------------------------------------
        // 8. Per-channel multi-bank BRAM isolation & curve bank switching
        // -----------------------------------------------------------------
        for (i = 0; i < N_CH; i = i + 1) begin
            // Write distinct values into bank = i (banks 0..15) and bank = 15-i
            write_lut(i[3:0], {i[3:0],         7'd77}, 8'h10 + i[7:0]);
            write_lut(i[3:0], {(4'd15 - i[3:0]), 7'd77}, 8'h80 + i[7:0]);
            write_in(i[3:0], 7'd48 + i[6:0], 7'd77);
            write_cfg(i[3:0], i[3:0], 5'd0, 1'b0, i[3:0]);
        end
        run_tick_and_check("bram_bank_a");

        for (i = 0; i < N_CH; i = i + 1) begin
            write_cfg(i[3:0], i[3:0], 5'd0, 1'b0, 4'd15 - i[3:0]);
        end
        run_tick_and_check("bram_bank_b");

        // -----------------------------------------------------------------
        // 9. Streaming back-to-back ticks with simultaneous arp_advance
        // -----------------------------------------------------------------
        // Use channel 3 for continuous streaming observation while firing 8 consecutive ticks
        write_lut(4'd3, {4'd2, 7'd50}, 8'hC3);
        write_in(4'd3, 7'd60, 7'd50);
        write_cfg(4'd3, 4'd3, 5'h03, 1'b0, 4'd2); // +3 semitones, bank 2
        // Mute other channels so any_active tracks ch 3 cleanly
        for (i = 0; i < N_CH; i = i + 1) begin
            if (i != 3) write_cfg(i[3:0], i[3:0], 5'd0, 1'b1, 4'd0);
        end

        // Precompute expected outputs for 8 streaming ticks (each simultaneously advances arp)
        for (t = 0; t < 8; t = t + 1) begin
            s_exp_note[t] = calc_note(7'd60, 5'h03, arp_lut(g_arp_step));
            s_exp_vel[t]  = 8'hC3;
            s_exp_act[t]  = 1'b1;
            s_exp_any[t]  = 1'b1;
            g_arp_step    = g_arp_step + 3'd1;
        end

        // Drive 8 consecutive tick_strobe + arp_advance pulses, plus 3 drain cycles
        for (t = 0; t < 11; t = t + 1) begin
            @(negedge clk);
            ch_sel = 4'd3;
            if (t < 8) begin
                tick_strobe = 1'b1;
                arp_advance = 1'b1;
            end else begin
                tick_strobe = 1'b0;
                arp_advance = 1'b0;
            end
            @(posedge clk);
            #1;
            if (t < 2) begin
                if (out_valid !== 1'b0) begin
                    $display("FAIL [stream] t=%0d: unexpected out_valid=1 during fill", t);
                    errors = errors + 1;
                end
            end else if (t < 10) begin
                if (out_valid !== 1'b1) begin
                    $display("FAIL [stream] t=%0d: expected out_valid=1", t);
                    errors = errors + 1;
                end
                if (rd_note !== s_exp_note[t-2] || rd_vel !== s_exp_vel[t-2] ||
                    rd_active !== s_exp_act[t-2] || any_active !== s_exp_any[t-2]) begin
                    $display("FAIL [stream] t=%0d: exp=(note=%0d vel=%0d act=%b any=%b) got=(note=%0d vel=%0d act=%b any=%b)",
                             t, s_exp_note[t-2], s_exp_vel[t-2], s_exp_act[t-2], s_exp_any[t-2],
                             rd_note, rd_vel, rd_active, any_active);
                    errors = errors + 1;
                end
            end else begin
                if (out_valid !== 1'b0) begin
                    $display("FAIL [stream] t=%0d: expected out_valid=0 after drain", t);
                    errors = errors + 1;
                end
            end
        end

        // -----------------------------------------------------------------
        // 10. 25 random trials against exact golden model
        // -----------------------------------------------------------------
        for (t = 0; t < 25; t = t + 1) begin
            // Randomize all 16 input channels
            for (i = 0; i < N_CH; i = i + 1) begin
                prng   = next_rand(prng);
                r_note = prng[6:0];
                r_vel  = (prng[15:12] == 4'd0) ? 7'd0 : prng[13:7];
                write_in(i[3:0], r_note, r_vel);
            end

            // Randomize all 16 output configs and program targeted BRAM entries
            for (i = 0; i < N_CH; i = i + 1) begin
                prng    = next_rand(prng);
                r_src   = prng[3:0];
                r_trans = prng[8:4];
                r_mute  = (prng[11:9] == 3'd0); // ~12.5% muted
                r_curve = prng[15:12];
                // Make some LUT outputs zero to exercise active/inactive transitions
                r_lval  = (prng[19:16] == 4'd0) ? 8'd0 : prng[23:16];

                // Program BRAM entry for both selected source velocity and vel=0
                write_lut(i[3:0], {r_curve, g_in_vel[r_src]}, r_lval);
                write_lut(i[3:0], {r_curve, 7'd0}, (prng[24] ? 8'hFF : 8'd0));
                write_cfg(i[3:0], r_src, r_trans, r_mute, r_curve);
            end

            // Randomly advance arpeggiator 0..3 steps
            prng  = next_rand(prng);
            r_adv = prng[1:0];
            repeat (r_adv) pulse_arp_advance;

            run_tick_and_check("random_trial");
        end

        if (errors == 0) begin
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end
endmodule
