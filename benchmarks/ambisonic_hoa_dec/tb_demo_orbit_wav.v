// =============================================================================
// tb_demo_orbit_wav.v
// Pure-RTL audio demo for ambisonic_hoa_dec (3rd-order 16-ch ACN/SN3D HOA ->
// 12-speaker 3D dome, dual-band LR2 crossover + Basic LF / max-rE HF decoding,
// per-speaker fractional delay alignment & distance trim, soft-knee peak
// limiter, 8-preset matrix bank, 24-bit Q1.23 audio).
//
// Zero testbench audio DSP: every sample written to both WAV files is taken
// directly from the DUT's 24-bit out_sample port at unity (1.0x) gain:
//   - Pass 1 (RTL Preset 0): 12-speaker regular-icosahedron 3D dome with
//     non-uniform physical speaker radii (1.85..2.50 m) aligned in hardware
//     via RTL fractional delay lines (cfg_sel=3), inverse-distance trim
//     (cfg_sel=6), and active soft-knee peak limiting (cfg_sel=4/5).
//     -> ambisonic_orbit_12ch.wav   (raw 12-ch RTL outputs)
//     -> ambisonic_speaker_rms.csv  (per-slice RMS of raw 12-ch RTL outputs)
//   - Pass 2 (RTL Preset 1): Direct hardware dual-band 3rd-order virtual-mic
//     stereo decode (S0 = Left at +70 deg, S1 = Right at -70 deg) using the
//     RTL's own LR2 crossover, dual-band matrix, delay/trim, and limiter.
//     -> ambisonic_orbit_stereo.wav (raw S0/S1 RTL outputs, zero TB downmix)
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_hoa.vvp \
//     benchmarks/ambisonic_hoa_dec/tb_demo_orbit_wav.v \
//     benchmarks/ambisonic_hoa_dec/ambisonic_hoa_dec.v
//   mkdir -p demos/ambisonic_hoa_dec
//   (cd demos/ambisonic_hoa_dec && vvp -n /tmp/demo_hoa.vvp +N_SAMPLES=36000)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_orbit_wav;
    localparam N_HOA       = 16;
    localparam N_SPK       = 12;
    localparam DELAY_DEPTH = 256;
    localparam N_PRESETS   = 8;

    localparam real PI          = 3.14159265358979323846;
    localparam integer FS_INT   = 24000;
    localparam real FS          = 24000.0;
    localparam real FC_XOVER    = 700.0;
    localparam real C_SOUND     = 343.0;
    localparam real AUDIO_SCALE = 8388608.0; // 2^23
    localparam real Q22_SCALE   = 4194304.0; // 2^22
    localparam real Q17_SCALE   = 131072.0;  // 2^17
    localparam real Q16_SCALE   = 65536.0;   // 2^16

    localparam integer MAX_SAMPLES = 72000;

    reg                   clk;
    reg                   rst_n;
    reg  [3:0]            in_ch;
    reg  signed [23:0]    in_sample;
    reg                   in_valid;
    reg                   in_frame_start;
    reg                   cfg_we;
    reg  [2:0]            cfg_sel;
    reg  [8:0]            cfg_addr;
    reg  [23:0]           cfg_data;

    wire [3:0]            out_spk;
    wire signed [23:0]    out_sample;
    wire                  out_valid;
    wire [N_SPK-1:0]      out_clip_mask;

    ambisonic_hoa_dec #(
        .N_HOA       (N_HOA),
        .N_SPK       (N_SPK),
        .DELAY_DEPTH (DELAY_DEPTH),
        .N_PRESETS   (N_PRESETS)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .in_ch         (in_ch),
        .in_sample     (in_sample),
        .in_valid      (in_valid),
        .in_frame_start(in_frame_start),
        .cfg_we        (cfg_we),
        .cfg_sel       (cfg_sel),
        .cfg_addr      (cfg_addr),
        .cfg_data      (cfg_data),
        .out_spk       (out_spk),
        .out_sample    (out_sample),
        .out_valid     (out_valid),
        .out_clip_mask (out_clip_mask)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    real spk_az   [0:N_SPK-1];
    real spk_el   [0:N_SPK-1];
    real spk_dist [0:N_SPK-1]; // physical speaker radius in meters
    real sh_tmp   [0:15];

    // Capture state (pass_mode: 0 = 12-ch dome Preset 0, 1 = stereo Preset 1)
    integer pass_mode;
    reg signed [23:0] cur_spk_q23 [0:N_SPK-1];
    integer spk_mask;
    integer cap_frames;
    integer fd_st, fd_12, fd_csv;
    integer n_samples;
    integer slice_len;
    real    slice_e2 [0:N_SPK-1];
    integer slice_cnt;
    integer lim_events_dome;
    integer lim_events_stereo;
    integer peak_dome_q23;
    integer peak_stereo_q23;

    // -------------------------------------------------------------------------
    // Helpers
    // -------------------------------------------------------------------------
    task eval_sh_sn3d;
        input real az, el;
        real ca, sa, ce, se, c2a, s2a, c3a, s3a, s2e;
        begin
            ca  = $cos(az);      sa  = $sin(az);
            ce  = $cos(el);      se  = $sin(el);
            c2a = $cos(2.0*az);  s2a = $sin(2.0*az);
            c3a = $cos(3.0*az);  s3a = $sin(3.0*az);
            s2e = $sin(2.0*el);

            sh_tmp[0]  = 1.0;
            sh_tmp[1]  = ce * sa;
            sh_tmp[2]  = se;
            sh_tmp[3]  = ce * ca;
            sh_tmp[4]  = ($sqrt(3.0) / 2.0) * (ce * ce) * s2a;
            sh_tmp[5]  = ($sqrt(3.0) / 2.0) * s2e * sa;
            sh_tmp[6]  = 0.5 * (3.0 * se * se - 1.0);
            sh_tmp[7]  = ($sqrt(3.0) / 2.0) * s2e * ca;
            sh_tmp[8]  = ($sqrt(3.0) / 2.0) * (ce * ce) * c2a;
            sh_tmp[9]  = $sqrt(5.0 / 8.0) * (ce * ce * ce) * s3a;
            sh_tmp[10] = ($sqrt(15.0) / 2.0) * se * (ce * ce) * s2a;
            sh_tmp[11] = $sqrt(3.0 / 8.0) * ce * (5.0 * se * se - 1.0) * sa;
            sh_tmp[12] = 0.5 * se * (5.0 * se * se - 3.0);
            sh_tmp[13] = $sqrt(3.0 / 8.0) * ce * (5.0 * se * se - 1.0) * ca;
            sh_tmp[14] = ($sqrt(15.0) / 2.0) * se * (ce * ce) * c2a;
            sh_tmp[15] = $sqrt(5.0 / 8.0) * (ce * ce * ce) * c3a;
        end
    endtask

    function signed [23:0] real_to_q23;
        input real v;
        real sc;
        integer iv;
        begin
            sc = v * AUDIO_SCALE;
            if (sc >= 8388607.0) iv = 8388607;
            else if (sc <= -8388608.0) iv = -8388608;
            else if (sc >= 0.0) iv = $rtoi(sc + 0.5);
            else iv = $rtoi(sc - 0.5);
            real_to_q23 = iv[23:0];
        end
    endfunction

    function signed [23:0] real_to_q22;
        input real v;
        real sc;
        integer iv;
        begin
            sc = v * Q22_SCALE;
            if (sc >= 8388607.0) iv = 8388607;
            else if (sc <= -8388608.0) iv = -8388608;
            else if (sc >= 0.0) iv = $rtoi(sc + 0.5);
            else iv = $rtoi(sc - 0.5);
            real_to_q22 = iv[23:0];
        end
    endfunction

    function signed [17:0] real_to_q16;
        input real v;
        real sc;
        integer iv;
        begin
            sc = v * Q16_SCALE;
            if (sc >= 131071.0) iv = 131071;
            else if (sc <= -131072.0) iv = -131072;
            else if (sc >= 0.0) iv = $rtoi(sc + 0.5);
            else iv = $rtoi(sc - 0.5);
            real_to_q16 = iv[17:0];
        end
    endfunction

    // Direct 24-bit Q1.23 -> 16-bit PCM quantization (unity 1.0x gain, no TB scaling)
    function signed [15:0] q23_to_pcm16;
        input signed [23:0] s24;
        integer rnd;
        begin
            rnd = ($signed(s24) + 128) >>> 8;
            if (rnd > 32767)       rnd = 32767;
            else if (rnd < -32768) rnd = -32768;
            q23_to_pcm16 = rnd[15:0];
        end
    endfunction

    task write_le16;
        input integer fd_h;
        input [15:0] val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0] val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    task write_wav_header;
        input integer fd_h;
        input integer n_ch;
        input integer sample_rate;
        input integer num_frames;
        integer data_bytes, byte_rate, block_align;
        begin
            block_align = n_ch * 2;
            byte_rate   = sample_rate * block_align;
            data_bytes  = num_frames * block_align;
            $fwrite(fd_h, "RIFF");
            write_le32(fd_h, 36 + data_bytes);
            $fwrite(fd_h, "WAVEfmt ");
            write_le32(fd_h, 32'd16);
            write_le16(fd_h, 16'd1); // PCM
            write_le16(fd_h, n_ch[15:0]);
            write_le32(fd_h, sample_rate);
            write_le32(fd_h, byte_rate);
            write_le16(fd_h, block_align[15:0]);
            write_le16(fd_h, 16'd16); // 16-bit PCM
            $fwrite(fd_h, "data");
            write_le32(fd_h, data_bytes);
        end
    endtask

    task cfg_write;
        input [2:0]  sel;
        input [8:0]  addr;
        input [23:0] data;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_sel  = sel;
            cfg_addr = addr;
            cfg_data = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we   = 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // Direct RTL Output Capture (no TB delay buffer, no TB binaural mix, no TB gain)
    // -------------------------------------------------------------------------
    integer s_idx, abs_s;
    real    val_r, t_norm, az_now, el_now;
    reg signed [15:0] p16;

    always @(posedge clk) begin
        if (rst_n && out_valid && (cap_frames < n_samples)) begin
            cur_spk_q23[out_spk] = out_sample;
            spk_mask[out_spk]    = 1'b1;

            abs_s = ($signed(out_sample) < 0) ? (-$signed(out_sample)) : $signed(out_sample);
            if (pass_mode == 0) begin
                if (abs_s > peak_dome_q23) peak_dome_q23 = abs_s;
                if ((out_spk == 4'd0) && (out_clip_mask != {N_SPK{1'b0}}))
                    lim_events_dome = lim_events_dome + 1;
            end else begin
                if ((out_spk < 4'd2) && (abs_s > peak_stereo_q23)) peak_stereo_q23 = abs_s;
                if ((out_spk == 4'd0) && (out_clip_mask[1:0] != 2'b00))
                    lim_events_stereo = lim_events_stereo + 1;
            end

            if (spk_mask == ((1 << N_SPK) - 1)) begin
                if (pass_mode == 0) begin
                    // Pass 1 (Preset 0): write raw 12-channel RTL speaker outputs directly
                    for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1) begin
                        val_r = $itor($signed(cur_spk_q23[s_idx])) / AUDIO_SCALE;
                        slice_e2[s_idx] = slice_e2[s_idx] + val_r * val_r;
                        p16 = q23_to_pcm16(cur_spk_q23[s_idx]);
                        write_le16(fd_12, p16);
                    end

                    cap_frames = cap_frames + 1;
                    slice_cnt  = slice_cnt + 1;
                    if (slice_cnt == slice_len) begin
                        t_norm = $itor(cap_frames) / $itor(n_samples);
                        az_now = 2.0 * PI * t_norm;
                        el_now = 0.55 * $sin(4.0 * PI * t_norm);
                        $fwrite(fd_csv, "%0.4f,%0.4f,%0.4f", t_norm * (n_samples / FS), az_now, el_now);
                        for (s_idx = 0; s_idx < N_SPK; s_idx = s_idx + 1) begin
                            $fwrite(fd_csv, ",%0.6f", $sqrt(slice_e2[s_idx] / slice_len));
                            slice_e2[s_idx] = 0.0;
                        end
                        $fwrite(fd_csv, "\n");
                        slice_cnt = 0;
                    end
                end else begin
                    // Pass 2 (Preset 1): write raw S0 (Left) and S1 (Right) directly from RTL
                    p16 = q23_to_pcm16(cur_spk_q23[0]);
                    write_le16(fd_st, p16);
                    p16 = q23_to_pcm16(cur_spk_q23[1]);
                    write_le16(fd_st, p16);
                    cap_frames = cap_frames + 1;
                end
                spk_mask = 0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stream the orbiting 3rd-order HOA source into the RTL
    // -------------------------------------------------------------------------
    real notes [0:7];

    task stream_orbit_source;
        integer n, c, note_idx;
        real t, note_t, env, f0, sig, pad, az, el;
        reg signed [23:0] sq;
        begin
            for (n = 0; n < n_samples; n = n + 1) begin
                t = $itor(n) / FS;
                // Smooth 360 deg horizontal orbit + 2-cycle vertical undulation
                az = 2.0 * PI * ($itor(n) / $itor(n_samples));
                el = 0.55 * $sin(4.0 * PI * ($itor(n) / $itor(n_samples)));

                // Plucked Cmaj9 pentatonic chime (excites both <700 Hz LF and >700 Hz HF)
                note_idx = (n / (FS_INT / 8)) & 7;
                note_t   = $itor(n % (FS_INT / 8)) / FS;
                env      = $exp(-16.0 * note_t) * (1.0 - $exp(-220.0 * note_t));
                f0       = notes[note_idx];

                // Driven hot enough for RTL soft-knee peak limiter to engage on loudest plucks
                sig = 0.88 * env * (
                        0.55 * $sin(2.0 * PI * f0 * t)
                      + 0.30 * $sin(2.0 * PI * 2.0 * f0 * t)
                      + 0.18 * $sin(2.0 * PI * 3.0 * f0 * t)
                      + 0.10 * $sin(2.0 * PI * 5.0 * f0 * t)
                      + 0.06 * $sin(2.0 * PI * 7.0 * f0 * t)
                      );
                pad = 0.16 * (0.6 * $sin(2.0 * PI * 196.0 * t) + 0.4 * $sin(2.0 * PI * 293.66 * t));
                sig = sig + pad;

                // Encode mono source into 3rd-order 16-ch ACN/SN3D Ambisonics
                eval_sh_sn3d(az, el);
                for (c = 0; c < N_HOA; c = c + 1) begin
                    sq = real_to_q23(sig * sh_tmp[c]);
                    @(negedge clk);
                    in_valid       = 1'b1;
                    in_ch          = c[3:0];
                    in_frame_start = (c == 0) ? 1'b1 : 1'b0;
                    in_sample      = sq;
                    @(posedge clk);
                end
            end
            @(negedge clk);
            in_valid       = 1'b0;
            in_frame_start = 1'b0;
            repeat (64) @(posedge clk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Initialization & Two-Preset Hardware Simulation
    // -------------------------------------------------------------------------
    real K, den, lp_b0, lp_b1, lp_b2, hp_b0, hp_b1, hp_b2, a1, a2;
    real el_ico, rE, sum_w2, g_re, e, gv;
    real a_l [0:3];
    real st_w_lf [0:3], st_w_hf [0:3];
    integer orders [0:15];
    integer k, s, c, l, iv;
    real r_max, del_samp, trim_val, d_lf_val, d_hf_val;
    integer d_int, d_frac;

    initial begin
        if (!$value$plusargs("N_SAMPLES=%d", n_samples))
            n_samples = 36000; // 1.50 seconds @ 24 kHz
        if (n_samples > MAX_SAMPLES) n_samples = MAX_SAMPLES;

        slice_len         = n_samples / 64;
        if (slice_len < 1) slice_len = 1;
        pass_mode         = 0;
        cap_frames        = 0;
        spk_mask          = 0;
        slice_cnt         = 0;
        lim_events_dome   = 0;
        lim_events_stereo = 0;
        peak_dome_q23     = 0;
        peak_stereo_q23   = 0;

        for (s = 0; s < N_SPK; s = s + 1) begin
            slice_e2[s]    = 0.0;
            cur_spk_q23[s] = 24'sd0;
        end

        // Bright Cmaj9 pentatonic chime/arpeggio frequencies (Hz)
        notes[0] = 261.63; // C4
        notes[1] = 329.63; // E4
        notes[2] = 392.00; // G4
        notes[3] = 493.88; // B4
        notes[4] = 587.33; // D5
        notes[5] = 659.25; // E5
        notes[6] = 783.99; // G5
        notes[7] = 523.25; // C5

        rst_n = 1'b0; in_ch = 4'd0; in_sample = 24'sd0; in_valid = 1'b0; in_frame_start = 1'b0;
        cfg_we = 1'b0; cfg_sel = 3'd0; cfg_addr = 9'd0; cfg_data = 24'd0;
        repeat (5) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // 1. Program exact LR2 crossover @ 700 Hz for FS = 24 kHz
        K     = $tan(PI * FC_XOVER / FS);
        den   = (1.0 + K) * (1.0 + K);
        lp_b0 = (K * K) / den;
        lp_b1 = (2.0 * K * K) / den;
        lp_b2 = (K * K) / den;
        hp_b0 = -1.0 / den;
        hp_b1 =  2.0 / den;
        hp_b2 = -1.0 / den;
        a1    = 2.0 * (K * K - 1.0) / den;
        a2    = ((1.0 - K) * (1.0 - K)) / den;

        cfg_write(3'd0, 9'd0, real_to_q22(lp_b0));
        cfg_write(3'd0, 9'd1, real_to_q22(lp_b1));
        cfg_write(3'd0, 9'd2, real_to_q22(lp_b2));
        cfg_write(3'd0, 9'd3, real_to_q22(hp_b0));
        cfg_write(3'd0, 9'd4, real_to_q22(hp_b1));
        cfg_write(3'd0, 9'd5, real_to_q22(hp_b2));
        cfg_write(3'd0, 9'd6, real_to_q22(a1));
        cfg_write(3'd0, 9'd7, real_to_q22(a2));

        // 2. Regular icosahedron 12-speaker 3D dome coordinates + non-uniform studio radii
        el_ico = $atan(0.5); // +26.565 deg
        for (k = 0; k < 5; k = k + 1) begin
            spk_az[k]     = (k * 72.0) * PI / 180.0;
            spk_el[k]     = el_ico;
            spk_az[k + 5] = (k * 72.0 + 36.0) * PI / 180.0;
            spk_el[k + 5] = -el_ico;
        end
        spk_az[10] = 0.0; spk_el[10] =  PI / 2.0; // Zenith
        spk_az[11] = 0.0; spk_el[11] = -PI / 2.0; // Nadir

        // Physical studio rig speaker radii (m): asymmetric room requiring RTL delay & trim alignment
        spk_dist[0]  = 2.05; spk_dist[1]  = 2.15; spk_dist[2]  = 2.30; spk_dist[3]  = 2.25; spk_dist[4]  = 2.10;
        spk_dist[5]  = 2.20; spk_dist[6]  = 2.35; spk_dist[7]  = 2.45; spk_dist[8]  = 2.38; spk_dist[9]  = 2.22;
        spk_dist[10] = 1.85; spk_dist[11] = 2.50;
        r_max        = 2.50;

        // 3. Load Preset 0: Dual-Band Basic LF + max-rE HF 12-Speaker Dome Matrix
        rE     = $sqrt((15.0 + 2.0 * $sqrt(30.0)) / 35.0);
        a_l[0] = 1.0;
        a_l[1] = rE;
        a_l[2] = 0.5 * (3.0 * rE * rE - 1.0);
        a_l[3] = 0.5 * (5.0 * rE * rE * rE - 3.0 * rE);

        sum_w2 = 0.0;
        for (l = 0; l < 4; l = l + 1)
            sum_w2 = sum_w2 + (2 * l + 1) * a_l[l] * a_l[l];
        g_re = $sqrt(16.0 / sum_w2);

        orders[0] = 0;
        orders[1] = 1; orders[2] = 1; orders[3] = 1;
        orders[4] = 2; orders[5] = 2; orders[6] = 2; orders[7] = 2; orders[8] = 2;
        orders[9] = 3; orders[10]= 3; orders[11]= 3; orders[12]= 3;
        orders[13]= 3; orders[14]= 3; orders[15]= 3;

        cfg_write(3'd4, 9'd4, {17'd0, 3'd0, 1'b0, 3'd0}); // wr_preset=0, act_preset=0
        for (s = 0; s < N_SPK; s = s + 1) begin
            eval_sh_sn3d(spk_az[s], spk_el[s]);
            for (c = 0; c < N_HOA; c = c + 1) begin
                d_lf_val = ((2 * orders[c] + 1) / 16.0) * sh_tmp[c];
                d_hf_val = ((2 * orders[c] + 1) / 16.0) * a_l[orders[c]] * g_re * sh_tmp[c];
                cfg_write(3'd1, {1'b0, s[3:0], c[3:0]}, {6'd0, real_to_q16(d_lf_val)});
                cfg_write(3'd2, {1'b0, s[3:0], c[3:0]}, {6'd0, real_to_q16(d_hf_val)});
            end
        end

        // 4. Load Preset 1: Direct Hardware Dual-Band 3rd-Order Virtual-Mic Stereo Pair
        //    S0 = Left (+70 deg), S1 = Right (-70 deg); S2..S11 muted.
        //    LF (<700 Hz): 1st-order smooth virtual cardioids.
        //    HF (>700 Hz): sharper 3rd-order directional beams (physical head-shadowing cue in RTL!).
        st_w_lf[0] = 0.50; st_w_lf[1] = 0.50; st_w_lf[2] = 0.00; st_w_lf[3] = 0.00;
        st_w_hf[0] = 0.36; st_w_hf[1] = 0.44; st_w_hf[2] = 0.15; st_w_hf[3] = 0.05;

        cfg_write(3'd4, 9'd4, {17'd0, 3'd1, 1'b0, 3'd0}); // wr_preset=1, act_preset=0
        for (s = 0; s < N_SPK; s = s + 1) begin
            if (s == 0)      eval_sh_sn3d( 70.0 * PI / 180.0, 0.0);
            else if (s == 1) eval_sh_sn3d(-70.0 * PI / 180.0, 0.0);
            for (c = 0; c < N_HOA; c = c + 1) begin
                if (s < 2) begin
                    d_lf_val = st_w_lf[orders[c]] * sh_tmp[c];
                    d_hf_val = st_w_hf[orders[c]] * sh_tmp[c];
                end else begin
                    d_lf_val = 0.0;
                    d_hf_val = 0.0;
                end
                cfg_write(3'd1, {1'b0, s[3:0], c[3:0]}, {6'd0, real_to_q16(d_lf_val)});
                cfg_write(3'd2, {1'b0, s[3:0], c[3:0]}, {6'd0, real_to_q16(d_hf_val)});
            end
        end

        // 5. Configure RTL Subsystem 4 (Soft-Knee Peak Limiter): threshold = 0.45 (-6.9 dBFS)
        cfg_write(3'd4, 9'd0, real_to_q23(0.45));
        cfg_write(3'd4, 9'd3, 24'd1); // lim_enable = 1
        for (k = 0; k < 64; k = k + 1) begin
            e  = k / 64.0;
            gv = 1.0 / (1.0 + (e / 0.35) * (e / (e + 0.04)));
            if (gv > 1.0) gv = 1.0;
            iv = $rtoi(gv * Q17_SCALE + 0.5);
            if (iv > 131072) iv = 131072;
            cfg_write(3'd5, k[8:0], {6'd0, iv[17:0]});
        end

        // 6. Configure RTL Subsystem 3 for Pass 1 (Preset 0 Dome):
        //    Exact time-of-flight fractional delays + inverse-distance rig trims
        for (s = 0; s < N_SPK; s = s + 1) begin
            del_samp = ((r_max - spk_dist[s]) / C_SOUND) * FS;
            d_int    = $rtoi(del_samp);
            d_frac   = $rtoi((del_samp - $itor(d_int)) * 256.0 + 0.5);
            if (d_frac >= 256) begin d_frac = 0; d_int = d_int + 1; end
            trim_val = 1.15 * (spk_dist[s] / r_max); // ~0.85..1.15 in Q2.16
            cfg_write(3'd3, s[8:0], {8'd0, d_frac[7:0], d_int[7:0]});
            cfg_write(3'd6, s[8:0], {6'd0, real_to_q16(trim_val)});
        end

        // 7. Pass 1: Run Preset 0 (12-speaker 3D dome) -> ambisonic_orbit_12ch.wav + CSV
        fd_12  = $fopen("ambisonic_orbit_12ch.wav",  "wb");
        fd_csv = $fopen("ambisonic_speaker_rms.csv", "w");
        write_wav_header(fd_12, N_SPK, FS_INT, n_samples);
        $fwrite(fd_csv, "time_s,az_rad,el_rad,s0,s1,s2,s3,s4,s5,s6,s7,s8,s9,s10,s11\n");

        pass_mode  = 0;
        cap_frames = 0;
        spk_mask   = 0;
        slice_cnt  = 0;
        cfg_write(3'd4, 9'd4, {17'd0, 3'd0, 1'b0, 3'd0}); // act_preset = 0
        stream_orbit_source();

        $fclose(fd_12);
        $fclose(fd_csv);

        // 8. Pass 2: Switch to Preset 1 (direct hardware stereo virtual-mic pair) -> stereo WAV
        //    Flush pipeline / reset filter & delay state cleanly by re-programming delays=2.50 samples
        //    (symmetric L/R fractional delay in RTL!) and trim=1.05 in Q2.16.
        for (s = 0; s < N_SPK; s = s + 1) begin
            cfg_write(3'd3, s[8:0], {8'd0, 8'd128, 8'd2}); // 2.50-sample symmetric fractional delay
            cfg_write(3'd6, s[8:0], {6'd0, real_to_q16(1.05)});
        end
        cfg_write(3'd4, 9'd4, {17'd0, 3'd1, 1'b0, 3'd1}); // act_preset = 1

        // Flush 64 zero frames so LR2 biquad, delay BRAM, & limiter envelope drain cleanly
        for (k = 0; k < 64; k = k + 1) begin
            for (c = 0; c < N_HOA; c = c + 1) begin
                @(negedge clk);
                in_valid       = 1'b1;
                in_ch          = c[3:0];
                in_frame_start = (c == 0) ? 1'b1 : 1'b0;
                in_sample      = 24'sd0;
                @(posedge clk);
            end
        end
        @(negedge clk);
        in_valid = 1'b0; in_frame_start = 1'b0;
        repeat (64) @(posedge clk);

        fd_st = $fopen("ambisonic_orbit_stereo.wav", "wb");
        write_wav_header(fd_st, 2, FS_INT, n_samples);

        pass_mode  = 1;
        cap_frames = 0;
        spk_mask   = 0;
        stream_orbit_source();

        $fclose(fd_st);

        $display("ambisonic_hoa_dec Pass 1 (Preset 0, 12-ch dome): peak=%0.4f, RTL_limiter_frames=%0d/%0d",
                 $itor(peak_dome_q23) / AUDIO_SCALE, lim_events_dome, n_samples);
        $display("ambisonic_hoa_dec Pass 2 (Preset 1, RTL stereo): peak=%0.4f, RTL_limiter_frames=%0d/%0d",
                 $itor(peak_stereo_q23) / AUDIO_SCALE, lim_events_stereo, n_samples);
        $display("PASS: Wrote raw RTL ambisonic_orbit_12ch.wav, ambisonic_orbit_stereo.wav, ambisonic_speaker_rms.csv");
        $finish;
    end
endmodule
