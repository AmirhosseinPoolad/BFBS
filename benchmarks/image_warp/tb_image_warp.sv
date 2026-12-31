// Self-checking testbench for image_warp.
//
// Each environment holds one instance and a model that is driven only by accepted transfers:
//  - a clock-level model of the documented timing predicts cfg_ready, s_ready, m_valid and busy, compared in every clock;
//  - the output pixels are computed from the formulas in the header, with products u*A00 instead of running sums and with
//    clamped coordinates instead of banks; every transferred pixel, user and last are compared.
// Four pictures computed by gen_warp.py (checked there against floating point) are independent of this model.
// The default run takes every test once, with fewer random frames. Its frames at the default size send only the first, middle and last
// lines; the lines between are skipped in design and model, which hold the same known contents there. +extended runs the long selection
// with complete 1024x768 frames.
`timescale 1ns/1ps

module warp_env #(
    parameter int ID = 0,
    parameter int MAX_W = 16,
    parameter int MAX_H = 8
) (
    input logic clk
);
    logic        rst = 1, cfg_we = 0, cfg_ready, busy, s_valid = 0, s_ready, s_user = 0, s_last = 0, m_valid, m_ready = 0, m_user, m_last;
    logic [4:0]  cfg_addr = 0;
    logic [31:0] cfg_wdata = 0, cfg_rdata;
    logic [23:0] s_data = 0, m_data;

    image_warp #(.MAX_W(MAX_W), .MAX_H(MAX_H)) dut (.*);

    int checks = 0, errors = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
        if (errors == 1000) begin $display("FAIL: env %0d stopped after 1000 errors", ID); $finish; end
    endtask

    // ---------------------------------------------------------------- model state
    localparam int LAT = 38;                    // issue of a pixel to m_valid
    logic [31:0] st [0:19];                     // staged registers
    logic [31:0] a [0:19];                      // active registers
    logic [23:0] img [0:2*MAX_W*MAX_H-1];
    logic [25:0] eq [0:63];                     // expected pixels, by issue number modulo 64
    longint      et [0:63];                     // clock from which each is visible
    longint      now = 0, n_iss = 0, n_out = 0, drain_t = 0;
    int          n_px = 0, k_px = 0;
    int          eng = 0;                       // 0 idle, 1 issuing, 2 waiting for the pipeline
    logic        mcommit = 0, mloaded = 0, m_in = 0, wb = 0, rb = 0, rd_chk = 0;
    logic [1:0]  mfull = 0, mflags = 0;
    int          x = 0, y = 0, fw = 0, fh = 0, iw = MAX_W, ih = MAX_H, bw [0:1], bh [0:1];
    logic [7:0]  mdrop = 0;
    logic [15:0] mgood = 0;
    logic [31:0] rd_exp = 0;
    // reach counters
    int n_frames = 0, n_drop = 0, n_stray = 0, n_wait = 0, n_stall = 0, n_cwait = 0, n_lines = 0;
    int c_sat [0:15], c_out [0:3], c_same = 0, c_clamp = 0;
    initial begin for (int i = 0; i < 16; i++) c_sat[i] = 0; for (int i = 0; i < 4; i++) c_out[i] = 0; end

    function automatic longint sat(input longint v, input int bits, input int id);
        longint m;
        m = 64'sd1 <<< (bits - 1);
        sat = v;
        if (v > m - 1) begin sat = m - 1; c_sat[2*id]++; end
        if (v < -m)    begin sat = -m;    c_sat[2*id + 1]++; end
    endfunction
    function automatic longint rnd(input longint v, input int s);
        rnd = (v + (64'sd1 <<< (s - 1))) >>> s;
    endfunction
    function automatic longint s24(input logic [31:0] v); s24 = $signed(v[23:0]); endfunction
    function automatic longint s25(input logic [31:0] v); s25 = $signed(v[24:0]); endfunction

    function automatic logic [23:0] tapc(input int b, input longint px, input longint py);
        longint qx, qy;
        qx = px; qy = py;
        if (px < 0) qx = 0;
        if (py < 0) qy = 0;
        if (px > bw[b] - 1) qx = bw[b] - 1;
        if (py > bh[b] - 1) qy = bh[b] - 1;
        if (px < 0) c_out[0]++;
        if (px > bw[b] - 1) c_out[1]++;
        if (py < 0) c_out[2]++;
        if (py > bh[b] - 1) c_out[3]++;
        if ((qx != px || qy != py) && !a[1][24]) tapc = a[1][23:0];
        else begin
            tapc = img[(b*MAX_H + qy)*MAX_W + qx];
            if (qx != px || qy != py) c_clamp++;
        end
    endfunction

    function automatic logic [23:0] pixel(input int b, input longint u, input longint v);
        longint px, py, xx, yy, xy, r2, f, xd, yd, x0, y0, wx, wy, s;
        logic [23:0] t0, t1, t2, t3;
        px = sat(rnd(u*$signed(a[2]) + v*$signed(a[3]) + $signed(a[4]), 6), 25, 0);
        py = sat(rnd(u*$signed(a[5]) + v*$signed(a[6]) + $signed(a[7]), 6), 25, 1);
        xx = rnd(px*px, 25); yy = rnd(py*py, 25); xy = rnd(px*py, 25);
        r2 = xx + yy;
        f  = sat(rnd(r2*s24(a[10]), 19) + s24(a[9]), 27, 2);
        f  = sat(rnd(r2*f, 19) + s24(a[8]), 27, 3);
        f  = sat(rnd(r2*f, 19) + 1048576, 27, 4);
        xd = sat(rnd(px*f + 8*(2*s24(a[11])*xy + s24(a[12])*(r2 + 2*xx)), 21), 27, 5);
        yd = sat(rnd(py*f + 8*(s24(a[11])*(r2 + 2*yy) + 2*s24(a[12])*xy), 21), 27, 6);
        px = rnd(longint'(a[13][23:0])*xd + s25(a[15])*2097152, 25);
        py = rnd(longint'(a[14][23:0])*yd + s25(a[16])*2097152, 25);
        x0 = px >>> 8; y0 = py >>> 8;
        wx = px - x0*256; wy = py - y0*256;
        t0 = tapc(b, x0, y0); t1 = tapc(b, x0 + 1, y0); t2 = tapc(b, x0, y0 + 1); t3 = tapc(b, x0 + 1, y0 + 1);
        for (int c = 0; c < 3; c++) begin
            s = (256 - wx)*(256 - wy)*t0[8*c +: 8] + wx*(256 - wy)*t1[8*c +: 8] + (256 - wx)*wy*t2[8*c +: 8] + wx*wy*t3[8*c +: 8];
            pixel[8*c +: 8] = 8'((s + 32768) >>> 16);
        end
    endfunction

    // ---------------------------------------------------------------- monitor and model, one step per clock
    int  mu, mv;                                // raster position of the model
    int  jump = 0;                              // line to continue at after the third line, 0: none
    logic e_mv, e_sr, wr, pop, acc, stop;
    always @(posedge clk) begin
        e_mv = n_out < n_iss && now >= et[n_out % 64];
        e_sr = m_in || !mfull[wb];
        stop = n_iss - n_out >= 64;
        wr   = cfg_we && !mcommit;
        pop  = e_mv && m_ready;
        acc  = s_valid && e_sr;
        if (now > 0) begin
            checks++;
            if (cfg_ready !== !mcommit) err($sformatf("cfg_ready %b", cfg_ready));
            if (s_ready !== e_sr) err($sformatf("s_ready %b", s_ready));
            if (m_valid !== e_mv) err($sformatf("m_valid %b", m_valid));
            if (busy !== (m_in || mfull != 0 || n_iss != n_out)) err($sformatf("busy %b", busy));
            if (rd_chk && cfg_rdata !== rd_exp) err($sformatf("register read %h expected %h", cfg_rdata, rd_exp));
            if (e_mv) begin
                checks++;
                if ({m_user, m_last, m_data} !== eq[n_out % 64])
                    err($sformatf("pixel %0d got %b %b %h expected %b %b %h", n_out, m_user, m_last, m_data,
                                  eq[n_out % 64][25], eq[n_out % 64][24], eq[n_out % 64][23:0]));
            end
        end
        if (s_valid && !e_sr) n_wait++;
        if (e_mv && !m_ready) n_stall++;
        if (cfg_we && mcommit) n_cwait++;

        // register read
        rd_chk = !rst;
        case (cfg_addr)
            5'd18: rd_exp = {4'd0, 12'(ih - 1), 4'd0, 12'(iw - 1)};
            5'd19: rd_exp = {mgood, mdrop, 6'd0, mflags};
            default: rd_exp = (cfg_addr < 17) ? st[cfg_addr] : 32'd0;
        endcase
        if (cfg_addr < 17 && ^rd_exp === 1'bx) rd_chk = 0;

        // engine: the state of this clock decides on the issue; pixels of a frame are calculated one by one
        if (!rst) begin
            if (eng == 0) begin
                if (mcommit) begin for (int i = 0; i < 17; i++) a[i] = st[i]; mcommit = 0; mloaded = 1; end
                else if (mloaded && mfull[rb]) begin eng = 1; mu = 0; mv = 0; end
            end else if (eng == 1) begin
                if (!stop) begin
                    eq[n_iss % 64] = {mu == 0 && mv == 0, mu == a[0][11:0], pixel(int'(rb), mu, mv)};
                    et[n_iss % 64] = now + LAT;
                    n_iss++;
                    if (mu == a[0][11:0]) begin
                        n_lines++;
                        mu = 0;
                        if (mv == a[0][27:16]) begin eng = 2; drain_t = now + LAT - 1; n_frames++; end
                        else mv = mv + 1;
                    end else mu = mu + 1;
                end
            end else if (now >= drain_t) begin eng = 0; mfull[rb] = 0; rb = !rb; end
        end

        // writer
        if (wr && cfg_addr == 19) mflags &= ~cfg_wdata[1:0];
        if (acc) begin
            if (s_user || m_in) begin
                if (s_user) begin
                    if (m_in) begin mdrop++; mflags[0] = 1; n_drop++; end
                    x = 0; y = 0; fw = iw; fh = ih; m_in = 1;
                end
                if (s_last != (x == fw - 1)) begin m_in = 0; mdrop++; mflags[0] = 1; n_drop++; end
                else begin
                    img[(int'(wb)*MAX_H + y)*MAX_W + x] = s_data;
                    x++;
                    if (x == fw) begin x = 0; y++; end
                    if (y == fh) begin m_in = 0; mgood++; bw[wb] = fw; bh[wb] = fh; mfull[wb] = 1; wb = !wb; end
                end
            end else begin mflags[1] = 1; n_stray++; end
        end
        if (wr) case (cfg_addr)
            0:  st[0] = cfg_wdata & 32'h0fff0fff;
            1, 15, 16: st[cfg_addr] = cfg_wdata & 32'h01ffffff;
            2, 3, 4, 5, 6, 7: st[cfg_addr] = cfg_wdata;
            8, 9, 10, 11, 12, 13, 14: st[cfg_addr] = cfg_wdata & 32'h00ffffff;
            17: mcommit = 1;
            18: begin
                iw = int'(cfg_wdata[11:0]) + 1;  if (iw > MAX_W) iw = MAX_W;
                ih = int'(cfg_wdata[27:16]) + 1; if (ih > MAX_H) ih = MAX_H;
            end
            default: ;
        endcase
        if (pop) n_out++;
        now++;
        if (rst) begin
            eng = 0; mcommit = 0; mloaded = 0; m_in = 0; mfull = 0; wb = 0; rb = 0; n_iss = 0; n_out = 0;
            mflags = 0; mdrop = 0; mgood = 0; iw = MAX_W; ih = MAX_H; rd_chk = 0;
        end
    end

    // ---------------------------------------------------------------- drivers (inputs change at the falling edge)
    int p_ready = 100, p_gap = 0;               // percent
    logic abort = 0;                            // ends all driver tasks at the next edge
    always @(negedge clk) m_ready = ($urandom % 100) < p_ready;

    task automatic put(input logic [23:0] d, input logic us, input logic la);
        while (($urandom % 100) < p_gap) @(negedge clk);
        if (!abort) begin
            s_valid = 1; s_data = d; s_user = us; s_last = la;
            do @(posedge clk); while (s_ready !== 1'b1 && !abort);
            @(negedge clk) s_valid = 0;
            s_user = $urandom; s_last = $urandom; s_data = $urandom;
        end
    endtask

    task automatic wreg(input int ad, input logic [31:0] d);
        if (!abort) begin
            cfg_we = 1; cfg_addr = ad; cfg_wdata = d;
            do @(posedge clk); while (cfg_ready !== 1'b1 && !abort);
            @(negedge clk) cfg_we = 0;
            cfg_addr = $urandom % 20;
        end
    endtask

    // good frame of random pixels
    task automatic frame(input int w, input int h);
        for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) put($urandom, i == 0 && j == 0, i == w - 1);
    endtask
    task automatic idle();
        cfg_we = 0;
        do @(negedge clk); while (busy !== 1'b0);
    endtask
    task automatic pulse_rst();
        rst = 1;
        @(negedge clk) rst = 0;
    endtask

    logic [31:0] cs [0:16];                     // register set under construction
    task automatic load();
        for (int i = 0; i < 17; i++) wreg(i, cs[i]);
        wreg(17, $urandom);
    endtask
    function automatic int rs(input int bits); rs = $signed($urandom) >>> (32 - bits); endfunction

    // kind 0: plausible lens over the picture, 1: affine only, 2: any bits
    task automatic random_set(input int kind, input int w, input int h, input int ow, input int oh);
        int f, sc;
        f  = 4 + $urandom % 12;                                    // focal length in pixels
        sc = 268435456 / f;                                        // one pixel in normalised coordinates
        for (int i = 0; i < 17; i++) cs[i] = $urandom;
        cs[0] = {4'($urandom), 12'(oh - 1), 4'($urandom), 12'(ow - 1)};
        if (kind < 2) begin
            cs[2] = $signed(sc) / 256 * (rs(10));  cs[3] = $signed(sc) / 256 * (rs(9));
            cs[5] = $signed(sc) / 256 * (rs(9));   cs[6] = $signed(sc) / 256 * (rs(10));
            cs[4] = -($signed(cs[2])*ow + $signed(cs[3])*oh) / 2;
            cs[7] = -($signed(cs[5])*ow + $signed(cs[6])*oh) / 2;
            for (int i = 8; i < 13; i++) cs[i] = (kind == 1) ? 0 : (i == 8) ? rs(20) : rs(17);
            cs[13] = f*4096 + rs(12); cs[14] = f*4096 + rs(12);
            cs[15] = w*2048 + rs(13); cs[16] = h*2048 + rs(13);
        end else if ($urandom % 2) begin                           // large, but the polynomial inside its range
            for (int i = 8; i < 13; i++) cs[i] = rs(16 + $urandom % 8);
            for (int i = 2; i < 8; i++) cs[i] = rs(22 + $urandom % 10);
            cs[13] = $urandom % 65536; cs[14] = $urandom % 65536;
            cs[15] = rs(17); cs[16] = rs(17);
        end
    endtask

    task automatic random_frames(input int n);
        int w, h, d;
        fork
            for (int i = 0; i < n; i++) begin
                p_gap = (i % 3 == 0) ? 40 : 0;
                if ($urandom % 3) wreg_size(w, h); else begin w = iw_now(); h = ih_now(); end
                d = $urandom % 8;
                if (d == 0) begin                                   // early last
                    int k;
                    k = $urandom % (w*h);
                    for (int j = 0; j < k; j++) put($urandom, j == 0, j % w == w - 1);
                    put($urandom, k == 0, k % w != w - 1);
                end
                if (d == 1 && w*h > 1) begin                        // user inside a frame, the new frame is good
                    int k;
                    k = 1 + $urandom % (w*h - 1);
                    for (int j = 0; j < k; j++) put($urandom, j == 0, j % w == w - 1);
                end
                if (d == 2 && !m_in) repeat (1 + $urandom % 3) put($urandom, 0, $urandom);
                frame(w, h);
            end
            begin
                // the sink and the register sets change independently of the input
                for (int i = 0; i < n; i++) begin
                    random_set(i % 3, iw_now(), ih_now(), 1 + $urandom % (2*MAX_W), 1 + $urandom % (2*MAX_H));
                    for (int k = 0; k < 17; k++) begin sem_get(); wreg(k, cs[k]); sem = 0; end
                    sem_get(); wreg(17, 0); sem = 0;
                    p_ready = (i % 4 == 0) ? 100 : (i % 4 == 1) ? 50 : (i % 4 == 2) ? 90 : 10;
                    repeat ($urandom % 400) @(negedge clk);
                    if (i % 8 == 7) begin sem_get(); wreg(19, $urandom); sem = 0; end
                end
                p_ready = 100;
            end
        join
        idle();
    endtask
    logic sem = 0;                              // the register port is shared by two processes
    task automatic sem_get(); while (sem) @(negedge clk); sem = 1; endtask
    function automatic int iw_now(); iw_now = iw; endfunction
    function automatic int ih_now(); ih_now = ih; endfunction
    task automatic wreg_size(output int w, output int h);
        w = 1 + $urandom % MAX_W; h = 1 + $urandom % MAX_H;
        if ($urandom % 6 == 0) w = 1;
        if ($urandom % 6 == 0) h = 1;
        if ($urandom % 6 == 0) w = MAX_W;
        if ($urandom % 6 == 0) h = MAX_H;
        sem_get();
        wreg(18, {4'd0, 12'((h == MAX_H) ? h - 1 + $urandom % (4097 - h) : h - 1), 4'd0, 12'((w == MAX_W) ? w - 1 + $urandom % (4097 - w) : w - 1)});
        sem = 0;
    endtask

    // single flags, cleared one by one, with the counters
    task automatic flags();
        wreg(18, {16'd2, 16'd3});
        put(1, 0, 0);          rdst(2'b10);     // between frames
        wreg(19, 1);           rdst(2'b10);
        wreg(19, 2);           rdst(2'b00);
        put(1, 1, 1);          rdst(2'b01);     // last too early
        wreg(19, 2);           rdst(2'b01);
        wreg(19, 1);           rdst(2'b00);
        for (int i = 0; i < 4; i++) put(i, i == 0, 0);
        rdst(2'b01);                            // last missing
        wreg(19, 1);
        put(1, 1, 0); put(1, 0, 0); put(1, 1, 0); rdst(2'b01);      // user inside the frame
        wreg(19, 1);
        put(1, 1, 1);          rdst(2'b01);     // two frames lost by one pixel
        wreg(19, 3);
        // an event in the clock of the clearing write stays visible
        fork put(1, 0, 0); wreg(19, 3); join
        rdst(2'b10);
        wreg(19, 3);
        fork put(1, 1, 1); wreg(19, 3); join
        rdst(2'b01);
        wreg(19, 3);
        // both counters wrap; the good frames up to there are skipped in design and model
        for (int i = 0; i < 260; i++) put(1, 1, 1);
        rdst(2'b01);
        mgood = 16'hfffe; dut.n_good = 16'hfffe;
        frame(4, 3); frame(4, 3); frame(4, 3);
        rdst(2'b01);
        wreg(19, 3);
        idle();
    endtask

    // IN_SIZE written at every clock of a frame: this frame keeps its size, the next one has the new size
    task automatic size_change();
        int w, h, nw, nh;
        w = 6; h = 4;
        random_set(0, 6, 4, 7, 5);
        load();
        wreg(18, {16'(h - 1), 16'(w - 1)});
        for (int k = 0; k < 30; k++) begin
            nw = (w == 6) ? 3 : 6;
            nh = (k % 3 == 0) ? 7 - h : (k % 3 == 1) ? 4 : 3;
            fork
                frame(w, h);
                begin repeat (k) @(negedge clk); wreg(18, {16'(nh - 1), 16'(nw - 1)}); end
            join
            w = nw; h = nh;
            frame(w, h);
            idle();
        end
    endtask

    // the whole maximum picture, one source pixel per step, upright and turned by 180 degrees
    task automatic span();
        p_gap = 0; p_ready = 100;
        wreg(18, 32'hffffffff);
        for (int k = 0; k < 2; k++) begin
            random_set(1, MAX_W, MAX_H, MAX_W, MAX_H);
            for (int i = 8; i < 13; i++) cs[i] = 0;
            cs[2] = k ? -131072 : 131072;  cs[3] = 0;  cs[4] = k ? (MAX_W/2 - 1)*131072 : -(MAX_W/2)*131072;
            cs[6] = cs[2];                 cs[5] = 0;  cs[7] = k ? (MAX_H/2 - 1)*131072 : -(MAX_H/2)*131072;
            cs[13] = 2048*4096;            cs[14] = 2048*4096;
            cs[15] = (MAX_W/2)*4096 + 1024; cs[16] = (MAX_H/2)*4096 + 1024;
            load();
            frame(MAX_W, MAX_H);
        end
        idle();
    endtask
    task automatic rdst(input logic [1:0] f);
        cfg_addr = 19;
        repeat (2) @(negedge clk);
        checks++;
        if (cfg_rdata[1:0] !== f) err($sformatf("flags %b expected %b", cfg_rdata[1:0], f));
    endtask

    // each register alone: a commit after a single write changes this register only, the others keep their values
    task automatic partial_sets();
        random_set(0, 8, 6, 9, 7);
        load();
        wreg(18, {16'd5, 16'd7});
        for (int k = 0; k < 34; k++) begin
            random_set(k % 2, 8, 6, 9, 7);
            wreg(k % 17, cs[k % 17]);
            wreg(17, 0);
            frame(8, 6);
        end
        // writes without a commit have no effect
        for (int k = 0; k < 17; k++) wreg(k, $urandom);
        frame(8, 6);
        idle();
    endtask

    // one-clock reset at every clock of a run: one frame going out, one waiting, a third coming in, a commit pending.
    // In the clock after the reset the next set and frame start.
    task automatic reset_sweep(input int step);
        int len;
        len = 420;
        for (int c = 1; c <= len; c += step) begin
            p_ready = (c % 3 == 0) ? 30 : 100; p_gap = 0;
            fork
                begin
                    wreg(18, {16'd2, 16'd4});
                    frame(5, 3); frame(5, 3); frame(5, 3); frame(5, 3);
                    put(1, 1, 1); put(1, 0, 0);
                    frame(5, 3); frame(5, 3);
                    while (!abort) begin put($urandom, 1, 0); put($urandom, 0, 0); end
                end
                begin
                    repeat (2) @(negedge clk);
                    while (!abort) begin
                        random_set(c % 2, 5, 3, 7, 6);
                        for (int i = 0; i < 17; i++) wreg(i, cs[i]);
                        wreg(17, 0);
                    end
                end
                begin
                    repeat (c) @(negedge clk);
                    rst = 1; abort = 1;
                    @(negedge clk) rst = 0;
                end
            join
            abort = 0;
            p_ready = 100;
            random_set(1, MAX_W, MAX_H, 6, 5);
            // a whole frame waits for the first commit
            if (c % 8 == 5) begin
                wreg(18, {16'd1, 16'd2});
                frame(3, 2);
                repeat (60) @(negedge clk);
                load();
            end
            // the maximum size holds again, one frame of it, and two small ones
            else fork
                load();
                begin
                    if (c % 8 == 1) frame(MAX_W, MAX_H);
                    else begin put($urandom, 1, MAX_W == 1); put($urandom, 0, 1); end
                end
            join
            wreg(18, {16'd1, 16'd2});
            frame(3, 2); frame(3, 2);
            idle();
        end
    endtask

    // ends of the ranges; clamped edges, so that a position beyond the wrong side of the picture shows
    task automatic limits();
        p_gap = 0; p_ready = 100;
        wreg(18, 32'hffffffff);
        // widest and highest output, largest steps of both signs
        for (int k = 0; k < 4; k++) begin
            random_set(1, MAX_W, MAX_H, (k < 2) ? 4096 : 3, (k < 2) ? 3 : 4096);
            cs[1][24] = 1;
            for (int i = 2; i < 8; i++) cs[i] = ((k + i) % 2) ? 32'h7fffffff : 32'h80000000;
            if (k == 1) begin cs[2] = 1; cs[3] = 0; cs[4] = 0; cs[5] = 0; cs[6] = -3; cs[7] = 5; end
            if (k == 3) begin cs[2] = 268435456/4096; cs[3] = 268435456/2048; cs[4] = -268435456; cs[5] = 0; cs[6] = 268435456/4096; cs[7] = -268435456/2; end
            load();
            frame(MAX_W, MAX_H);
        end
        idle();
        // corners of the normalised square with coefficients of both signs: every saturation, both ways
        for (int k = 0; k < 128; k++) begin
            random_set(1, MAX_W, MAX_H, 2, 2);
            cs[1][24] = 1;
            cs[2] = 0; cs[3] = 0; cs[5] = 0; cs[6] = 0;
            cs[4] = k[0] ? 32'h3fffffff : 32'hc0000000;
            cs[7] = k[1] ? 32'h3fffffff : 32'hc0000000;
            for (int i = 0; i < 5; i++) cs[8 + i] = k[2 + i] ? 32'h7fffff : 32'h800000;
            cs[13] = (k % 3) ? 1 + $urandom % 2048 : 32'hffffff;
            cs[14] = (k % 3) ? 1 + $urandom % 2048 : 32'hffffff;
            cs[15] = (k % 5) ? rs(16) : k[1] ? 32'h0ffffff : 32'h1000000;
            cs[16] = (k % 5) ? rs(16) : k[0] ? 32'h0ffffff : 32'h1000000;
            load();
            frame(MAX_W, MAX_H);
        end
        idle();
    endtask

    // last lines of a 4096 x 4096 frame with the largest steps, the lines between skipped in design and model
    task automatic last_lines();
        p_gap = 0; p_ready = 100;
        wreg(18, 32'hffffffff);
        for (int k = 0; k < 2; k++) begin
            random_set(1, MAX_W, MAX_H, 4096, 4096);
            cs[1][24] = 1;
            cs[2] = k ? 32'h7fffffff : 32'h80000000; cs[3] = cs[2]; cs[4] = cs[2];
            cs[5] = ~cs[2]; cs[6] = ~cs[2]; cs[7] = ~cs[2];
            load();
            frame(MAX_W, MAX_H);
            while (!(eng == 1 && mv == 2 && mu == 100)) @(negedge clk);
            mv = 4094; dut.v = 4094;
            dut.rx = 45'(4094*longint'($signed(cs[3])) + $signed(cs[4]));
            dut.ry = 45'(4094*longint'($signed(cs[6])) + $signed(cs[7]));
            dut.ax = 45'(longint'(mu)*$signed(cs[2]) + 4094*longint'($signed(cs[3])) + $signed(cs[4]));
            dut.ay = 45'(longint'(mu)*$signed(cs[5]) + 4094*longint'($signed(cs[6])) + $signed(cs[7]));
            idle();
        end
    endtask

    // pictures of gen_warp.py; needs MAX_W >= 48, MAX_H >= 36
    task automatic reference();
        logic [23:0] src [0:1727], rf [0:4799];
        logic [31:0] cf [0:67];
        int bad;
        $readmemh("warp_src.hex", src);
        $readmemh("warp_exp.hex", rf);
        $readmemh("warp_cfg.hex", cf);
        p_gap = 0; p_ready = 100;
        wreg(18, {16'd35, 16'd47});
        for (int k = 0; k < 4; k++) begin
            for (int i = 0; i < 17; i++) cs[i] = cf[17*k + i];
            idle();
            load();
            bad = 0;
            fork
                for (int i = 0; i < 1728; i++) put(src[i], i == 0, i % 48 == 47);
                for (int i = 0; i < 1200; i++) begin
                    do @(posedge clk); while (!(m_valid && m_ready));
                    checks++;
                    if (m_data !== rf[1200*k + i]) begin bad++; if (bad == 1) err($sformatf("picture %0d pixel %0d got %h, python %h", k, i, m_data, rf[1200*k + i])); end
                end
            join
            $display("env %0d: reference picture %0d, %0d wrong pixels", ID, k, bad);
        end
        idle();
    endtask

    // frame time with a sink that is always ready, and first pixel after the last input pixel, as documented
    task automatic timing();
        longint t0, t1, t2;
        idle();
        p_ready = 100; p_gap = 0;
        random_set(0, 4, 2, 11, 9);
        load();
        wreg(18, {16'd1, 16'd3});
        fork
            begin frame(4, 2); t0 = now; frame(4, 2); end
            begin
                do @(posedge clk); while (!(m_valid && m_user)); t1 = now;
                do @(posedge clk); while (!(m_valid && m_user)); t2 = now;
            end
        join
        idle();
        $display("env %0d: first pixel %0d clocks after the last input pixel, frame period %0d for %0d pixels", ID, t1 - t0, t2 - t1, 99);
        checks += 2;
        if (t1 - t0 != 40) err("latency");
        if (t2 - t1 != 99 + 37) err("frame period");
    endtask

    // both buffers filled with a pattern that differs from pixel to pixel, in the design and in the model
    function automatic logic [23:0] pattern(input int b, input int px, input int py);
        pattern = 24'(px*40503) ^ 24'(py*69069) ^ (b ? 24'h5a3c96 : 24'h0);
    endfunction
    event prefill;
    genvar gb, gp;
    generate for (gb = 0; gb < 2; gb = gb + 1) begin : g_fb
        for (gp = 0; gp < 4; gp = gp + 1) begin : g_fp
            always @(prefill) for (int k = 0; k < MAX_W*MAX_H/4; k++)
                dut.g_buf[gb].g_bank[gp].mem[k] = pattern(gb, 2*(k % (MAX_W/2)) + gp % 2, 2*(k / (MAX_W/2)) + gp / 2);
        end
    end endgenerate
    task automatic fill_buffers();
        for (int b = 0; b < 2; b++) for (int j = 0; j < MAX_H; j++) for (int i = 0; i < MAX_W; i++)
            img[(b*MAX_H + j)*MAX_W + i] = pattern(b, i, j);
        -> prefill;
        @(negedge clk);
    endtask
    // a frame of the maximum size of which only lines 0..3, the middle four and the last four are sent
    task automatic skipped_frame();
        for (int j = 0; j < MAX_H; j++) if (j < 4 || (j >= MAX_H/2 - 2 && j < MAX_H/2 + 2) || j >= MAX_H - 4) begin
            if (j == MAX_H/2 - 2 || j == MAX_H - 4) begin y = j; dut.wy = j; end
            for (int i = 0; i < MAX_W; i++) put($urandom, i == 0 && j == 0, i == MAX_W - 1);
        end
    endtask

    task automatic start_up();
        repeat (3) @(negedge clk);
        pulse_rst();
        // no output before the first commit
        frame(MAX_W, MAX_H);
        repeat (100) @(negedge clk);
        random_set(0, MAX_W, MAX_H, 5, 4);
        load();
        idle();
    endtask

    task automatic report(input int full_cov);
        idle();
        $display("env %0d: %0dx%0d: %0d checks %0d errors; %0d frames out, %0d dropped, %0d stray pixels; waits: input %0d, output %0d, registers %0d",
                 ID, MAX_W, MAX_H, checks, errors, n_frames, n_drop, n_stray, n_wait, n_stall, n_cwait);
        $display("env %0d: saturated x %0d/%0d y %0d/%0d h2 %0d/%0d h1 %0d/%0d f %0d/%0d xd %0d/%0d yd %0d/%0d; taps outside l %0d r %0d t %0d b %0d, clamped %0d",
                 ID, c_sat[0], c_sat[1], c_sat[2], c_sat[3], c_sat[4], c_sat[5], c_sat[6], c_sat[7], c_sat[8], c_sat[9], c_sat[10], c_sat[11],
                 c_sat[12], c_sat[13], c_out[0], c_out[1], c_out[2], c_out[3], c_clamp);
        if (full_cov) begin
            for (int i = 0; i < 14; i++) if (c_sat[i] == 0) err($sformatf("coverage: saturation %0d", i));
            for (int i = 0; i < 4; i++) if (c_out[i] < 100) err("coverage: taps outside");
            if (c_clamp < 100 || n_drop < 10 || n_stray < 10 || n_wait < 100 || n_stall < 100 || n_cwait < 100) err("coverage");
        end
    endtask
endmodule

module tb_image_warp;
    logic clk = 0;
    logic [5:0] on = 6'b000001;                   // only one instance is clocked at a time
    always #5 clk = !clk;
    wire clk1 = clk & on[0], clk2 = clk & on[1], clk3 = clk & on[2], clk4 = clk & on[3], clk5 = clk & on[4], clk6 = clk & on[5];

    warp_env #(.ID(1), .MAX_W(16),   .MAX_H(8))   e1 (.clk(clk1));
    warp_env #(.ID(2), .MAX_W(64),   .MAX_H(36))  e2 (.clk(clk2));
    warp_env #(.ID(3), .MAX_W(4),    .MAX_H(2))   e3 (.clk(clk3));
    warp_env #(.ID(4), .MAX_W(1024), .MAX_H(768)) e4 (.clk(clk4));     // the defaults of the design
    warp_env #(.ID(5), .MAX_W(4096), .MAX_H(2))    e5 (.clk(clk5));
    warp_env #(.ID(6), .MAX_W(4),    .MAX_H(4096)) e6 (.clk(clk6));

    task automatic sw(input logic [5:0] n);
        @(negedge clk);
        #1 on = n;
        @(negedge clk);
    endtask

    int checks, errors;
    bit extended;
    initial begin
        extended = $test$plusargs("extended");
        e1.start_up();
        e1.timing();
        e1.flags();
        e1.size_change();
        e1.partial_sets();
        e1.random_frames(extended ? 300 : 80);
        e1.limits();
        e1.last_lines();
        e1.reset_sweep(1);
        e1.report(1);

        sw(6'b000010);
        e2.start_up();
        e2.reference();
        e2.random_frames(extended ? 40 : 8);
        e2.report(0);

        sw(6'b000100);
        e3.start_up();
        e3.timing();
        e3.random_frames(extended ? 200 : 60);
        e3.report(0);

        sw(6'b001000);
        repeat (3) @(negedge clk4);
        e4.pulse_rst();
        if (extended) begin
            // lens correction of a full picture, half a turn (the last source line is needed first), reduction to a thumbnail
            for (int i = 0; i < 17; i++) e4.cs[i] = 0;
            e4.cs[0] = {16'd767, 16'd1023};
            e4.cs[1] = 24'h102030;
            e4.cs[2] = 268435456/800; e4.cs[4] = -1023*(268435456/1600);
            e4.cs[6] = 268435456/800; e4.cs[7] = -767*(268435456/1600);
            e4.cs[8] = -262144; e4.cs[9] = 62915; e4.cs[10] = -5243; e4.cs[11] = 1049; e4.cs[12] = -734;
            e4.cs[13] = 800*4096; e4.cs[14] = 800*4096; e4.cs[15] = 1023*2048; e4.cs[16] = 767*2048;
            e4.load();
            e4.frame(1024, 768);
            for (int i = 8; i < 13; i++) e4.cs[i] = 0;
            e4.cs[2] = -e4.cs[2]; e4.cs[4] = -e4.cs[4]; e4.cs[6] = -e4.cs[6]; e4.cs[7] = -e4.cs[7];
            e4.load();
            e4.frame(1024, 768);
            e4.random_set(0, 1024, 768, 160, 120);
            e4.cs[2] = 268435456/125; e4.cs[3] = 268435456/900; e4.cs[4] = -170000000; e4.cs[5] = 268435456/1000; e4.cs[6] = 268435456/125; e4.cs[7] = -130000000;
            e4.cs[13] = 800*4096; e4.cs[14] = 800*4096; e4.cs[15] = 1023*2048; e4.cs[16] = 767*2048;
            e4.load();
            e4.frame(1024, 768);
        end
        else begin
            e4.fill_buffers();
            for (int i = 0; i < 17; i++) e4.cs[i] = 0;
            e4.cs[1] = 24'h102030;
            e4.cs[13] = 800*4096; e4.cs[14] = 800*4096; e4.cs[15] = 1023*2048; e4.cs[16] = 767*2048;
            // seven lines of 1024 pixels, one source pixel per step, 127 1/3 lines apart and falling by almost four lines from left to
            // right: they cross all lines that were sent. The second frame, in the other buffer, is read turned by 180 degrees
            e4.cs[0] = {16'd6, 16'd1023};
            e4.cs[2] = 268435456/800;     e4.cs[4] = -1023*(268435456/1600);
            e4.cs[5] = 1307; e4.cs[6] = 42725977; e4.cs[7] = -767*(268435456/1600);
            e4.load();
            e4.skipped_frame();
            for (int i = 2; i < 8; i++) e4.cs[i] = -e4.cs[i];
            e4.load();
            e4.skipped_frame();
            // the whole picture with lens correction in 160x120, then rotated and reduced
            e4.cs[0] = {16'd119, 16'd159};
            e4.cs[2] = 268435456/125; e4.cs[3] = 0; e4.cs[4] = -159*(268435456/250);
            e4.cs[5] = 0; e4.cs[6] = 268435456/125; e4.cs[7] = -119*(268435456/250);
            e4.cs[8] = -262144; e4.cs[9] = 62915; e4.cs[10] = -5243; e4.cs[11] = 1049; e4.cs[12] = -734;
            e4.load();
            e4.skipped_frame();
            for (int i = 8; i < 13; i++) e4.cs[i] = 0;
            e4.cs[3] = 268435456/900; e4.cs[5] = 268435456/1000;
            e4.load();
            e4.skipped_frame();
        end
        e4.report(0);

        sw(6'b010000);
        e5.start_up();
        e5.span();
        e5.random_frames(extended ? 12 : 3);
        e5.report(0);

        sw(6'b100000);
        e6.start_up();
        e6.span();
        e6.random_frames(extended ? 12 : 3);
        e6.report(0);

        checks = e1.checks + e2.checks + e3.checks + e4.checks + e5.checks + e6.checks;
        errors = e1.errors + e2.errors + e3.errors + e4.errors + e5.errors + e6.errors;
        if (errors == 0) $display("PASS (%0d checks)", checks);
        else             $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    initial begin
        #200ms;
        $display("FAIL: timeout");
        $finish;
    end
endmodule
