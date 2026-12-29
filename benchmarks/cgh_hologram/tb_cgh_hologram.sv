// Self-checking testbench for cgh_hologram. The reference is computed here from the definition, pixel by
// pixel and point by point, with $cos, $sin and $atan2; it shares no structure with the array.
//  - complex sums of all pixels, compared exactly at the shadow registers
//  - output pixels, order, number of beats, out_last, stability under stalls. arg U may be either neighbour
//    if the exact value is within 0.0005 step of a rounding boundary (error of the CORDIC); counted. Frames
//    with one point have many such pixels: their phase is a multiple of 1/8 step
//  - angle before byte rounding, within 0.0005 step of $atan2 of each nonzero quantized sum
//  - the fixed-point sums against the wave formula in real arithmetic, within the documented rounding
//  - cos/sin table of two pixels, length of the table set-up, clocks per frame
//  - busy in every clock: high in the set-up and from the start to the last beat taken, low otherwise
//  - points of the next frame loaded while a frame runs, start ignored in a frame and in the set-up
//  - frames started in the first clock in which busy is low
//  - one-clock resets in frames and in the table set-up, each followed by complete frames or a table check
// The ordinary run checks the setup boundary, both full-depth point banks, one or a few
// cases of every item above on the 8 x 4 array and a two-block frame on the default array.
// Define CGH_EXTENDED for the complete suite on both reduced arrays and all four default
// frames, including the maximum coherent sum.
`timescale 1ns/1ns

module cgh_harness #(
    parameter int COLS = 8, ROWS = 4, LANES = 2, POINTS = 64,
    parameter int MAXPIX = 32768
) ();
    localparam int PW = $clog2(POINTS), ACC = 32 + PW, STEPS = COLS*ROWS/LANES;
    localparam int REG = 1 << (PW+2);
    localparam int FIRST_START_EDGE = 2078;       // first rising edge with rst low is edge 1
    localparam real PI = 3.14159265358979323846;
    localparam real ANG_TOL = 0.0005;            // steps of 1/256 turn

    logic clk = 0, run = 0, rst = 1;
    always #5 if (run) clk = ~clk;
    logic               cfg_valid = 0, busy, out_valid, out_ready = 1, out_last;
    logic [PW+2:0]      cfg_addr = 0;
    logic [31:0]        cfg_data = 0;
    logic [8*LANES-1:0] out_data;
    cgh_hologram #(.COLS(COLS), .ROWS(ROWS), .LANES(LANES), .POINTS(POINTS)) dut (.*);

    integer errors = 0, seed = 3, cyc = 0, stall = 0;
    integer n_sum = 0, n_pix = 0, n_amb = 0, n_frame = 0;
    task fail(input [8*32-1:0] what, input [63:0] got, input [63:0] exp);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR %m %0t: %0s got %0h expected %0h", $time, what, got, exp);
            if (errors == 200) begin $display("FAIL too many errors"); $finish; end
        end
    endtask

    // ------------------------------------------------------------ reference
    integer          tc [0:2047], ts [0:2047];
    integer          X [0:POINTS-1], Y [0:POINTS-1], R [0:POINTS-1], A [0:POINTS-1], F [0:POINTS-1];
    longint          e_re [0:MAXPIX-1], e_im [0:MAXPIX-1];     // frame being prepared
    integer          e_val [0:MAXPIX-1], e_alt [0:MAXPIX-1], e_n = 0;
    longint          w_re [0:MAXPIX-1], w_im [0:MAXPIX-1];     // frame being checked
    integer          w_val [0:MAXPIX-1], w_alt [0:MAXPIX-1], w_n = 0;
    real             e_ang [0:MAXPIX-1], w_ang [0:MAXPIX-1];   // exact angle in steps, -1000 for a zero sum
    real             worst = 0.0, worst_ang = 0.0;
    initial for (int k = 0; k < 2048; k++) begin
        tc[k] = $rtoi($floor(32767.0 * $cos(2.0*PI*k/2048.0) + 0.5));
        ts[k] = $rtoi($floor(32767.0 * $sin(2.0*PI*k/2048.0) + 0.5));
    end

    function automatic integer rnd(input integer n);
        rnd = $unsigned($random(seed)) % n;
    endfunction

    // t = floor(floor(rho*d/2^16) * d / 2^12) mod 2^16
    function automatic integer term(input integer rho, input integer d);
        longint a, p;
        a = longint'(rho) * longint'(d);
        a = a >>> 16;
        p = a * longint'(d);
        term = int'((p >>> 12) & 64'hFFFF);
    endfunction

    integer m_n, m_bx, m_by, m_mode, m_shift;
    task reference;
        integer px, py, k, i;
        longint sr, si, v;
        real    fr, fi, ph, amp, d2, ang, u, err;
        begin
            i = 0;
            for (int b = 0; b < m_by; b++) for (int a = 0; a < m_bx; a++)
            for (int r = 0; r < ROWS; r++) for (int c = 0; c < COLS; c++) begin
                px = a*COLS + c; py = b*ROWS + r;
                sr = 0; si = 0; fr = 0.0; fi = 0.0; amp = 0.0;
                for (int j = 0; j < m_n; j++) begin
                    k = (term(R[j], px*16 - X[j]) + term(R[j], py*16 - Y[j]) + F[j] + 16) & 65535;
                    k = k >> 5;
                    sr = sr + longint'(A[j]) * tc[k];
                    si = si + longint'(A[j]) * ts[k];
                    d2 = (px - X[j]/16.0)*(px - X[j]/16.0) + (py - Y[j]/16.0)*(py - Y[j]/16.0);
                    ph = R[j] / 68719476736.0 * d2 + F[j] / 65536.0;
                    ph = 2.0*PI * (ph - $floor(ph));
                    fr = fr + A[j] * $cos(ph);
                    fi = fi + A[j] * $sin(ph);
                    amp = amp + A[j];
                end
                // Phase error at most 2^-12 (table) + 2 * 2^-12 (a, for |d| up to 4096) + 2 * 2^-16 (t) turns,
                // table rounding at most 0.71 / 32767
                fr = sr / 32767.0 - fr; fi = si / 32767.0 - fi;
                err = $sqrt(fr*fr + fi*fi) / (amp + 1.0);
                if (err > worst) worst = err;
                if (err > 2.0*PI*(3.0/4096.0 + 2.0/65536.0) + 0.0001) fail("distance from the wave formula", i, 0);
                e_re[i] = sr; e_im[i] = si;
                e_ang[i] = (sr == 0 && si == 0) ? -1000.0 : $atan2(1.0*si, 1.0*sr) * 128.0 / PI;
                if (m_mode == 1) begin
                    v = (sr >>> m_shift) + 128;
                    e_val[i] = (v < 0) ? 0 : (v > 255) ? 255 : int'(v);
                    e_alt[i] = e_val[i];
                end else if (sr == 0 && si == 0) begin
                    e_val[i] = 0; e_alt[i] = 0;
                end else begin
                    ang = e_ang[i] + 256.5;
                    u = ang - $floor(ang);
                    e_val[i] = $rtoi($floor(ang)) & 255;
                    e_alt[i] = (u < ANG_TOL) ? (e_val[i] + 255) & 255 : (u > 1.0 - ANG_TOL) ? (e_val[i] + 1) & 255 : e_val[i];
                end
                i = i + 1;
            end
            e_n = i;
        end
    endtask

    // ------------------------------------------------------------ checkers
    integer si = 0, ai = 0, oi = 0, frame_start = 0, frame_clocks = 0;
    wire signed [ACC-1:0] sr_l [0:LANES-1], si_l [0:LANES-1];
    for (genvar l = 0; l < LANES; l++) begin : g_l
        assign sr_l[l] = dut.sum[l][ACC-1:0];
        assign si_l[l] = dut.sum[l][2*ACC-1:ACC];
    end
    wire [23:0]           z_l [0:LANES-1];       // angle of a lane before the rounding, 24 clocks after the sum
    for (genvar l = 0; l < LANES; l++) begin : g_z
        assign z_l[l] = dut.g_lane[l].u_lane.z[18];
    end
    real                  dev;
    integer               n_ang = 0, n_first = 0, n_rcopy = 0;
    logic                 ended = 0;             // the last beat of a frame was taken in the clock before
    logic                 held = 0;
    logic [8*LANES:0]     was;
    integer               g;
    logic                 live = 0;              // a frame was started and its last beat is not taken yet
    integer               since = 0;             // completed rising edges since the last reset
    wire                  setup_busy = since < FIRST_START_EDGE - 1;
    wire                  expect_busy = setup_busy || live;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        since <= rst ? 0 : since + 1;
        ended <= !rst && out_valid === 1'b1 && out_ready && out_last;
        if (ended && !rst && cfg_valid && cfg_addr == (PW+3)'(REG + 4)) n_first = n_first + 1;
        if (rst && dut.ld[ROWS*COLS-1] === 1'b1) n_rcopy = n_rcopy + 1;   // reset while the read-out is armed
        if (rst) live <= 0;
        else begin
            if (busy !== expect_busy) fail("busy", busy, expect_busy);
            if (cfg_valid && cfg_addr == (PW+3)'(REG + 4)) begin
                if (since + 1 == FIRST_START_EDGE - 1 || since + 1 == FIRST_START_EDGE)
                    $display("%m: start offered on edge %0d, busy=%b", since + 1, busy);
                if (!expect_busy) live <= 1;
            end
        end
        out_ready <= (stall == 100) ? (cyc % 1500) >= 1400 : rnd(100) >= stall;
        if (rst) held <= 0;
        else begin
            if (dut.step_r) for (int l = 0; l < LANES; l++) begin
                if (si >= w_n) fail("sum beyond the frame", si, w_n);
                else begin
                    if (longint'(sr_l[l]) !== w_re[si]) fail("real sum", 64'(sr_l[l]), w_re[si]);
                    if (longint'(si_l[l]) !== w_im[si]) fail("imaginary sum", 64'(si_l[l]), w_im[si]);
                end
                si = si + 1; n_sum = n_sum + 1;
            end
            if (dut.ov[23]) for (int l = 0; l < LANES; l++) begin
                if (ai < w_n && w_ang[ai] > -999.0) begin
                    dev = z_l[l] / 65536.0 - w_ang[ai];
                    dev = dev - 256.0 * $floor(dev / 256.0 + 0.5);
                    if (dev < 0.0) dev = -dev;
                    if (dev > worst_ang) worst_ang = dev;
                    if (^z_l[l] === 1'bx || dev > ANG_TOL) fail("angle error in 1e-6 step", $rtoi(dev * 1.0e6), 500);
                    n_ang = n_ang + 1;
                end
                ai = ai + 1;
            end
            if (held && (out_valid !== 1'b1 || {out_last, out_data} !== was)) fail("stalled beat changed", {out_last, out_data}, was);
            held <= (out_valid === 1'b1) && !out_ready;
            was  <= {out_last, out_data};
            if (out_valid !== 1'b0 && out_ready) begin
                if (busy !== 1'b1) fail("busy during output", busy, 1);
                if (out_last !== (oi + LANES == w_n)) fail("out_last", out_last, oi);
                for (int l = 0; l < LANES; l++) begin
                    g = out_data[8*l +: 8];
                    if (oi >= w_n) fail("pixel beyond the frame", oi, w_n);
                    else if (^out_data[8*l +: 8] === 1'bx || (g != w_val[oi] && g != w_alt[oi]))
                        fail("pixel", out_data[8*l +: 8], w_val[oi]);
                    else if (g != w_val[oi]) n_amb = n_amb + 1;
                    oi = oi + 1; n_pix = n_pix + 1;
                end
                if (out_last) begin frame_clocks = cyc - frame_start; live <= 0; end
            end
        end
    end

    // ------------------------------------------------------------ driver
    task cfg(input integer a, input [31:0] d);
        begin
            cfg_valid <= 1; cfg_addr <= (PW+3)'(a); cfg_data <= d;
            @(posedge clk);
            cfg_valid <= 0;
        end
    endtask

    // style 0: points around the frame   1: largest distances and rho   2..5: rho = 0, full amplitude, all in
    // phase at 0, 1/4, 1/2, 3/4 turn    6: no light    7: any legal value    8..11: real part 128, 127, -129,
    // -128 after a shift by 15, for one point
    task prepare(input integer style, n, bx, by, mode, shift);
        integer wx, wy;
        begin
            m_n = n; m_bx = bx; m_by = by; m_mode = mode; m_shift = shift;
            wx = bx * COLS; wy = by * ROWS;
            if (wx * wy > MAXPIX || n > POINTS) begin $display("FAIL bench arrays too small"); $finish; end
            for (int j = 0; j < n; j++) begin
                R[j] = rnd(1 << (16 + rnd(11)));
                A[j] = rnd(65536); F[j] = rnd(65536);
                X[j] = rnd(16*(wx + 400)) - 3200; Y[j] = rnd(16*(wy + 400)) - 3200;
                if (style == 1) begin
                    X[j] = rnd(2) ? 65535 : 16*(wx - 1) - 65535;
                    Y[j] = rnd(2) ? 65535 : 16*(wy - 1) - 65535;
                    R[j] = (1 << 26) - 1 - rnd(3);
                end
                if (style >= 2 && style <= 5) begin R[j] = 0; A[j] = 65535; F[j] = (style - 2) * 16384; end
                if (style == 6) A[j] = 0;
                if (style >= 8) begin R[j] = 0; A[j] = (style % 2 == 0) ? 129 : 128; F[j] = (style >= 10) ? 32768 : 0; end
                if (style == 7) begin
                    X[j] = 65535 - rnd(131071 - 16*(wx - 1)); Y[j] = 65535 - rnd(131071 - 16*(wy - 1));
                    R[j] = rnd(1 << 26);
                end
            end
            load_points;
        end
    endtask

    task load_points;
        begin
            reference;
            for (int j = 0; j < m_n; j++) begin
                cfg(4*j, X[j]); cfg(4*j + 1, Y[j]); cfg(4*j + 2, R[j]); cfg(4*j + 3, {A[j][15:0], F[j][15:0]});
            end
            cfg(REG, m_n); cfg(REG + 1, m_bx); cfg(REG + 2, m_by); cfg(REG + 3, m_mode * 64 + m_shift);
            // must be ignored, in a frame and in the table set-up; not sent when the frame ends in this clock
            if (busy === 1'b1 && !(out_valid === 1'b1 && out_last)) cfg(REG + 4, 0);
        end
    endtask

    task await_idle;
        integer lim;
        begin
            lim = cyc + 400000;
            while (busy !== 1'b0 && cyc < lim) @(posedge clk);
            if (busy !== 1'b0) begin fail("busy does not end", busy, 0); $display("FAIL"); $finish; end
        end
    endtask

    task finish_frame;                           // the running frame is complete, nothing follows
        begin
            await_idle;
            if (si != w_n) fail("sums of the frame", si, w_n);
            if (ai != w_n) fail("angles of the frame", ai, w_n);
            if (oi != w_n) fail("pixels of the frame", oi, w_n);
        end
    endtask

    task launch;                                 // start the prepared frame
        begin
            finish_frame;
            start_frame;
        end
    endtask

    task launch_now;                             // the same in the first idle clock after the running frame
        begin
            if (busy !== 1'b1) begin $display("FAIL bench: the frame ended before the next one was prepared"); $finish; end
            while (!(out_valid === 1'b1 && out_ready && out_last)) @(posedge clk);
            #1;                                  // the checkers have taken the last beat
            finish_frame;
            start_frame;
        end
    endtask

    task start_frame;
        begin
            for (int i = 0; i < e_n; i++) begin
                w_re[i] = e_re[i]; w_im[i] = e_im[i]; w_val[i] = e_val[i]; w_alt[i] = e_alt[i];
                w_ang[i] = e_ang[i];
            end
            w_n = e_n; si = 0; ai = 0; oi = 0; n_frame = n_frame + 1;
            cfg(REG + 4, 0);
            frame_start = cyc;
            @(posedge clk);
            if (busy !== 1'b1) fail("busy after start", busy, 1);
        end
    endtask

    task reset;
        begin
            rst <= 1; cfg_valid <= 0;
            @(posedge clk);
            rst <= 0;
            w_n = 0; si = 0; ai = 0; oi = 0;
            @(posedge clk);
        end
    endtask

    task check_speed(input integer n, blocks);   // frame just finished, no stalls
        integer per, lim;
        begin
            finish_frame;
            per = (n > STEPS + COLS + ROWS + 14) ? n : STEPS + COLS + ROWS + 14;
            lim = (blocks - 1) * per + n + STEPS + COLS + ROWS + 42;
            $display("%m: %0d points, %0d blocks in %0d clocks (expected %0d)", n, blocks, frame_clocks, lim);
            if (frame_clocks != lim) fail("clocks per frame", frame_clocks, lim);
        end
    endtask

    task check_setup;
        begin
            while (since < FIRST_START_EDGE - 1) @(posedge clk);
            @(negedge clk);                      // final local table write has committed
            for (int k = 0; k < 2048; k++) begin
                if (dut.g_row[0].g_pix[0].u_pix.tab[k] !== {ts[k][15:0], tc[k][15:0]})
                    fail("table, first pixel", dut.g_row[0].g_pix[0].u_pix.tab[k], {ts[k][15:0], tc[k][15:0]});
                if (dut.g_row[ROWS-1].g_pix[COLS-1].u_pix.tab[k] !== {ts[k][15:0], tc[k][15:0]})
                    fail("table, last pixel", dut.g_row[ROWS-1].g_pix[COLS-1].u_pix.tab[k], {ts[k][15:0], tc[k][15:0]});
            end
        end
    endtask

    task run_small;
        begin
            run = 1;
            reset;
            check_setup;
            // speed, without stalls: many points, then the read-out as the limit
            prepare(0, POINTS, 3, 2, 0, 0); launch; check_speed(POINTS, 6);
            prepare(0, 1, 4, 3, 0, 0);      launch; check_speed(1, 12);
            // full scale of both components and signs, no light, all output formats
            for (int s = 2; s <= 6; s++) begin
                prepare(s, POINTS, 1, 1, 0, 0);           launch;
                prepare(s, POINTS, 1, 1, 1, ACC - 9);     launch;
                prepare(s, POINTS, 1, 1, 1, ACC - 8);     launch;
            end
            for (int s = 0; s < 64; s++) begin prepare(7, 1 + rnd(POINTS), 1, 1, 1, s); launch; end
            for (int s = 8; s < 12; s++) begin prepare(s, 1, 1, 1, 1, 15); launch; end   // both sides of the clip limits
            // largest frames in both directions
            prepare(7, 1, 2048/COLS, 1, 0, 0); launch;
            prepare(7, 1, 1, 2048/ROWS, 0, 0); launch;
            for (int k = 0; k < 60; k++) begin
                stall = (k % 5 == 0) ? 100 : (k % 5 == 1) ? 50 : (k % 5 == 2) ? 90 : 0;
                prepare((k % 3 == 0) ? 1 : (k % 3 == 1) ? 7 : 0, (k % 4 == 0) ? 1 + rnd(3) : 1 + rnd(POINTS),
                        1 + rnd(3), 1 + rnd(3), k % 2, 20 + rnd(16));
                launch;
            end
            // each frame started in the first idle clock after the one before
            stall = 0;
            prepare(0, 5, 2, 2, 0, 0); launch;
            for (int k = 0; k < 40; k++) begin
                stall = (k % 3 == 1) ? 50 : 0;
                prepare((k % 2) ? 7 : 0, 1 + rnd(8), 2, 1 + rnd(2), k % 2, 20 + rnd(10)); launch_now;
            end
            finish_frame;
            if (n_first != 40) fail("starts in the first idle clock", n_first, 40);
            // one-clock reset at every distance from the start of a frame, then two frames. The number of points
            // is constant, so that the reset also moves against the end of a block by one clock per pass
            for (int d = 0; d < 160; d++) begin
                stall = (d % 4 == 3) ? 100 : 0;
                prepare(0, 3, 2, 1, 0, 0); launch;
                repeat (d) @(posedge clk);
                reset;
                stall = 0;
                prepare(7, 1 + rnd(8), 1, 1, 0, 0); launch;
                prepare(0, 2, 1, 2, 0, 0); launch;
                finish_frame;
            end
            if (n_rcopy == 0) fail("resets while the read-out is armed", n_rcopy, 1);
            // reset during the table set-up: anywhere, then at every clock around the last table entry, which
            // must not end the set-up that follows
            for (int d = 0; d < 18; d++) begin
                reset;
                repeat ((d < 4) ? rnd(2060) : 2064 + d) @(posedge clk);
                reset;
                check_setup;
            end
            prepare(0, 9, 2, 2, 0, 0); launch; finish_frame;
            repeat (200) @(posedge clk);
            run = 0;
        end
    endtask

    // One case or a few of everything in run_small
    task run_brief;
        begin
            run = 1;
            reset;
            check_setup;
            prepare(0, POINTS, 3, 2, 0, 0); launch; check_speed(POINTS, 6);
            prepare(0, 1, 4, 3, 0, 0);      launch; check_speed(1, 12);
            for (int s = 2; s <= 6; s++) begin
                prepare(s, POINTS, 1, 1, 0, 0);           launch;
                prepare(s, POINTS, 1, 1, 1, ACC - 9);     launch;
            end
            for (int s = 0; s < 64; s = s + 3) begin prepare(7, 1 + rnd(POINTS), 1, 1, 1, s); launch; end
            for (int s = 8; s < 12; s++) begin prepare(s, 1, 1, 1, 1, 15); launch; end
            for (int k = 0; k < 10; k++) begin
                stall = (k % 5 == 0) ? 100 : (k % 5 == 1) ? 50 : (k % 5 == 2) ? 90 : 0;
                prepare((k % 3 == 0) ? 1 : (k % 3 == 1) ? 7 : 0, (k % 4 == 0) ? 1 + rnd(3) : 1 + rnd(POINTS),
                        1 + rnd(3), 1 + rnd(3), k % 2, 20 + rnd(16));
                launch;
            end
            stall = 0;
            prepare(0, 5, 2, 2, 0, 0); launch;
            for (int k = 0; k < 6; k++) begin
                stall = (k % 3 == 1) ? 50 : 0;
                prepare((k % 2) ? 7 : 0, 1 + rnd(8), 2, 1 + rnd(2), k % 2, 20 + rnd(10)); launch_now;
            end
            finish_frame;
            if (n_first != 6) fail("starts in the first idle clock", n_first, 6);
            for (int d = 0; d < 160; d = d + 4) begin
                stall = (d % 16 == 12) ? 100 : 0;
                prepare(0, 3, 2, 1, 0, 0); launch;
                repeat (d) @(posedge clk);
                reset;
                stall = 0;
                prepare(7, 1 + rnd(8), 1, 1, 0, 0); launch;
                prepare(0, 2, 1, 2, 0, 0); launch;
                finish_frame;
            end
            for (int d = 3; d < 18; d++) begin   // a reset in the set-up, then at every clock around its last entry
                reset;
                repeat ((d == 3) ? 1000 : 2064 + d) @(posedge clk);
                reset;
                check_setup;
            end
            prepare(0, 9, 2, 2, 0, 0); launch; finish_frame;
            repeat (200) @(posedge clk);
            run = 0;
        end
    endtask

    task run_full(input bit extended);
        begin
            run = 1;
            reset;
            check_setup;
            if (extended) begin
                prepare(0, 400, 2, 1, 0, 0); launch;         // more points than read-out clocks
            end
            prepare(7, 40, 1, 2, 1, 26); launch;
            check_speed(40, 2);
            if (extended) begin
                prepare(2, POINTS, 1, 1, 0, 0); launch;      // full scale of the accumulators
                prepare(5, 100, 1, 1, 0, 0); launch;
                finish_frame;
            end
            repeat (200) @(posedge clk);
            run = 0;
        end
    endtask

    // Offer start on consecutive edges spanning the end of setup. The first point
    // reads the last table word written, and both points contribute to every pixel.
    task run_setup_boundary;
        begin
            run = 1;
            reset;
            m_n = 2; m_bx = 1; m_by = 1; m_mode = 0; m_shift = 0;
            X[0] = 0; Y[0] = 0; R[0] = 0; A[0] = 30000; F[0] = 65504;
            X[1] = 0; Y[1] = 0; R[1] = 0; A[1] = 5000;  F[1] = 16384;
            load_points;
            while (since < FIRST_START_EDGE - 2) @(negedge clk);
            cfg(REG + 4, 0);
            if (since + 1 != FIRST_START_EDGE - 1) fail("blocked start edge", since + 1, FIRST_START_EDGE - 1);
            start_frame;                         // offer start again on the very next edge
            if (since != FIRST_START_EDGE) fail("eligible start edge", since, FIRST_START_EDGE);
            check_speed(2, 1);
            run = 0;
        end
    endtask

    // Exercise both physical banks at the default point depth using only two pixels.
    task run_high_addresses;
        longint component, expected_re;
        integer phase;
        begin
            run = 1;
            reset;
            check_setup;
            m_n = POINTS; m_bx = 1; m_by = 1; m_mode = 0; m_shift = 0;
            component = (POINTS/2 - 1) * 64'sd65535 * 32767;
            for (int bank = 0; bank < 2; bank++) begin
                for (int j = 0; j < POINTS; j++) begin
                    X[j] = 0; Y[j] = 0; R[j] = 0; A[j] = 65535;
                    // Lower half on +real, upper half on +imaginary, final point on -real.
                    if (j < POINTS/2) phase = 0;
                    else if (j == POINTS - 1) phase = 32768;
                    else phase = 16384;
                    F[j] = phase + bank*16384;  // rotate the second bank by a quarter turn
                end
                load_points;
                expected_re = bank == 0 ? component : -component;
                for (int i = 0; i < e_n; i++) begin
                    if (e_re[i] !== expected_re) fail("address fixture real", e_re[i], expected_re);
                    if (e_im[i] !== component) fail("address fixture imaginary", e_im[i], component);
                    if (e_val[i] !== 32 + 64*bank) fail("address fixture phase", e_val[i], 32 + 64*bank);
                end
                launch;
                finish_frame;
            end
            // Any legal x, y, rho, amplitude and phase at every address, one frame per bank
            repeat (2) begin prepare(7, POINTS, 1, 1, 0, 0); launch; finish_frame; end
            run = 0;
        end
    endtask

    task summary;
        $display("%m: %0d frames, %0d sums, %0d pixels, %0d on a rounding boundary, largest error against the wave formula %0.5f, %0d errors",
                 n_frame, n_sum, n_pix, n_amb, worst, errors);
        $display("%m: %0d angles, largest error %0.6f step; %0d starts in the first idle clock, %0d resets while the read-out is armed",
                 n_ang, worst_ang, n_first, n_rcopy);
    endtask
endmodule

module tb_cgh_hologram;
    cgh_harness #(.COLS(8),  .ROWS(4),  .LANES(2), .POINTS(64)) u_small ();
`ifdef CGH_EXTENDED
    cgh_harness #(.COLS(4),  .ROWS(16), .LANES(1), .POINTS(16)) u_tall ();
`endif
    cgh_harness #(.COLS(64), .ROWS(32), .LANES(8), .POINTS(4096)) u_full ();
    cgh_harness #(.COLS(2), .ROWS(1), .LANES(1), .POINTS(4096), .MAXPIX(2)) u_points ();
    integer errors;
    initial begin
        u_points.run_setup_boundary;
        u_points.run_high_addresses; u_points.summary;
        errors = u_points.errors;
`ifdef CGH_EXTENDED
        u_small.run_small; u_small.summary;
        u_tall.run_small;  u_tall.summary;
        errors = errors + u_small.errors + u_tall.errors;
        u_full.run_full(1);
`else
        u_small.run_brief; u_small.summary;
        errors = errors + u_small.errors;
        u_full.run_full(0);
`endif
        u_full.summary;
        errors = errors + u_full.errors;
        if (errors == 0) $display("PASS");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
    initial begin
        #100000000;
        $display("FAIL timeout");
        $finish;
    end
endmodule
