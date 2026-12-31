// Self-checking testbench for xengine. The reference is the definition itself: every output word
// is compared with sum x_i * conj(x_j) evaluated directly from the samples that were sent, and
// every unordered pair of inputs must come out exactly once per channel and integration.
//  - six small configurations run several integrations through the output port: random and
//    extreme samples, varying acc_len, input gaps, output stalls, a blocked output that must
//    stall the input without loss, the last word of an integration leaving in the clock that takes the
//    last beat of the next one (either buffer), resets at chosen and random points, with both buffers
//    unread, and of a single clock while the last window is finished and read out. One of them has the tap and bank structure of the
//    default, one the largest window (T = 255)
//  - long integrations, with the frame counter moved by hierarchical access: acc_len = 0 (65536
//    frames), and two lengths whose end is told apart from every frame number one bit away. At T = 255
//    the frames left out are added in the banks, so that 65536 frames of constant full-scale samples
//    take the sums from -1871708160 to 2139095040
//  - default configuration (672 inputs), from states placed by hierarchical access: two full windows
//    that overwrite, with the last result of all 10768 cells compared; twelve short windows, six in
//    each buffer, that accumulate on preset sums, at positions where every bit of the bank and block
//    memory addresses takes both values, the bank address carries into each of its bits and every tap has
//    its first window without and its last one with wrap-around; all other bank words must keep their
//    preset. Meanwhile 128 words of the other buffer go through the port in runs of four that reach every
//    bit of address, tap, chain, out_i and out_j and hand over to the next buffer. The block memory pointer
//    and the counter before the read-out are stepped into each bit, to their end and past the numbers one
//    bit away from it
//  - the read-out walker of the default size alone, through all taps, chains and windows
//  - define XENGINE_FULL for the extended run: in addition the default configuration runs one
//    integration of two frames to its end (first output words through the port, a sample of every bank),
//    acc_len = 0 runs all 65536 frames, the configurations with resets have 12 rounds of random ones
//    (standard: 4, and 12 in the smallest) and 4/21/2/4 has six integrations at the port
//    (standard: two with gaps and stalls, the second one compared in the banks and 1500 words at the port)
`timescale 1ns/1ps

module xe_run #(
    parameter int G = 4, M = 5, T = 8, C = 2,
    parameter int FULL = 0,                             // default-size run
    parameter int SHORT = 0,                            // shorter sequence
    parameter int ALL = 0,                              // extended run
    parameter int LONG = 0                              // include the 65536-frame integration
) (input logic clk, input logic go, output logic done, output int errors, output int checks);
    localparam int NIN = G*M, FB = C*M*T, H = (M-1)/2, NVIS = C*NIN*(NIN+1)/2;
    localparam int GW = $clog2(G), SW = $clog2(M), CW = C > 1 ? $clog2(C) : 1;
    localparam int RING = 65536;

    logic             rst = 1, in_valid = 0, in_ready, out_valid, out_ready = 0, out_last;
    logic [15:0]      acc_len = 1;
    logic [G*8-1:0]   in_data = 0;
    logic [CW-1:0]    out_chan;
    logic [SW+GW-1:0] out_i, out_j;
    logic [31:0]      out_re, out_im;

    generate if (FULL) begin : g_d
        xengine dut (.*);                               // default parameters
    end else begin : g_d
        xengine #(.G(G), .M(M), .T(T), .C(C)) dut (.*);
    end endgenerate

    // ------------------------------------------------------------------ bookkeeping
    logic [G*8-1:0] ring [0:RING-1];                    // samples by beat number since reset
    integer ibase [0:63], ialen [0:63], imode [0:63];   // integrations since reset
    integer n_int, n_beat, k_out, n_out, seed, gap, stall, expect_ints, want_out;
    logic   seen [0:C*NIN*NIN-1];
    logic   hold;                                       // output blocked
    integer i;

    task fail(input [8*40-1:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors < 20) begin
                $display("FAIL G=%0d M=%0d T=%0d C=%0d %0s: got %0d, expected %0d (int %0d, word %0d) t=%0t",
                         G, M, T, C, what, got, want, k_out, n_out, $time);
                $fflush;
            end
        end
    endtask
    task check(input [8*40-1:0] what, input integer got, input integer want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    // mode 0 random, 1 random from {-8, 7}, 2 fixed per input, 3 all -8-8i,
    // 6 random, but samples 4 to T-5 of every window are zero (short windows, preset_test)
    // 4 the corners -8-8i, 7+7i, -8+7i, 7-8i by input, 5 corners and random inputs mixed
    function is_const(input integer mode); is_const = mode >= 2 && mode <= 4; endfunction
    function [7:0] fixed(input integer inp, input integer mode);
        case (mode)
            3: fixed = 8'h88;
            4, 5: case ((inp + inp / 4) % 4) 0: fixed = 8'h88; 1: fixed = 8'h77; 2: fixed = 8'h87; default: fixed = 8'h78; endcase
            default: fixed = 8'((inp * 37 + 8'h88) ^ (inp >> 3));
        endcase
    endfunction
    function [G*8-1:0] beat_data(input integer grp, input integer mode);
        integer g; logic [31:0] x;
        for (g = 0; g < G; g = g + 1) begin
            x = $urandom(seed);
            case (mode)
                0: beat_data[8*g +: 8] = x[7:0];
                1: beat_data[8*g +: 8] = {x[0] ? 4'h7 : 4'h8, x[1] ? 4'h7 : 4'h8};
                5: beat_data[8*g +: 8] = (grp*G + g) % 8 < 4 ? fixed(grp*G + g, mode) : x[7:0];
                default: beat_data[8*g +: 8] = fixed(grp*G + g, mode);
            endcase
        end
    endfunction

    // definition of a visibility, from the samples
    integer xr, xi, yr, yi, f, u, bp, bq, sp, sq;
    logic [G*8-1:0] wa, wb;
    logic signed [31:0] e_re, e_im;
    function integer s4(input [3:0] v); s4 = v[3] ? v - 16 : v; endfunction
    task expected(input integer k, input integer ch, input integer p, input integer q);
        integer nf, nt;
        begin
            e_re = 0; e_im = 0;
            nf = is_const(imode[k]) ? 1 : ialen[k]; nt = is_const(imode[k]) ? 1 : T;
            sp = 8*(p%G); sq = 8*(q%G);
            for (f = 0; f < nf; f = f + 1) for (u = 0; u < nt; u = u + 1) begin
                if (u == 0) begin                       // first beat of the two windows
                    bp = ibase[k] + ((f*C + ch)*M + p/G)*T; bq = ibase[k] + ((f*C + ch)*M + q/G)*T;
                end
                if (is_const(imode[k])) begin
                    {xr, xi} = {s4(fixed(p, imode[k]) >> 4), s4(fixed(p, imode[k]))};
                    {yr, yi} = {s4(fixed(q, imode[k]) >> 4), s4(fixed(q, imode[k]))};
                end else begin
                    wa = ring[(bp + u) % RING]; wb = ring[(bq + u) % RING];
                    xi = $signed(wa[sp +: 4]); xr = $signed(wa[sp+4 +: 4]);
                    yi = $signed(wb[sq +: 4]); yr = $signed(wb[sq+4 +: 4]);
                    if (imode[k] == 6 && u == 3) u = T - 5;    // the samples between are zero
                end
                e_re = e_re + xr*yr + xi*yi;
                e_im = e_im + xi*yr - xr*yi;
            end
            if (is_const(imode[k])) begin e_re = e_re * ialen[k] * T; e_im = e_im * ialen[k] * T; end
        end
    endtask

    // ------------------------------------------------------------------ output side
    integer key;
    logic [2*(SW+GW)+CW+65:0] prev_out; logic prev_stalled = 0;
    always @(posedge clk) begin
        if (rst) prev_stalled = 0;
        else begin
            if (prev_stalled && {out_valid, out_last, out_chan, out_i, out_j, out_re, out_im} !== prev_out) fail("output held while stalled", 0, 1);
            prev_stalled = out_valid && !out_ready;
            prev_out = {out_valid, out_last, out_chan, out_i, out_j, out_re, out_im};
        end
        if (!rst && out_valid === 1'b1 && out_ready && !pos_mode) begin
            if (k_out >= expect_ints) fail("unexpected output", k_out, expect_ints);
            else begin
                if (out_i >= NIN || out_j >= NIN || out_chan >= C) fail("tag range", out_i, out_j);
                key = out_chan*NIN*NIN + (out_i > out_j ? out_i*NIN + out_j : out_j*NIN + out_i);
                if (seen[key]) fail("pair repeated", key, 0);
                seen[key] = 1;
                expected(k_out, out_chan, out_i, out_j);
                checks = checks + 1;
                if (out_re !== e_re) fail("real part", out_re, e_re);
                if (out_im !== e_im) fail("imaginary part", out_im, e_im);
                n_out = n_out + 1;
                if (out_last !== (n_out == NVIS)) fail("out_last", out_last, n_out == NVIS);
                if (n_out == NVIS) begin
                    k_out = k_out + 1; n_out = 0;
                    for (key = 0; key < C*NIN*NIN; key = key + 1) seen[key] = 0;
                end
            end
        end
    end
    always @(negedge clk) out_ready = !hold && ($urandom(seed) % 100 >= stall);

    // ------------------------------------------------------------------ input side
    task clear;
        begin
            n_int = 0; n_beat = 0; k_out = 0; n_out = 0; expect_ints = 0; hold = 0;
            for (i = 0; i < C*NIN*NIN; i = i + 1) seen[i] = 0;
        end
    endtask
    integer rst_len = 2;                                // clocks
    task do_reset;
        begin
            rst = 1; in_valid = 1; in_data = {G{8'h5a}};
            #1 check("not ready during rst", in_ready, 0);
            repeat (rst_len) @(negedge clk); in_valid = 0; rst = 0;
            clear;
            #1 check("no output after rst", out_valid, 0);
            @(negedge clk);
        end
    endtask
    integer t_wait, len_now;
    logic   opened = 0;                                 // the next beat is the first one of an integration
    task send(input integer beats, input integer mode);  // beats of the current integration
        integer s;
        begin
            for (s = 0; s < beats; s = s + 1) begin
                while ($urandom(seed) % 100 < gap) begin if (opened) acc_len = ~len_now; @(negedge clk); end
                if (opened) begin acc_len = len_now; opened = 0; end
                in_valid = 1; in_data = beat_data((s / T) % M, mode);
                t_wait = 0;
                #1 while (!in_ready) begin
                    if (s != 0) fail("stall inside an integration", s, 0);
                    @(negedge clk); in_data = in_data; t_wait = t_wait + 1;
                    #1 if (t_wait > 100000 + 40*NVIS) begin fail("input stuck", 1, 0); s = beats; in_valid = 0; disable send; end
                end
                ring[n_beat % RING] = in_data;
                n_beat = n_beat + 1;
                @(negedge clk);
                in_valid = 0; in_data = {G{8'ha5}};
                acc_len = $urandom(seed);                 // only sampled with the first beat
            end
        end
    endtask
    task open_int(input integer alen, input integer mode, input integer real_one);
        begin
            ibase[n_int] = n_beat; ialen[n_int] = alen; imode[n_int] = mode;
            n_int = n_int + 1; if (real_one) expect_ints = n_int;
            acc_len = alen; len_now = alen; opened = 1;
        end
    endtask
    task integration(input integer alen, input integer mode);
        begin open_int(alen, mode, 1); send(alen*FB, mode); end
    endtask
    task flush;                                         // the windows that complete the last one
        begin open_int(1, 0, 0); send(H*T, 0); end
    endtask
    task drain;
        integer w;
        begin
            w = 0;
            while (k_out < expect_ints && w < 40*NVIS + 10000) begin @(negedge clk); w = w + 1; end
            check("integrations received", k_out, expect_ints);
            repeat (50) @(negedge clk);
            check("no extra words", n_out, 0);
        end
    endtask

    integer a, b;
    task small_tests;
        begin
            do_reset; gap = 0; stall = 0;
            if (SHORT && !ALL) begin                        // second integration: all words in buffer 1, 1500 at the port
                gap = 30; stall = 10; integration(2, 5); integration(1, 0); flush;
                repeat (T + H + 30) @(negedge clk);
                bank_words(1, 1, 0, 0, 0, NW, T, 1);
                a = 0; while (n_out < 1500 && a < 20000) begin @(negedge clk); a = a + 1; end
                check("integrations received", k_out, 1); check("words of the next one", n_out >= 1500, 1);
            end else begin integration(2, 5); flush; drain; peek_banks; end
            check("bank words", n_peek, NVIS);
            if (!SHORT || ALL) begin do_reset; integration(1, 3); integration(1, 4); integration(2, 4); flush; drain; end
            if (SHORT && ALL) begin
                do_reset; gap = 30; stall = 30; integration(1, 5); integration(2, 0); flush; drain;
            end
            if (!SHORT) begin more_tests; pause_tests; end
        end
    endtask
    task pause_tests;
        begin
            // each integration is read out to its end while the input is idle, then the input goes on without a reset
            do_reset; gap = 0; stall = 0; integration(1, 0);
            for (a = 1; a < 4; a = a + 1) begin
                open_int(1, 0, 1); send(H*T, 0);
                b = 0; while (k_out != a && b < 40*NVIS + 10000) begin @(negedge clk); b = b + 1; end
                check("read out while the input is idle", k_out, a);
                send(FB - H*T, 0);
            end
            flush; drain;
            // reset of a single clock in the clock in which the last word would leave
            do_reset; integration(1, 0); flush;
            b = 0; while (n_out != NVIS-1 && b < 40*NVIS + 10000) begin @(posedge clk); #1 b = b + 1; end
            hold = 1; repeat (3) @(negedge clk);
            check("last word waits", out_valid && out_last, 1); #1 hold = 0; @(negedge clk);
            #1 check("last word may leave", out_ready, 1);
            rst_len = 1; do_reset; rst_len = 2; integration(1, 0); flush; drain;
        end
    endtask
    task more_tests;
        begin
            do_reset; gap = 0; stall = 0;
            integration(1, 0); integration(1, 0); integration(2, 1); integration(3, 0); integration(1, 2);
            integration(1, 3); integration(5, 3); integration(1, 0); flush; drain;
            // gaps and output stalls
            do_reset; gap = 40; stall = 50;
            integration(2, 0); integration(1, 1); integration(4, 0); integration(1, 0); flush; drain;
            gap = 5; stall = 75;
            do_reset; integration(1, 0); integration(1, 0); integration(1, 1); flush; drain;
            // output blocked: two integrations fit, the third has to wait at its first beat
            do_reset; gap = 0; stall = 0; hold = 1;
            integration(1, 0); integration(1, 0); open_int(2, 0, 1);
            in_valid = 1; in_data = beat_data(0, 0);
            for (a = 0; a < 300; a = a + 1) begin
                #1 if (in_ready !== 0) fail("input must wait", in_ready, 0);
                @(negedge clk);
            end
            checks = checks + 1;
            check("nothing read yet", k_out, 0);
            in_valid = 0; hold = 0;
            send(2*FB, 0); flush; drain;
            // the last word of integration a leaves in the clock that takes the last beat of the next one: one
            // buffer becomes free, the other one full. The integration after the next has to wait for the latter
            for (a = 0; a < 2; a = a + 1) begin
                do_reset; gap = 0; stall = 0;
                repeat (a + 1) integration(1, 0);
                open_int(1, 0, 1); send(1, 0); hold = 1; send(FB-2, 0); hold = 0;
                b = 0; while (n_out != NVIS-1 && b < 40*NVIS + 10000) begin @(posedge clk); #1 b = b + 1; end
                hold = 1; repeat (3) @(negedge clk);
                check("last word waits", k_out, a); #1 hold = 0; @(negedge clk); send(1, 0); hold = 1;
                check("last word and last beat", k_out, a + 1); check("in one clock", n_beat, (a + 2)*FB);
                integration(1, 0); open_int(1, 0, 1); in_valid = 1; in_data = beat_data(0, 0);
                for (b = 0; b < 20; b = b + 1) begin #1 check("input must wait", in_ready, 0); @(negedge clk); end
                in_valid = 0; if (a == 0) begin hold = 0; send(FB, 0); flush; drain; end
            end
            // reset with both buffers full and the output blocked, then both are used again
            do_reset;
            integration(1, 0); integration(1, 0); integration(1, 0); flush; drain;
            // reset with frame, channel (C > 1), group and beat counter all away from 0
            do_reset; open_int(3, 0, 0); send(FB + (C > 1 ? M*T : 0) + T + 1, 0);
            check("position before the reset", {g_d.dut.frame, 16'(g_d.dut.blk*256 + g_d.dut.slot*16 + g_d.dut.beat)}, {16'd1, C > 1 ? 16'h111 : 16'h011});
            do_reset; integration(1, 0); flush; drain;
            // reset anywhere: input, wrap windows, read-out
            for (b = 0; b < (ALL || LONG ? 12 : 4); b = b + 1) begin
                do_reset; gap = 0; stall = 20;
                integration(1, 0);
                open_int(1, 0, 0); send(H*T, 0);
                repeat ($urandom(seed) % (NVIS + T)) @(negedge clk);
                if (b % 2) begin do_reset; open_int(3, 0, 0); send(1 + $urandom(seed) % (3*FB-1), 0); end
                do_reset; integration(1 + b % 2, b % 3 == 1); flush; drain;
            end
            // reset of a single clock at each step of the last window through the last tap (H+9 steps),
            // around the start of the read-out (12) and during it (4). Even rounds: nothing may come
            // out afterwards; odd rounds (standard: every fourth): the next integration follows at once.
            // Standard run at T = 255: every fourth step
            for (b = 0; b < 2*(H + 25); b = b + 1) if (ALL || b % (T == 255 ? 8 : 2) == 0 || b % 8 == 1) begin
                do_reset; gap = 0; stall = 0;
                integration(1, 0); flush;
                a = b / 2;
                if (a >= H + 21) a = T + H + 12 + $urandom(seed) % NVIS; else if (a >= H + 9) a = a - 9 + T;
                repeat (a) @(negedge clk);
                rst_len = 1; do_reset; rst_len = 2;
                if (b % 2 == 0) begin repeat (T + H + 60) @(negedge clk); check("silent after rst", n_out + out_valid, 0); end
                if (ALL || b % 2) begin integration(1, 1); flush; drain; end
            end
            if (LONG) begin
                do_reset; gap = 0; stall = 0;
                open_int(0, 4, 1);
                if (ALL) begin ialen[0] = 65536; send(65536*FB, 4); end
                else begin                                  // frames 0, 1, 65534, 65535
                    ialen[0] = 4; send(2*FB, 4);
                    check("frame counter", g_d.dut.frame, 2);
                    g_d.dut.frame = 16'd65534; send(2*FB, 4);
                end
                integration(2, 0); flush; drain;
                do_reset; long_length(16'hA5C3); long_length(16'h5A3C); integration(2, 0); flush; drain;
            end
            if (T == 255) begin                             // 65536 full-scale frames: sums from -1871708160 to 2139095040
                do_reset; gap = 0; stall = 0;
                open_int(0, 4, 1); send(2*FB, 4);
                repeat (T + H + 30) @(negedge clk);
                ialen[0] = 65533; bank_words(0, 0, 0, 1, 0, M*C, T, 1);     // frames 2 to 65534 added in the banks
                ialen[0] = 65536; g_d.dut.frame = 16'd65535; send(FB, 4);
                integration(2, 0); flush; drain;
            end
        end
    endtask
    // An integration of nm1 + 1 frames, of which 48 are sent: the frame counter is moved to 2^k - 1 (the
    // next frame is 2^k: neither the first nor the last), to every value that differs from the last
    // frame in one bit, and to the last frame.
    task one_frame(input integer at);                   // -1: where the counter stands
        logic [15:0] f0;
        begin
            if (at >= 0) g_d.dut.frame = at;
            f0 = g_d.dut.frame; send(FB, 0); ialen[n_int-1] = ialen[n_int-1] + 1;
            if (at != -2) check("frame counter", g_d.dut.frame, 16'(f0 + 16'd1));
        end
    endtask
    task long_length(input logic [15:0] nm1);
        integer k;
        begin
            open_int(nm1 + 1, 0, 1); ialen[n_int-1] = 0;
            one_frame(-1);
            for (k = 1; k < 16; k = k + 1) begin one_frame((1 << k) - 1); one_frame(-1); end
            for (k = 0; k < 16; k = k + 1) one_frame(nm1 ^ (1 << k));
            g_d.dut.frame = nm1; one_frame(-2);
            check("frame counter after the last frame", g_d.dut.frame, 0);
        end
    endtask

    // ------------------------------------------------------------------ bank words, preset state
    // One process per bank, since generate blocks cannot be indexed from a loop. They take turns:
    // expected() is a static task and must not be entered twice.
    localparam int NCH0 = (G*(G+1)/2+T-1)/T, NCH1 = (G*G+T-1)/T, NBANK = NCH0 + H*NCH1;
    localparam int NW = M*C;                            // windows in a frame
    integer turn = NBANK, n_peek = 0;
    integer pk_int, pk_w0, pk_nw, pk_pos, pk_stride;    // integration, windows, words of a window, stride
    logic   pk_buf, pk_add, pk_poke;                    // buffer, add the preset sum, advance the word instead
    // preset long-term sums, different for every word: one half (real or imaginary part) is random, in the
    // other the bits from 4 up to one of 15 to 30 are all ones or all zeros, so that adding a small
    // number carries or borrows into every upper bit up to 31
    localparam logic [63:0] OLD_K = 64'h9E37_79B9_7F4A_7C15;
    function [63:0] old_c(input integer id); old_c = 64'(id + 1) * 64'hD1B5_4A32_D192_ED03; endfunction
    function [63:0] old_f(input logic [63:0] x);
        logic [31:0] m, v;
        begin
            m = ((32'h0001_0000 << x[63:60]) - 32'd1) & 32'hffff_fff0;
            v = x[58] ? x[31:0] | m : x[31:0] & ~m;
            old_f = x[59] ? {x[63:32], v} : {v, x[63:32]};
        end
    endfunction
    function [63:0] swap(input logic [63:0] v); swap = {v[31:0], v[63:32]}; endfunction     // buffer 1: parts exchanged
    function [63:0] old_w(input integer id, input logic b, input integer ad);
        old_w = old_f(old_c(id) + ad*OLD_K); if (b) old_w = swap(old_w);
    endfunction
    genvar  t, h;
    generate if (1) begin : g_peek
        for (t = 0; t <= H; t = t + 1) begin : g_t
            localparam int NC = t == 0 ? G*(G+1)/2 : G*G;
            for (h = 0; h < (NC+T-1)/T; h = h + 1) begin : g_h
                localparam int ID = t == 0 ? h : NCH0 + (t-1)*NCH1 + h;
                localparam int L = (h+1)*T <= NC ? T : NC - h*T;
                integer ad, n, r, c, s, bl, wd, ps; logic [63:0] w, o;
                always begin
                    wait (turn == ID);
                    for (wd = pk_w0; wd < pk_w0 + pk_nw; wd = wd + 1) for (ps = (5*t + h + 3*wd) % pk_stride; ps < (L < pk_pos ? L : pk_pos); ps = ps + pk_stride) begin
                        ad = wd*L + ps;
                        w = pk_buf ? g_d.dut.g_tap[t].u.g_ch[h].u.mem1[ad] : g_d.dut.g_tap[t].u.g_ch[h].u.mem0[ad];
                        n = h*T + ps; s = wd % M; bl = wd / M;
                        if (t == 0) begin r = 0; while (n > r) begin n = n - r - 1; r = r + 1; end c = n; end
                        else begin r = n / G; c = n % G; end
                        if (s < t) bl = (bl + C - 1) % C;
                        expected(pk_int, bl, s*G + r, ((s + M - t) % M)*G + c);
                        if (pk_add) begin o = old_w(ID, pk_buf, ad); e_re = e_re + o[63:32]; e_im = e_im + o[31:0]; end
                        if (pk_poke) begin
                            if (pk_buf) g_d.dut.g_tap[t].u.g_ch[h].u.mem1[ad] = {w[63:32] + e_re, w[31:0] + e_im};
                            else        g_d.dut.g_tap[t].u.g_ch[h].u.mem0[ad] = {w[63:32] + e_re, w[31:0] + e_im};
                        end else begin
                            n_peek = n_peek + 1;
                            if (w !== {e_re, e_im}) begin
                                if (errors < 19) $display("  tap %0d bank %0d buffer %0d address %0d:", t, h, pk_buf, ad);
                                if (w[63:32] !== e_re) fail("bank word, real part", w[63:32], e_re);
                                if (w[31:0]  !== e_im) fail("bank word, imaginary part", w[31:0], e_im);
                            end
                        end
                    end
                    turn = ID + 1;
                end
            end
        end
    end endgenerate
    task bank_words(input integer k, input logic b, input logic add, input logic poke, input integer w0, input integer nw, input integer np, input integer stride);
        integer m;
        begin
            pk_int = k; pk_buf = b; pk_add = add; pk_poke = poke; pk_w0 = w0; pk_nw = nw; pk_pos = np; pk_stride = stride;
            m = n_peek; turn = 0; wait (turn == NBANK); checks = checks + n_peek - m;
        end
    endtask
    task peek_banks; bank_words(0, 0, 0, 0, 0, NW, T, FULL ? 11 : 1); endtask

    // ------------------------------------------------------------------ default size
    // A run of this size from the first beat takes too long, so the state is placed by hierarchical
    // assignment: old sums in all bank words, and before a window the sequencer, the block and
    // delay memories, the flags of the block before and the bank addresses, as a real run would
    // leave them. The samples come from a frame kept in ring[] (windows before the first are those
    // of the frame before). Everything after that is done by the design.
    integer pl_w, pl_base, pl_frame, n_written = 0;
    logic   pl_buf, pl_short;
    logic   written [0:1][0:NW-1];                      // windows accumulated on the preset sums
    event   preload, fill_banks, scan_banks;
    localparam int WF = M + M/4;                        // two full windows: WF, WF+1
    // short windows: samples 4 to T-5 are zero and skipped
    function integer skip(input integer q); skip = !pl_short || q < 4 ? q : q < 8 ? q + T - 8 : q - 4; endfunction
    generate if (FULL) begin : g_pre
        integer u, wd;
        always @(preload) begin
            g_d.dut.blk   = pl_w / M;       g_d.dut.slot = pl_w % M;  g_d.dut.beat = 0;
            g_d.dut.bptr  = (pl_w % M) * T; g_d.dut.alen = 5;         // the integration does not end here
            g_d.dut.frame = pl_frame;       g_d.dut.ibuf = pl_buf;
            g_d.dut.prev  = {1'b1, pl_short, (pl_w >= M ? pl_frame : pl_frame - 1) == 0, pl_buf};
            for (wd = pl_w + NW - M; wd < pl_w + NW; wd = wd + 1)
                for (u = 0; u < T; u = u + 1) g_d.dut.bmem[(wd % M)*T + u] = ring[pl_base + (wd % NW)*T + u];
        end
        for (t = 0; t < H; t = t + 1) begin : g_t
            integer i;
            always @(preload) begin
                g_d.dut.g_tap[t].u.g_dly.dptr = 0;
                for (i = 0; i < T; i = i + 1) g_d.dut.g_tap[t].u.g_dly.dmem[i] = ring[pl_base + ((pl_w + NW - 1 - t) % NW)*T + skip(i)];
            end
        end
        for (t = 0; t <= H; t = t + 1) begin : g_b
            localparam int NC = t == 0 ? G*(G+1)/2 : G*G;
            for (h = 0; h < (NC+T-1)/T; h = h + 1) begin : g_h
                localparam int ID = t == 0 ? h : NCH0 + (t-1)*NCH1 + h;
                localparam int L = (h+1)*T <= NC ? T : NC - h*T;
                integer i, k; logic [63:0] x, y;
                always @(preload) g_d.dut.g_tap[t].u.g_ch[h].u.addr = L*(pl_w == 0 ? NW : pl_w) - 1;
                always @(fill_banks) begin
                    x = old_c(ID);
                    for (i = 0; i < L*NW; i = i + 1) begin
                        y = old_f(x); x = x + OLD_K;
                        g_d.dut.g_tap[t].u.g_ch[h].u.mem0[i] = y;
                        g_d.dut.g_tap[t].u.g_ch[h].u.mem1[i] = {y[31:0], y[63:32]};
                    end
                end
                // words of windows that were not processed must be as preset
                always @(scan_banks) for (k = 0; k < NW; k = k + 1) begin
                    x = old_c(ID) + (k*L)*OLD_K;
                    for (i = k*L; i < (k+1)*L; i = i + 1) begin
                        y = old_f(x); x = x + OLD_K;
                        if ({g_d.dut.g_tap[t].u.g_ch[h].u.mem1[i], g_d.dut.g_tap[t].u.g_ch[h].u.mem0[i]} !== {y[31:0], y[63:32], y}) begin
                            if (!written[0][k] && k != WF && k != WF+1 && g_d.dut.g_tap[t].u.g_ch[h].u.mem0[i] !== y) fail("word of buffer 0 changed", i, t*100 + h);
                            if (!written[1][k] && g_d.dut.g_tap[t].u.g_ch[h].u.mem1[i] !== swap(y)) fail("word of buffer 1 changed", i, t*100 + h);
                        end
                    end
                end
            end
        end
    end endgenerate
    // the block memory after window wd: this window and the M-1 before it
    task check_bmem(input integer wd);
        integer v, q;
        begin
            for (v = wd + NW + 1 - M; v <= wd + NW; v = v + 1) for (q = 0; q < T; q = q + 1)
                if (g_d.dut.bmem[(v % M)*T + q] !== ring[pl_base + (v % NW)*T + q]) fail("block memory word", g_d.dut.bmem[(v % M)*T + q], ring[pl_base + (v % NW)*T + q]);
            checks = checks + 1;
        end
    endtask
    // one short window at position wd of a later frame, accumulated on the preset sums; the first np
    // words of every chain are compared. A reset (cut) stops what is left of the window before. While a
    // window with all words is written, the other buffer is read out. The block before is marked as the
    // last of an integration: the wait before the read-out may start in slot H-1 only
    task short_window(input integer wd, input logic b, input integer np, input logic cut);
        integer q;
        begin
            in_valid = 0; if (cut) begin rst = 1; @(negedge clk); rst = 0; end
            pl_w = wd; pl_buf = b; pl_frame = 2; pl_base = NW*T; pl_short = 1;
            -> preload; #1;
            if (np == T) read_start(!b);
            for (q = 0; q < 8; q = q + 1) begin
                if (q == 4) begin g_d.dut.beat = T - 4; g_d.dut.bptr = (wd % M)*T + T - 4; end
                in_valid = 1; in_data = ring[pl_base + wd*T + skip(q)];
                #1 if (in_ready !== 1) fail("input ready", in_ready, 1);
                @(negedge clk);
            end
            in_valid = 0; in_data = {G{8'ha5}};
            repeat (H + 9 + np) @(negedge clk);
            if (np == T) read_end;
            written[b][wd] = 1; n_written = n_written + 1;
            bank_words(1, b, 1, 0, wd, 1, np, 1);
            check_bmem(wd);
            check("end of the integration", g_d.dut.wait_v, wd % M == H - 1);
        end
    endtask
    // every bit of window and group takes both values in each buffer; 2^k times an odd number for every k
    // (carry into bit k of the window number); all groups from 0 to H (with the full windows)
    function integer seg(input logic b, input integer k);
        case ({b, k[2:0]}) 0: seg = 64; 1: seg = 48; 2: seg = 10; 3: seg = 7; 4: seg = 24; 5: seg = 0;
                           8: seg = 32; 9: seg = 44; 10: seg = 72; 11: seg = 4; 12: seg = 8; default: seg = 83; endcase
    endfunction

    // read-out of one buffer in NRUN runs of four words: both walkers are put on the first word of a
    // run, the tags and words that follow are compared with the layout of the banks. The last run
    // ends with the last word of the integration, which hands over to the other buffer.
    localparam int NRUN = 32;
    integer r_t [0:NRUN], r_h [0:NRUN], r_w [0:NRUN], r_p [0:NRUN];
    time    t_first, t_last;
    integer n_req = 0, n_pos = 0, x_t, x_h, x_w, x_p, x_l;
    logic   pos_mode = 0, rd_buf = 0;
    logic [31:0] or_1 [0:5], or_0 [0:5];                // address, tap, chain, out_i, out_j, address of the short bank: ones and zeros seen
    function integer nch(input integer tp);   nch = tp == 0 ? NCH0 : NCH1; endfunction
    function integer clen(input integer tp, input integer c);
        clen = c < nch(tp) - 1 ? T : (tp == 0 ? G*(G+1)/2 : G*G) - c*T;
    endfunction
    integer cr, cc;
    task cell_of(input integer tp, input integer n);
        if (tp == 0) begin cr = 0; cc = n; while (cc > cr) begin cc = cc - cr - 1; cr = cr + 1; end end
        else begin cr = n / G; cc = n % G; end
    endtask
    task make_runs(input logic b);
        integer k;
        for (k = 0; k < NRUN; k = k + 1) begin
            r_t[k] = k % (H+1); r_h[k] = (k*5 + k/11 + b) % nch(r_t[k]);
            if (k % 2 == 0) begin r_w[k] = seg(b, (k/2) % 6); r_p[k] = (k/2) % 5; end
            else begin
                r_w[k] = (k*31 + 17*b) % NW; while (written[b][r_w[k]]) r_w[k] = (r_w[k] + 1) % NW;
                r_p[k] = (k*29) % clen(r_t[k], r_h[k]);
            end
            if (k == 5)       begin r_t[k] = 0; r_h[k] = nch(0) - 1; r_w[k] = NW-1; end     // on to tap 1
            if (k == 9)       begin r_t[k] = 3; r_h[k] = nch(3)/2 - (nch(3) > 1); r_w[k] = NW-1; end // on to the next chain
            if (k == 13)      begin r_t[k] = 0; r_h[k] = nch(0) - 1; r_w[k] = 44; r_p[k] = 1; end // short bank again, see k = 5
            if (k == NRUN-1)  begin r_t[k] = H; r_h[k] = nch(H) - 1; r_w[k] = NW-1; end     // to the end
            if (k == 5 || k == 9) r_p[k] = clen(r_t[k], r_h[k]) - 2;
            if (k == NRUN-1)      r_p[k] = clen(r_t[k], r_h[k]) - 4;
        end
    endtask
    task put_req(input integer k);
        begin
            g_d.dut.u_req.tap  = r_t[k];     g_d.dut.u_req.ch   = r_h[k];
            g_d.dut.u_req.blk  = r_w[k] / M; g_d.dut.u_req.slot = r_w[k] % M;
            g_d.dut.u_req.pos  = r_p[k];     g_d.dut.u_req.addr = r_w[k]*clen(r_t[k], r_h[k]) + r_p[k];
            cell_of(r_t[k], r_h[k]*T);          g_d.dut.u_req.row0 = cr; g_d.dut.u_req.col0 = cc;
            cell_of(r_t[k], r_h[k]*T + r_p[k]); g_d.dut.u_req.row  = cr; g_d.dut.u_req.col  = cc;
        end
    endtask
    task put_tag(input integer k);
        begin
            g_d.dut.u_tag.tap  = r_t[k];     g_d.dut.u_tag.ch   = r_h[k];
            g_d.dut.u_tag.blk  = r_w[k] / M; g_d.dut.u_tag.slot = r_w[k] % M;
            g_d.dut.u_tag.pos  = r_p[k];     g_d.dut.u_tag.addr = r_w[k]*clen(r_t[k], r_h[k]) + r_p[k];
            cell_of(r_t[k], r_h[k]*T);          g_d.dut.u_tag.row0 = cr; g_d.dut.u_tag.col0 = cc;
            cell_of(r_t[k], r_h[k]*T + r_p[k]); g_d.dut.u_tag.row  = cr; g_d.dut.u_tag.col  = cc;
        end
    endtask
    generate if (FULL) begin : g_read
        integer id, ad, xi_, xj_, xc; logic [63:0] o; logic rb;
        always @(posedge clk) if (pos_mode && g_d.dut.issue) n_req = n_req + 1;
        always @(posedge clk) if (pos_mode && out_valid === 1'b1 && out_ready) begin
            if (n_pos >= 4*NRUN) fail("words after the end", n_pos, 4*NRUN);
            else begin
                if (n_pos % 4 == 0) begin x_t = r_t[n_pos/4]; x_h = r_h[n_pos/4]; x_w = r_w[n_pos/4]; x_p = r_p[n_pos/4]; end
                x_l = clen(x_t, x_h); ad = x_w*x_l + x_p;
                cell_of(x_t, x_h*T + x_p);
                xi_ = (x_w % M)*G + cr; xj_ = ((x_w % M + M - x_t) % M)*G + cc;
                xc = x_w % M < x_t ? (x_w / M + C - 1) % C : x_w / M;
                check("out_i", out_i, xi_); check("out_j", out_j, xj_); check("out_chan", out_chan, xc);
                check("out_last", out_last, n_pos == 4*NRUN-1);
                rb = rd_buf; id = x_t == 0 ? x_h : NCH0 + (x_t-1)*NCH1 + x_h;
                o = old_w(id, rb, ad); e_re = 0; e_im = 0;
                if (!rb && (x_w == WF || x_w == WF+1)) begin expected(0, xc, xi_, xj_); o = 0; end
                else if (written[rb][x_w]) expected(1, xc, xi_, xj_);
                check("port word, real part", out_re, o[63:32] + e_re);
                check("port word, imaginary part", out_im, o[31:0] + e_im);
                or_1[0] = or_1[0] | ad;  or_1[1] = or_1[1] | x_t;  or_1[2] = or_1[2] | x_h;  or_1[3] = or_1[3] | xi_;  or_1[4] = or_1[4] | xj_;
                or_0[0] = or_0[0] | ~ad; or_0[1] = or_0[1] | ~x_t; or_0[2] = or_0[2] | ~x_h; or_0[3] = or_0[3] | ~xi_; or_0[4] = or_0[4] | ~xj_;
                if (x_t == 0 && x_h == NCH0-1) begin or_1[5] = or_1[5] | ad; or_0[5] = or_0[5] | ~ad; end
                x_p = x_p + 1;                              // next word: position, window, chain, tap
                if (x_p == x_l) begin
                    x_p = 0; x_w = x_w + 1;
                    if (x_w == NW) begin x_w = 0; x_h = x_h + 1; if (x_h == nch(x_t)) begin x_h = 0; x_t = x_t + 1; end end
                end
            end
            if (n_pos == 0) t_first = $time;
            t_last = $time; n_pos = n_pos + 1;
        end
        always @(negedge clk) if (pos_mode) begin
            if (n_req % 4 == 0 && n_req < 4*NRUN) put_req(n_req / 4);
            if (n_pos % 4 == 0 && n_pos < 4*NRUN) put_tag(n_pos / 4);
        end
    end endgenerate
    task read_start(input logic b);
        integer k;
        begin
            check("buffer to be read", g_d.dut.obuf, b);
            make_runs(b); rd_buf = b; n_req = 0; n_pos = 0;
            for (k = 0; k < 6; k = k + 1) begin or_1[k] = 0; or_0[k] = 0; end
            put_req(0); put_tag(0); pos_mode = 1; g_d.dut.reading = 1;
        end
    endtask
    task read_end;
        integer k;
        begin
            k = 0; while (n_pos < 4*NRUN && k < 1000) begin @(negedge clk); k = k + 1; end
            repeat (4) @(negedge clk);
            check("port words", n_pos, 4*NRUN); check("requests", n_req, 4*NRUN);
            check("clocks from the first to the last word", (t_last - t_first)/10, 4*NRUN - 1);
            check("read-out has ended", g_d.dut.reading, 0);
            check("address bits seen",  or_1[0] & or_0[0], (1 << $clog2(clen(H, 0)*NW)) - 1);
            check("tap bits seen",      or_1[1] & or_0[1], (1 << $clog2(H+1)) - 1);
            check("chain bits seen",    or_1[2] & or_0[2], (1 << $clog2(NCH1)) - 1);
            check("out_i bits seen",    or_1[3] & or_0[3], (1 << (SW+GW)) - 1);
            check("out_j bits seen",    or_1[4] & or_0[4], (1 << (SW+GW)) - 1);
            check("address bits seen, short bank", or_1[5] & or_0[5], (1 << $clog2(clen(0, NCH0-1)*NW)) - 1);
            pos_mode = 0; n_words = n_words + n_pos;
        end
    endtask
    integer n_words = 0;
    // The block memory pointer carries into each of its bits and wraps after its last value, not after one
    // that differs in one bit; the same for the counter that starts the read-out when the banks are written
    task counter_steps;
        integer k, p, w;
        localparam int BW = $clog2(M*T), WW = $clog2(T+8);
        begin
            in_valid = 0; rst = 1; @(negedge clk); rst = 0;
            for (k = 0; k <= 2*BW; k = k + 1) begin
                p = k < BW ? (1 << k) - 1 : k < 2*BW ? (M*T-1) ^ (1 << (k-BW)) : M*T - 1;
                if (p >= M*T) p = 0;
                w = k < WW ? (1 << k) - 1 : k < 2*WW ? (T+6) ^ (1 << (k-WW)) : k < 2*BW ? 0 : T + 6;
                g_d.dut.bptr = p; g_d.dut.wait_n = w; g_d.dut.wait_v = 1;
                in_valid = 1; in_data = 0; @(negedge clk);
                check("block memory pointer", g_d.dut.bptr, k == 2*BW ? 0 : p + 1);
                check("wait counter", g_d.dut.wait_n, w + 1);
                check("waiting", g_d.dut.wait_v, k != 2*BW);
                check("read-out starts", g_d.dut.reading, k == 2*BW);
            end
            in_valid = 0;
        end
    endtask
    task preset_test;
        integer m;
        begin
            do_reset; gap = 0; stall = 0;
            for (a = 0; a < 2; a = a + 1) for (b = 0; b < NW; b = b + 1) written[a][b] = 0;
            // samples of a frame for the full windows (integration 0) and of one for the short ones (1)
            ibase[0] = 0; ibase[1] = NW*T; ialen[0] = 1; ialen[1] = 1; imode[0] = 5; imode[1] = 6;
            for (a = 0; a < NW*T; a = a + 1) begin
                ring[a] = beat_data((a / T) % M, 5);
                ring[NW*T + a] = a % T < 4 || a % T >= T - 4 ? beat_data((a / T) % M, 0) : '0;
            end
            -> fill_banks; #1;
            // two whole windows in the first frame; they overwrite the preset sums
            pl_w = WF; pl_buf = 0; pl_frame = 0; pl_base = 0; pl_short = 0; -> preload; #1;
            for (a = 0; a < 2*T; a = a + 1) begin
                in_valid = 1; in_data = ring[WF*T + a];
                #1 if (in_ready !== 1) fail("input ready", in_ready, 1);
                @(negedge clk);
            end
            in_valid = 0; in_data = {G{8'ha5}};
            repeat (T + H + 12) @(negedge clk);
            bank_words(0, 0, 0, 0, WF, 1, T, 11); bank_words(0, 0, 0, 0, WF+1, 1, T, 1); check_bmem(WF+1);
            for (a = 0; a < 10; a = a + 1) short_window(seg(a >= 5, a % 5), a >= 5, 8, 1);
            short_window(seg(1, 5), 1, T, 1); short_window(seg(0, 5), 0, T, 0);     // reading buffer 0, then 1
            -> scan_banks; #1 checks = checks + 1;
            counter_steps;
            $display("  default size, preset state: %0d bank words and %0d port words compared", n_peek, n_words); $fflush;
        end
    endtask
    task full_test;
        begin
            do_reset; gap = 0; stall = 0; n_peek = 0;
            integration(2, 5);
            $display("  default size: %0d beats sent at %0t", n_beat, $time); $fflush;
            flush;
            a = 0;
            while (n_out < 1500 && a < 20000) begin @(negedge clk); a = a + 1; end
            check("words through the port", n_out >= 1500, 1);
            peek_banks;
            $display("  default size: %0d port words and %0d bank words compared", n_out, n_peek);
            check("bank words", n_peek > 80000, 1);
        end
    endtask

    initial begin
        done = 0; errors = 0; checks = 0; seed = 32'h1234 + G*M*T*C; hold = 0; gap = 0; stall = 0; clear;
        wait (go);
        @(negedge clk);
        if (FULL) begin preset_test; if (ALL) full_test; end else small_tests;
        $display("G=%0d M=%0d T=%0d C=%0d: %0d checks, %0d errors", G, M, T, C, checks, errors); $fflush;
        done = 1;
    end
endmodule

// The address and tag walker alone at the default size: the first and the last window of every chain
// word by word; in the others the words between the third and the third from the end are skipped (position,
// address, row and column are moved on). The order is written out from the layout of the banks.
module xe_walk_run (input logic clk, output logic done, output int errors, output int checks);
    localparam int G = 32, M = 21, T = 128, C = 4, H = (M-1)/2;
    logic rst = 1, step = 0, last;
    logic [3:0] tap; logic [2:0] ch; logic [13:0] addr; logic [1:0] chan; logic [4:0] grp_i, grp_j, row, col;
    xe_walk dut (.*);
    integer t, h, w, p, nc, l, r, c, r3, c3, s;
    task cell_of(input integer n);
        if (t == 0) begin r = 0; c = n; while (c > r) begin c = c - r - 1; r = r + 1; end end
        else begin r = n / G; c = n % G; end
    endtask
    initial begin
        done = 0; errors = 0; checks = 0;
        repeat (2) @(negedge clk); rst = 0; step = 1;
        for (t = 0; t <= H; t = t + 1) begin
            nc = t == 0 ? G*(G+1)/2 : G*G;
            for (h = 0; h*T < nc; h = h + 1) begin
                l = (h+1)*T <= nc ? T : nc - h*T;
                for (w = 0; w < M*C; w = w + 1) for (p = 0; p < l; p = p + 1) begin
                    if (p == 3 && w != 0 && w != M*C-1) begin
                        p = l - 3; cell_of(h*T + p);
                        dut.pos = p; dut.addr = w*l + p; dut.row = r; dut.col = c;
                    end
                    cell_of(h*T + p); s = w % M;
                    #1 checks = checks + 1;
                    if (tap !== t || ch !== h || addr !== w*l + p || grp_i !== s || grp_j !== (s + M - t) % M || row !== r || col !== c
                        || chan !== (s < t ? (w/M + C - 1) % C : w/M) || last !== (t == H && (h+1)*T >= nc && w == M*C-1 && p == l-1)) begin
                        errors = errors + 1;
                        if (errors < 10) $display("FAIL walker at tap %0d chain %0d window %0d position %0d: tap %0d chain %0d address %0d channel %0d i %0d,%0d j %0d,%0d last %0d",
                                                  t, h, w, p, tap, ch, addr, chan, grp_i, row, grp_j, col, last);
                    end
                    @(negedge clk);
                end
            end
        end
        #1 if (tap !== 0 || ch !== 0 || addr !== 0 || row !== 0 || col !== 0 || grp_i !== 0) begin errors = errors + 1; $display("FAIL walker does not start again"); end
        $display("walker, default size: %0d steps, %0d errors", checks, errors); $fflush;
        done = 1;
    end
endmodule

module tb_xengine;
`ifdef XENGINE_FULL
    localparam int ALL = 1;
`else
    localparam int ALL = 0;
`endif
    logic clk = 0;
    always #5 clk = !clk;
    wire  [6:0] d;
    int   e [0:7];
    int   n [0:7];
    wire  dw;
    wire  small_done = &d[5:0] && dw === 1'b1;
    // one instance after the other, the others have no clock: much faster than all at once
    wire  [6:0] go = {small_done, d[4:0] === 5'h1f, d[3:0] === 4'hf, d[2:0] === 3'h7, d[1:0] === 2'h3, d[0] === 1'b1, dw === 1'b1};
    wire  [6:0] ck;
    genvar i;
    generate for (i = 0; i < 7; i = i + 1) begin : g_ck assign ck[i] = clk && go[i] && d[i] !== 1'b1; end endgenerate
    xe_run #(.ALL(ALL), .G(4), .M(5), .T(8),  .C(2))            u0 (ck[0], go[0], d[0], e[0], n[0]);
    xe_run #(.ALL(ALL), .G(8), .M(3), .T(5),  .C(3))            u1 (ck[1], go[1], d[1], e[1], n[1]);
    xe_run #(.ALL(ALL), .G(4), .M(7), .T(16), .C(1))            u2 (ck[2], go[2], d[2], e[2], n[2]);
    xe_run #(.ALL(ALL), .G(2), .M(3), .T(2),  .C(1), .LONG(1))  u3 (ck[3], go[3], d[3], e[3], n[3]);
    xe_run #(.ALL(ALL), .G(4), .M(3), .T(255), .C(1))           u4 (ck[4], go[4], d[4], e[4], n[4]);
    xe_run #(.ALL(ALL), .G(4), .M(21), .T(2),  .C(4), .SHORT(1)) u5 (ck[5], go[5], d[5], e[5], n[5]);
    xe_run #(.ALL(ALL), .G(32), .M(21), .T(128), .C(4), .FULL(1)) u6 (ck[6], go[6], d[6], e[6], n[6]);
    xe_walk_run u7 (clk && dw !== 1'b1, dw, e[7], n[7]);
    initial begin
        wait (small_done === 1'b1); wait (d[6] === 1'b1);
        // the exact numbers of checks: a part left out does not pass
        if (e[0]+e[1]+e[2]+e[3]+e[4]+e[5]+e[6]+e[7] == 0
            && n[0] >= (ALL ? 48243 : 22670) && n[1] >= (ALL ? 99896 : 48208) && n[2] >= (ALL ? 46577 : 22020)
            && n[3] >= (ALL ? 2967 : 1811) && n[4] >= (ALL ? 8970 : 4346) && n[5] >= (ALL ? 99973 : 30065)
            && n[6] >= (ALL ? 125502 : 41769) && n[7] >= 63356)
            $display("PASS (%0d checks)", n[0]+n[1]+n[2]+n[3]+n[4]+n[5]+n[6]+n[7]);
        else $display("FAIL: %0d errors, %0d checks", e[0]+e[1]+e[2]+e[3]+e[4]+e[5]+e[6]+e[7], n[0]+n[1]+n[2]+n[3]+n[4]+n[5]+n[6]+n[7]);
        $finish;
    end
    initial begin #100000000; $display("FAIL: timeout"); $finish; end
endmodule
