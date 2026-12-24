// Self-checking testbench for xengine. The reference is the definition itself: every output word
// is compared with sum x_i * conj(x_j) evaluated directly from the samples that were sent, and
// every unordered pair of inputs must come out exactly once per channel and integration.
//  - six small configurations run several integrations through the output port: random and
//    extreme samples, varying acc_len, input gaps, output stalls, a blocked output that must
//    stall the input without loss, reset at random points, acc_len = 0 (65536 frames)
//    One of them has the tap and bank structure of the default, one the largest window (T = 255),
//    where constant full-scale samples take the packed fields to the end of their range
//  - the default configuration (672 inputs) runs one integration of two frames: the first output
//    words through the port, and a sample of every accumulator bank by hierarchical access
`timescale 1ns/1ps

module xe_run #(
    parameter int G = 4, M = 5, T = 8, C = 2,
    parameter int FULL = 0,                             // default-size run
    parameter int SHORT = 0,                            // shorter sequence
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
    integer xr, xi, yr, yi, f, u, b0;
    logic [G*8-1:0] wa, wb;
    logic signed [31:0] e_re, e_im;
    function integer s4(input [3:0] v); s4 = v[3] ? v - 16 : v; endfunction
    task expected(input integer k, input integer ch, input integer p, input integer q);
        integer nf, nt;
        begin
            e_re = 0; e_im = 0;
            nf = is_const(imode[k]) ? 1 : ialen[k]; nt = is_const(imode[k]) ? 1 : T;
            for (f = 0; f < nf; f = f + 1) for (u = 0; u < nt; u = u + 1) begin
                if (is_const(imode[k])) begin
                    {xr, xi} = {s4(fixed(p, imode[k]) >> 4), s4(fixed(p, imode[k]))};
                    {yr, yi} = {s4(fixed(q, imode[k]) >> 4), s4(fixed(q, imode[k]))};
                end else begin
                    b0 = ibase[k] + (f*C + ch)*M*T + u;
                    wa = ring[(b0 + (p/G)*T) % RING]; wb = ring[(b0 + (q/G)*T) % RING];
                    xi = s4(wa[8*(p%G) +: 4]); xr = s4(wa[8*(p%G)+4 +: 4]);
                    yi = s4(wb[8*(q%G) +: 4]); yr = s4(wb[8*(q%G)+4 +: 4]);
                end
                e_re = e_re + xr*yr + xi*yi;
                e_im = e_im + xi*yr - xr*yi;
            end
            if (is_const(imode[k])) begin e_re = e_re * ialen[k] * T; e_im = e_im * ialen[k] * T; end
        end
    endtask

    // ------------------------------------------------------------------ output side
    integer key;
    logic [2*(SW+GW)+CW+64:0] prev_out; logic prev_stalled = 0;
    always @(posedge clk) begin
        if (rst) prev_stalled = 0;
        else begin
            if (prev_stalled && {out_valid, out_chan, out_i, out_j, out_re, out_im} !== prev_out) fail("output held while stalled", 0, 1);
            prev_stalled = out_valid && !out_ready;
            prev_out = {out_valid, out_chan, out_i, out_j, out_re, out_im};
        end
        if (!rst && out_valid === 1'b1 && out_ready) begin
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
    task do_reset;
        begin
            rst = 1; in_valid = 1; in_data = {G{8'h5a}};
            #1 check("not ready during rst", in_ready, 0);
            @(negedge clk); @(negedge clk); in_valid = 0; rst = 0;
            clear;
            #1 check("no output after rst", out_valid, 0);
            @(negedge clk);
        end
    endtask
    integer t_wait;
    task send(input integer beats, input integer mode);  // beats of the current integration
        integer s;
        begin
            for (s = 0; s < beats; s = s + 1) begin
                while ($urandom(seed) % 100 < gap) @(negedge clk);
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
            acc_len = alen;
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
            integration(2, 5); flush; drain; peek_banks;
            check("bank words", n_peek, NVIS);
            do_reset;
            integration(1, 3); integration(1, 4); integration(2, 4); flush; drain;
            if (SHORT) begin
                do_reset; gap = 30; stall = 30; integration(1, 5); integration(2, 0); flush; drain;
            end else more_tests;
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
            gap = 5; stall = 90;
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
            // reset anywhere: input, wrap windows, read-out
            for (b = 0; b < 12; b = b + 1) begin
                do_reset; gap = 0; stall = 20;
                integration(1, 0);
                open_int(1, 0, 0); send(H*T, 0);
                repeat ($urandom(seed) % (NVIS + T)) @(negedge clk);
                if (b % 2) begin do_reset; open_int(3, 0, 0); send(1 + $urandom(seed) % (3*FB-1), 0); end
                do_reset; integration(1 + b % 2, b % 3 == 1); flush; drain;
            end
            if (LONG) begin
                do_reset; gap = 0; stall = 0;
                open_int(0, 4, 1); ialen[0] = 65536; send(65536*FB, 4);
                integration(2, 0); flush; drain;
            end
        end
    endtask

    // ------------------------------------------------------------------ default size
    // One process per bank, since generate blocks cannot be indexed from a loop. They take turns:
    // expected() is a static task and must not be entered twice.
    localparam int NBANK = (G*(G+1)/2+T-1)/T + H*((G*G+T-1)/T);
    integer turn = NBANK;
    integer n_peek = 0;
    genvar  t, h;
    localparam int STRIDE = FULL ? 11 : 1;
    generate if (1) begin : g_peek
        for (t = 0; t <= H; t = t + 1) begin : g_t
            localparam int NC = t == 0 ? G*(G+1)/2 : G*G;
            for (h = 0; h < (NC+T-1)/T; h = h + 1) begin : g_h
                localparam int ID = t == 0 ? h : (G*(G+1)/2+T-1)/T + (t-1)*((G*G+T-1)/T) + h;
                localparam int L = (h+1)*T <= NC ? T : NC - h*T;
                integer ad, n, r, c, s, bl; logic [63:0] w;
                always begin
                    wait (turn == ID);
                    for (ad = (5*t + h) % STRIDE; ad < L*M*C; ad = ad + STRIDE) begin
                        w = g_d.dut.g_tap[t].u.g_ch[h].u.mem0[ad];
                        n = h*T + ad % L; s = (ad / L) % M; bl = ad / L / M;
                        if (t == 0) begin r = 0; while (n > r) begin n = n - r - 1; r = r + 1; end c = n; end
                        else begin r = n / G; c = n % G; end
                        if (s < t) bl = (bl + C - 1) % C;
                        expected(0, bl, s*G + r, ((s + M - t) % M)*G + c);
                        n_peek = n_peek + 1;
                        if (w !== {e_re, e_im}) fail("bank word", ad, t*100 + h);
                    end
                    turn = ID + 1;
                end
            end
        end
    end endgenerate
    task peek_banks; begin turn = 0; wait (turn == NBANK); checks = checks + n_peek; end endtask
    task full_test;
        begin
            do_reset; gap = 0; stall = 0;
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
        if (FULL) full_test; else small_tests;
        $display("G=%0d M=%0d T=%0d C=%0d: %0d checks, %0d errors", G, M, T, C, checks, errors); $fflush;
        done = 1;
    end
endmodule

module tb_xengine;
    logic clk = 0;
    always #5 clk = !clk;
    wire  [6:0] d;
    int   e [0:6];
    int   n [0:6];
    wire  small_done = &d[5:0];
    wire  [5:0] ck;                                     // finished instances stop
    genvar i;
    generate for (i = 0; i < 6; i = i + 1) begin : g_ck assign ck[i] = clk && d[i] !== 1'b1; end endgenerate
    wire  clk_full = clk && small_done;                 // the large array sleeps meanwhile
    xe_run #(.G(4), .M(5), .T(8),  .C(2))            u0 (ck[0], 1'b1, d[0], e[0], n[0]);
    xe_run #(.G(8), .M(3), .T(5),  .C(3))            u1 (ck[1], 1'b1, d[1], e[1], n[1]);
    xe_run #(.G(4), .M(7), .T(16), .C(1))            u2 (ck[2], 1'b1, d[2], e[2], n[2]);
    xe_run #(.G(2), .M(3), .T(2),  .C(1), .LONG(1))  u3 (ck[3], 1'b1, d[3], e[3], n[3]);
    xe_run #(.G(4), .M(3), .T(255), .C(1))           u4 (ck[4], 1'b1, d[4], e[4], n[4]);
    xe_run #(.G(4), .M(21), .T(2),  .C(4), .SHORT(1)) u5 (ck[5], 1'b1, d[5], e[5], n[5]);
    xe_run #(.G(32), .M(21), .T(128), .C(4), .FULL(1)) u6 (clk_full, small_done, d[6], e[6], n[6]);
    initial begin
        wait (small_done === 1'b1); wait (d[6] === 1'b1);
        if (e[0]+e[1]+e[2]+e[3]+e[4]+e[5]+e[6] == 0 && n[0] > 10000 && n[1] > 10000 && n[2] > 10000 && n[3] > 300 && n[4] > 2000 && n[5] > 70000
            && n[6] > 80000)
            $display("PASS (%0d checks)", n[0]+n[1]+n[2]+n[3]+n[4]+n[5]+n[6]);
        else $display("FAIL: %0d errors", e[0]+e[1]+e[2]+e[3]+e[4]+e[5]+e[6]);
        $finish;
    end
    initial begin #100000000; $display("FAIL: timeout"); $finish; end
endmodule
