// Self-checking bench. Frames and expected spectra come from gen_fft.py (integer model of the arithmetic, compared there with the
// definition of the transform). Each size replays its frames
//   0 without a pause: s_ready always high, bins without a gap, first bin after exactly the documented latency
//   1 with pauses between frames only, every length from 0 on    2 with random pauses anywhere    3 with a random m_ready
//   4 with both    5 output closed until the input stops, amount taken compared, then open or slow
//   6 one-clock resets with a sample offered, at every (small sizes) or many places of five frames, each followed by frames,
//     once immediately and once after a silence long enough for anything left inside to come out
// Checked in every clock: no unknown handshake, outputs hold while stalled, s_ready low in reset and otherwise only when two frames
// wait in the buffer, no output without a frame. s_inv, s_win, s_tag and s_data are random when they have no meaning.
//
// The default run replays all frames of every size without a pause and does everything else with fewer frames and, from 64 points
// on, fewer reset points. EXTENDED = 1 replays all frames in every mode with the dense reset points (about 12 minutes):
//   iverilog -g2012 -s tb_fft1024_sdf -Ptb_fft1024_sdf.EXTENDED=1 -o /tmp/fft.vvp fft1024_sdf.sv tb_fft1024_sdf.sv && vvp -n /tmp/fft.vvp
`timescale 1ns/1ps

module fft_env #(
    parameter int LOGN = 6,
    parameter int CH = 1,
    parameter string FILE = "n64.hex",
    parameter int MAXW = 4096,
    parameter int RSTEP = 1,                                             // distance of the reset points
    parameter int NF = 0,                                                // frames replayed in the modes 1 to 4, 0: all
    parameter int ID = 0
) (
    output logic   done,
    output integer errors,
    output integer checks
);
    localparam int N   = 1 << LOGN;
    localparam int P   = LOGN / 2;
    localparam int OW  = 18 + LOGN;
    localparam int FW  = 1 + 3*N*CH;                                     // words per frame
    localparam int LAT = N - 1 + 10*P - 1;                               // steps from the first sample to the reorder buffer

    logic                       clk = 0, rst = 1;
    logic                       s_valid = 0, s_ready, s_inv = 0, m_valid, m_ready = 0, m_last;
    logic [1:0]                 s_win = 0;
    logic [3:0]                 s_tag = 0, m_tag;
    logic [CH-1:0][1:0][15:0]   s_data = 0;
    logic [CH-1:0][1:0][OW-1:0] m_data;
    always #5 if (!done) clk = ~clk;
    fft1024_sdf #(.LOGN(LOGN), .CH(CH)) dut (.*);

    logic [31:0] vec [MAXW];
    integer      F, L, seed;
    integer      sent, got;                                              // beats since the last reset
    integer      base;                                                   // frame of the file that beat 0 belongs to
    integer      cyc, t_first, t_out0, t_outn;                           // clocks of the first sample, the first and the last bin
    integer      rmode;                                                  // m_ready: 0 low, 1 high, 2 random, 3 mostly low
    bit          steady;                                                 // s_ready must stay high

    task automatic fail(input string what);
        errors = errors + 1;
        if (errors <= 20) $display("[%0d] ERROR t=%0t: %s", ID, $time, what);
        if (errors == 20) begin
            $display("FAIL: stopped after 20 errors");
            $finish;
        end
    endtask

    // ---- output side
    logic                 held;
    logic [CH*2*OW+4:0]   was;
    logic [OW-1:0]        have, want;
    wire  [CH*2*OW-1:0]   flat = m_data;
    initial begin
        held = 0; was = 0; cyc = 0;
    end
    always @(posedge clk) begin
        integer f, k, a;
        cyc = cyc + 1;
        if (^{s_ready, m_valid} === 1'bx && !rst) fail("unknown handshake");
        if (rst && s_ready !== 1'b0) fail("s_ready during a reset");
        if (!rst && s_ready === 1'b0 && (steady || sent - got <= 2*N)) fail("s_ready low without two waiting frames");
        if (held && !rst && {m_valid, m_last, m_tag, m_data} !== {1'b1, was}) fail("output changed while stalled");
        held = m_valid === 1'b1 && !m_ready && !rst;
        was  = {m_last, m_tag, m_data};
        if (m_valid === 1'b1 && m_ready && !rst) begin
            f = (base + got / N) % F;
            k = got % N;
            a = 1 + f*FW;
            if (got / N >= sent / N) fail("output without a complete frame");
            else begin
                checks = checks + 1;
                if (m_last !== (k == N-1) || m_tag !== vec[a][7:4])
                    fail($sformatf("frame %0d bin %0d: last %b tag %0d, expected tag %0d", f, k, m_last, m_tag, vec[a][7:4]));
                for (int c = 0; c < CH; c++)
                    for (int i = 0; i < 2; i++)
                        begin
                            have = flat[OW*(2*c + i) +: OW];
                            want = vec[a + 1 + N*CH + 2*(k*CH + c) + i][OW-1:0];
                            if (have !== want) fail($sformatf("frame %0d bin %0d channel %0d part %0d: %h, expected %h", f, k, c, i, have, want));
                        end
            end
            if (got == 0) t_out0 = cyc;
            t_outn = cyc;
            got = got + 1;
        end
        if (s_valid && s_ready === 1'b1) begin
            if (sent == 0) t_first = cyc;
            sent = sent + 1;
        end
        case (rmode)
            0:       m_ready <= 0;
            1:       m_ready <= 1;
            2:       m_ready <= $urandom(seed);
            default: m_ready <= $unsigned($urandom(seed)) % 4 == 0;
        endcase
    end

    // ---- input side
    task automatic junk;                                                 // on all inputs without meaning
        s_inv <= $urandom(seed); s_win <= $urandom(seed); s_tag <= $urandom(seed);
        s_data <= {CH{$urandom(seed)}};
    endtask
    task automatic pause(input integer n);
        for (int i = 0; i < n; i++) begin
            s_valid <= 0;
            junk;
            @(posedge clk);
        end
    endtask
    // drives beat b of the stream; does not wait for it
    task automatic drive(input integer b);
        integer a;
        a = 1 + ((base + b / N) % F)*FW;
        s_valid <= 1;
        junk;
        if (b % N == 0) begin
            s_inv <= vec[a][0]; s_win <= vec[a][2:1]; s_tag <= vec[a][7:4];
        end
        for (int c = 0; c < CH; c++) s_data[c] <= vec[a + 1 + (b % N)*CH + c];
    endtask
    // gaps: 0 none, 1 frame number clocks before each frame, 2 random. Ends when `limit` beats are taken or after `wt` clocks without one
    task automatic send(input integer first, input integer limit, input integer gaps, input integer wt);
        integer w;
        w = 0;
        for (int b = first; b < limit && w < wt; b++) begin
            if (gaps == 1 && b % N == 0) pause(b / N);
            if (gaps == 2 && $unsigned($urandom(seed)) % 4 == 0) pause(1 + $unsigned($urandom(seed)) % 5);
            drive(b);
            w = 0;
            @(posedge clk);
            while (s_ready !== 1'b1 && w < wt) begin
                w = w + 1;
                @(posedge clk);
            end
        end
        if (w < wt) s_valid <= 0;
    endtask
    task automatic drain(input integer want);
        integer w;
        w = 0;
        while (got < want && w < 40*N + 1000) begin
            w = w + 1;
            @(posedge clk);
            #1;
        end
        checks = checks + 1;
        if (got != want) fail($sformatf("%0d bins came out, expected %0d", got, want));
        pause(20);                                                       // nothing may follow
    endtask
    task automatic restart(input integer b);                             // counters for a new stream, after a drain or a reset
        sent = 0; got = 0; base = b;
    endtask

    integer b, w;
    initial begin
        errors = 0; checks = 0; done = 0; seed = 11 + ID; rmode = 1; steady = 1; sent = 0; got = 0; base = 0;
        $readmemh(FILE, vec);
        F = vec[0];
        L = NF == 0 ? F : NF;
        if (vec[1 + F*FW] !== 32'hfedcba98) begin
            fail("vector file damaged");
            $display("FAIL: vector file");
            $finish;
        end
        @(posedge clk);
        rst <= 0;
        // 0
        send(0, F*N, 0, 100);
        drain(F*N);
        checks = checks + 2;
        if (t_out0 - t_first != LAT + N + 2) fail($sformatf("latency %0d, expected %0d", t_out0 - t_first, LAT + N + 2));
        if (t_outn - t_out0 != F*N - 1) fail("bins of a stream without pauses have gaps");
        // 1: pauses between frames; the output is as long as the input or shorter
        #1; restart(3);
        send(0, L*N, 1, 100);
        drain(L*N);
        // 2
        #1; restart(5);
        send(0, L*N, 2, 100);
        drain(L*N);
        steady = 0;
        // 3, 4
        for (int m = 0; m < 4; m++) begin
            #1; restart(m);
            rmode = 2 + m % 2;
            send(0, L*N, m / 2 * 2, 100*N);
            drain(L*N);
        end
        // 5: two frames in the buffer, everything in front of it full
        for (int m = 0; m < 3; m++) begin
            #1; restart(m + 1);
            rmode = 0;
            repeat (3) @(posedge clk);
            send(0, 5*N, 0, 50);
            #1;
            checks = checks + 1;
            if (sent != 2*N + LAT) fail($sformatf("%0d samples taken with the output closed, expected %0d", sent, 2*N + LAT));
            rmode = 1 + m;
            @(posedge clk);
            while (s_ready !== 1'b1) @(posedge clk);
            #1;
            send(sent, 5*N, 0, 100*N);
            drain(5*N);
        end
        // 6
        for (int t = 1; t < 5*N + 60; t = t + RSTEP) for (int quiet = 0; quiet < 2; quiet++) begin
            #1; restart(t);
            rmode = t % 3 == 0 ? 0 : 1;
            b = 0; w = 0;
            while (w < t) begin                                          // frames back to back until the reset
                drive(b);
                @(posedge clk);
                #1;
                w = w + 1;
                b = sent;
            end
            rst <= 1;
            drive(b);
            @(posedge clk);
            rst <= 0;
            #1;
            restart(t + 2);
            rmode = 1;
            if (quiet == 1) pause(4*N + 60);                             // nothing may come out before a new frame went in
            send(0, 2*N, 0, 100);
            drain(2*N);
            if (errors > 0) t = 6*N + 60;                                // the first failing reset is enough
        end
        $display("[%0d] N=%0d CH=%0d: frames in the file=%0d checks=%0d errors=%0d clocks=%0d", ID, N, CH, F, checks, errors, cyc);
        done = 1;
    end
endmodule

module tb_fft1024_sdf #(parameter bit EXTENDED = 0);
    localparam int K = 4;
    logic   [K-1:0] done;
    integer errors [K];
    integer checks [K];
    fft_env #(.ID(0), .LOGN(4), .CH(1), .FILE("n16.hex"), .MAXW(3922)) e0 (.done(done[0]), .errors(errors[0]), .checks(checks[0]));
    fft_env #(.ID(1), .LOGN(6), .CH(3), .FILE("n64.hex"), .MAXW(23082), .RSTEP(EXTENDED ? 1 : 5), .NF(EXTENDED ? 0 : 12)) e1 (.done(done[1]), .errors(errors[1]), .checks(checks[1]));
    fft_env #(.ID(2), .LOGN(8), .CH(1), .FILE("n256.hex"), .MAXW(15382), .RSTEP(EXTENDED ? 7 : 97), .NF(EXTENDED ? 0 : 8)) e2 (.done(done[2]), .errors(errors[2]), .checks(checks[2]));
    fft_env #(.ID(3), .LOGN(10), .CH(2), .FILE("n1024.hex"), .MAXW(61452), .RSTEP(EXTENDED ? 311 : 1553), .NF(EXTENDED ? 0 : 4)) e3 (.done(done[3]), .errors(errors[3]), .checks(checks[3]));

    integer e, c;
    initial begin
        #1;
        wait (&done);
        #1;
        e = 0; c = 0;
        for (int i = 0; i < K; i++) begin
            e = e + errors[i];
            c = c + checks[i];
        end
        if (e == 0 && c > 0) $display("PASS: %0d checks", c);
        else                 $display("FAIL: %0d errors in %0d checks", e, c);
        $finish;
    end
    initial begin
        #100000000;                                                      // 10M clocks
        $display("FAIL: timeout");
        $finish;
    end
endmodule
