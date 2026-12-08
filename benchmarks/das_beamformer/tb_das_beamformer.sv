// Self-checking TB for das_beamformer. A broadband (white) source impinges on the array from a
// chosen direction (per-channel integer arrival delays from the array geometry, plus independent
// channel noise); the direction changes every 2 frames. Checks:
//  - every cycle: beam_out of a rotating rd_beam equals the delay-and-sum of the channel history;
//  - every frame: all 32 latched energies equal the model's sum of |beam| over the frame;
//  - every scan: best_beam equals the model argmax and is the beam closest to the true direction.
`timescale 1ns/1ps
module tb_das_beamformer;
    localparam int NCH = 16, W = 12, NB = 32, FL = 10, F = 1 << FL, T = 14 * F;
    `include "steer_table.svh"
    `include "steer_sin.svh"
    logic clk = 0, rst = 1; logic [NCH*W-1:0] x = '0; logic [4:0] rd_beam = 0;
    logic signed [W+3:0] beam_out; logic [31:0] rd_energy, best_energy; logic frame_done, scan_done; logic [4:0] best_beam;
    always #5 clk = ~clk;
    das_beamformer dut(.*);

    logic signed [W-1:0] h [NCH][T];
    int src [T + 512];
    longint menergy [NB], macc [NB];
    int edge_i = 0, errors = 0, nframes = 0, nscans = 0, true_b [T];
    real s_src;

    function automatic int model_beam(int b, int e);   // sum of channel samples e-1-tap
        int s, i;
        s = 0;
        for (int c = 0; c < NCH; c++) begin
            i = e - 1 - steer_tap(b, c);
            s += (i >= 0) ? int'(h[c][i]) : 0;
        end
        return s;
    endfunction

    // stimulus at negedge: sample index = number of the next posedge
    initial begin
        for (int i = 0; i < T + 512; i++) src[i] = $signed($urandom % 801) - 400;
    end
    always @(negedge clk) begin
        int n, seg, tb; real sv;
        n = edge_i;
        if (n < T) begin
            seg = n / (2 * F);
            case (seg % 4)
                0: tb = 3; 1: tb = 17; 2: tb = 29; default: tb = 10;
            endcase
            sv = steer_sin(tb);
            if (seg == 5) sv = (steer_sin(20) + steer_sin(21)) / 2.0 + 0.3 * (steer_sin(21) - steer_sin(20));  // off-grid, nearer 21
            if (seg == 5) tb = 21;
            true_b[n] = tb;
            for (int c = 0; c < NCH; c++) begin
                int d, v;
                d = $rtoi((c - 7.5) * 16.0 * sv + 1000.5) - 1000;      // arrival delay (samples)
                v = src[n + 256 - d] + ($signed($urandom % 61) - 30);
                h[c][n] = v; x[c*W +: W] = v;
            end
        end
        rd_beam = n % NB;
    end

    logic wprev; int ev, mv, mb; longint me;
    always @(posedge clk) begin
        wprev = dut.warm;                       // value before this edge
        edge_i <= edge_i + 1;
        #1;
        // after posedge k (edge_i = k+1): beam_out = beam (k % NB) of samples k-2-tap
        if (!rst && edge_i > 230 && edge_i < T) begin
            ev = model_beam((edge_i - 1) % NB, edge_i - 2);
            if (beam_out !== ev) begin errors++; if (errors < 10) $display("edge %0d beam %0d: %0d exp %0d", edge_i, (edge_i-1)%NB, beam_out, ev); end
        end
        if (!rst && wprev) for (int b = 0; b < NB; b++) begin
            mv = model_beam(b, edge_i - 2);
            macc[b] = macc[b] + ((mv < 0) ? -mv : mv);
        end
        if (frame_done) begin
            nframes++;
            for (int b = 0; b < NB; b++) begin
                menergy[b] = macc[b]; macc[b] = 0;
                if (dut.energy[b*32 +: 32] !== 32'(menergy[b])) begin
                    errors++; if (errors < 10) $display("frame %0d beam %0d energy %0d exp %0d", nframes, b, dut.energy[b*32 +: 32], menergy[b]);
                end
            end
        end
        if (scan_done) begin
            mb = 0; me = menergy[0];
            for (int b = 1; b < NB; b++) if (menergy[b] > me) begin me = menergy[b]; mb = b; end
            nscans++;
            if (best_beam !== mb || best_energy !== 32'(me)) begin errors++; $display("scan %0d: best %0d/%0d exp %0d/%0d", nscans, best_beam, best_energy, mb, me); end
            // physical check when the whole frame saw a single source direction
            if (true_b[edge_i - 1200] == true_b[edge_i - 60]) begin
                if (best_beam !== true_b[edge_i - 60]) begin errors++; $display("scan %0d: DOA beam %0d, source beam %0d", nscans, best_beam, true_b[edge_i - 60]); end
                else $display("scan %0d: DOA beam %0d = source beam", nscans, best_beam);
            end
        end
    end

    initial begin
        for (int b = 0; b < NB; b++) begin macc[b] = 0; menergy[b] = 0; end
        @(posedge clk); #2 rst = 0;
        while (edge_i < T - 10) @(posedge clk);
        if (errors == 0 && nframes >= 12) $display("PASS (%0d frames, %0d scans)", nframes, nscans);
        else $display("FAIL %0d errors, %0d frames", errors, nframes);
        $finish;
    end
endmodule
