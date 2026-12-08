// Delay-and-sum (true-time-delay) beamformer for a 16-element uniform linear sonar/ultrasound
// array, with a beam-energy direction-of-arrival scan.
// - One 12-bit signed sample per channel per clock (ADC-rate streaming, no enables).
// - Per channel a free-running sample delay line (shift registers, depth up to STEER_MAXD).
// - NB = 32 fixed beams over -60..+60 degrees (uniform in sin(theta)); beam b sums channel c
//   taken at the steering tap steer_tap(b, c) (table from gen_steer.py, K = 16 samples per
//   element spacing). Full-precision 16-bit beam sums.
// - Per beam |sum| energy accumulated over frames of 2^FRAME_LOG samples; at each frame end the
//   energies are latched and a sequential scan reports the strongest beam (DOA estimate).
// - Readout: rd_beam selects a live beam sample and its latched frame energy.
module das_beamformer #(
    parameter int NCH = 16,
    parameter int W = 12,
    parameter int NB = 32,
    parameter int FRAME_LOG = 10
) (
    input  logic                    clk,
    input  logic                    rst,
    input  logic [NCH*W-1:0]        x,            // channel c at [c*W +: W], signed
    input  logic [4:0]              rd_beam,
    output logic signed [W+3:0]     beam_out,
    output logic [31:0]             rd_energy,
    output logic                    frame_done,   // energies latched
    output logic                    scan_done,    // best_beam / best_energy valid
    output logic [4:0]              best_beam,
    output logic [31:0]             best_energy
);
    `include "steer_table.svh"
    localparam int SW = W + 4;

    // ---------------- delay lines ----------------
    for (genvar c = 0; c < NCH; c++) begin : ch
        logic [STEER_MAXD:0][W-1:0] d;        // d[k] = sample from k+1 clocks ago
        always_ff @(posedge clk) d <= {d[STEER_MAXD-1:0], x[c*W +: W]};
    end

    // ---------------- beams + frame energy ----------------
    logic [FRAME_LOG-1:0] fcnt;
    logic                 warm, fend;         // pipeline filled; last sample of a frame
    logic [8:0]           wcnt;
    logic [NB*SW-1:0]     bsum;
    logic [NB*32-1:0]     energy;
    assign fend = warm && fcnt == '1;
    always_ff @(posedge clk) begin
        frame_done <= 1'b0;
        if (rst) begin fcnt <= '0; warm <= 1'b0; wcnt <= '0; end
        else if (!warm) begin
            wcnt <= wcnt + 1'b1;
            if (wcnt == 9'(STEER_MAXD + 2)) warm <= 1'b1;
        end else begin
            fcnt <= fcnt + 1'b1;
            if (fend) frame_done <= 1'b1;
        end
    end
    for (genvar b = 0; b < NB; b++) begin : beam
        logic [NCH*W-1:0] tv;                 // steered taps of this beam
        for (genvar c = 0; c < NCH; c++) begin : tap
            localparam int TP = steer_tap(b, c);
            assign tv[c*W +: W] = ch[c].d[TP];
        end
        logic signed [SW-1:0] s;
        logic [31:0] acc;
        always_comb begin
            s = '0;
            for (int c = 0; c < NCH; c++) s += SW'($signed(tv[c*W +: W]));
        end
        wire [SW-1:0] bs = bsum[b*SW +: SW];
        wire [SW-1:0] m  = bs[SW-1] ? -bs : bs;
        always_ff @(posedge clk) begin
            bsum[b*SW +: SW] <= s;
            if (rst) acc <= '0;
            else if (warm) begin
                if (fend) begin energy[b*32 +: 32] <= acc + 32'(m); acc <= '0; end
                else acc <= acc + 32'(m);
            end
        end
    end

    // ---------------- strongest-beam scan ----------------
    logic       scanning; logic [4:0] si;
    wire [31:0] esi = energy[si*32 +: 32];
    always_ff @(posedge clk) begin
        scan_done <= 1'b0;
        if (rst) begin scanning <= 1'b0; si <= '0; end
        else if (frame_done) begin scanning <= 1'b1; si <= 5'd1; best_beam <= '0; best_energy <= energy[31:0]; end
        else if (scanning) begin
            if (esi > best_energy) begin best_energy <= esi; best_beam <= si; end
            si <= si + 1'b1;
            if (si == 5'(NB - 1)) begin scanning <= 1'b0; scan_done <= 1'b1; end
        end
    end

    always_ff @(posedge clk) begin
        beam_out  <= bsum[rd_beam*SW +: SW];
        rd_energy <= energy[rd_beam*32 +: 32];
    end
endmodule
