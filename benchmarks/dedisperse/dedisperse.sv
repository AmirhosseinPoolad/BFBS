// Incoherent dedispersion engine for pulsar / fast-radio-burst search (radio astronomy).
// Input: detected filterbank power, 128 frequency channels (1500 -> 1200 MHz) x 8 bits, arriving
// channel-serially (one channel sample per clock, sos = channel 0 of each spectrum).
// The last DMAX+1 spectra are held in a free-running sample shift chain (SRL-style, 128*(DMAX+1)
// x 8 bits). For each of 32 trial dispersion measures (DM 0..1000 pc cm^-3) the engine
// accumulates, channel by channel, the sample of that channel taken DMAX - delay(DM, ch)
// spectra ago, i.e. the dedispersed time series aligned to the lowest channel
//   S_d(t) = sum_c x_c(t - DMAX + delay(d, c)),  delay = 4.149e3 DM (f^-2 - f_hi^-2) / tsamp.
// At the end of each spectrum the 32 sums are latched; a comparator tree reports the strongest
// DM trial and a trigger when it exceeds a programmable threshold. Delay table: gen_delays.py.
module dedisperse #(
    parameter int NCH = 128,
    parameter int ND  = 32
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        sos,
    input  logic [7:0]  x,
    input  logic [14:0] threshold,
    input  logic [4:0]  rd_dm,
    output logic [14:0] rd_sum,
    output logic        out_valid,
    output logic [4:0]  best_dm,
    output logic [14:0] best_sum,
    output logic        trigger
);
    `include "delays.svh"
    localparam int L = NCH * (DMAX + 1);
    localparam int SW = 15;

    logic [L*8-1:0] sr;                      // sr[k*8 +: 8]: k samples ago (k = 0 newest)
    always_ff @(posedge clk) sr <= {sr[(L-1)*8-1:0], x};

    // channel index of the newest sample sr[0]
    logic [6:0] ch; logic run;
    always_ff @(posedge clk) begin
        if (rst) begin ch <= '0; run <= 1'b0; end
        else if (sos) begin ch <= '0; run <= 1'b1; end
        else ch <= ch + 1'b1;
    end

    logic [ND*SW-1:0] sums;
    for (genvar d = 0; d < ND; d++) begin : dm
        logic [NCH*8-1:0] tv;
        for (genvar c = 0; c < NCH; c++) begin : tap
            localparam int POS = NCH * (DMAX - dly(d, c));
            assign tv[c*8 +: 8] = sr[POS*8 +: 8];
        end
        wire [7:0] tsel = tv[ch*8 +: 8];
        logic [SW-1:0] acc;
        always_ff @(posedge clk) begin
            if (ch == 7'd0) acc <= SW'(tsel);
            else acc <= acc + SW'(tsel);
            if (ch == 7'(NCH - 1)) sums[d*SW +: SW] <= acc + SW'(tsel);
        end
    end

    // strongest DM: registered after the spectrum completes (sums valid one cycle after ch=NCH-1)
    logic done;
    logic [4:0] best_dm_c; logic [SW-1:0] best_sum_c;
    always_ff @(posedge clk) done <= !rst && run && ch == 7'(NCH - 1);
    always_comb begin : best
        logic [SW-1:0] bv; logic [4:0] bi;
        bv = sums[0 +: SW]; bi = '0;
        for (int d = 1; d < ND; d++) if (sums[d*SW +: SW] > bv) begin bv = sums[d*SW +: SW]; bi = 5'(d); end
        best_dm_c = bi; best_sum_c = bv;
    end
    always_ff @(posedge clk) begin
        out_valid <= done;
        if (done) begin best_dm <= best_dm_c; best_sum <= best_sum_c; trigger <= best_sum_c > threshold; end
        rd_sum <= sums[rd_dm*SW +: SW];
    end
endmodule
