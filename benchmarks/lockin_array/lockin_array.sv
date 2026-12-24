// Multichannel digital lock-in amplifier. CH simultaneous 16-bit ADCs with serial outputs (one data
// line each, MSB first, common frame strobe) are deserialized, scaled by a per-channel calibration
// gain, multiplied by the in-phase and quadrature reference, and low-pass filtered by ORD cascaded
// one-pole sections per phase. The reference is a phase accumulator addressing a loadable waveform
// table (cosine and sine read a quarter period apart); the filter time constant is 2^TC frames.
module lockin_array #(
    parameter CH = 128, parameter ORD = 2, parameter TC = 6, parameter AW = 32
) (
    input  logic                  clk,
    input  logic                  rst,
    input  logic [CH-1:0]         sdi,          // serial ADC data
    input  logic                  frame,        // high with the MSB of a conversion
    input  logic [31:0]           freq,         // reference phase step per frame
    input  logic                  tab_we,       // reference table write
    input  logic                  gain_we,      // shift one calibration gain into the chain
    input  logic [9:0]            waddr,
    input  logic signed [15:0]    wdata,
    input  logic                  rd,           // snapshot all channels, then stream them out
    output logic                  rd_valid,
    output logic [AW-1:0]         rd_i,
    output logic [AW-1:0]         rd_q
);
    // ---- frame timing: sample complete 16 clocks after `frame`
    logic [15:0] ph;
    always_ff @(posedge clk) ph <= rst ? '0 : {ph[14:0], frame};
    wire smp = ph[15];                         // shift registers hold the whole word
    logic s1, s2, s3;
    always_ff @(posedge clk) begin s1 <= smp & ~rst; s2 <= s1 & ~rst; s3 <= s2 & ~rst; end

    // ---- reference oscillator
    logic signed [15:0] tab [0:1023];
    logic signed [15:0] ref_c, ref_s;
    logic [31:0] acc;
    wire [9:0] pc = acc[31:22] + 10'd256;
    always_ff @(posedge clk) begin
        if (tab_we) tab[waddr] <= wdata;
        ref_s <= tab[acc[31:22]];
        ref_c <= tab[pc];
        if (rst) acc <= '0;
        else if (s3) acc <= acc + freq;
    end

    logic [CH*AW-1:0] yi, yq;
    logic [(CH+1)*16-1:0] gchain;
    assign gchain[CH*16 +: 16] = wdata;
    for (genvar c = 0; c < CH; c++) begin : chan
        logic [15:0] sh;
        logic signed [15:0] x, gain;
        logic signed [31:0] scaled;
        logic signed [31:0] pi, pq;
        assign gchain[c*16 +: 16] = gain;
        always_ff @(posedge clk) begin
            sh <= {sh[14:0], sdi[c]};
            if (gain_we) gain <= gchain[(c+1)*16 +: 16];
            scaled <= $signed(sh) * gain;       // Q1.15 gain
            pi <= x * ref_c;
            pq <= x * ref_s;
        end
        assign x = scaled[30:15];
        // y += (x - y) / 2^TC, ORD times in cascade; TC guard bits are kept below the output LSB
        for (genvar p = 0; p < 2; p++) begin : ph2
            wire signed [31:0] prod = p ? pq : pi;
            logic [(ORD+1)*AW-1:0] st;
            assign st[0 +: AW] = prod[31 -: AW];
            for (genvar o = 0; o < ORD; o++) begin : pole
                logic signed [AW+TC-1:0] y;
                wire signed [AW-1:0] in  = st[o*AW +: AW];
                wire signed [AW-1:0] top = y[AW+TC-1 -: AW];
                wire signed [AW:0]   dif = in - top;
                always_ff @(posedge clk) if (rst) y <= '0; else if (s2) y <= y + dif;
                assign st[(o+1)*AW +: AW] = top;
            end
            if (p) assign yq[c*AW +: AW] = st[ORD*AW +: AW];
            else   assign yi[c*AW +: AW] = st[ORD*AW +: AW];
        end
    end

    // ---- readout: snapshot, then one channel per clock starting with channel 0
    logic [CH*AW-1:0] si, sq;
    logic [$clog2(CH):0] left;
    always_ff @(posedge clk) begin
        if (rst) left <= '0;
        else if (rd) left <= CH;
        else if (left != 0) left <= left - 1'b1;
        si <= rd ? yi : si >> AW;
        sq <= rd ? yq : sq >> AW;
    end
    assign rd_valid = (left != 0);
    assign rd_i = si[AW-1:0];
    assign rd_q = sq[AW-1:0];
endmodule
