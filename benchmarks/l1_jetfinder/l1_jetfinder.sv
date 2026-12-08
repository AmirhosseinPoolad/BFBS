// Level-1 calorimeter trigger jet finder (collider experiment, CMS/ATLAS-style sliding window).
// Tower grid: NE = 32 in eta (no wrap) x NP = 72 in phi (wraps around), 10-bit transverse energy.
// For every tower the full-grid parallel datapath decides, in one cycle:
//  - seed: ET > seed threshold and the tower is the local maximum of its 5x5 neighbourhood, with
//    the standard tie-break (strictly greater than neighbours "before" it -- lower eta, or same
//    eta and lower phi -- and greater-or-equal to the neighbours "after" it), so equal-energy
//    plateaus yield exactly one seed;
//  - jet ET: sum of the 3x3 towers around the seed.
// A jet is a seed whose 3x3 ET exceeds the jet threshold. Towers are written 4 per beat
// (wr_addr = tower/4, tower = eta*NP + phi); `start` evaluates the event into result registers.
// Readout: rd_eta -> 72-bit jet mask of that eta row; rd_tower -> its 13-bit jet ET.
module l1_jetfinder #(
    parameter int NE = 32,
    parameter int NP = 72
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        wr_en,
    input  logic [9:0]  wr_addr,
    input  logic [39:0] wr_data,
    input  logic [9:0]  seed_thr,
    input  logic [12:0] jet_thr,
    input  logic        start,
    output logic        done,
    output logic        any_jet,
    input  logic [4:0]  rd_eta,
    output logic [NP-1:0] rd_mask,
    input  logic [11:0] rd_tower,
    output logic [12:0] rd_et
);
    localparam int NT = NE * NP;
    logic [NT*10-1:0] et;                        // tower ET, index (e*NP + p)
    always_ff @(posedge clk) begin
        if (wr_en) for (int g = 0; g < NT / 4; g++) if (wr_addr == g) et[g*40 +: 40] <= wr_data;
    end

    function automatic logic [9:0] tw(input int e, input int p);
        if (e < 0 || e >= NE) return 10'd0;
        return et[(e * NP + ((p % NP + NP) % NP)) * 10 +: 10];
    endfunction

    logic [NT-1:0]    jet;
    logic [NT*13-1:0] jet_et;
    for (genvar e = 0; e < NE; e++) begin : ge
        for (genvar p = 0; p < NP; p++) begin : gp
            always_ff @(posedge clk) if (start) begin : eval
                logic seed; logic [12:0] s3; logic [9:0] c;
                c = tw(e, p);
                seed = c > seed_thr;
                for (int de = -2; de <= 2; de++)
                    for (int dp = -2; dp <= 2; dp++)
                        if (de != 0 || dp != 0) begin
                            if (de < 0 || (de == 0 && dp < 0)) seed &= c > tw(e + de, p + dp);
                            else                               seed &= c >= tw(e + de, p + dp);
                        end
                s3 = '0;
                for (int de = -1; de <= 1; de++)
                    for (int dp = -1; dp <= 1; dp++) s3 += 13'(tw(e + de, p + dp));
                jet[e*NP + p] <= seed && s3 > jet_thr;
                jet_et[(e*NP + p)*13 +: 13] <= s3;
            end
        end
    end

    always_ff @(posedge clk) begin
        done    <= !rst && start;
        any_jet <= |jet;
        rd_mask <= jet[rd_eta*NP +: NP];
        rd_et   <= jet[rd_tower] ? jet_et[rd_tower*13 +: 13] : 13'd0;
    end
endmodule
