// FHP-I lattice-gas cellular automaton (Frisch-Hasslacher-Pomeau 2D hydrodynamics), one full
// lattice update per clock.
//
// Hexagonal lattice of ROWS x COLS sites on a torus (odd rows offset by half a site to the
// east). Each site holds 6 particle bits (directions 0=E 1=NE 2=NW 3=W 4=SW 5=SE; opposite
// direction = d+3) and an obstacle bit. One step = collision at every site, then propagation:
//   * obstacle site: bounce-back (all particles reversed)
//   * head-on pair {d, d+3} alone: rotated by +60 deg (chirality 1) or -60 deg (chirality 0)
//   * symmetric triple {0,2,4} <-> {1,3,5}
//   * anything else passes through unchanged
// Chirality bits come from a rule-30 cellular-automaton RNG ring per row (one bit per site),
// advanced every step.
//
// Host interface: the lattice is one raster-order shift chain (site 0 = row 0 col 0
// ... last = row ROWS-1 col COLS-1). Each sh_en cycle shifts {obstacle, particles[5:0]} into
// site 0 and the last site's contents out of sh_out, so loading a new lattice unloads the old
// one. run with steps = n advances the automaton n steps (busy while running).
module fhp_lattice_gas #(
    parameter int ROWS = 256,          // even (torus with offset rows)
    parameter int COLS = 256
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        sh_en,
    input  logic [6:0]  sh_in,
    output logic [6:0]  sh_out,
    input  logic        run,
    input  logic [15:0] steps,
    output logic        busy
);
    localparam int N = ROWS * COLS;

    logic [15:0] left;
    wire         step = busy;
    always_ff @(posedge clk) begin
        if (rst) begin busy <= 1'b0; left <= '0; end
        else if (!busy) begin
            if (run && steps != 0) begin busy <= 1'b1; left <= steps; end
        end else begin
            left <= left - 1'b1;
            if (left == 16'd1) busy <= 1'b0;
        end
    end

    // state: packed per site {obs, p[5:0]}
    logic [ROWS-1:0][COLS-1:0][5:0] p;
    logic [ROWS-1:0][COLS-1:0]      obs;
    logic [ROWS-1:0][COLS-1:0]      rng;
    logic [ROWS-1:0][COLS-1:0][5:0] post;

    function automatic logic [5:0] rot(input logic [5:0] x, input int k);   // rotate CCW by k*60
        rot = 6'(x << k) | 6'(x >> (6 - k));
    endfunction
    function automatic logic [5:0] collide(input logic [5:0] x, input logic chi, input logic ob);
        if (ob)                                   collide = rot(x, 3);
        else if (x == 6'b001001 || x == 6'b010010 || x == 6'b100100)
                                                  collide = chi ? rot(x, 1) : rot(x, 5);
        else if (x == 6'b010101 || x == 6'b101010) collide = ~x;
        else                                      collide = x;
    endfunction

    for (genvar r = 0; r < ROWS; r++) begin : g_r
        // hex neighbours (offset rows): odd rows are shifted east by half a site
        localparam int OD = r % 2;
        localparam int RN = (r + ROWS - 1) % ROWS;    // north row
        localparam int RS = (r + 1) % ROWS;           // south row
        for (genvar c = 0; c < COLS; c++) begin : g_c
            localparam int CE  = (c + 1) % COLS;
            localparam int CW  = (c + COLS - 1) % COLS;
            localparam int CNE = (c + OD) % COLS;           // NE / SE column
            localparam int CNW = (c + OD + COLS - 1) % COLS;// NW / SW column
            localparam int SI  = r * COLS + c;               // chain index
            localparam int PR  = (SI == 0) ? 0 : (SI - 1) / COLS;
            localparam int PC  = (SI == 0) ? 0 : (SI - 1) % COLS;

            assign post[r][c] = collide(p[r][c], rng[r][c], obs[r][c]);

            // particle moving in direction d arrives from the neighbour in direction d+3
            wire [5:0] arrive = {post[RN][CNW][5],    // SE-mover from the NW neighbour
                                 post[RN][CNE][4],    // SW-mover from the NE neighbour
                                 post[r][CE][3],      // W-mover  from the E neighbour
                                 post[RS][CNE][2],    // NW-mover from the SE neighbour
                                 post[RS][CNW][1],    // NE-mover from the SW neighbour
                                 post[r][CW][0]};     // E-mover  from the W neighbour
            wire [6:0] chain_in = (SI == 0) ? sh_in : {obs[PR][PC], p[PR][PC]};

            always_ff @(posedge clk) begin
                if (sh_en) begin
                    p[r][c]   <= chain_in[5:0];
                    obs[r][c] <= chain_in[6];
                end else if (step) begin
                    p[r][c]   <= arrive;
                end
            end
        end

        // rule-30 RNG ring for this row
        always_ff @(posedge clk) begin
            if (rst) begin
                rng[r] <= '0;
                rng[r][(r * 37 + 11) % COLS] <= 1'b1;
                rng[r][(r * 101 + 3) % COLS] <= 1'b1;
            end else if (step) begin
                for (int c = 0; c < COLS; c++)
                    rng[r][c] <= rng[r][(c + COLS - 1) % COLS] ^
                                 (rng[r][c] | rng[r][(c + 1) % COLS]);
            end
        end
    end

    assign sh_out = {obs[ROWS-1][COLS-1], p[ROWS-1][COLS-1]};
endmodule
