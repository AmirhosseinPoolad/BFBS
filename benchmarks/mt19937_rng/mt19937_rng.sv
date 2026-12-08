// MT19937 Mersenne Twister pseudo-random number generator (Matsumoto & Nishimura 1998),
// shift-register formulation: the 624-word state is a word-wide shift chain (SRL-style), so one
// recurrence step x[k+624] = x[k+397] ^ twist(x[k], x[k+1]) and one tempered 32-bit output are
// produced per clock with no memory ports.
// Seeding (init_genrand): x[0] = seed, x[i] = 1812433253 * (x[i-1] ^ (x[i-1] >> 30)) + i,
// one word per clock for 624 clocks (busy). Output sequence equals the reference genrand_int32().
module mt19937_rng (
    input  logic        clk,
    input  logic        rst,
    input  logic        seed_we,
    input  logic [31:0] seed,
    input  logic        en,
    output logic        busy,
    output logic        out_valid,
    output logic [31:0] out
);
    localparam int N = 624, M = 397;
    logic [N-1:0][31:0] sr;            // sr[0] = x[k] (oldest), sr[N-1] = x[k+623]
    logic [9:0]  scnt;
    logic [31:0] sprev;

    wire [31:0] y   = {sr[0][31], sr[1][30:0]};
    wire [31:0] nxt = sr[M] ^ {1'b0, y[31:1]} ^ (y[0] ? 32'h9908_B0DF : 32'h0);
    wire [31:0] sx  = sprev ^ (sprev >> 30);
    wire [31:0] snew = 32'd1812433253 * sx + {22'b0, scnt};

    function automatic logic [31:0] temper(input logic [31:0] v);
        logic [31:0] t;
        t = v ^ (v >> 11);
        t = t ^ ((t << 7)  & 32'h9D2C_5680);
        t = t ^ ((t << 15) & 32'hEFC6_0000);
        return t ^ (t >> 18);
    endfunction

    always_ff @(posedge clk) begin
        out_valid <= 1'b0;
        if (rst) begin busy <= 1'b0; scnt <= '0; end
        else if (seed_we) begin
            busy <= 1'b1; scnt <= 10'd1; sprev <= seed;
            sr <= {seed, sr[N-1:1]};
        end else if (busy) begin
            sr <= {snew, sr[N-1:1]}; sprev <= snew;
            scnt <= scnt + 1'b1;
            if (scnt == 10'(N - 1)) busy <= 1'b0;
        end else if (en) begin
            sr <= {nxt, sr[N-1:1]};
            out <= temper(nxt);
            out_valid <= 1'b1;
        end
    end
endmodule
