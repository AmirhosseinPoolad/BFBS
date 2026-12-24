// X25519 Diffie-Hellman function (RFC 7748): constant-time Montgomery ladder over GF(2^255 - 19)
// followed by inversion (z^(p-2)) and full reduction. A small microprogram drives a 256-bit
// datapath: a 16-entry register file, a modular add/subtract unit and a digit-serial multiplier
// made of 64 16x16 multipliers (256 x 64 bits per clock, 4 clocks per product) with folding by
// 2^256 = 38. Values are kept in 256 bits, reduced modulo 2^256 - 38, until the final step.
module x25519 (
    input  logic        clk,
    input  logic        rst,
    input  logic        we,             // load a 32-bit word: addr[3] = 0 scalar, 1 u-coordinate
    input  logic [3:0]  addr,           // addr[2:0] = word index, little endian
    input  logic [31:0] wdata,
    input  logic        start,
    output logic        busy,
    output logic        done,
    input  logic [2:0]  raddr,
    output logic [31:0] rdata
);
    // register names
    localparam [3:0] X1 = 0, X2 = 1, Z2 = 2, X3 = 3, Z3 = 4, A = 5, B = 6, C = 7, D = 8, AA = 9,
                     BB = 10, E = 11, T = 12, ONE = 13, ZERO = 14, K24 = 15;
    localparam [2:0] ADD = 0, SUB = 1, MUL = 2, END = 3, SWP = 4;

    // ---- microprogram: {op, dst, src1, src2}
    logic [4:0]  pc;
    logic [14:0] ins;
    always_comb begin
        case (pc)
            // ladder step (RFC 7748 section 5); SWP conditionally swaps (x2,x3) and (z2,z3)
            5'd0:  ins = {SWP, 4'd0, 4'd0, 4'd0};
            5'd1:  ins = {ADD, A,  X2, Z2};
            5'd2:  ins = {SUB, B,  X2, Z2};
            5'd3:  ins = {ADD, C,  X3, Z3};
            5'd4:  ins = {SUB, D,  X3, Z3};
            5'd5:  ins = {MUL, D,  D,  A};      // DA
            5'd6:  ins = {MUL, C,  C,  B};      // CB
            5'd7:  ins = {MUL, AA, A,  A};
            5'd8:  ins = {MUL, BB, B,  B};
            5'd9:  ins = {ADD, X3, D,  C};
            5'd10: ins = {SUB, Z3, D,  C};
            5'd11: ins = {MUL, X3, X3, X3};
            5'd12: ins = {MUL, Z3, Z3, Z3};
            5'd13: ins = {MUL, Z3, Z3, X1};
            5'd14: ins = {MUL, X2, AA, BB};
            5'd15: ins = {SUB, E,  AA, BB};
            5'd16: ins = {MUL, T,  E,  K24};
            5'd17: ins = {ADD, T,  T,  AA};
            5'd18: ins = {MUL, Z2, E,  T};
            5'd19: ins = {END, 4'd0, 4'd0, 4'd0};
            // inversion: T = Z2^(p-2), left to right over the exponent bits
            5'd20: ins = {ADD, T,  Z2, ZERO};
            5'd21: ins = {END, 4'd0, 4'd0, 4'd0};
            5'd22: ins = {MUL, T,  T,  T};
            5'd23: ins = {MUL, T,  T,  Z2};     // skipped when the exponent bit is 0
            5'd24: ins = {END, 4'd0, 4'd0, 4'd0};
            // affine result
            5'd25: ins = {MUL, T,  X2, T};
            5'd26: ins = {END, 4'd0, 4'd0, 4'd0};
            default: ins = {END, 4'd0, 4'd0, 4'd0};
        endcase
    end
    wire [2:0] op = ins[14:12];
    wire [3:0] rd = ins[11:8], ra = ins[7:4], rb = ins[3:0];

    // ---- register file: two copies for two read ports
    logic [255:0] rf0 [0:15];
    logic [255:0] rf1 [0:15];
    logic         rf_we;
    logic [3:0]   rf_wa, rf_ra, rf_rb;
    logic [255:0] rf_wd, qa, qb;
    always_ff @(posedge clk) begin
        if (rf_we) begin rf0[rf_wa] <= rf_wd; rf1[rf_wa] <= rf_wd; end
        qa <= rf0[rf_ra]; qb <= rf1[rf_rb];
    end

    logic [255:0] k, u;
    logic         swap;                 // pending swap state of the ladder
    function automatic logic [3:0] ren(input logic [3:0] r, input logic s);
        // conditional swap by renaming (x2,z2) <-> (x3,z3)
        case (r)
            4'd1: ren = s ? 4'd3 : 4'd1;
            4'd2: ren = s ? 4'd4 : 4'd2;
            4'd3: ren = s ? 4'd1 : 4'd3;
            4'd4: ren = s ? 4'd2 : 4'd4;
            default: ren = r;
        endcase
    endfunction
    assign rf_ra = ren(ra, swap);
    assign rf_rb = ren(rb, swap);

    // ---- modular add / subtract mod 2^256 - 38
    wire [256:0] as0 = (op == SUB) ? {1'b0, qa} - {1'b0, qb} : {1'b0, qa} + {1'b0, qb};
    logic [256:0] as1;
    logic         as_sub;
    wire [256:0] as2 = as_sub ? {1'b0, as1[255:0]} - (as1[256] ? 257'd38 : 257'd0)
                              : {1'b0, as1[255:0]} + (as1[256] ? 257'd38 : 257'd0);
    logic [256:0] as3;
    wire [255:0] as4 = as_sub ? as3[255:0] - (as3[256] ? 256'd38 : 256'd0)
                              : as3[255:0] + (as3[256] ? 256'd38 : 256'd0);

    // ---- multiplier: qa * qb[64 bits per clock], most significant digit first
    logic [255:0] mb;
    logic [255:0] ma;
    logic [63:0]  dig;
    logic [64*32-1:0] pp;               // 16 x 4 partial products
    for (genvar i = 0; i < 16; i++) begin : mi
        for (genvar j = 0; j < 4; j++) begin : mj
            always_ff @(posedge clk) pp[(4*i+j)*32 +: 32] <= ma[16*i +: 16] * dig[16*j +: 16];
        end
    end
    // sum the products of digit j over even and odd i, then the four 272-bit rows
    logic [4*272-1:0] rowr;
    for (genvar j = 0; j < 4; j++) begin : rj
        wire [271:0] ev, od;
        for (genvar i = 0; i < 8; i++) begin : ri
            assign ev[32*i +: 32]    = pp[(4*(2*i)+j)*32 +: 32];
            assign od[32*i+16 +: 32] = pp[(4*(2*i+1)+j)*32 +: 32];
        end
        assign ev[271:256] = 16'd0;
        assign od[15:0] = 16'd0;
        always_ff @(posedge clk) rowr[272*j +: 272] <= ev + od;
    end
    logic [288:0] s01, s23;
    logic [320:0] sum;
    always_ff @(posedge clk) begin
        s01 <= {17'd0, rowr[0 +: 272]} + {1'b0, rowr[272 +: 272], 16'd0};
        s23 <= {17'd0, rowr[544 +: 272]} + {1'b0, rowr[816 +: 272], 16'd0};
        sum <= {32'd0, s01} + {s23, 32'd0};
    end
    // accumulate: acc = (acc * 2^64 + sum) with bits above 256 folded back by 38
    logic [262:0] acc;                  // < 2^256 + small excess
    wire [326:0] sh = {acc, 64'd0};
    logic        m_first;
    wire [70:0]  hi = m_first ? 71'd0 : sh[326:256];
    wire [255:0] lo = m_first ? 256'd0 : sh[255:0];
    wire [76:0]  hi38 = {1'b0, hi, 5'd0} + {4'd0, hi, 2'd0} + {5'd0, hi, 1'd0};
    wire [70:0]  shi = {6'd0, sum[320:256]};
    wire [76:0]  shi38 = {1'b0, shi, 5'd0} + {4'd0, shi, 2'd0} + {5'd0, shi, 1'd0};
    wire [77:0]  f38 = {1'b0, hi38} + {1'b0, shi38};
    wire [256:0] ls = {1'b0, lo} + {1'b0, sum[255:0]};
    wire [262:0] acc_n = {6'd0, ls} + {185'd0, f38};
    // final folds
    wire [256:0] fa = {1'b0, acc[255:0]} + {244'd0, {1'b0, acc[262:256], 5'd0} + {4'd0, acc[262:256], 2'd0} + {5'd0, acc[262:256], 1'd0}};
    logic [256:0] fb;
    wire [255:0] fc = fb[255:0] + (fb[256] ? 256'd38 : 256'd0);

    // ---- final reduction to [0, p): value < 2^256 < 3p
    localparam logic [255:0] P = {1'b0, {250{1'b1}}, 5'b01101};
    logic [255:0] res;
    wire [256:0] red = {1'b0, res} - {1'b0, P};

    // ---- control
    typedef enum logic [3:0] {IDLE, INIT, FETCH, READ, EXEC, AS1, AS2, MWAIT, MF1, MF2, WB, RED} state_t;
    state_t st;
    logic [3:0]  icnt;
    logic [3:0]  mcnt;
    logic [7:0]  bitn;
    logic [1:0]  phase;                 // 0 ladder, 1 copy, 2 inversion, 3 final multiply
    logic [255:0] wval;
    logic [1:0]  rcnt;
    wire kbit = k[255];                 // scalar shifted left, bit 254 first
    // p - 2 = 2^255 - 21: every bit from 254 down is one except bits 2 and 4
    wire ebit = ~(bitn == 8'd2 || bitn == 8'd4);
    assign busy = (st != IDLE);
    always_comb begin
        rf_we = 1'b0; rf_wa = ren(rd, swap); rf_wd = wval;
        if (st == INIT) begin
            rf_we = 1'b1; rf_wa = icnt;
            case (icnt)
                4'd0, 4'd3:  rf_wd = {1'b0, u[254:0]};
                4'd1, 4'd4, 4'd13: rf_wd = 256'd1;
                4'd15:       rf_wd = 256'd121665;
                default:     rf_wd = 256'd0;
            endcase
        end else if (st == WB) rf_we = 1'b1;
    end
    assign rdata = res[32*raddr +: 32];

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (we && !busy) begin
            if (addr[3]) u[32*addr[2:0] +: 32] <= wdata; else k[32*addr[2:0] +: 32] <= wdata;
        end
        case (st)
            IDLE: if (start) begin
                st <= INIT; icnt <= '0; swap <= 1'b0; bitn <= 8'd254; phase <= 2'd0; pc <= 5'd0;
                k <= {1'b1, k[253:3], 3'b000, 1'b0};             // clamp and left-justify
            end
            INIT: begin icnt <= icnt + 1'b1; if (&icnt) st <= FETCH; end
            FETCH: begin
                if (op == SWP) begin
                    // renaming state = parity of processed bits: registers follow the current bit
                    swap <= kbit; k <= {k[254:0], 1'b0}; pc <= pc + 1'b1;
                end else if (op == END) begin
                    case (phase)
                        2'd0:                                    // ladder bit done
                            if (bitn == 0) begin phase <= 2'd1; pc <= 5'd20; end
                            else begin bitn <= bitn - 1'b1; pc <= 5'd0; end
                        2'd1: begin phase <= 2'd2; bitn <= 8'd253; pc <= 5'd22; end
                        2'd2:                                    // exponent bit done
                            if (bitn == 0) begin phase <= 2'd3; pc <= 5'd25; end
                            else begin bitn <= bitn - 1'b1; pc <= 5'd22; end
                        default: begin st <= RED; rcnt <= 2'd0; end
                    endcase
                end else if (pc == 5'd23 && !ebit) pc <= pc + 1'b1;
                else st <= READ;
            end
            READ: st <= EXEC;
            EXEC: begin
                if (op == MUL) begin
                    ma <= qa; mb <= {qb[191:0], 64'd0}; dig <= qb[255:192]; mcnt <= '0; st <= MWAIT;
                end else begin as1 <= as0; as_sub <= (op == SUB); st <= AS1; end
            end
            AS1: begin as3 <= as2; st <= AS2; end
            AS2: begin wval <= as4; st <= WB; end
            MWAIT: begin
                mcnt <= mcnt + 1'b1;
                dig <= mb[255:192]; mb <= {mb[191:0], 64'd0};
                if (mcnt >= 4'd4) acc <= acc_n;                  // digits 3, 2, 1, 0
                m_first <= (mcnt == 4'd3);
                if (mcnt == 4'd7) st <= MF1;
            end
            MF1: begin fb <= fa; st <= MF2; end
            MF2: begin wval <= fc; st <= WB; end
            WB: begin pc <= pc + 1'b1; st <= FETCH; if (phase == 2'd3) res <= wval; end
            RED: begin                                          // v < 2^256 < 3p: subtract p twice
                if (!red[256]) res <= red[255:0];
                rcnt <= rcnt + 1'b1;
                if (rcnt == 2'd2) begin st <= IDLE; done <= 1'b1; end
            end
            default: st <= IDLE;
        endcase
        if (rst) begin st <= IDLE; done <= 1'b0; end
    end
endmodule
