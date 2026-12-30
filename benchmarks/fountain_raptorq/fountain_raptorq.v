// Sparse GF(2^8) (0x11D) LT Fountain Code
// Systematic/Repair Encoder + Hybrid Peeling & Dense Inactivation Decoder
//
// Note: Implements a sparse GF(2^8) Luby Transform (LT) fountain code with a
// fixed LUT degree distribution and xorshift32 PRNG (no RFC 6330 LDPC/HDPC
// precode, RFC 6330 tuple generator, or robust soliton distribution).
//
// Three heterogeneous subsystems:
//   1. Systematic & Repair GF(2^8) LT Encoder (64 x 256b source BRAM,
//      LUT degree/xorshift32 neighbor generator, 32-byte GF(2^8) MAC)
//   2. Phase 1 Sparse Belief-Propagation Peeling Engine (96 x 512b coef BRAM,
//      96 x 256b symbol BRAM, degree tracker, hardware Ripple Queue,
//      32-byte parallel GF(2^8) scaling & elimination)
//   3. Phase 2 Dense 48x32 Parallel GF(2^8) Inactivation Gauss-Jordan Solver
//      (column/row compaction + cleanly pipelined 48-row x 64-byte parallel
//      GF(2^8) elimination + source-symbol writeback & consistency check)

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Combinational GF(2^8) multiplier modulo x^8 + x^4 + x^3 + x^2 + 1 (0x11D)
// Pure LUT AND-XOR logic (zero DSP multipliers).
// -----------------------------------------------------------------------------
module gf256_mul (
    input  wire [7:0] a,
    input  wire [7:0] b,
    output wire [7:0] y
);
    wire [14:0] p;

    assign p[0]  = (a[0] & b[0]);
    assign p[1]  = (a[0] & b[1]) ^ (a[1] & b[0]);
    assign p[2]  = (a[0] & b[2]) ^ (a[1] & b[1]) ^ (a[2] & b[0]);
    assign p[3]  = (a[0] & b[3]) ^ (a[1] & b[2]) ^ (a[2] & b[1]) ^ (a[3] & b[0]);
    assign p[4]  = (a[0] & b[4]) ^ (a[1] & b[3]) ^ (a[2] & b[2]) ^ (a[3] & b[1]) ^ (a[4] & b[0]);
    assign p[5]  = (a[0] & b[5]) ^ (a[1] & b[4]) ^ (a[2] & b[3]) ^ (a[3] & b[2]) ^ (a[4] & b[1]) ^ (a[5] & b[0]);
    assign p[6]  = (a[0] & b[6]) ^ (a[1] & b[5]) ^ (a[2] & b[4]) ^ (a[3] & b[3]) ^ (a[4] & b[2]) ^ (a[5] & b[1]) ^ (a[6] & b[0]);
    assign p[7]  = (a[0] & b[7]) ^ (a[1] & b[6]) ^ (a[2] & b[5]) ^ (a[3] & b[4]) ^ (a[4] & b[3]) ^ (a[5] & b[2]) ^ (a[6] & b[1]) ^ (a[7] & b[0]);
    assign p[8]  = (a[1] & b[7]) ^ (a[2] & b[6]) ^ (a[3] & b[5]) ^ (a[4] & b[4]) ^ (a[5] & b[3]) ^ (a[6] & b[2]) ^ (a[7] & b[1]);
    assign p[9]  = (a[2] & b[7]) ^ (a[3] & b[6]) ^ (a[4] & b[5]) ^ (a[5] & b[4]) ^ (a[6] & b[3]) ^ (a[7] & b[2]);
    assign p[10] = (a[3] & b[7]) ^ (a[4] & b[6]) ^ (a[5] & b[5]) ^ (a[6] & b[4]) ^ (a[7] & b[3]);
    assign p[11] = (a[4] & b[7]) ^ (a[5] & b[6]) ^ (a[6] & b[5]) ^ (a[7] & b[4]);
    assign p[12] = (a[5] & b[7]) ^ (a[6] & b[6]) ^ (a[7] & b[5]);
    assign p[13] = (a[6] & b[7]) ^ (a[7] & b[6]);
    assign p[14] = (a[7] & b[7]);

    assign y[0] = p[0] ^ p[8] ^ p[12] ^ p[13] ^ p[14];
    assign y[1] = p[1] ^ p[9] ^ p[13] ^ p[14];
    assign y[2] = p[2] ^ p[8] ^ p[10] ^ p[12] ^ p[13];
    assign y[3] = p[3] ^ p[8] ^ p[9] ^ p[11] ^ p[12];
    assign y[4] = p[4] ^ p[8] ^ p[9] ^ p[10] ^ p[14];
    assign y[5] = p[5] ^ p[9] ^ p[10] ^ p[11];
    assign y[6] = p[6] ^ p[10] ^ p[11] ^ p[12];
    assign y[7] = p[7] ^ p[11] ^ p[12] ^ p[13];
endmodule

// -----------------------------------------------------------------------------
// Parallel GF(2^8) scalar-by-vector multiplier
// -----------------------------------------------------------------------------
module gf256_vec_mul #(
    parameter BYTES = 32
) (
    input  wire [7:0]           scalar,
    input  wire [BYTES*8-1:0]   vec_in,
    output wire [BYTES*8-1:0]   vec_out
);
    genvar i;
    generate
        for (i = 0; i < BYTES; i = i + 1) begin : gen_mul
            gf256_mul u_mul (
                .a(scalar),
                .b(vec_in[i*8 +: 8]),
                .y(vec_out[i*8 +: 8])
            );
        end
    endgenerate
endmodule

// -----------------------------------------------------------------------------
// Combinational 256 x 8 GF(2^8) multiplicative inverse ROM (poly 0x11D)
// -----------------------------------------------------------------------------
module gf256_inv_rom (
    input  wire [7:0] a,
    output reg  [7:0] inv
);
    always @(*) begin
        case (a)
            8'h00: inv = 8'h00; 8'h01: inv = 8'h01; 8'h02: inv = 8'h8E; 8'h03: inv = 8'hF4;
            8'h04: inv = 8'h47; 8'h05: inv = 8'hA7; 8'h06: inv = 8'h7A; 8'h07: inv = 8'hBA;
            8'h08: inv = 8'hAD; 8'h09: inv = 8'h9D; 8'h0A: inv = 8'hDD; 8'h0B: inv = 8'h98;
            8'h0C: inv = 8'h3D; 8'h0D: inv = 8'hAA; 8'h0E: inv = 8'h5D; 8'h0F: inv = 8'h96;
            8'h10: inv = 8'hD8; 8'h11: inv = 8'h72; 8'h12: inv = 8'hC0; 8'h13: inv = 8'h58;
            8'h14: inv = 8'hE0; 8'h15: inv = 8'h3E; 8'h16: inv = 8'h4C; 8'h17: inv = 8'h66;
            8'h18: inv = 8'h90; 8'h19: inv = 8'hDE; 8'h1A: inv = 8'h55; 8'h1B: inv = 8'h80;
            8'h1C: inv = 8'hA0; 8'h1D: inv = 8'h83; 8'h1E: inv = 8'h4B; 8'h1F: inv = 8'h2A;
            8'h20: inv = 8'h6C; 8'h21: inv = 8'hED; 8'h22: inv = 8'h39; 8'h23: inv = 8'h51;
            8'h24: inv = 8'h60; 8'h25: inv = 8'h56; 8'h26: inv = 8'h2C; 8'h27: inv = 8'h8A;
            8'h28: inv = 8'h70; 8'h29: inv = 8'hD0; 8'h2A: inv = 8'h1F; 8'h2B: inv = 8'h4A;
            8'h2C: inv = 8'h26; 8'h2D: inv = 8'h8B; 8'h2E: inv = 8'h33; 8'h2F: inv = 8'h6E;
            8'h30: inv = 8'h48; 8'h31: inv = 8'h89; 8'h32: inv = 8'h6F; 8'h33: inv = 8'h2E;
            8'h34: inv = 8'hA4; 8'h35: inv = 8'hC3; 8'h36: inv = 8'h40; 8'h37: inv = 8'h5E;
            8'h38: inv = 8'h50; 8'h39: inv = 8'h22; 8'h3A: inv = 8'hCF; 8'h3B: inv = 8'hA9;
            8'h3C: inv = 8'hAB; 8'h3D: inv = 8'h0C; 8'h3E: inv = 8'h15; 8'h3F: inv = 8'hE1;
            8'h40: inv = 8'h36; 8'h41: inv = 8'h5F; 8'h42: inv = 8'hF8; 8'h43: inv = 8'hD5;
            8'h44: inv = 8'h92; 8'h45: inv = 8'h4E; 8'h46: inv = 8'hA6; 8'h47: inv = 8'h04;
            8'h48: inv = 8'h30; 8'h49: inv = 8'h88; 8'h4A: inv = 8'h2B; 8'h4B: inv = 8'h1E;
            8'h4C: inv = 8'h16; 8'h4D: inv = 8'h67; 8'h4E: inv = 8'h45; 8'h4F: inv = 8'h93;
            8'h50: inv = 8'h38; 8'h51: inv = 8'h23; 8'h52: inv = 8'h68; 8'h53: inv = 8'h8C;
            8'h54: inv = 8'h81; 8'h55: inv = 8'h1A; 8'h56: inv = 8'h25; 8'h57: inv = 8'h61;
            8'h58: inv = 8'h13; 8'h59: inv = 8'hC1; 8'h5A: inv = 8'hCB; 8'h5B: inv = 8'h63;
            8'h5C: inv = 8'h97; 8'h5D: inv = 8'h0E; 8'h5E: inv = 8'h37; 8'h5F: inv = 8'h41;
            8'h60: inv = 8'h24; 8'h61: inv = 8'h57; 8'h62: inv = 8'hCA; 8'h63: inv = 8'h5B;
            8'h64: inv = 8'hB9; 8'h65: inv = 8'hC4; 8'h66: inv = 8'h17; 8'h67: inv = 8'h4D;
            8'h68: inv = 8'h52; 8'h69: inv = 8'h8D; 8'h6A: inv = 8'hEF; 8'h6B: inv = 8'hB3;
            8'h6C: inv = 8'h20; 8'h6D: inv = 8'hEC; 8'h6E: inv = 8'h2F; 8'h6F: inv = 8'h32;
            8'h70: inv = 8'h28; 8'h71: inv = 8'hD1; 8'h72: inv = 8'h11; 8'h73: inv = 8'hD9;
            8'h74: inv = 8'hE9; 8'h75: inv = 8'hFB; 8'h76: inv = 8'hDA; 8'h77: inv = 8'h79;
            8'h78: inv = 8'hDB; 8'h79: inv = 8'h77; 8'h7A: inv = 8'h06; 8'h7B: inv = 8'hBB;
            8'h7C: inv = 8'h84; 8'h7D: inv = 8'hCD; 8'h7E: inv = 8'hFE; 8'h7F: inv = 8'hFC;
            8'h80: inv = 8'h1B; 8'h81: inv = 8'h54; 8'h82: inv = 8'hA1; 8'h83: inv = 8'h1D;
            8'h84: inv = 8'h7C; 8'h85: inv = 8'hCC; 8'h86: inv = 8'hE4; 8'h87: inv = 8'hB0;
            8'h88: inv = 8'h49; 8'h89: inv = 8'h31; 8'h8A: inv = 8'h27; 8'h8B: inv = 8'h2D;
            8'h8C: inv = 8'h53; 8'h8D: inv = 8'h69; 8'h8E: inv = 8'h02; 8'h8F: inv = 8'hF5;
            8'h90: inv = 8'h18; 8'h91: inv = 8'hDF; 8'h92: inv = 8'h44; 8'h93: inv = 8'h4F;
            8'h94: inv = 8'h9B; 8'h95: inv = 8'hBC; 8'h96: inv = 8'h0F; 8'h97: inv = 8'h5C;
            8'h98: inv = 8'h0B; 8'h99: inv = 8'hDC; 8'h9A: inv = 8'hBD; 8'h9B: inv = 8'h94;
            8'h9C: inv = 8'hAC; 8'h9D: inv = 8'h09; 8'h9E: inv = 8'hC7; 8'h9F: inv = 8'hA2;
            8'hA0: inv = 8'h1C; 8'hA1: inv = 8'h82; 8'hA2: inv = 8'h9F; 8'hA3: inv = 8'hC6;
            8'hA4: inv = 8'h34; 8'hA5: inv = 8'hC2; 8'hA6: inv = 8'h46; 8'hA7: inv = 8'h05;
            8'hA8: inv = 8'hCE; 8'hA9: inv = 8'h3B; 8'hAA: inv = 8'h0D; 8'hAB: inv = 8'h3C;
            8'hAC: inv = 8'h9C; 8'hAD: inv = 8'h08; 8'hAE: inv = 8'hBE; 8'hAF: inv = 8'hB7;
            8'hB0: inv = 8'h87; 8'hB1: inv = 8'hE5; 8'hB2: inv = 8'hEE; 8'hB3: inv = 8'h6B;
            8'hB4: inv = 8'hEB; 8'hB5: inv = 8'hF2; 8'hB6: inv = 8'hBF; 8'hB7: inv = 8'hAF;
            8'hB8: inv = 8'hC5; 8'hB9: inv = 8'h64; 8'hBA: inv = 8'h07; 8'hBB: inv = 8'h7B;
            8'hBC: inv = 8'h95; 8'hBD: inv = 8'h9A; 8'hBE: inv = 8'hAE; 8'hBF: inv = 8'hB6;
            8'hC0: inv = 8'h12; 8'hC1: inv = 8'h59; 8'hC2: inv = 8'hA5; 8'hC3: inv = 8'h35;
            8'hC4: inv = 8'h65; 8'hC5: inv = 8'hB8; 8'hC6: inv = 8'hA3; 8'hC7: inv = 8'h9E;
            8'hC8: inv = 8'hD2; 8'hC9: inv = 8'hF7; 8'hCA: inv = 8'h62; 8'hCB: inv = 8'h5A;
            8'hCC: inv = 8'h85; 8'hCD: inv = 8'h7D; 8'hCE: inv = 8'hA8; 8'hCF: inv = 8'h3A;
            8'hD0: inv = 8'h29; 8'hD1: inv = 8'h71; 8'hD2: inv = 8'hC8; 8'hD3: inv = 8'hF6;
            8'hD4: inv = 8'hF9; 8'hD5: inv = 8'h43; 8'hD6: inv = 8'hD7; 8'hD7: inv = 8'hD6;
            8'hD8: inv = 8'h10; 8'hD9: inv = 8'h73; 8'hDA: inv = 8'h76; 8'hDB: inv = 8'h78;
            8'hDC: inv = 8'h99; 8'hDD: inv = 8'h0A; 8'hDE: inv = 8'h19; 8'hDF: inv = 8'h91;
            8'hE0: inv = 8'h14; 8'hE1: inv = 8'h3F; 8'hE2: inv = 8'hE6; 8'hE3: inv = 8'hF0;
            8'hE4: inv = 8'h86; 8'hE5: inv = 8'hB1; 8'hE6: inv = 8'hE2; 8'hE7: inv = 8'hF1;
            8'hE8: inv = 8'hFA; 8'hE9: inv = 8'h74; 8'hEA: inv = 8'hF3; 8'hEB: inv = 8'hB4;
            8'hEC: inv = 8'h6D; 8'hED: inv = 8'h21; 8'hEE: inv = 8'hB2; 8'hEF: inv = 8'h6A;
            8'hF0: inv = 8'hE3; 8'hF1: inv = 8'hE7; 8'hF2: inv = 8'hB5; 8'hF3: inv = 8'hEA;
            8'hF4: inv = 8'h03; 8'hF5: inv = 8'h8F; 8'hF6: inv = 8'hD3; 8'hF7: inv = 8'hC9;
            8'hF8: inv = 8'h42; 8'hF9: inv = 8'hD4; 8'hFA: inv = 8'hE8; 8'hFB: inv = 8'h75;
            8'hFC: inv = 8'h7F; 8'hFD: inv = 8'hFF; 8'hFE: inv = 8'h7E; 8'hFF: inv = 8'hFD;
        endcase
    end
endmodule

// -----------------------------------------------------------------------------
// Single pipelined row engine of the 48-row dense GF(2^8) Gauss-Jordan core
// Holds 32 matrix bytes + 32 symbol bytes (512b), dedicated 32:1 pivot-column
// byte extractor, 64 parallel GF(2^8) multipliers, and product pipeline reg.
// -----------------------------------------------------------------------------
module dense_inact_row #(
    parameter MAX_INACT = 32,
    parameter SYM_BYTES = 32
) (
    input  wire                                clk,
    input  wire                                rst_n,
    input  wire                                row_active,
    input  wire                                is_piv_row,
    input  wire [4:0]                          piv_col,
    input  wire                                latch_col,
    input  wire                                latch_fac,
    input  wire                                we_load,
    input  wire                                we_swap_b,
    input  wire                                we_norm,
    input  wire                                en_mul,
    input  wire                                we_elim,
    input  wire [(MAX_INACT+SYM_BYTES)*8-1:0]  load_row,
    input  wire [(MAX_INACT+SYM_BYTES)*8-1:0]  swap_b_row,
    input  wire [(MAX_INACT+SYM_BYTES)*8-1:0]  norm_row,
    output reg  [(MAX_INACT+SYM_BYTES)*8-1:0]  row_out,
    output reg  [7:0]                          fac_out
);
    localparam ROW_BYTES = MAX_INACT + SYM_BYTES;
    localparam ROW_BITS  = ROW_BYTES * 8;

    wire [7:0]          col_byte;
    wire [ROW_BITS-1:0] prod_comb;
    reg  [ROW_BITS-1:0] prod_reg;
    reg                 fac_nz_reg;

    assign col_byte = row_out[piv_col*8 +: 8];

    gf256_vec_mul #(.BYTES(ROW_BYTES)) u_row_mul (
        .scalar (fac_out),
        .vec_in (norm_row),
        .vec_out(prod_comb)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            row_out    <= {ROW_BITS{1'b0}};
            prod_reg   <= {ROW_BITS{1'b0}};
            fac_out    <= 8'd0;
            fac_nz_reg <= 1'b0;
        end else begin
            if (latch_col) begin
                fac_out <= row_active ? col_byte : 8'd0;
            end else if (latch_fac) begin
                fac_out    <= (row_active && !is_piv_row) ? col_byte : 8'd0;
                fac_nz_reg <= row_active && !is_piv_row && (col_byte != 8'd0);
            end

            if (en_mul) begin
                prod_reg <= prod_comb;
            end

            if (we_load) begin
                row_out <= load_row;
            end else if (we_swap_b) begin
                row_out <= swap_b_row;
            end else if (we_norm) begin
                row_out <= norm_row;
            end else if (we_elim && fac_nz_reg) begin
                row_out <= row_out ^ prod_reg;
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Top-level module: fountain_raptorq
// -----------------------------------------------------------------------------
module fountain_raptorq #(
    parameter K          = 64,
    parameter M_MAX      = 96,
    parameter SYM_BYTES  = 32,
    parameter MAX_INACT  = 32,
    parameter DENSE_ROWS = 48
) (
    input  wire        clk,
    input  wire        rst_n,

    // Operation control
    input  wire        op_mode,      // 0 = ENCODE, 1 = DECODE
    input  wire        start,        // 1-cycle start pulse (when !busy)

    // Narrow 64-bit host interface
    // host_target:
    //   2'd0: src_mem    (4 beats x 64b = 256b symbol, idx 0..K-1)
    //   2'd1: eq_sym_mem (write, 4 beats) / enc_sym_r  (read, 4 beats)
    //   2'd2: eq_coef_mem(write, 8 beats) / enc_coef_r (read, 8 beats)
    //   2'd3: config reg ({32'd0, cfg_esi[15:0], 1'b0, cfg_m[6:0], 1'b0, cfg_k[6:0]})
    input  wire        host_we,
    input  wire        host_re,
    input  wire [1:0]  host_target,
    input  wire [6:0]  host_idx,
    input  wire [2:0]  host_beat,
    input  wire [63:0] host_wdata,
    output reg         host_rvalid,
    output reg  [63:0] host_rdata,

    // Status outputs
    output wire        busy,
    output reg         done,
    output reg         decode_ok,
    output reg  [6:0]  peeled_cnt,
    output reg  [6:0]  inact_cnt
);
    localparam SYM_BITS   = SYM_BYTES * 8;              // 256
    localparam COEF_BITS  = K * 8;                      // 512
    localparam ROW_BYTES  = MAX_INACT + SYM_BYTES;      // 64
    localparam ROW_BITS   = ROW_BYTES * 8;              // 512

    // FSM States
    localparam [4:0]
        S_IDLE           = 5'd0,
        S_ENC_SYS_RD     = 5'd1,
        S_ENC_SEED       = 5'd2,
        S_ENC_DEG        = 5'd3,
        S_ENC_PICK       = 5'd4,
        S_ENC_MAC_MUL    = 5'd5,
        S_ENC_MAC_ACC    = 5'd6,
        S_DEC_INIT_ADDR  = 5'd7,
        S_DEC_INIT_PROC  = 5'd8,
        S_PEEL_POP       = 5'd9,
        S_PEEL_FIND      = 5'd10,
        S_PEEL_SCALE     = 5'd11,
        S_PEEL_WRITE_SRC = 5'd12,
        S_PEEL_ELIM_RD   = 5'd13,
        S_PEEL_ELIM_MUL  = 5'd14,
        S_PEEL_ELIM_WR   = 5'd15,
        S_COMPACT_COLS   = 5'd16,
        S_COMPACT_SCAN   = 5'd17,
        S_COMPACT_LATCH  = 5'd18,
        S_COMPACT_WR     = 5'd19,
        S_GJ_COL_FETCH   = 5'd20,
        S_GJ_PIV_FIND    = 5'd21,
        S_GJ_ROW_FETCH   = 5'd22,
        S_GJ_SWAP_NORM   = 5'd23,
        S_GJ_WRITE_NORM  = 5'd24,
        S_GJ_ELIM_MUL    = 5'd25,
        S_GJ_ELIM_XOR    = 5'd26,
        S_GJ_WB_RD       = 5'd27,
        S_GJ_WB_WR       = 5'd28;

    reg [4:0] state;
    assign busy = (state != S_IDLE);

    // Configuration registers
    reg [6:0]  cfg_k;
    reg [6:0]  cfg_m;
    reg [15:0] cfg_esi;

    // Host write staging buffers (accumulate 64b beats before full-word BRAM write)
    reg [191:0] host_sym_buf;
    reg [447:0] host_coef_buf;

    // Host read pipeline registers (1-cycle latency across all targets)
    reg        host_rd_pend;
    reg [1:0]  host_rd_tgt_r;
    reg [2:0]  host_rd_beat_r;

    // -------------------------------------------------------------------------
    // Synchronous BRAMs (1W1R, cleanly inferred as $mem_v2)
    // -------------------------------------------------------------------------
    reg [SYM_BITS-1:0]  src_mem     [0:K-1];
    reg [SYM_BITS-1:0]  eq_sym_mem  [0:M_MAX-1];
    reg [COEF_BITS-1:0] eq_coef_mem [0:M_MAX-1];

    reg [SYM_BITS-1:0]  src_rd;
    reg [SYM_BITS-1:0]  eq_sym_rd;
    reg [COEF_BITS-1:0] eq_coef_rd;

    reg                 src_we;
    reg [5:0]           src_waddr;
    reg [SYM_BITS-1:0]  src_wdata;
    reg [5:0]           src_raddr;

    reg                 eq_sym_we;
    reg [6:0]           eq_sym_waddr;
    reg [SYM_BITS-1:0]  eq_sym_wdata;

    reg                 eq_coef_we;
    reg [6:0]           eq_coef_waddr;
    reg [COEF_BITS-1:0] eq_coef_wdata;
    reg [6:0]           eq_raddr;

    always @(posedge clk) begin
        if (src_we)
            src_mem[src_waddr] <= src_wdata;
        src_rd <= src_mem[src_raddr];
    end

    always @(posedge clk) begin
        if (eq_sym_we)
            eq_sym_mem[eq_sym_waddr] <= eq_sym_wdata;
        eq_sym_rd <= eq_sym_mem[eq_raddr];
    end

    always @(posedge clk) begin
        if (eq_coef_we)
            eq_coef_mem[eq_coef_waddr] <= eq_coef_wdata;
        eq_coef_rd <= eq_coef_mem[eq_raddr];
    end

    // -------------------------------------------------------------------------
    // Subsystem 1: Systematic & Repair GF(2^8) LT Encoder
    // -------------------------------------------------------------------------
    reg [SYM_BITS-1:0]  enc_sym_r;
    reg [COEF_BITS-1:0] enc_coef_r;
    reg [SYM_BITS-1:0]  enc_prod_r;
    reg [31:0]          prng_r;
    reg [1:0]           seed_cnt;
    reg [6:0]           deg_rem;
    reg [5:0]           b_idx;
    reg [5:0]           a_step;
    reg [7:0]           enc_g_r;

    wire [SYM_BITS-1:0] enc_mul_out;

    gf256_vec_mul #(.BYTES(SYM_BYTES)) u_enc_mul (
        .scalar (enc_g_r),
        .vec_in (src_rd),
        .vec_out(enc_mul_out)
    );

    function [31:0] xorshift32;
        input [31:0] s;
        reg [31:0] x;
        begin
            x = s;
            x = x ^ (x << 13);
            x = x ^ (x >> 17);
            x = x ^ (x << 5);
            xorshift32 = x;
        end
    endfunction

    function [6:0] deg_lut;
        input [9:0] v;
        begin
            if (v < 10'd64)       deg_lut = 7'd6;
            else if (v < 10'd192) deg_lut = 7'd8;
            else if (v < 10'd384) deg_lut = 7'd10;
            else if (v < 10'd640) deg_lut = 7'd12;
            else if (v < 10'd832) deg_lut = 7'd14;
            else if (v < 10'd960) deg_lut = 7'd16;
            else                  deg_lut = 7'd20;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Subsystem 2: Phase 1 Sparse Belief-Propagation Peeling Engine
    // -------------------------------------------------------------------------
    (* mem2reg *) reg [6:0] deg_arr [0:M_MAX-1];
    (* mem2reg *) reg [6:0] rq_mem  [0:M_MAX-1];

    reg [6:0]           rq_head;
    reg [6:0]           rq_tail;
    reg [6:0]           rq_cnt;
    reg [K-1:0]         solved_mask;
    reg [6:0]           scan_row;

    reg [5:0]           peel_col_r;
    reg [7:0]           peel_inv_r;
    reg [SYM_BITS-1:0]  peel_sym_raw_r;
    reg [SYM_BITS-1:0]  peel_sym_r;
    reg [7:0]           elim_f_r;
    reg [COEF_BITS-1:0] elim_coef_r;
    reg [SYM_BITS-1:0]  elim_sym_r;
    reg [SYM_BITS-1:0]  peel_prod_r;

    // Nonzero byte flags and degree popcount for eq_coef_rd
    wire [K-1:0] eq_nz_bits;
    genvar gk;
    generate
        for (gk = 0; gk < K; gk = gk + 1) begin : gen_nz
            assign eq_nz_bits[gk] = ({1'b0, gk[5:0]} < cfg_k) && (eq_coef_rd[gk*8 +: 8] != 8'd0);
        end
    endgenerate

    // Balanced adder tree for 64-bit popcount (depth ~4 LUTs)
    wire [6:0] eq_deg_comb;
    reg  [6:0] eq_deg_sum;
    integer pi;
    always @(*) begin
        eq_deg_sum = 7'd0;
        for (pi = 0; pi < K; pi = pi + 1) begin
            eq_deg_sum = eq_deg_sum + {6'd0, eq_nz_bits[pi]};
        end
    end
    assign eq_deg_comb = eq_deg_sum;

    // One-hot column index and value extractor for degree-1 equations (depth ~3 LUTs)
    reg [5:0] peel_col_comb;
    reg [7:0] peel_val_comb;
    integer oi;
    always @(*) begin
        peel_col_comb = 6'd0;
        peel_val_comb = 8'd0;
        for (oi = 0; oi < K; oi = oi + 1) begin
            if (eq_nz_bits[oi]) begin
                peel_col_comb = peel_col_comb | oi[5:0];
                peel_val_comb = peel_val_comb | eq_coef_rd[oi*8 +: 8];
            end
        end
    end

    wire [7:0] peel_inv_comb;
    gf256_inv_rom u_peel_inv (
        .a  (peel_val_comb),
        .inv(peel_inv_comb)
    );

    // Shared 32-byte GF(2^8) multiplier for peeling scale & row elimination
    wire [7:0]          peel_mul_scalar;
    wire [SYM_BITS-1:0] peel_mul_vec;
    wire [SYM_BITS-1:0] peel_mul_out;

    assign peel_mul_scalar = (state == S_PEEL_SCALE) ? peel_inv_r     : elim_f_r;
    assign peel_mul_vec    = (state == S_PEEL_SCALE) ? peel_sym_raw_r : peel_sym_r;

    gf256_vec_mul #(.BYTES(SYM_BYTES)) u_peel_mul (
        .scalar (peel_mul_scalar),
        .vec_in (peel_mul_vec),
        .vec_out(peel_mul_out)
    );

    // Selected byte & cleared coefficient vector during peeling elimination
    wire [7:0]           peel_elim_f_comb;
    reg  [COEF_BITS-1:0] peel_coef_cleared;
    integer ci;

    assign peel_elim_f_comb = eq_coef_rd[peel_col_r*8 +: 8];

    always @(*) begin
        peel_coef_cleared = eq_coef_rd;
        for (ci = 0; ci < K; ci = ci + 1) begin
            if (ci[5:0] == peel_col_r)
                peel_coef_cleared[ci*8 +: 8] = 8'd0;
        end
    end

    // -------------------------------------------------------------------------
    // Subsystem 3: Phase 2 Dense 48 x 32 Parallel GF(2^8) Inactivation Core
    // -------------------------------------------------------------------------
    reg [6:0]                 col_idx;
    reg [5:0]                 dense_ncols;
    reg [5:0]                 dense_nrows;
    reg [MAX_INACT*6-1:0]     col_map_flat;
    reg [ROW_BITS-1:0]        compact_row_r;

    reg [5:0]                 piv_col;
    reg [5:0]                 piv_row;
    reg [5:0]                 found_row;
    reg [7:0]                 found_val;
    reg [7:0]                 piv_inv_r;
    reg [ROW_BITS-1:0]        swap_a_r;
    reg [ROW_BITS-1:0]        swap_b_r;
    reg [ROW_BITS-1:0]        norm_row_r;
    reg [5:0]                 wb_idx;
    reg                       wb_consistent;

    // Extract compacted 32-column coefficient vector from eq_coef_rd
    wire [MAX_INACT*8-1:0] compact_coef_comb;
    genvar gc;
    generate
        for (gc = 0; gc < MAX_INACT; gc = gc + 1) begin : gen_compact
            wire [5:0] mapped_c = col_map_flat[gc*6 +: 6];
            assign compact_coef_comb[gc*8 +: 8] =
                (gc[5:0] < dense_ncols) ? eq_coef_rd[mapped_c*8 +: 8] : 8'd0;
        end
    endgenerate

    // 64-byte GF(2^8) pivot row normalizer
    wire [7:0]          gj_inv_comb;
    wire [ROW_BITS-1:0] norm_row_comb;

    gf256_inv_rom u_gj_inv (
        .a  (found_val),
        .inv(gj_inv_comb)
    );

    gf256_vec_mul #(.BYTES(ROW_BYTES)) u_gj_norm (
        .scalar (piv_inv_r),
        .vec_in (swap_a_r),
        .vec_out(norm_row_comb)
    );

    // 48 parallel dense Gauss-Jordan row engines
    wire [DENSE_ROWS*ROW_BITS-1:0] dense_flat;
    wire [DENSE_ROWS*8-1:0]        fac_flat;

    wire gj_latch_col = (state == S_GJ_COL_FETCH);
    wire gj_latch_fac = (state == S_GJ_WRITE_NORM);
    wire gj_en_mul    = (state == S_GJ_ELIM_MUL);
    wire gj_we_elim   = (state == S_GJ_ELIM_XOR);

    genvar gr;
    generate
        for (gr = 0; gr < DENSE_ROWS; gr = gr + 1) begin : gen_dense_row
            wire r_active  = (gr[5:0] < dense_nrows);
            wire r_is_piv  = (gr[5:0] == piv_row);
            wire r_we_load = (state == S_COMPACT_WR)   && (gr[5:0] == dense_nrows);
            wire r_we_swpb = (state == S_GJ_SWAP_NORM) && (gr[5:0] == found_row) && (found_row != piv_row);
            wire r_we_norm = (state == S_GJ_WRITE_NORM)&& (gr[5:0] == piv_row);

            dense_inact_row #(
                .MAX_INACT(MAX_INACT),
                .SYM_BYTES(SYM_BYTES)
            ) u_row (
                .clk       (clk),
                .rst_n     (rst_n),
                .row_active(r_active),
                .is_piv_row(r_is_piv),
                .piv_col   (piv_col[4:0]),
                .latch_col (gj_latch_col),
                .latch_fac (gj_latch_fac),
                .we_load   (r_we_load),
                .we_swap_b (r_we_swpb),
                .we_norm   (r_we_norm),
                .en_mul    (gj_en_mul),
                .we_elim   (gj_we_elim),
                .load_row  (compact_row_r),
                .swap_b_row(swap_b_r),
                .norm_row  (norm_row_r),
                .row_out   (dense_flat[gr*ROW_BITS +: ROW_BITS]),
                .fac_out   (fac_flat[gr*8 +: 8])
            );
        end
    endgenerate

    // Two-level balanced priority encoder over 48 rows (6 groups of 8 rows)
    wire [5:0]     grp_found;
    wire [6*6-1:0] grp_row_flat;
    wire [6*8-1:0] grp_val_flat;

    genvar gg;
    generate
        for (gg = 0; gg < 6; gg = gg + 1) begin : gen_piv_grp
            reg        gf_r;
            reg [5:0]  gr_r;
            reg [7:0]  gv_r;
            integer    gj;
            always @(*) begin
                gf_r = 1'b0;
                gr_r = 6'd0;
                gv_r = 8'd0;
                for (gj = 7; gj >= 0; gj = gj - 1) begin
                    if ((((gg * 8) + gj) < DENSE_ROWS) &&
                        (((gg * 8) + gj) >= piv_row) &&
                        (((gg * 8) + gj) <  dense_nrows) &&
                        (fac_flat[((gg * 8) + gj)*8 +: 8] != 8'd0)) begin
                        gf_r = 1'b1;
                        gr_r = gg * 8 + gj;
                        gv_r = fac_flat[((gg * 8) + gj)*8 +: 8];
                    end
                end
            end
            assign grp_found[gg]            = gf_r;
            assign grp_row_flat[gg*6 +: 6]  = gr_r;
            assign grp_val_flat[gg*8 +: 8]  = gv_r;
        end
    endgenerate

    reg        piv_found_comb;
    reg [5:0]  piv_found_row_comb;
    reg [7:0]  piv_found_val_comb;
    always @(*) begin
        if (grp_found[0]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[0*6 +: 6];
            piv_found_val_comb = grp_val_flat[0*8 +: 8];
        end else if (grp_found[1]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[1*6 +: 6];
            piv_found_val_comb = grp_val_flat[1*8 +: 8];
        end else if (grp_found[2]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[2*6 +: 6];
            piv_found_val_comb = grp_val_flat[2*8 +: 8];
        end else if (grp_found[3]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[3*6 +: 6];
            piv_found_val_comb = grp_val_flat[3*8 +: 8];
        end else if (grp_found[4]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[4*6 +: 6];
            piv_found_val_comb = grp_val_flat[4*8 +: 8];
        end else if (grp_found[5]) begin
            piv_found_comb     = 1'b1;
            piv_found_row_comb = grp_row_flat[5*6 +: 6];
            piv_found_val_comb = grp_val_flat[5*8 +: 8];
        end else begin
            piv_found_comb     = 1'b0;
            piv_found_row_comb = 6'd0;
            piv_found_val_comb = 8'd0;
        end
    end

    // Shared 48:1 row read muxes (A used for found_row & writeback; B used for piv_row)
    wire [5:0]          row_rd_idx_a = (state == S_GJ_WB_RD) ? wb_idx : found_row;
    wire [ROW_BITS-1:0] row_rd_a     = dense_flat[row_rd_idx_a*ROW_BITS +: ROW_BITS];
    wire [ROW_BITS-1:0] row_rd_b     = dense_flat[piv_row*ROW_BITS +: ROW_BITS];

    // Mapped column for current writeback row
    wire [5:0] wb_mapped_col = col_map_flat[wb_idx[4:0]*6 +: 6];

    // -------------------------------------------------------------------------
    // Combinational BRAM port control muxes
    // -------------------------------------------------------------------------
    wire [6:0] rq_front_row = rq_mem[rq_head];
    wire [6:0] scan_row_p1  = scan_row + 7'd1;

    always @(*) begin
        // Defaults
        src_we        = 1'b0;
        src_waddr     = 6'd0;
        src_wdata     = {SYM_BITS{1'b0}};
        src_raddr     = host_idx[5:0];

        eq_sym_we     = 1'b0;
        eq_sym_waddr  = 7'd0;
        eq_sym_wdata  = {SYM_BITS{1'b0}};

        eq_coef_we    = 1'b0;
        eq_coef_waddr = 7'd0;
        eq_coef_wdata = {COEF_BITS{1'b0}};
        eq_raddr      = 7'd0;

        // Host writes when idle
        if (!busy && host_we) begin
            if (host_target == 2'd0 && host_beat == 3'd3) begin
                src_we    = 1'b1;
                src_waddr = host_idx[5:0];
                src_wdata = {host_wdata, host_sym_buf};
            end else if (host_target == 2'd1 && host_beat == 3'd3) begin
                eq_sym_we    = 1'b1;
                eq_sym_waddr = host_idx;
                eq_sym_wdata = {host_wdata, host_sym_buf};
            end else if (host_target == 2'd2 && host_beat == 3'd7) begin
                eq_coef_we    = 1'b1;
                eq_coef_waddr = host_idx;
                eq_coef_wdata = {host_wdata, host_coef_buf};
            end
        end

        // Internal src_mem write / read
        if (state == S_IDLE && start && !op_mode && (cfg_esi < {9'd0, cfg_k})) begin
            src_raddr = cfg_esi[5:0];
        end else if (state == S_ENC_PICK) begin
            src_raddr = b_idx;
        end else if (state == S_PEEL_WRITE_SRC) begin
            src_we    = 1'b1;
            src_waddr = peel_col_r;
            src_wdata = peel_sym_r;
        end else if (state == S_GJ_WB_WR && (wb_idx < dense_ncols)) begin
            src_we    = 1'b1;
            src_waddr = wb_mapped_col;
            src_wdata = swap_a_r[ROW_BITS-1 : MAX_INACT*8];
        end

        // Internal eq_sym_mem & eq_coef_mem write / read
        case (state)
            S_DEC_INIT_ADDR: begin
                eq_raddr = 7'd0;
            end
            S_DEC_INIT_PROC: begin
                eq_raddr = scan_row_p1;
            end
            S_PEEL_POP: begin
                eq_raddr = rq_front_row;
            end
            S_PEEL_WRITE_SRC: begin
                eq_raddr = 7'd0;
            end
            S_PEEL_ELIM_RD: begin
                eq_raddr = scan_row_p1;
            end
            S_PEEL_ELIM_WR: begin
                eq_coef_we    = 1'b1;
                eq_coef_waddr = scan_row;
                eq_coef_wdata = elim_coef_r;
                eq_sym_we     = 1'b1;
                eq_sym_waddr  = scan_row;
                eq_sym_wdata  = elim_sym_r ^ peel_prod_r;
                eq_raddr      = scan_row_p1;
            end
            S_COMPACT_SCAN: begin
                eq_raddr = scan_row;
            end
            default: begin
                eq_raddr = 7'd0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Main Sequential FSM & Host Interface
    // -------------------------------------------------------------------------
    reg [6:0]  raw_deg_v;
    reg [6:0]  b_init_v;
    reg [6:0]  a_raw_v;
    reg [6:0]  b_next_v;
    reg [7:0]  g_val_v;
    reg [5:0]  next_ncols_v;
    integer    ei;

    always @(posedge clk) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            cfg_k          <= K[6:0];
            cfg_m          <= M_MAX[6:0];
            cfg_esi        <= 16'd0;
            host_sym_buf   <= 192'd0;
            host_coef_buf  <= 448'd0;
            host_rd_pend   <= 1'b0;
            host_rd_tgt_r  <= 2'd0;
            host_rd_beat_r <= 3'd0;
            host_rvalid    <= 1'b0;
            host_rdata     <= 64'd0;
            done           <= 1'b0;
            decode_ok      <= 1'b0;
            peeled_cnt     <= 7'd0;
            inact_cnt      <= 7'd0;

            enc_sym_r      <= {SYM_BITS{1'b0}};
            enc_coef_r     <= {COEF_BITS{1'b0}};
            enc_prod_r     <= {SYM_BITS{1'b0}};
            prng_r         <= 32'd0;
            seed_cnt       <= 2'd0;
            deg_rem        <= 7'd0;
            b_idx          <= 6'd0;
            a_step         <= 6'd1;
            enc_g_r        <= 8'd0;

            rq_head        <= 7'd0;
            rq_tail        <= 7'd0;
            rq_cnt         <= 7'd0;
            solved_mask    <= {K{1'b0}};
            scan_row       <= 7'd0;
            peel_col_r     <= 6'd0;
            peel_inv_r     <= 8'd0;
            peel_sym_raw_r <= {SYM_BITS{1'b0}};
            peel_sym_r     <= {SYM_BITS{1'b0}};
            elim_f_r       <= 8'd0;
            elim_coef_r    <= {COEF_BITS{1'b0}};
            elim_sym_r     <= {SYM_BITS{1'b0}};
            peel_prod_r    <= {SYM_BITS{1'b0}};

            col_idx        <= 7'd0;
            dense_ncols    <= 6'd0;
            dense_nrows    <= 6'd0;
            col_map_flat   <= {(MAX_INACT*6){1'b0}};
            compact_row_r  <= {ROW_BITS{1'b0}};
            piv_col        <= 6'd0;
            piv_row        <= 6'd0;
            found_row      <= 6'd0;
            found_val      <= 8'd0;
            piv_inv_r      <= 8'd0;
            swap_a_r       <= {ROW_BITS{1'b0}};
            swap_b_r       <= {ROW_BITS{1'b0}};
            norm_row_r     <= {ROW_BITS{1'b0}};
            wb_idx         <= 6'd0;
            wb_consistent  <= 1'b1;
        end else begin
            // -----------------------------------------------------------------
            // Host read response (1-cycle synchronous latency)
            // -----------------------------------------------------------------
            host_rd_pend <= (!busy && host_re);
            if (!busy && host_re) begin
                host_rd_tgt_r  <= host_target;
                host_rd_beat_r <= host_beat;
            end

            host_rvalid <= host_rd_pend;
            if (host_rd_pend) begin
                case (host_rd_tgt_r)
                    2'd0: host_rdata <= src_rd[host_rd_beat_r[1:0]*64 +: 64];
                    2'd1: host_rdata <= enc_sym_r[host_rd_beat_r[1:0]*64 +: 64];
                    2'd2: host_rdata <= enc_coef_r[host_rd_beat_r*64 +: 64];
                    2'd3: host_rdata <= {32'd0, cfg_esi, 1'b0, cfg_m, 1'b0, cfg_k};
                endcase
            end

            // -----------------------------------------------------------------
            // Host write staging & config registers (when idle)
            // -----------------------------------------------------------------
            if (!busy && host_we) begin
                if (host_target == 2'd0 || host_target == 2'd1) begin
                    case (host_beat[1:0])
                        2'd0: host_sym_buf[63:0]    <= host_wdata;
                        2'd1: host_sym_buf[127:64]  <= host_wdata;
                        2'd2: host_sym_buf[191:128] <= host_wdata;
                        default: ;
                    endcase
                end else if (host_target == 2'd2) begin
                    case (host_beat)
                        3'd0: host_coef_buf[63:0]    <= host_wdata;
                        3'd1: host_coef_buf[127:64]  <= host_wdata;
                        3'd2: host_coef_buf[191:128] <= host_wdata;
                        3'd3: host_coef_buf[255:192] <= host_wdata;
                        3'd4: host_coef_buf[319:256] <= host_wdata;
                        3'd5: host_coef_buf[383:320] <= host_wdata;
                        3'd6: host_coef_buf[447:384] <= host_wdata;
                        default: ;
                    endcase
                end else if (host_target == 2'd3) begin
                    cfg_k   <= host_wdata[6:0];
                    cfg_m   <= host_wdata[14:8];
                    cfg_esi <= host_wdata[31:16];
                end
            end

            // -----------------------------------------------------------------
            // Main FSM
            // -----------------------------------------------------------------
            case (state)
                S_IDLE: begin
                    if (start) begin
                        done      <= 1'b0;
                        decode_ok <= 1'b0;
                        if (!op_mode) begin
                            // ENCODE mode
                            enc_sym_r  <= {SYM_BITS{1'b0}};
                            enc_coef_r <= {COEF_BITS{1'b0}};
                            if (cfg_k == 7'd0) begin
                                done  <= 1'b1;
                                state <= S_IDLE;
                            end else if (cfg_esi < {9'd0, cfg_k}) begin
                                for (ei = 0; ei < K; ei = ei + 1) begin
                                    if (ei[5:0] == cfg_esi[5:0])
                                        enc_coef_r[ei*8 +: 8] <= 8'h01;
                                end
                                state <= S_ENC_SYS_RD;
                            end else begin
                                prng_r   <= {cfg_esi ^ 16'h9E37,
                                             {cfg_esi[10:0], cfg_esi[15:11]} ^ 16'h5A3C};
                                seed_cnt <= 2'd0;
                                state    <= S_ENC_SEED;
                            end
                        end else begin
                            // DECODE mode
                            peeled_cnt  <= 7'd0;
                            inact_cnt   <= 7'd0;
                            solved_mask <= {K{1'b0}};
                            rq_head     <= 7'd0;
                            rq_tail     <= 7'd0;
                            rq_cnt      <= 7'd0;
                            scan_row    <= 7'd0;
                            if (cfg_k == 7'd0 || cfg_m == 7'd0) begin
                                done      <= 1'b1;
                                decode_ok <= 1'b0;
                                state     <= S_IDLE;
                            end else begin
                                state <= S_DEC_INIT_ADDR;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // Subsystem 1: Encoder States
                // -------------------------------------------------------------
                S_ENC_SYS_RD: begin
                    enc_sym_r <= src_rd;
                    done      <= 1'b1;
                    state     <= S_IDLE;
                end

                S_ENC_SEED: begin
                    prng_r <= xorshift32(prng_r);
                    if (seed_cnt == 2'd2) begin
                        state <= S_ENC_DEG;
                    end else begin
                        seed_cnt <= seed_cnt + 2'd1;
                    end
                end

                S_ENC_DEG: begin
                    raw_deg_v = deg_lut(prng_r[9:0]);
                    deg_rem  <= (raw_deg_v > cfg_k) ? cfg_k : raw_deg_v;

                    b_init_v  = {1'b0, prng_r[15:10]};
                    if (b_init_v >= cfg_k) b_init_v = b_init_v - cfg_k;
                    if (b_init_v >= cfg_k) b_init_v = b_init_v - cfg_k;
                    if (b_init_v >= cfg_k) b_init_v = b_init_v - cfg_k;
                    b_idx    <= (b_init_v >= cfg_k) ? 6'd0 : b_init_v[5:0];

                    a_raw_v   = {1'b0, prng_r[20:16], 1'b1};
                    a_step   <= (a_raw_v >= cfg_k) ? 6'd1 : a_raw_v[5:0];

                    prng_r   <= xorshift32(prng_r);
                    state    <= S_ENC_PICK;
                end

                S_ENC_PICK: begin
                    if (enc_coef_r[b_idx*8 +: 8] != 8'd0) begin
                        b_next_v = {1'b0, b_idx} + 7'd1;
                        b_idx   <= (b_next_v >= cfg_k) ? 6'd0 : b_next_v[5:0];
                    end else begin
                        g_val_v  = (prng_r[7:0] == 8'd0) ? 8'h01 : prng_r[7:0];
                        for (ei = 0; ei < K; ei = ei + 1) begin
                            if (ei[5:0] == b_idx)
                                enc_coef_r[ei*8 +: 8] <= g_val_v;
                        end
                        enc_g_r  <= g_val_v;
                        b_next_v  = {1'b0, b_idx} + {1'b0, a_step};
                        b_idx    <= (b_next_v >= cfg_k) ? (b_next_v - cfg_k) : b_next_v[5:0];
                        prng_r   <= xorshift32(prng_r);
                        state    <= S_ENC_MAC_MUL;
                    end
                end

                S_ENC_MAC_MUL: begin
                    enc_prod_r <= enc_mul_out;
                    state      <= S_ENC_MAC_ACC;
                end

                S_ENC_MAC_ACC: begin
                    enc_sym_r <= enc_sym_r ^ enc_prod_r;
                    if (deg_rem == 7'd1) begin
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        deg_rem <= deg_rem - 7'd1;
                        state   <= S_ENC_PICK;
                    end
                end

                // -------------------------------------------------------------
                // Subsystem 2: Phase 1 Sparse Peeling States
                // -------------------------------------------------------------
                S_DEC_INIT_ADDR: begin
                    state <= S_DEC_INIT_PROC;
                end

                S_DEC_INIT_PROC: begin
                    deg_arr[scan_row] <= eq_deg_comb;
                    if (eq_deg_comb == 7'd1) begin
                        rq_mem[rq_tail] <= scan_row;
                        rq_tail         <= rq_tail + 7'd1;
                        rq_cnt          <= rq_cnt + 7'd1;
                    end
                    if (scan_row_p1 == cfg_m) begin
                        state <= S_PEEL_POP;
                    end else begin
                        scan_row <= scan_row_p1;
                    end
                end

                S_PEEL_POP: begin
                    if (peeled_cnt == cfg_k) begin
                        done      <= 1'b1;
                        decode_ok <= 1'b1;
                        state     <= S_IDLE;
                    end else if (rq_cnt == 7'd0) begin
                        col_idx     <= 7'd0;
                        dense_ncols <= 6'd0;
                        state       <= S_COMPACT_COLS;
                    end else begin
                        rq_head <= rq_head + 7'd1;
                        rq_cnt  <= rq_cnt - 7'd1;
                        if (deg_arr[rq_front_row] == 7'd1) begin
                            state <= S_PEEL_FIND;
                        end
                    end
                end

                S_PEEL_FIND: begin
                    peel_col_r     <= peel_col_comb;
                    peel_inv_r     <= peel_inv_comb;
                    peel_sym_raw_r <= eq_sym_rd;
                    state          <= S_PEEL_SCALE;
                end

                S_PEEL_SCALE: begin
                    peel_sym_r  <= peel_mul_out;
                    solved_mask <= solved_mask | ({{(K-1){1'b0}}, 1'b1} << peel_col_r);
                    peeled_cnt  <= peeled_cnt + 7'd1;
                    scan_row    <= 7'd0;
                    state       <= S_PEEL_WRITE_SRC;
                end

                S_PEEL_WRITE_SRC: begin
                    state <= S_PEEL_ELIM_RD;
                end

                S_PEEL_ELIM_RD: begin
                    if (deg_arr[scan_row] == 7'd0 || peel_elim_f_comb == 8'd0) begin
                        if (scan_row_p1 == cfg_m) begin
                            state <= S_PEEL_POP;
                        end else begin
                            scan_row <= scan_row_p1;
                        end
                    end else begin
                        elim_f_r    <= peel_elim_f_comb;
                        elim_coef_r <= peel_coef_cleared;
                        elim_sym_r  <= eq_sym_rd;
                        state       <= S_PEEL_ELIM_MUL;
                    end
                end

                S_PEEL_ELIM_MUL: begin
                    peel_prod_r <= peel_mul_out;
                    state       <= S_PEEL_ELIM_WR;
                end

                S_PEEL_ELIM_WR: begin
                    deg_arr[scan_row] <= deg_arr[scan_row] - 7'd1;
                    if (deg_arr[scan_row] == 7'd2) begin
                        rq_mem[rq_tail] <= scan_row;
                        rq_tail         <= rq_tail + 7'd1;
                        rq_cnt          <= rq_cnt + 7'd1;
                    end
                    if (scan_row_p1 == cfg_m) begin
                        state <= S_PEEL_POP;
                    end else begin
                        scan_row <= scan_row_p1;
                        state    <= S_PEEL_ELIM_RD;
                    end
                end

                // -------------------------------------------------------------
                // Subsystem 3: Phase 2 Compaction & Dense GF(2^8) Gauss-Jordan
                // -------------------------------------------------------------
                S_COMPACT_COLS: begin
                    if (!solved_mask[col_idx[5:0]] && (dense_ncols == MAX_INACT[5:0])) begin
                        // More than MAX_INACT unsolved columns remain
                        done      <= 1'b1;
                        decode_ok <= 1'b0;
                        state     <= S_IDLE;
                    end else begin
                        next_ncols_v = dense_ncols;
                        if (!solved_mask[col_idx[5:0]]) begin
                            for (ei = 0; ei < MAX_INACT; ei = ei + 1) begin
                                if (ei[5:0] == dense_ncols)
                                    col_map_flat[ei*6 +: 6] <= col_idx[5:0];
                            end
                            next_ncols_v = dense_ncols + 6'd1;
                            dense_ncols <= next_ncols_v;
                        end

                        if (col_idx + 7'd1 == cfg_k) begin
                            if (next_ncols_v == 6'd0) begin
                                done      <= 1'b1;
                                decode_ok <= 1'b1;
                                state     <= S_IDLE;
                            end else begin
                                scan_row    <= 7'd0;
                                dense_nrows <= 6'd0;
                                state       <= S_COMPACT_SCAN;
                            end
                        end else begin
                            col_idx <= col_idx + 7'd1;
                        end
                    end
                end

                S_COMPACT_SCAN: begin
                    if (scan_row == cfg_m || dense_nrows == DENSE_ROWS[5:0]) begin
                        if (dense_nrows < dense_ncols) begin
                            done      <= 1'b1;
                            decode_ok <= 1'b0;
                            state     <= S_IDLE;
                        end else begin
                            piv_col <= 6'd0;
                            piv_row <= 6'd0;
                            state   <= S_GJ_COL_FETCH;
                        end
                    end else if (deg_arr[scan_row] < 7'd2) begin
                        scan_row <= scan_row_p1;
                    end else begin
                        state <= S_COMPACT_LATCH;
                    end
                end

                S_COMPACT_LATCH: begin
                    compact_row_r <= {eq_sym_rd, compact_coef_comb};
                    state         <= S_COMPACT_WR;
                end

                S_COMPACT_WR: begin
                    dense_nrows <= dense_nrows + 6'd1;
                    scan_row    <= scan_row_p1;
                    state       <= S_COMPACT_SCAN;
                end

                S_GJ_COL_FETCH: begin
                    state <= S_GJ_PIV_FIND;
                end

                S_GJ_PIV_FIND: begin
                    if (!piv_found_comb) begin
                        done      <= 1'b1;
                        decode_ok <= 1'b0;
                        state     <= S_IDLE;
                    end else begin
                        found_row <= piv_found_row_comb;
                        found_val <= piv_found_val_comb;
                        state     <= S_GJ_ROW_FETCH;
                    end
                end

                S_GJ_ROW_FETCH: begin
                    swap_a_r  <= row_rd_a;
                    swap_b_r  <= row_rd_b;
                    piv_inv_r <= gj_inv_comb;
                    state     <= S_GJ_SWAP_NORM;
                end

                S_GJ_SWAP_NORM: begin
                    norm_row_r <= norm_row_comb;
                    state      <= S_GJ_WRITE_NORM;
                end

                S_GJ_WRITE_NORM: begin
                    state <= S_GJ_ELIM_MUL;
                end

                S_GJ_ELIM_MUL: begin
                    state <= S_GJ_ELIM_XOR;
                end

                S_GJ_ELIM_XOR: begin
                    if (piv_col + 6'd1 == dense_ncols) begin
                        wb_idx        <= 6'd0;
                        wb_consistent <= 1'b1;
                        state         <= S_GJ_WB_RD;
                    end else begin
                        piv_col <= piv_col + 6'd1;
                        piv_row <= piv_row + 6'd1;
                        state   <= S_GJ_COL_FETCH;
                    end
                end

                S_GJ_WB_RD: begin
                    swap_a_r <= row_rd_a;
                    state    <= S_GJ_WB_WR;
                end

                S_GJ_WB_WR: begin
                    if (wb_idx < dense_ncols) begin
                        inact_cnt <= inact_cnt + 7'd1;
                    end else if (swap_a_r[ROW_BITS-1 : MAX_INACT*8] != {SYM_BITS{1'b0}}) begin
                        wb_consistent <= 1'b0;
                    end

                    if (wb_idx + 6'd1 == dense_nrows) begin
                        done      <= 1'b1;
                        decode_ok <= (wb_idx < dense_ncols) ? wb_consistent :
                                     (wb_consistent && (swap_a_r[ROW_BITS-1 : MAX_INACT*8] == {SYM_BITS{1'b0}}));
                        state     <= S_IDLE;
                    end else begin
                        wb_idx <= wb_idx + 6'd1;
                        state  <= S_GJ_WB_RD;
                    end
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
