// Hardware RAID-6 (P+Q Reed-Solomon over GF(2^8), primitive polynomial 0x11D)
// Storage Stripe Controller & 2-Disk Degraded Reconstruction Engine with
// 64-bit CRC-32C DIF Protection Information and Silent-Corruption Drive Locator.
//
// Features:
//  - 16 data drives (0..15) + 2 parity drives (P = 16, Q = 17), 18 drives total.
//  - 64-byte (512-bit) parallel stripe processing across all 18 drives per pass.
//  - 256-stripe banked synchronous BRAM cache per drive (18 x 256 x 512b data +
//    18 x 256 x 64b DIF Protection Information: CRC-32C + AppTag + RefTag).
//  - Exact Castagnoli CRC-32C (0x1EDC6F41, reflected 0x82F63B78, init ~0,
//    final XOR ~0): streaming 64-bit/cycle on host I/O + 18 parallel 512-bit
//    verification pipelines + 2 parallel 512-bit parity/recovery CRC generators.
//  - Pipelined P+Q Reed-Solomon encoder/syndrome engine + 16-drive single-error
//    silent-corruption syndrome locator outputting exact drive ID (loc_drive_id).
//  - Pipelined 64-byte parallel 2-drive simultaneous degraded reconstruction engine
//    handling all 4 erasure cases: (D_x, D_y), (D_x, P), (D_x, Q), and (P, Q).
//  - Partial-stripe Read-Modify-Write (RMW) delta-P/Q update and DIF Guard fault
//    injection (Write Uncorrectable) operations.
//
// Pure Verilog-2005; portable behavioral RTL with clean synchronous BRAM inference.

// ---------------------------------------------------------------------------
// Per-drive synchronous stripe data + T10-DIF Protection Information BRAM bank
// ---------------------------------------------------------------------------
module nvme_raid6_drive_bank #(
    parameter STRIPE_BITS = 512,
    parameter DIF_BITS    = 64,
    parameter CACHE_LINES = 256,
    parameter ADDR_W      = 8
) (
    input  wire                   clk,
    input  wire                   we,
    input  wire [ADDR_W-1:0]      waddr,
    input  wire [STRIPE_BITS-1:0] wdata,
    input  wire [DIF_BITS-1:0]    wdif,
    input  wire                   re,
    input  wire [ADDR_W-1:0]      raddr,
    output reg  [STRIPE_BITS-1:0] rdata,
    output reg  [DIF_BITS-1:0]    rdif
);
    reg [STRIPE_BITS-1:0] data_mem [0:CACHE_LINES-1];
    reg [DIF_BITS-1:0]    dif_mem  [0:CACHE_LINES-1];

    always @(posedge clk) begin
        if (we) begin
            data_mem[waddr] <= wdata;
            dif_mem[waddr]  <= wdif;
        end
        if (re) begin
            rdata <= data_mem[raddr];
            rdif  <= dif_mem[raddr];
        end
    end
endmodule

// ---------------------------------------------------------------------------
// Combinational 64-bit Castagnoli CRC-32C step (reflected poly 0x82F63B78)
// Uses exact GF(2) linear matrices: crc_next = M64(data) ^ Shift8(crc_in).
// ---------------------------------------------------------------------------
module nvme_raid6_crc32c_64 (
    input  wire [31:0] crc_in,
    input  wire [63:0] data_in,
    output wire [31:0] crc_out
);
    function [31:0] crc32c_64_zero;
        input [63:0] d;
        begin
            crc32c_64_zero[ 0] = ^(d & 64'h1F91CAF6386F2C25);
            crc32c_64_zero[ 1] = ^(d & 64'h3F2395EC70DE584B);
            crc32c_64_zero[ 2] = ^(d & 64'h7E472BD8E1BCB097);
            crc32c_64_zero[ 3] = ^(d & 64'hFC8E57B1C379612E);
            crc32c_64_zero[ 4] = ^(d & 64'hE68D6595BE9DEE78);
            crc32c_64_zero[ 5] = ^(d & 64'hD28B01DD4554F0D5);
            crc32c_64_zero[ 6] = ^(d & 64'hBA87C94CB2C6CD8E);
            crc32c_64_zero[ 7] = ^(d & 64'h6A9E586F5DE2B738);
            crc32c_64_zero[ 8] = ^(d & 64'hD53CB0DEBBC56E71);
            crc32c_64_zero[ 9] = ^(d & 64'hB5E8AB4B4FE5F0C6);
            crc32c_64_zero[10] = ^(d & 64'h74409C60A7A4CDA9);
            crc32c_64_zero[11] = ^(d & 64'hE88138C14F499B53);
            crc32c_64_zero[12] = ^(d & 64'hCE93BB74A6FC1A83);
            crc32c_64_zero[13] = ^(d & 64'h82B6BC1F75971923);
            crc32c_64_zero[14] = ^(d & 64'h1AFCB2C8D3411E63);
            crc32c_64_zero[15] = ^(d & 64'h35F96591A6823CC6);
            crc32c_64_zero[16] = ^(d & 64'h6BF2CB234D04798C);
            crc32c_64_zero[17] = ^(d & 64'hD7E596469A08F318);
            crc32c_64_zero[18] = ^(d & 64'hB05AE67B0C7ECA15);
            crc32c_64_zero[19] = ^(d & 64'h7F2406002092B80F);
            crc32c_64_zero[20] = ^(d & 64'hFE480C004125701F);
            crc32c_64_zero[21] = ^(d & 64'hE301D2F6BA25CC1B);
            crc32c_64_zero[22] = ^(d & 64'hD9926F1B4C24B412);
            crc32c_64_zero[23] = ^(d & 64'hACB514C0A0264400);
            crc32c_64_zero[24] = ^(d & 64'h46FBE3777823A425);
            crc32c_64_zero[25] = ^(d & 64'h8DF7C6EEF047484A);
            crc32c_64_zero[26] = ^(d & 64'h047E472BD8E1BCB0);
            crc32c_64_zero[27] = ^(d & 64'h08FC8E57B1C37961);
            crc32c_64_zero[28] = ^(d & 64'h11F91CAF6386F2C2);
            crc32c_64_zero[29] = ^(d & 64'h23F2395EC70DE584);
            crc32c_64_zero[30] = ^(d & 64'h47E472BD8E1BCB09);
            crc32c_64_zero[31] = ^(d & 64'h8FC8E57B1C379612);
        end
    endfunction

    function [31:0] crc32c_shift8;
        input [31:0] c;
        begin
            crc32c_shift8[ 0] = ^(c & 32'h386F2C25);
            crc32c_shift8[ 1] = ^(c & 32'h70DE584B);
            crc32c_shift8[ 2] = ^(c & 32'hE1BCB097);
            crc32c_shift8[ 3] = ^(c & 32'hC379612E);
            crc32c_shift8[ 4] = ^(c & 32'hBE9DEE78);
            crc32c_shift8[ 5] = ^(c & 32'h4554F0D5);
            crc32c_shift8[ 6] = ^(c & 32'hB2C6CD8E);
            crc32c_shift8[ 7] = ^(c & 32'h5DE2B738);
            crc32c_shift8[ 8] = ^(c & 32'hBBC56E71);
            crc32c_shift8[ 9] = ^(c & 32'h4FE5F0C6);
            crc32c_shift8[10] = ^(c & 32'hA7A4CDA9);
            crc32c_shift8[11] = ^(c & 32'h4F499B53);
            crc32c_shift8[12] = ^(c & 32'hA6FC1A83);
            crc32c_shift8[13] = ^(c & 32'h75971923);
            crc32c_shift8[14] = ^(c & 32'hD3411E63);
            crc32c_shift8[15] = ^(c & 32'hA6823CC6);
            crc32c_shift8[16] = ^(c & 32'h4D04798C);
            crc32c_shift8[17] = ^(c & 32'h9A08F318);
            crc32c_shift8[18] = ^(c & 32'h0C7ECA15);
            crc32c_shift8[19] = ^(c & 32'h2092B80F);
            crc32c_shift8[20] = ^(c & 32'h4125701F);
            crc32c_shift8[21] = ^(c & 32'hBA25CC1B);
            crc32c_shift8[22] = ^(c & 32'h4C24B412);
            crc32c_shift8[23] = ^(c & 32'hA0264400);
            crc32c_shift8[24] = ^(c & 32'h7823A425);
            crc32c_shift8[25] = ^(c & 32'hF047484A);
            crc32c_shift8[26] = ^(c & 32'hD8E1BCB0);
            crc32c_shift8[27] = ^(c & 32'hB1C37961);
            crc32c_shift8[28] = ^(c & 32'h6386F2C2);
            crc32c_shift8[29] = ^(c & 32'hC70DE584);
            crc32c_shift8[30] = ^(c & 32'h8E1BCB09);
            crc32c_shift8[31] = ^(c & 32'h1C379612);
        end
    endfunction

    assign crc_out = crc32c_64_zero(data_in) ^ crc32c_shift8(crc_in);
endmodule

// ---------------------------------------------------------------------------
// 3-Stage Pipelined 512-bit (64-byte) Parallel Castagnoli CRC-32C Engine
// Latency: 3 clock cycles from data_in to finalized crc_out (with ~init, ~out).
// ---------------------------------------------------------------------------
module nvme_raid6_crc32c_512_pipe (
    input  wire         clk,
    input  wire         rst,
    input  wire [511:0] data_in,
    output reg  [31:0]  crc_out
);
    localparam [31:0] SHIFT8_ONES = 32'h73D74D75;

    function [31:0] crc32c_64_zero;
        input [63:0] d;
        begin
            crc32c_64_zero[ 0] = ^(d & 64'h1F91CAF6386F2C25);
            crc32c_64_zero[ 1] = ^(d & 64'h3F2395EC70DE584B);
            crc32c_64_zero[ 2] = ^(d & 64'h7E472BD8E1BCB097);
            crc32c_64_zero[ 3] = ^(d & 64'hFC8E57B1C379612E);
            crc32c_64_zero[ 4] = ^(d & 64'hE68D6595BE9DEE78);
            crc32c_64_zero[ 5] = ^(d & 64'hD28B01DD4554F0D5);
            crc32c_64_zero[ 6] = ^(d & 64'hBA87C94CB2C6CD8E);
            crc32c_64_zero[ 7] = ^(d & 64'h6A9E586F5DE2B738);
            crc32c_64_zero[ 8] = ^(d & 64'hD53CB0DEBBC56E71);
            crc32c_64_zero[ 9] = ^(d & 64'hB5E8AB4B4FE5F0C6);
            crc32c_64_zero[10] = ^(d & 64'h74409C60A7A4CDA9);
            crc32c_64_zero[11] = ^(d & 64'hE88138C14F499B53);
            crc32c_64_zero[12] = ^(d & 64'hCE93BB74A6FC1A83);
            crc32c_64_zero[13] = ^(d & 64'h82B6BC1F75971923);
            crc32c_64_zero[14] = ^(d & 64'h1AFCB2C8D3411E63);
            crc32c_64_zero[15] = ^(d & 64'h35F96591A6823CC6);
            crc32c_64_zero[16] = ^(d & 64'h6BF2CB234D04798C);
            crc32c_64_zero[17] = ^(d & 64'hD7E596469A08F318);
            crc32c_64_zero[18] = ^(d & 64'hB05AE67B0C7ECA15);
            crc32c_64_zero[19] = ^(d & 64'h7F2406002092B80F);
            crc32c_64_zero[20] = ^(d & 64'hFE480C004125701F);
            crc32c_64_zero[21] = ^(d & 64'hE301D2F6BA25CC1B);
            crc32c_64_zero[22] = ^(d & 64'hD9926F1B4C24B412);
            crc32c_64_zero[23] = ^(d & 64'hACB514C0A0264400);
            crc32c_64_zero[24] = ^(d & 64'h46FBE3777823A425);
            crc32c_64_zero[25] = ^(d & 64'h8DF7C6EEF047484A);
            crc32c_64_zero[26] = ^(d & 64'h047E472BD8E1BCB0);
            crc32c_64_zero[27] = ^(d & 64'h08FC8E57B1C37961);
            crc32c_64_zero[28] = ^(d & 64'h11F91CAF6386F2C2);
            crc32c_64_zero[29] = ^(d & 64'h23F2395EC70DE584);
            crc32c_64_zero[30] = ^(d & 64'h47E472BD8E1BCB09);
            crc32c_64_zero[31] = ^(d & 64'h8FC8E57B1C379612);
        end
    endfunction

    function [31:0] crc32c_shift8;
        input [31:0] c;
        begin
            crc32c_shift8[ 0] = ^(c & 32'h386F2C25);
            crc32c_shift8[ 1] = ^(c & 32'h70DE584B);
            crc32c_shift8[ 2] = ^(c & 32'hE1BCB097);
            crc32c_shift8[ 3] = ^(c & 32'hC379612E);
            crc32c_shift8[ 4] = ^(c & 32'hBE9DEE78);
            crc32c_shift8[ 5] = ^(c & 32'h4554F0D5);
            crc32c_shift8[ 6] = ^(c & 32'hB2C6CD8E);
            crc32c_shift8[ 7] = ^(c & 32'h5DE2B738);
            crc32c_shift8[ 8] = ^(c & 32'hBBC56E71);
            crc32c_shift8[ 9] = ^(c & 32'h4FE5F0C6);
            crc32c_shift8[10] = ^(c & 32'hA7A4CDA9);
            crc32c_shift8[11] = ^(c & 32'h4F499B53);
            crc32c_shift8[12] = ^(c & 32'hA6FC1A83);
            crc32c_shift8[13] = ^(c & 32'h75971923);
            crc32c_shift8[14] = ^(c & 32'hD3411E63);
            crc32c_shift8[15] = ^(c & 32'hA6823CC6);
            crc32c_shift8[16] = ^(c & 32'h4D04798C);
            crc32c_shift8[17] = ^(c & 32'h9A08F318);
            crc32c_shift8[18] = ^(c & 32'h0C7ECA15);
            crc32c_shift8[19] = ^(c & 32'h2092B80F);
            crc32c_shift8[20] = ^(c & 32'h4125701F);
            crc32c_shift8[21] = ^(c & 32'hBA25CC1B);
            crc32c_shift8[22] = ^(c & 32'h4C24B412);
            crc32c_shift8[23] = ^(c & 32'hA0264400);
            crc32c_shift8[24] = ^(c & 32'h7823A425);
            crc32c_shift8[25] = ^(c & 32'hF047484A);
            crc32c_shift8[26] = ^(c & 32'hD8E1BCB0);
            crc32c_shift8[27] = ^(c & 32'hB1C37961);
            crc32c_shift8[28] = ^(c & 32'h6386F2C2);
            crc32c_shift8[29] = ^(c & 32'hC70DE584);
            crc32c_shift8[30] = ^(c & 32'h8E1BCB09);
            crc32c_shift8[31] = ^(c & 32'h1C379612);
        end
    endfunction

    function [31:0] crc32c_shift16;
        input [31:0] c;
        begin
            crc32c_shift16[ 0] = ^(c & 32'h1954CD1E);
            crc32c_shift16[ 1] = ^(c & 32'h32A99A3D);
            crc32c_shift16[ 2] = ^(c & 32'h6553347B);
            crc32c_shift16[ 3] = ^(c & 32'hCAA668F7);
            crc32c_shift16[ 4] = ^(c & 32'h8C181CF1);
            crc32c_shift16[ 5] = ^(c & 32'h0164F4FD);
            crc32c_shift16[ 6] = ^(c & 32'h1B9D24E5);
            crc32c_shift16[ 7] = ^(c & 32'h2E6E84D5);
            crc32c_shift16[ 8] = ^(c & 32'h5CDD09AB);
            crc32c_shift16[ 9] = ^(c & 32'hA0EEDE48);
            crc32c_shift16[10] = ^(c & 32'h5889718F);
            crc32c_shift16[11] = ^(c & 32'hB112E31F);
            crc32c_shift16[12] = ^(c & 32'h7B710B20);
            crc32c_shift16[13] = ^(c & 32'hEFB6DB5E);
            crc32c_shift16[14] = ^(c & 32'hC6397BA2);
            crc32c_shift16[15] = ^(c & 32'h8C72F744);
            crc32c_shift16[16] = ^(c & 32'h18E5EE88);
            crc32c_shift16[17] = ^(c & 32'h31CBDD10);
            crc32c_shift16[18] = ^(c & 32'h7AC3773F);
            crc32c_shift16[19] = ^(c & 32'hECD22361);
            crc32c_shift16[20] = ^(c & 32'hD9A446C2);
            crc32c_shift16[21] = ^(c & 32'hAA1C409A);
            crc32c_shift16[22] = ^(c & 32'h4D6C4C2A);
            crc32c_shift16[23] = ^(c & 32'h838C554A);
            crc32c_shift16[24] = ^(c & 32'h1E4C678A);
            crc32c_shift16[25] = ^(c & 32'h3C98CF15);
            crc32c_shift16[26] = ^(c & 32'h60655334);
            crc32c_shift16[27] = ^(c & 32'hC0CAA668);
            crc32c_shift16[28] = ^(c & 32'h81954CD1);
            crc32c_shift16[29] = ^(c & 32'h032A99A3);
            crc32c_shift16[30] = ^(c & 32'h06553347);
            crc32c_shift16[31] = ^(c & 32'h0CAA668F);
        end
    endfunction

    function [31:0] crc32c_shift24;
        input [31:0] c;
        begin
            crc32c_shift24[ 0] = ^(c & 32'h61745C3A);
            crc32c_shift24[ 1] = ^(c & 32'hC2E8B875);
            crc32c_shift24[ 2] = ^(c & 32'h85D170EB);
            crc32c_shift24[ 3] = ^(c & 32'h0BA2E1D7);
            crc32c_shift24[ 4] = ^(c & 32'h76319F94);
            crc32c_shift24[ 5] = ^(c & 32'h8D176312);
            crc32c_shift24[ 6] = ^(c & 32'h7B5A9A1E);
            crc32c_shift24[ 7] = ^(c & 32'h97C16807);
            crc32c_shift24[ 8] = ^(c & 32'h2F82D00E);
            crc32c_shift24[ 9] = ^(c & 32'h3E71FC27);
            crc32c_shift24[10] = ^(c & 32'h1D97A474);
            crc32c_shift24[11] = ^(c & 32'h3B2F48E8);
            crc32c_shift24[12] = ^(c & 32'h172ACDEA);
            crc32c_shift24[13] = ^(c & 32'h4F21C7EE);
            crc32c_shift24[14] = ^(c & 32'hFF37D3E7);
            crc32c_shift24[15] = ^(c & 32'hFE6FA7CF);
            crc32c_shift24[16] = ^(c & 32'hFCDF4F9F);
            crc32c_shift24[17] = ^(c & 32'hF9BE9F3F);
            crc32c_shift24[18] = ^(c & 32'h92096245);
            crc32c_shift24[19] = ^(c & 32'h456698B1);
            crc32c_shift24[20] = ^(c & 32'h8ACD3162);
            crc32c_shift24[21] = ^(c & 32'h74EE3EFE);
            crc32c_shift24[22] = ^(c & 32'h88A821C7);
            crc32c_shift24[23] = ^(c & 32'h70241FB4);
            crc32c_shift24[24] = ^(c & 32'h813C6352);
            crc32c_shift24[25] = ^(c & 32'h0278C6A5);
            crc32c_shift24[26] = ^(c & 32'h6585D170);
            crc32c_shift24[27] = ^(c & 32'hCB0BA2E1);
            crc32c_shift24[28] = ^(c & 32'h961745C3);
            crc32c_shift24[29] = ^(c & 32'h2C2E8B87);
            crc32c_shift24[30] = ^(c & 32'h585D170E);
            crc32c_shift24[31] = ^(c & 32'hB0BA2E1D);
        end
    endfunction

    function [31:0] crc32c_shift32;
        input [31:0] c;
        begin
            crc32c_shift32[ 0] = ^(c & 32'h5F513D79);
            crc32c_shift32[ 1] = ^(c & 32'hBEA27AF3);
            crc32c_shift32[ 2] = ^(c & 32'h7D44F5E6);
            crc32c_shift32[ 3] = ^(c & 32'hFA89EBCD);
            crc32c_shift32[ 4] = ^(c & 32'hAA42EAE2);
            crc32c_shift32[ 5] = ^(c & 32'h0BD4E8BC);
            crc32c_shift32[ 6] = ^(c & 32'h48F8EC01);
            crc32c_shift32[ 7] = ^(c & 32'hCEA0E57B);
            crc32c_shift32[ 8] = ^(c & 32'h9D41CAF6);
            crc32c_shift32[ 9] = ^(c & 32'h65D2A894);
            crc32c_shift32[10] = ^(c & 32'h94F46C50);
            crc32c_shift32[11] = ^(c & 32'h29E8D8A0);
            crc32c_shift32[12] = ^(c & 32'h0C808C39);
            crc32c_shift32[13] = ^(c & 32'h4650250A);
            crc32c_shift32[14] = ^(c & 32'hD3F1776D);
            crc32c_shift32[15] = ^(c & 32'hA7E2EEDB);
            crc32c_shift32[16] = ^(c & 32'h4FC5DDB6);
            crc32c_shift32[17] = ^(c & 32'h9F8BBB6D);
            crc32c_shift32[18] = ^(c & 32'h60464BA3);
            crc32c_shift32[19] = ^(c & 32'h9FDDAA3E);
            crc32c_shift32[20] = ^(c & 32'h3FBB547C);
            crc32c_shift32[21] = ^(c & 32'h20279581);
            crc32c_shift32[22] = ^(c & 32'h1F1E167A);
            crc32c_shift32[23] = ^(c & 32'h616D118D);
            crc32c_shift32[24] = ^(c & 32'h9D8B1E63);
            crc32c_shift32[25] = ^(c & 32'h3B163CC6);
            crc32c_shift32[26] = ^(c & 32'h297D44F5);
            crc32c_shift32[27] = ^(c & 32'h52FA89EB);
            crc32c_shift32[28] = ^(c & 32'hA5F513D7);
            crc32c_shift32[29] = ^(c & 32'h4BEA27AF);
            crc32c_shift32[30] = ^(c & 32'h97D44F5E);
            crc32c_shift32[31] = ^(c & 32'h2FA89EBC);
        end
    endfunction

    reg [31:0] s1_c0, s1_c1, s1_c2, s1_c3, s1_c4, s1_c5, s1_c6, s1_c7;
    reg [31:0] s2_q0, s2_q1;

    always @(posedge clk) begin
        if (rst) begin
            s1_c0   <= 32'd0;
            s1_c1   <= 32'd0;
            s1_c2   <= 32'd0;
            s1_c3   <= 32'd0;
            s1_c4   <= 32'd0;
            s1_c5   <= 32'd0;
            s1_c6   <= 32'd0;
            s1_c7   <= 32'd0;
            s2_q0   <= 32'd0;
            s2_q1   <= 32'd0;
            crc_out <= 32'd0;
        end else begin
            // Stage 1: 8 parallel 64-bit chunks
            s1_c0 <= crc32c_64_zero(data_in[ 63:  0]) ^ SHIFT8_ONES;
            s1_c1 <= crc32c_64_zero(data_in[127: 64]);
            s1_c2 <= crc32c_64_zero(data_in[191:128]);
            s1_c3 <= crc32c_64_zero(data_in[255:192]);
            s1_c4 <= crc32c_64_zero(data_in[319:256]);
            s1_c5 <= crc32c_64_zero(data_in[383:320]);
            s1_c6 <= crc32c_64_zero(data_in[447:384]);
            s1_c7 <= crc32c_64_zero(data_in[511:448]);

            // Stage 2: fold lower 32 bytes and upper 32 bytes
            s2_q0 <= crc32c_shift24(s1_c0) ^ crc32c_shift16(s1_c1) ^ crc32c_shift8(s1_c2) ^ s1_c3;
            s2_q1 <= crc32c_shift24(s1_c4) ^ crc32c_shift16(s1_c5) ^ crc32c_shift8(s1_c6) ^ s1_c7;

            // Stage 3: final 64-byte fold and CRC-32C final XOR inversion
            crc_out <= ~(crc32c_shift32(s2_q0) ^ s2_q1);
        end
    end
endmodule

// ---------------------------------------------------------------------------
// 64-byte (512-bit) parallel constant GF(2^8) scalar multiplier mod 0x11D
// Uses explicit flat schoolbook AND-XOR polynomial product + constant reduction.
// ---------------------------------------------------------------------------
module nvme_raid6_gf_mul_const_blk #(
    parameter [7:0] COEF         = 8'h01,
    parameter       STRIPE_BYTES = 64
) (
    input  wire [STRIPE_BYTES*8-1:0] din,
    output wire [STRIPE_BYTES*8-1:0] dout
);
    function [7:0] gf_mul8;
        input [7:0] a;
        input [7:0] b;
        reg [14:0] p;
        begin
            p[ 0] = (a[0] & b[0]);
            p[ 1] = (a[0] & b[1]) ^ (a[1] & b[0]);
            p[ 2] = (a[0] & b[2]) ^ (a[1] & b[1]) ^ (a[2] & b[0]);
            p[ 3] = (a[0] & b[3]) ^ (a[1] & b[2]) ^ (a[2] & b[1]) ^ (a[3] & b[0]);
            p[ 4] = (a[0] & b[4]) ^ (a[1] & b[3]) ^ (a[2] & b[2]) ^ (a[3] & b[1]) ^ (a[4] & b[0]);
            p[ 5] = (a[0] & b[5]) ^ (a[1] & b[4]) ^ (a[2] & b[3]) ^ (a[3] & b[2]) ^ (a[4] & b[1]) ^ (a[5] & b[0]);
            p[ 6] = (a[0] & b[6]) ^ (a[1] & b[5]) ^ (a[2] & b[4]) ^ (a[3] & b[3]) ^ (a[4] & b[2]) ^ (a[5] & b[1]) ^ (a[6] & b[0]);
            p[ 7] = (a[0] & b[7]) ^ (a[1] & b[6]) ^ (a[2] & b[5]) ^ (a[3] & b[4]) ^ (a[4] & b[3]) ^ (a[5] & b[2]) ^ (a[6] & b[1]) ^ (a[7] & b[0]);
            p[ 8] = (a[1] & b[7]) ^ (a[2] & b[6]) ^ (a[3] & b[5]) ^ (a[4] & b[4]) ^ (a[5] & b[3]) ^ (a[6] & b[2]) ^ (a[7] & b[1]);
            p[ 9] = (a[2] & b[7]) ^ (a[3] & b[6]) ^ (a[4] & b[5]) ^ (a[5] & b[4]) ^ (a[6] & b[3]) ^ (a[7] & b[2]);
            p[10] = (a[3] & b[7]) ^ (a[4] & b[6]) ^ (a[5] & b[5]) ^ (a[6] & b[4]) ^ (a[7] & b[3]);
            p[11] = (a[4] & b[7]) ^ (a[5] & b[6]) ^ (a[6] & b[5]) ^ (a[7] & b[4]);
            p[12] = (a[5] & b[7]) ^ (a[6] & b[6]) ^ (a[7] & b[5]);
            p[13] = (a[6] & b[7]) ^ (a[7] & b[6]);
            p[14] = (a[7] & b[7]);

            gf_mul8[0] = p[0] ^ p[ 8] ^ p[12] ^ p[13] ^ p[14];
            gf_mul8[1] = p[1] ^ p[ 9] ^ p[13] ^ p[14];
            gf_mul8[2] = p[2] ^ p[ 8] ^ p[10] ^ p[12] ^ p[13];
            gf_mul8[3] = p[3] ^ p[ 8] ^ p[ 9] ^ p[11] ^ p[12];
            gf_mul8[4] = p[4] ^ p[ 8] ^ p[ 9] ^ p[10] ^ p[14];
            gf_mul8[5] = p[5] ^ p[ 9] ^ p[10] ^ p[11];
            gf_mul8[6] = p[6] ^ p[10] ^ p[11] ^ p[12];
            gf_mul8[7] = p[7] ^ p[11] ^ p[12] ^ p[13];
        end
    endfunction

    genvar b;
    generate
        for (b = 0; b < STRIPE_BYTES; b = b + 1) begin : gen_byte
            assign dout[b*8 +: 8] = gf_mul8(din[b*8 +: 8], COEF);
        end
    endgenerate
endmodule

// ---------------------------------------------------------------------------
// GF(2^8) Recovery Coefficient Generator (g^k, g^-k, and 256x8 GF inverse ROM)
// ---------------------------------------------------------------------------
module nvme_raid6_gf_ctrl (
    input  wire [3:0] fx,
    input  wire [3:0] fy,
    input  wire [2:0] rec_case, // 0:DD, 1:DP, 2:DQ, 3:PQ, 4:RMW
    output reg  [7:0] coef_p,
    output reg  [7:0] coef_a
);
    function [7:0] g_pow;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  g_pow = 8'h01;
                4'd1:  g_pow = 8'h02;
                4'd2:  g_pow = 8'h04;
                4'd3:  g_pow = 8'h08;
                4'd4:  g_pow = 8'h10;
                4'd5:  g_pow = 8'h20;
                4'd6:  g_pow = 8'h40;
                4'd7:  g_pow = 8'h80;
                4'd8:  g_pow = 8'h1D;
                4'd9:  g_pow = 8'h3A;
                4'd10: g_pow = 8'h74;
                4'd11: g_pow = 8'hE8;
                4'd12: g_pow = 8'hCD;
                4'd13: g_pow = 8'h87;
                4'd14: g_pow = 8'h13;
                4'd15: g_pow = 8'h26;
                default: g_pow = 8'h01;
            endcase
        end
    endfunction

    function [7:0] g_inv_pow;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  g_inv_pow = 8'h01;
                4'd1:  g_inv_pow = 8'h8E;
                4'd2:  g_inv_pow = 8'h47;
                4'd3:  g_inv_pow = 8'hAD;
                4'd4:  g_inv_pow = 8'hD8;
                4'd5:  g_inv_pow = 8'h6C;
                4'd6:  g_inv_pow = 8'h36;
                4'd7:  g_inv_pow = 8'h1B;
                4'd8:  g_inv_pow = 8'h83;
                4'd9:  g_inv_pow = 8'hCF;
                4'd10: g_inv_pow = 8'hE9;
                4'd11: g_inv_pow = 8'hFA;
                4'd12: g_inv_pow = 8'h7D;
                4'd13: g_inv_pow = 8'hB0;
                4'd14: g_inv_pow = 8'h58;
                4'd15: g_inv_pow = 8'h2C;
                default: g_inv_pow = 8'h01;
            endcase
        end
    endfunction

    function [7:0] gf_inv;
        input [7:0] v;
        begin
            case (v)
                8'h00: gf_inv = 8'h00; 8'h01: gf_inv = 8'h01; 8'h02: gf_inv = 8'h8E; 8'h03: gf_inv = 8'hF4;
                8'h04: gf_inv = 8'h47; 8'h05: gf_inv = 8'hA7; 8'h06: gf_inv = 8'h7A; 8'h07: gf_inv = 8'hBA;
                8'h08: gf_inv = 8'hAD; 8'h09: gf_inv = 8'h9D; 8'h0A: gf_inv = 8'hDD; 8'h0B: gf_inv = 8'h98;
                8'h0C: gf_inv = 8'h3D; 8'h0D: gf_inv = 8'hAA; 8'h0E: gf_inv = 8'h5D; 8'h0F: gf_inv = 8'h96;
                8'h10: gf_inv = 8'hD8; 8'h11: gf_inv = 8'h72; 8'h12: gf_inv = 8'hC0; 8'h13: gf_inv = 8'h58;
                8'h14: gf_inv = 8'hE0; 8'h15: gf_inv = 8'h3E; 8'h16: gf_inv = 8'h4C; 8'h17: gf_inv = 8'h66;
                8'h18: gf_inv = 8'h90; 8'h19: gf_inv = 8'hDE; 8'h1A: gf_inv = 8'h55; 8'h1B: gf_inv = 8'h80;
                8'h1C: gf_inv = 8'hA0; 8'h1D: gf_inv = 8'h83; 8'h1E: gf_inv = 8'h4B; 8'h1F: gf_inv = 8'h2A;
                8'h20: gf_inv = 8'h6C; 8'h21: gf_inv = 8'hED; 8'h22: gf_inv = 8'h39; 8'h23: gf_inv = 8'h51;
                8'h24: gf_inv = 8'h60; 8'h25: gf_inv = 8'h56; 8'h26: gf_inv = 8'h2C; 8'h27: gf_inv = 8'h8A;
                8'h28: gf_inv = 8'h70; 8'h29: gf_inv = 8'hD0; 8'h2A: gf_inv = 8'h1F; 8'h2B: gf_inv = 8'h4A;
                8'h2C: gf_inv = 8'h26; 8'h2D: gf_inv = 8'h8B; 8'h2E: gf_inv = 8'h33; 8'h2F: gf_inv = 8'h6E;
                8'h30: gf_inv = 8'h48; 8'h31: gf_inv = 8'h89; 8'h32: gf_inv = 8'h6F; 8'h33: gf_inv = 8'h2E;
                8'h34: gf_inv = 8'hA4; 8'h35: gf_inv = 8'hC3; 8'h36: gf_inv = 8'h40; 8'h37: gf_inv = 8'h5E;
                8'h38: gf_inv = 8'h50; 8'h39: gf_inv = 8'h22; 8'h3A: gf_inv = 8'hCF; 8'h3B: gf_inv = 8'hA9;
                8'h3C: gf_inv = 8'hAB; 8'h3D: gf_inv = 8'h0C; 8'h3E: gf_inv = 8'h15; 8'h3F: gf_inv = 8'hE1;
                8'h40: gf_inv = 8'h36; 8'h41: gf_inv = 8'h5F; 8'h42: gf_inv = 8'hF8; 8'h43: gf_inv = 8'hD5;
                8'h44: gf_inv = 8'h92; 8'h45: gf_inv = 8'h4E; 8'h46: gf_inv = 8'hA6; 8'h47: gf_inv = 8'h04;
                8'h48: gf_inv = 8'h30; 8'h49: gf_inv = 8'h88; 8'h4A: gf_inv = 8'h2B; 8'h4B: gf_inv = 8'h1E;
                8'h4C: gf_inv = 8'h16; 8'h4D: gf_inv = 8'h67; 8'h4E: gf_inv = 8'h45; 8'h4F: gf_inv = 8'h93;
                8'h50: gf_inv = 8'h38; 8'h51: gf_inv = 8'h23; 8'h52: gf_inv = 8'h68; 8'h53: gf_inv = 8'h8C;
                8'h54: gf_inv = 8'h81; 8'h55: gf_inv = 8'h1A; 8'h56: gf_inv = 8'h25; 8'h57: gf_inv = 8'h61;
                8'h58: gf_inv = 8'h13; 8'h59: gf_inv = 8'hC1; 8'h5A: gf_inv = 8'hCB; 8'h5B: gf_inv = 8'h63;
                8'h5C: gf_inv = 8'h97; 8'h5D: gf_inv = 8'h0E; 8'h5E: gf_inv = 8'h37; 8'h5F: gf_inv = 8'h41;
                8'h60: gf_inv = 8'h24; 8'h61: gf_inv = 8'h57; 8'h62: gf_inv = 8'hCA; 8'h63: gf_inv = 8'h5B;
                8'h64: gf_inv = 8'hB9; 8'h65: gf_inv = 8'hC4; 8'h66: gf_inv = 8'h17; 8'h67: gf_inv = 8'h4D;
                8'h68: gf_inv = 8'h52; 8'h69: gf_inv = 8'h8D; 8'h6A: gf_inv = 8'hEF; 8'h6B: gf_inv = 8'hB3;
                8'h6C: gf_inv = 8'h20; 8'h6D: gf_inv = 8'hEC; 8'h6E: gf_inv = 8'h2F; 8'h6F: gf_inv = 8'h32;
                8'h70: gf_inv = 8'h28; 8'h71: gf_inv = 8'hD1; 8'h72: gf_inv = 8'h11; 8'h73: gf_inv = 8'hD9;
                8'h74: gf_inv = 8'hE9; 8'h75: gf_inv = 8'hFB; 8'h76: gf_inv = 8'hDA; 8'h77: gf_inv = 8'h79;
                8'h78: gf_inv = 8'hDB; 8'h79: gf_inv = 8'h77; 8'h7A: gf_inv = 8'h06; 8'h7B: gf_inv = 8'hBB;
                8'h7C: gf_inv = 8'h84; 8'h7D: gf_inv = 8'hCD; 8'h7E: gf_inv = 8'hFE; 8'h7F: gf_inv = 8'hFC;
                8'h80: gf_inv = 8'h1B; 8'h81: gf_inv = 8'h54; 8'h82: gf_inv = 8'hA1; 8'h83: gf_inv = 8'h1D;
                8'h84: gf_inv = 8'h7C; 8'h85: gf_inv = 8'hCC; 8'h86: gf_inv = 8'hE4; 8'h87: gf_inv = 8'hB0;
                8'h88: gf_inv = 8'h49; 8'h89: gf_inv = 8'h31; 8'h8A: gf_inv = 8'h27; 8'h8B: gf_inv = 8'h2D;
                8'h8C: gf_inv = 8'h53; 8'h8D: gf_inv = 8'h69; 8'h8E: gf_inv = 8'h02; 8'h8F: gf_inv = 8'hF5;
                8'h90: gf_inv = 8'h18; 8'h91: gf_inv = 8'hDF; 8'h92: gf_inv = 8'h44; 8'h93: gf_inv = 8'h4F;
                8'h94: gf_inv = 8'h9B; 8'h95: gf_inv = 8'hBC; 8'h96: gf_inv = 8'h0F; 8'h97: gf_inv = 8'h5C;
                8'h98: gf_inv = 8'h0B; 8'h99: gf_inv = 8'hDC; 8'h9A: gf_inv = 8'hBD; 8'h9B: gf_inv = 8'h94;
                8'h9C: gf_inv = 8'hAC; 8'h9D: gf_inv = 8'h09; 8'h9E: gf_inv = 8'hC7; 8'h9F: gf_inv = 8'hA2;
                8'hA0: gf_inv = 8'h1C; 8'hA1: gf_inv = 8'h82; 8'hA2: gf_inv = 8'h9F; 8'hA3: gf_inv = 8'hC6;
                8'hA4: gf_inv = 8'h34; 8'hA5: gf_inv = 8'hC2; 8'hA6: gf_inv = 8'h46; 8'hA7: gf_inv = 8'h05;
                8'hA8: gf_inv = 8'hCE; 8'hA9: gf_inv = 8'h3B; 8'hAA: gf_inv = 8'h0D; 8'hAB: gf_inv = 8'h3C;
                8'hAC: gf_inv = 8'h9C; 8'hAD: gf_inv = 8'h08; 8'hAE: gf_inv = 8'hBE; 8'hAF: gf_inv = 8'hB7;
                8'hB0: gf_inv = 8'h87; 8'hB1: gf_inv = 8'hE5; 8'hB2: gf_inv = 8'hEE; 8'hB3: gf_inv = 8'h6B;
                8'hB4: gf_inv = 8'hEB; 8'hB5: gf_inv = 8'hF2; 8'hB6: gf_inv = 8'hBF; 8'hB7: gf_inv = 8'hAF;
                8'hB8: gf_inv = 8'hC5; 8'hB9: gf_inv = 8'h64; 8'hBA: gf_inv = 8'h07; 8'hBB: gf_inv = 8'h7B;
                8'hBC: gf_inv = 8'h95; 8'hBD: gf_inv = 8'h9A; 8'hBE: gf_inv = 8'hAE; 8'hBF: gf_inv = 8'hB6;
                8'hC0: gf_inv = 8'h12; 8'hC1: gf_inv = 8'h59; 8'hC2: gf_inv = 8'hA5; 8'hC3: gf_inv = 8'h35;
                8'hC4: gf_inv = 8'h65; 8'hC5: gf_inv = 8'hB8; 8'hC6: gf_inv = 8'hA3; 8'hC7: gf_inv = 8'h9E;
                8'hC8: gf_inv = 8'hD2; 8'hC9: gf_inv = 8'hF7; 8'hCA: gf_inv = 8'h62; 8'hCB: gf_inv = 8'h5A;
                8'hCC: gf_inv = 8'h85; 8'hCD: gf_inv = 8'h7D; 8'hCE: gf_inv = 8'hA8; 8'hCF: gf_inv = 8'h3A;
                8'hD0: gf_inv = 8'h29; 8'hD1: gf_inv = 8'h71; 8'hD2: gf_inv = 8'hC8; 8'hD3: gf_inv = 8'hF6;
                8'hD4: gf_inv = 8'hF9; 8'hD5: gf_inv = 8'h43; 8'hD6: gf_inv = 8'hD7; 8'hD7: gf_inv = 8'hD6;
                8'hD8: gf_inv = 8'h10; 8'hD9: gf_inv = 8'h73; 8'hDA: gf_inv = 8'h76; 8'hDB: gf_inv = 8'h78;
                8'hDC: gf_inv = 8'h99; 8'hDD: gf_inv = 8'h0A; 8'hDE: gf_inv = 8'h19; 8'hDF: gf_inv = 8'h91;
                8'hE0: gf_inv = 8'h14; 8'hE1: gf_inv = 8'h3F; 8'hE2: gf_inv = 8'hE6; 8'hE3: gf_inv = 8'hF0;
                8'hE4: gf_inv = 8'h86; 8'hE5: gf_inv = 8'hB1; 8'hE6: gf_inv = 8'hE2; 8'hE7: gf_inv = 8'hF1;
                8'hE8: gf_inv = 8'hFA; 8'hE9: gf_inv = 8'h74; 8'hEA: gf_inv = 8'hF3; 8'hEB: gf_inv = 8'hB4;
                8'hEC: gf_inv = 8'h6D; 8'hED: gf_inv = 8'h21; 8'hEE: gf_inv = 8'hB2; 8'hEF: gf_inv = 8'h6A;
                8'hF0: gf_inv = 8'hE3; 8'hF1: gf_inv = 8'hE7; 8'hF2: gf_inv = 8'hB5; 8'hF3: gf_inv = 8'hEA;
                8'hF4: gf_inv = 8'h03; 8'hF5: gf_inv = 8'h8F; 8'hF6: gf_inv = 8'hD3; 8'hF7: gf_inv = 8'hC9;
                8'hF8: gf_inv = 8'h42; 8'hF9: gf_inv = 8'hD4; 8'hFA: gf_inv = 8'hE8; 8'hFB: gf_inv = 8'h75;
                8'hFC: gf_inv = 8'h7F; 8'hFD: gf_inv = 8'hFF; 8'hFE: gf_inv = 8'h7E; 8'hFF: gf_inv = 8'hFD;
                default: gf_inv = 8'h00;
            endcase
        end
    endfunction

    wire [7:0] gx = g_pow(fx);
    wire [7:0] gy = g_pow(fy);
    wire [7:0] gx_xor_gy = gx ^ gy;
    wire [7:0] inv_diff  = gf_inv(gx_xor_gy);
    wire [7:0] gx_inv    = g_inv_pow(fx);

    always @(*) begin
        coef_p = 8'h00;
        coef_a = 8'h01;
        case (rec_case)
            3'd0: begin // Both data drives (fx, fy)
                coef_p = gx;
                coef_a = inv_diff;
            end
            3'd1: begin // Data drive fx + P
                coef_p = 8'h00;
                coef_a = gx_inv;
            end
            3'd2: begin // Data drive fx + Q
                coef_p = gx;
                coef_a = 8'h01;
            end
            3'd3: begin // P + Q
                coef_p = 8'h00;
                coef_a = 8'h01;
            end
            3'd4: begin // Partial-stripe RMW on drive fx
                coef_p = gx;
                coef_a = 8'h01;
            end
            default: begin
                coef_p = 8'h00;
                coef_a = 8'h01;
            end
        endcase
    end
endmodule

// ---------------------------------------------------------------------------
// Pipelined 18-Drive P+Q Reed-Solomon Tree & Single-Drive Silent-Error Locator
//  - Latency to (p_syn, q_syn): 2 cycles
//  - Latency to (p_err, q_err, loc_match): 3 cycles
// ---------------------------------------------------------------------------
module nvme_raid6_pq_tree #(
    parameter N_DATA       = 16,
    parameter STRIPE_BYTES = 64,
    parameter N_DRIVES     = N_DATA + 2,
    parameter STRIPE_BITS  = STRIPE_BYTES * 8
) (
    input  wire                          clk,
    input  wire                          rst,
    input  wire [N_DRIVES*STRIPE_BITS-1:0] all_data,
    input  wire [N_DRIVES-1:0]           drive_mask,
    output reg  [STRIPE_BITS-1:0]        p_syn,
    output reg  [STRIPE_BITS-1:0]        q_syn,
    output reg                           p_err,
    output reg                           q_err,
    output reg  [N_DATA-1:0]             loc_match
);
    localparam [16*8-1:0] G_POW_TABLE = {
        8'h26, 8'h13, 8'h87, 8'hCD, 8'hE8, 8'h74, 8'h3A, 8'h1D,
        8'h80, 8'h40, 8'h20, 8'h10, 8'h08, 8'h04, 8'h02, 8'h01
    };

    // Masked drive slices and constant g^i-scaled Q terms
    wire [STRIPE_BITS-1:0] md [0:N_DRIVES-1];
    wire [STRIPE_BITS-1:0] qd [0:N_DATA-1];
    wire [STRIPE_BITS-1:0] loc_scaled [0:N_DATA-1];

    genvar gi;
    generate
        for (gi = 0; gi < N_DRIVES; gi = gi + 1) begin : gen_mask
            assign md[gi] = drive_mask[gi] ? all_data[gi*STRIPE_BITS +: STRIPE_BITS] : {STRIPE_BITS{1'b0}};
        end
        for (gi = 0; gi < N_DATA; gi = gi + 1) begin : gen_qmul
            localparam [7:0] G_COEF = G_POW_TABLE[gi*8 +: 8];
            nvme_raid6_gf_mul_const_blk #(
                .COEF         (G_COEF),
                .STRIPE_BYTES (STRIPE_BYTES)
            ) u_q_scale (
                .din  (md[gi]),
                .dout (qd[gi])
            );

            // Single-drive silent corruption locator: check g^i * P_syn == Q_syn
            nvme_raid6_gf_mul_const_blk #(
                .COEF         (G_COEF),
                .STRIPE_BYTES (STRIPE_BYTES)
            ) u_loc_scale (
                .din  (p_syn),
                .dout (loc_scaled[gi])
            );
        end
    endgenerate

    // Stage 1: 6 groups of 3-way partial XORs for P (18 drives) and Q (16 data + Q)
    reg [STRIPE_BITS-1:0] p_grp0, p_grp1, p_grp2, p_grp3, p_grp4, p_grp5;
    reg [STRIPE_BITS-1:0] q_grp0, q_grp1, q_grp2, q_grp3, q_grp4, q_grp5;

    integer li;
    always @(posedge clk) begin
        if (rst) begin
            p_grp0    <= {STRIPE_BITS{1'b0}};
            p_grp1    <= {STRIPE_BITS{1'b0}};
            p_grp2    <= {STRIPE_BITS{1'b0}};
            p_grp3    <= {STRIPE_BITS{1'b0}};
            p_grp4    <= {STRIPE_BITS{1'b0}};
            p_grp5    <= {STRIPE_BITS{1'b0}};
            q_grp0    <= {STRIPE_BITS{1'b0}};
            q_grp1    <= {STRIPE_BITS{1'b0}};
            q_grp2    <= {STRIPE_BITS{1'b0}};
            q_grp3    <= {STRIPE_BITS{1'b0}};
            q_grp4    <= {STRIPE_BITS{1'b0}};
            q_grp5    <= {STRIPE_BITS{1'b0}};
            p_syn     <= {STRIPE_BITS{1'b0}};
            q_syn     <= {STRIPE_BITS{1'b0}};
            p_err     <= 1'b0;
            q_err     <= 1'b0;
            loc_match <= {N_DATA{1'b0}};
        end else begin
            // Stage 1: 3-way partial sums
            p_grp0 <= md[ 0] ^ md[ 1] ^ md[ 2];
            p_grp1 <= md[ 3] ^ md[ 4] ^ md[ 5];
            p_grp2 <= md[ 6] ^ md[ 7] ^ md[ 8];
            p_grp3 <= md[ 9] ^ md[10] ^ md[11];
            p_grp4 <= md[12] ^ md[13] ^ md[14];
            p_grp5 <= md[15] ^ md[16];

            q_grp0 <= qd[ 0] ^ qd[ 1] ^ qd[ 2];
            q_grp1 <= qd[ 3] ^ qd[ 4] ^ qd[ 5];
            q_grp2 <= qd[ 6] ^ qd[ 7] ^ qd[ 8];
            q_grp3 <= qd[ 9] ^ qd[10] ^ qd[11];
            q_grp4 <= qd[12] ^ qd[13] ^ qd[14];
            q_grp5 <= qd[15] ^ md[17];

            // Stage 2: 6-way final syndrome/parity XOR (single 6-LUT level)
            p_syn <= p_grp0 ^ p_grp1 ^ p_grp2 ^ p_grp3 ^ p_grp4 ^ p_grp5;
            q_syn <= q_grp0 ^ q_grp1 ^ q_grp2 ^ q_grp3 ^ q_grp4 ^ q_grp5;

            // Stage 3: Zero-syndrome detection & parallel 16-drive silent-error locator
            p_err <= (p_syn != {STRIPE_BITS{1'b0}});
            q_err <= (q_syn != {STRIPE_BITS{1'b0}});
            for (li = 0; li < N_DATA; li = li + 1) begin
                loc_match[li] <= (loc_scaled[li] == q_syn);
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------
// 2-Stage Pipelined 64-Byte Parallel GF(2^8) Degraded Recovery & RMW Engine
//  - Stage 1: s1_q = q_in ^ (coef_p * p_in)  [64 parallel GF(2^8) multipliers]
//  - Stage 2: prod2 = coef_a * s1_q          [64 parallel GF(2^8) multipliers]
//             selects (rec_a, rec_b) according to rec_mode.
// ---------------------------------------------------------------------------
module nvme_raid6_recover_pipe #(
    parameter STRIPE_BYTES = 64,
    parameter STRIPE_BITS  = STRIPE_BYTES * 8
) (
    input  wire                   clk,
    input  wire                   rst,
    input  wire [STRIPE_BITS-1:0] p_in,
    input  wire [STRIPE_BITS-1:0] q_in,
    input  wire [STRIPE_BITS-1:0] rmw_p_in,
    input  wire [7:0]             coef_p,
    input  wire [7:0]             coef_a,
    input  wire [2:0]             rec_mode,
    output reg  [STRIPE_BITS-1:0] rec_a,
    output reg  [STRIPE_BITS-1:0] rec_b
);
    localparam [2:0]
        RMODE_ENC_PQ  = 3'd0, // rec_a = P, rec_b = Q
        RMODE_REC1_P  = 3'd1, // rec_a = P_syn (D_x or P)
        RMODE_REC1_Q  = 3'd2, // rec_a = Q_syn (Q)
        RMODE_REC2_DD = 3'd3, // Case 1: rec_a = D_fx = P_xy ^ D_fy, rec_b = D_fy = prod2
        RMODE_REC2_DP = 3'd4, // Case 2: rec_a = D_fx = prod2,        rec_b = P = P_part ^ D_fx
        RMODE_REC2_DQ = 3'd5, // Case 3: rec_a = D_fx = s1_p,         rec_b = Q = s1_q
        RMODE_RMW     = 3'd6; // RMW:    rec_a = P' = s1_rmw_p,       rec_b = Q' = s1_q

    wire [STRIPE_BITS-1:0] prod1;
    wire [STRIPE_BITS-1:0] prod2;

    reg  [STRIPE_BITS-1:0] s1_p;
    reg  [STRIPE_BITS-1:0] s1_q;
    reg  [STRIPE_BITS-1:0] s1_rmw_p;
    reg  [7:0]             s1_coef_a;
    reg  [2:0]             s1_mode;

    function [7:0] gf_mul8;
        input [7:0] a;
        input [7:0] b;
        reg [14:0] p;
        begin
            p[ 0] = (a[0] & b[0]);
            p[ 1] = (a[0] & b[1]) ^ (a[1] & b[0]);
            p[ 2] = (a[0] & b[2]) ^ (a[1] & b[1]) ^ (a[2] & b[0]);
            p[ 3] = (a[0] & b[3]) ^ (a[1] & b[2]) ^ (a[2] & b[1]) ^ (a[3] & b[0]);
            p[ 4] = (a[0] & b[4]) ^ (a[1] & b[3]) ^ (a[2] & b[2]) ^ (a[3] & b[1]) ^ (a[4] & b[0]);
            p[ 5] = (a[0] & b[5]) ^ (a[1] & b[4]) ^ (a[2] & b[3]) ^ (a[3] & b[2]) ^ (a[4] & b[1]) ^ (a[5] & b[0]);
            p[ 6] = (a[0] & b[6]) ^ (a[1] & b[5]) ^ (a[2] & b[4]) ^ (a[3] & b[3]) ^ (a[4] & b[2]) ^ (a[5] & b[1]) ^ (a[6] & b[0]);
            p[ 7] = (a[0] & b[7]) ^ (a[1] & b[6]) ^ (a[2] & b[5]) ^ (a[3] & b[4]) ^ (a[4] & b[3]) ^ (a[5] & b[2]) ^ (a[6] & b[1]) ^ (a[7] & b[0]);
            p[ 8] = (a[1] & b[7]) ^ (a[2] & b[6]) ^ (a[3] & b[5]) ^ (a[4] & b[4]) ^ (a[5] & b[3]) ^ (a[6] & b[2]) ^ (a[7] & b[1]);
            p[ 9] = (a[2] & b[7]) ^ (a[3] & b[6]) ^ (a[4] & b[5]) ^ (a[5] & b[4]) ^ (a[6] & b[3]) ^ (a[7] & b[2]);
            p[10] = (a[3] & b[7]) ^ (a[4] & b[6]) ^ (a[5] & b[5]) ^ (a[6] & b[4]) ^ (a[7] & b[3]);
            p[11] = (a[4] & b[7]) ^ (a[5] & b[6]) ^ (a[6] & b[5]) ^ (a[7] & b[4]);
            p[12] = (a[5] & b[7]) ^ (a[6] & b[6]) ^ (a[7] & b[5]);
            p[13] = (a[6] & b[7]) ^ (a[7] & b[6]);
            p[14] = (a[7] & b[7]);

            gf_mul8[0] = p[0] ^ p[ 8] ^ p[12] ^ p[13] ^ p[14];
            gf_mul8[1] = p[1] ^ p[ 9] ^ p[13] ^ p[14];
            gf_mul8[2] = p[2] ^ p[ 8] ^ p[10] ^ p[12] ^ p[13];
            gf_mul8[3] = p[3] ^ p[ 8] ^ p[ 9] ^ p[11] ^ p[12];
            gf_mul8[4] = p[4] ^ p[ 8] ^ p[ 9] ^ p[10] ^ p[14];
            gf_mul8[5] = p[5] ^ p[ 9] ^ p[10] ^ p[11];
            gf_mul8[6] = p[6] ^ p[10] ^ p[11] ^ p[12];
            gf_mul8[7] = p[7] ^ p[11] ^ p[12] ^ p[13];
        end
    endfunction

    genvar b;
    generate
        for (b = 0; b < STRIPE_BYTES; b = b + 1) begin : gen_gf_lane
            assign prod1[b*8 +: 8] = gf_mul8(p_in[b*8 +: 8], coef_p);
            assign prod2[b*8 +: 8] = gf_mul8(s1_q[b*8 +: 8], s1_coef_a);
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            s1_p      <= {STRIPE_BITS{1'b0}};
            s1_q      <= {STRIPE_BITS{1'b0}};
            s1_rmw_p  <= {STRIPE_BITS{1'b0}};
            s1_coef_a <= 8'h01;
            s1_mode   <= RMODE_ENC_PQ;
            rec_a     <= {STRIPE_BITS{1'b0}};
            rec_b     <= {STRIPE_BITS{1'b0}};
        end else begin
            // Stage 1
            s1_p      <= p_in;
            s1_q      <= q_in ^ prod1;
            s1_rmw_p  <= rmw_p_in;
            s1_coef_a <= coef_a;
            s1_mode   <= rec_mode;

            // Stage 2
            case (s1_mode)
                RMODE_ENC_PQ: begin
                    rec_a <= s1_p;
                    rec_b <= s1_q;
                end
                RMODE_REC1_P: begin
                    rec_a <= s1_p;
                    rec_b <= {STRIPE_BITS{1'b0}};
                end
                RMODE_REC1_Q: begin
                    rec_a <= s1_q;
                    rec_b <= {STRIPE_BITS{1'b0}};
                end
                RMODE_REC2_DD: begin
                    rec_a <= s1_p ^ prod2;
                    rec_b <= prod2;
                end
                RMODE_REC2_DP: begin
                    rec_a <= prod2;
                    rec_b <= s1_p ^ prod2;
                end
                RMODE_REC2_DQ: begin
                    rec_a <= s1_p;
                    rec_b <= s1_q;
                end
                RMODE_RMW: begin
                    rec_a <= s1_rmw_p;
                    rec_b <= s1_q;
                end
                default: begin
                    rec_a <= s1_p;
                    rec_b <= s1_q;
                end
            endcase
        end
    end
endmodule

// ---------------------------------------------------------------------------
// Top-Level Module: nvme_raid6_ctrl
// ---------------------------------------------------------------------------
module nvme_raid6_ctrl #(
    parameter N_DATA        = 16,
    parameter STRIPE_BYTES  = 64,
    parameter CACHE_LINES   = 256,
    parameter STRIPE_ADDR_W = 8
) (
    input  wire                     clk,
    input  wire                     rst,

    // Command channel
    input  wire                     cmd_valid,
    output wire                     cmd_ready,
    input  wire [2:0]               cmd_op,
    input  wire [STRIPE_ADDR_W-1:0] cmd_stripe,
    input  wire [4:0]               cmd_drive,
    input  wire [4:0]               cmd_fail_x,
    input  wire [4:0]               cmd_fail_y,

    // 64-bit host write stream (8 beats = 64 bytes per drive stripe chunk)
    input  wire [63:0]              wdata,
    input  wire                     wvalid,
    input  wire                     wlast,

    // 64-bit host read stream (8 beats = 64 bytes per drive stripe chunk)
    output reg  [63:0]              rdata,
    output reg                      rvalid,
    output reg                      rlast,

    // Completion status, silent-error located drive ID, & per-drive DIF error mask
    output reg                      resp_valid,
    output reg  [N_DATA+1:0]        crc_err_mask,
    output reg  [4:0]               loc_drive_id,
    output reg  [7:0]               status
);
    localparam N_DRIVES    = N_DATA + 2;          // 18 (0..15 data, 16=P, 17=Q)
    localparam STRIPE_BITS = STRIPE_BYTES * 8;    // 512
    localparam DIF_BITS    = 64;                  // {RefTag[15:0], AppTag[15:0], CRC32C[31:0]}
    localparam [15:0] DIF_APP_TAG = 16'h4E56;     // "NV" NVMe RAID-6 namespace tag

    // Command opcodes
    localparam [2:0]
        OP_WRITE_DRIVE   = 3'd0,
        OP_ENCODE_PQ     = 3'd1,
        OP_VERIFY_STRIPE = 3'd2,
        OP_RECOVER_1     = 3'd3,
        OP_RECOVER_2     = 3'd4,
        OP_READ_DRIVE    = 3'd5,
        OP_WRITE_BAD_CRC = 3'd6,
        OP_RMW_UPDATE    = 3'd7;

    // Recovery pipe modes
    localparam [2:0]
        RMODE_ENC_PQ  = 3'd0,
        RMODE_REC1_P  = 3'd1,
        RMODE_REC1_Q  = 3'd2,
        RMODE_REC2_DD = 3'd3,
        RMODE_REC2_DP = 3'd4,
        RMODE_REC2_DQ = 3'd5,
        RMODE_RMW     = 3'd6;

    // Controller FSM states
    localparam [3:0]
        S_IDLE      = 4'd0,
        S_WR_STREAM = 4'd1,
        S_WR_COMMIT = 4'd2,
        S_BRAM_RD   = 4'd3,
        S_PIPE_1    = 4'd4,
        S_PIPE_2    = 4'd5,
        S_PIPE_3    = 4'd6,
        S_VFY_DONE  = 4'd7,
        S_RMW_PREP  = 4'd8,
        S_REC_1     = 4'd9,
        S_REC_2     = 4'd10,
        S_GCRC_1    = 4'd11,
        S_GCRC_2    = 4'd12,
        S_GCRC_3    = 4'd13,
        S_WRITEBACK = 4'd14,
        S_RD_STREAM = 4'd15;

    reg [3:0]               state;
    reg                     rd_sub_done; // 0: latch/stream beats, 1: finalize status

    // Latched command parameters
    reg [2:0]               cur_op;
    reg [STRIPE_ADDR_W-1:0] cur_stripe;
    reg [4:0]               cur_drive;
    reg [4:0]               cur_fx;
    reg [4:0]               cur_fy;
    reg [2:0]               cur_rec_mode;
    reg [2:0]               cur_gf_case;
    reg [N_DRIVES-1:0]      cur_drive_mask;

    // Per-stripe metadata bitmaps
    reg [CACHE_LINES-1:0]   stripe_dirty;
    reg [CACHE_LINES-1:0]   stripe_valid;

    // Streaming write buffer & CRC-32C state
    reg [STRIPE_BITS-1:0]   wbuf;
    reg [2:0]               w_beat;
    reg [31:0]              w_crc;
    wire [31:0]             w_crc_next;
    wire [31:0]             w_crc_final = ~w_crc;

    nvme_raid6_crc32c_64 u_w_crc (
        .crc_in  (w_crc),
        .data_in (wdata),
        .crc_out (w_crc_next)
    );

    // Streaming read buffer & CRC-32C state
    reg [STRIPE_BITS-1:0]   rbuf;
    reg [DIF_BITS-1:0]      rdif_reg;
    reg [2:0]               r_beat;
    reg [31:0]              r_crc;
    reg [63:0]              r_word;
    wire [31:0]             r_crc_next;

    always @(*) begin
        case (r_beat)
            3'd0: r_word = rbuf[ 63:  0];
            3'd1: r_word = rbuf[127: 64];
            3'd2: r_word = rbuf[191:128];
            3'd3: r_word = rbuf[255:192];
            3'd4: r_word = rbuf[319:256];
            3'd5: r_word = rbuf[383:320];
            3'd6: r_word = rbuf[447:384];
            3'd7: r_word = rbuf[511:448];
            default: r_word = 64'd0;
        endcase
    end

    nvme_raid6_crc32c_64 u_r_crc (
        .crc_in  (r_crc),
        .data_in (r_word),
        .crc_out (r_crc_next)
    );

    // -----------------------------------------------------------------------
    // 18 Banked Synchronous BRAMs (Data + 64-bit T10-DIF Protection Info)
    // -----------------------------------------------------------------------
    wire [N_DRIVES*STRIPE_BITS-1:0] bram_rdata_flat;
    wire [N_DRIVES*DIF_BITS-1:0]    bram_rdif_flat;
    wire                            bram_re = (state == S_BRAM_RD);

    // Writeback routing signals
    reg  [4:0]             dest_a;
    reg  [4:0]             dest_b;
    reg                    we_a_en;
    reg                    we_b_en;
    reg                    we_w_en;

    wire [STRIPE_BITS-1:0] rec_a;
    wire [STRIPE_BITS-1:0] rec_b;
    wire [31:0]            gen_crc_a;
    wire [31:0]            gen_crc_b;

    wire [31:0]            w_guard_tag = (cur_op == OP_WRITE_BAD_CRC) ? (~w_crc_final) : w_crc_final;
    wire [DIF_BITS-1:0]    dif_w = {3'b000, cur_drive, cur_stripe, DIF_APP_TAG, w_guard_tag};
    wire [DIF_BITS-1:0]    dif_a = {3'b000, dest_a,    cur_stripe, DIF_APP_TAG, gen_crc_a};
    wire [DIF_BITS-1:0]    dif_b = {3'b000, dest_b,    cur_stripe, DIF_APP_TAG, gen_crc_b};

    always @(*) begin
        dest_a  = 5'd16;
        dest_b  = 5'd17;
        we_a_en = 1'b0;
        we_b_en = 1'b0;
        we_w_en = 1'b0;
        if (state == S_WR_COMMIT) begin
            we_w_en = 1'b1;
        end else if (state == S_WRITEBACK) begin
            case (cur_op)
                OP_ENCODE_PQ: begin
                    dest_a  = 5'd16;
                    dest_b  = 5'd17;
                    we_a_en = 1'b1;
                    we_b_en = 1'b1;
                end
                OP_RECOVER_1: begin
                    dest_a  = cur_fx;
                    we_a_en = 1'b1;
                end
                OP_RECOVER_2: begin
                    dest_a  = cur_fx;
                    dest_b  = cur_fy;
                    we_a_en = 1'b1;
                    we_b_en = 1'b1;
                end
                OP_RMW_UPDATE: begin
                    dest_a  = 5'd16;
                    dest_b  = 5'd17;
                    we_w_en = 1'b1;
                    we_a_en = 1'b1;
                    we_b_en = 1'b1;
                end
                default: begin
                    we_a_en = 1'b0;
                    we_b_en = 1'b0;
                    we_w_en = 1'b0;
                end
            endcase
        end
    end

    genvar gd;
    generate
        for (gd = 0; gd < N_DRIVES; gd = gd + 1) begin : gen_drive_bank
            localparam [4:0] DRV_ID = gd;
            wire sel_w = we_w_en && (cur_drive == DRV_ID);
            wire sel_a = we_a_en && (dest_a == DRV_ID);
            wire sel_b = we_b_en && (dest_b == DRV_ID);
            wire bank_we = sel_w | sel_a | sel_b;

            wire [STRIPE_BITS-1:0] bank_wdata = sel_w ? wbuf  : (sel_a ? rec_a : rec_b);
            wire [DIF_BITS-1:0]    bank_wdif  = sel_w ? dif_w : (sel_a ? dif_a : dif_b);

            nvme_raid6_drive_bank #(
                .STRIPE_BITS (STRIPE_BITS),
                .DIF_BITS    (DIF_BITS),
                .CACHE_LINES (CACHE_LINES),
                .ADDR_W      (STRIPE_ADDR_W)
            ) u_bank (
                .clk   (clk),
                .we    (bank_we),
                .waddr (cur_stripe),
                .wdata (bank_wdata),
                .wdif  (bank_wdif),
                .re    (bram_re),
                .raddr (cur_stripe),
                .rdata (bram_rdata_flat[gd*STRIPE_BITS +: STRIPE_BITS]),
                .rdif  (bram_rdif_flat[gd*DIF_BITS +: DIF_BITS])
            );
        end
    endgenerate

    // -----------------------------------------------------------------------
    // 18 Parallel 512-bit T10-DIF CRC-32C Verification Pipelines
    // -----------------------------------------------------------------------
    wire [N_DRIVES-1:0]    vfy_err_vec;

    generate
        for (gd = 0; gd < N_DRIVES; gd = gd + 1) begin : gen_vfy_crc
            localparam [4:0] DRV_ID = gd;
            wire [STRIPE_BITS-1:0] d_blk   = bram_rdata_flat[gd*STRIPE_BITS +: STRIPE_BITS];
            wire [DIF_BITS-1:0]    dif_blk = bram_rdif_flat[gd*DIF_BITS +: DIF_BITS];
            wire [31:0]            calc_crc;

            nvme_raid6_crc32c_512_pipe u_vfy_crc (
                .clk     (clk),
                .rst     (rst),
                .data_in (d_blk),
                .crc_out (calc_crc)
            );

            wire [DIF_BITS-1:0] exp_dif = {3'b000, DRV_ID, cur_stripe, DIF_APP_TAG, calc_crc};
            assign vfy_err_vec[gd] = (dif_blk != exp_dif);
        end
    endgenerate

    // -----------------------------------------------------------------------
    // 18:1 Drive Readout Mux (used by OP_READ_DRIVE and OP_RMW_UPDATE)
    // -----------------------------------------------------------------------
    reg [STRIPE_BITS-1:0] sel_drive_data;
    reg [DIF_BITS-1:0]    sel_drive_dif;

    always @(*) begin
        case (cur_drive)
            5'd0:  begin sel_drive_data = bram_rdata_flat[ 0*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 0*DIF_BITS +: DIF_BITS]; end
            5'd1:  begin sel_drive_data = bram_rdata_flat[ 1*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 1*DIF_BITS +: DIF_BITS]; end
            5'd2:  begin sel_drive_data = bram_rdata_flat[ 2*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 2*DIF_BITS +: DIF_BITS]; end
            5'd3:  begin sel_drive_data = bram_rdata_flat[ 3*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 3*DIF_BITS +: DIF_BITS]; end
            5'd4:  begin sel_drive_data = bram_rdata_flat[ 4*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 4*DIF_BITS +: DIF_BITS]; end
            5'd5:  begin sel_drive_data = bram_rdata_flat[ 5*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 5*DIF_BITS +: DIF_BITS]; end
            5'd6:  begin sel_drive_data = bram_rdata_flat[ 6*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 6*DIF_BITS +: DIF_BITS]; end
            5'd7:  begin sel_drive_data = bram_rdata_flat[ 7*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 7*DIF_BITS +: DIF_BITS]; end
            5'd8:  begin sel_drive_data = bram_rdata_flat[ 8*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 8*DIF_BITS +: DIF_BITS]; end
            5'd9:  begin sel_drive_data = bram_rdata_flat[ 9*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[ 9*DIF_BITS +: DIF_BITS]; end
            5'd10: begin sel_drive_data = bram_rdata_flat[10*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[10*DIF_BITS +: DIF_BITS]; end
            5'd11: begin sel_drive_data = bram_rdata_flat[11*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[11*DIF_BITS +: DIF_BITS]; end
            5'd12: begin sel_drive_data = bram_rdata_flat[12*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[12*DIF_BITS +: DIF_BITS]; end
            5'd13: begin sel_drive_data = bram_rdata_flat[13*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[13*DIF_BITS +: DIF_BITS]; end
            5'd14: begin sel_drive_data = bram_rdata_flat[14*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[14*DIF_BITS +: DIF_BITS]; end
            5'd15: begin sel_drive_data = bram_rdata_flat[15*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[15*DIF_BITS +: DIF_BITS]; end
            5'd16: begin sel_drive_data = bram_rdata_flat[16*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[16*DIF_BITS +: DIF_BITS]; end
            5'd17: begin sel_drive_data = bram_rdata_flat[17*STRIPE_BITS +: STRIPE_BITS]; sel_drive_dif = bram_rdif_flat[17*DIF_BITS +: DIF_BITS]; end
            default: begin sel_drive_data = {STRIPE_BITS{1'b0}}; sel_drive_dif = {DIF_BITS{1'b0}}; end
        endcase
    end

    // -----------------------------------------------------------------------
    // Pipelined P+Q Reed-Solomon Tree + Single-Drive Silent-Error Locator
    // -----------------------------------------------------------------------
    wire [STRIPE_BITS-1:0] p_syn;
    wire [STRIPE_BITS-1:0] q_syn;
    wire                   p_err;
    wire                   q_err;
    wire [N_DATA-1:0]      loc_match;

    nvme_raid6_pq_tree #(
        .N_DATA       (N_DATA),
        .STRIPE_BYTES (STRIPE_BYTES)
    ) u_pq_tree (
        .clk        (clk),
        .rst        (rst),
        .all_data   (bram_rdata_flat),
        .drive_mask (cur_drive_mask),
        .p_syn      (p_syn),
        .q_syn      (q_syn),
        .p_err      (p_err),
        .q_err      (q_err),
        .loc_match  (loc_match)
    );

    // -----------------------------------------------------------------------
    // GF(2^8) Coefficient Lookup & Registered Pipeline Staging for Recovery/RMW
    // -----------------------------------------------------------------------
    wire [3:0] gf_fx_idx = (cur_op == OP_RMW_UPDATE) ? cur_drive[3:0] : cur_fx[3:0];
    wire [7:0] gf_coef_p_comb;
    wire [7:0] gf_coef_a_comb;
    reg  [7:0] coef_p_reg;
    reg  [7:0] coef_a_reg;

    nvme_raid6_gf_ctrl u_gf_ctrl (
        .fx       (gf_fx_idx),
        .fy       (cur_fy[3:0]),
        .rec_case (cur_gf_case),
        .coef_p   (gf_coef_p_comb),
        .coef_a   (gf_coef_a_comb)
    );

    // Partial-stripe RMW staging registers
    reg [STRIPE_BITS-1:0] rmw_delta;
    reg [STRIPE_BITS-1:0] rmw_p_new;
    reg [STRIPE_BITS-1:0] rmw_old_q;

    wire use_rmw_in = (cur_op == OP_RMW_UPDATE);
    wire [STRIPE_BITS-1:0] rec_p_in = use_rmw_in ? rmw_delta : p_syn;
    wire [STRIPE_BITS-1:0] rec_q_in = use_rmw_in ? rmw_old_q : q_syn;

    nvme_raid6_recover_pipe #(
        .STRIPE_BYTES (STRIPE_BYTES)
    ) u_recover_pipe (
        .clk      (clk),
        .rst      (rst),
        .p_in     (rec_p_in),
        .q_in     (rec_q_in),
        .rmw_p_in (rmw_p_new),
        .coef_p   (coef_p_reg),
        .coef_a   (coef_a_reg),
        .rec_mode (cur_rec_mode),
        .rec_a    (rec_a),
        .rec_b    (rec_b)
    );

    // 2 Parallel 512-bit CRC-32C Generation Engines for newly computed rec_a / rec_b
    nvme_raid6_crc32c_512_pipe u_gen_crc_a (
        .clk     (clk),
        .rst     (rst),
        .data_in (rec_a),
        .crc_out (gen_crc_a)
    );

    nvme_raid6_crc32c_512_pipe u_gen_crc_b (
        .clk     (clk),
        .rst     (rst),
        .data_in (rec_b),
        .crc_out (gen_crc_b)
    );

    // -----------------------------------------------------------------------
    // Command Validation & Sorting Helpers (Combinational)
    // -----------------------------------------------------------------------
    wire [4:0] sorted_fx = (cmd_fail_x < cmd_fail_y) ? cmd_fail_x : cmd_fail_y;
    wire [4:0] sorted_fy = (cmd_fail_x < cmd_fail_y) ? cmd_fail_y : cmd_fail_x;

    reg cmd_invalid;
    always @(*) begin
        cmd_invalid = 1'b0;
        case (cmd_op)
            OP_WRITE_DRIVE,
            OP_WRITE_BAD_CRC,
            OP_READ_DRIVE: begin
                if (cmd_drive >= 5'd18) cmd_invalid = 1'b1;
            end
            OP_RMW_UPDATE: begin
                if ((cmd_drive >= 5'd16) || (!stripe_valid[cmd_stripe])) cmd_invalid = 1'b1;
            end
            OP_RECOVER_1: begin
                if ((cmd_fail_x >= 5'd18) || (!stripe_valid[cmd_stripe]))
                    cmd_invalid = 1'b1;
            end
            OP_RECOVER_2: begin
                if ((cmd_fail_x >= 5'd18) || (cmd_fail_y >= 5'd18) ||
                    (cmd_fail_x == cmd_fail_y) || (!stripe_valid[cmd_stripe]))
                    cmd_invalid = 1'b1;
            end
            OP_ENCODE_PQ,
            OP_VERIFY_STRIPE: begin
                cmd_invalid = 1'b0;
            end
            default: cmd_invalid = 1'b1;
        endcase
    end

    wire [N_DRIVES-1:0] mask_bit_fx     = (18'd1 << sorted_fx);
    wire [N_DRIVES-1:0] mask_bit_fy     = (18'd1 << sorted_fy);
    wire [N_DRIVES-1:0] mask_bit_x1     = (18'd1 << cmd_fail_x);
    wire [N_DRIVES-1:0] mask_bit_drv    = (18'd1 << cmd_drive);
    wire [N_DRIVES-1:0] mask_bit_cur_fx = (18'd1 << cur_fx);

    wire [N_DRIVES-1:0] surv_crc_err       = vfy_err_vec & cur_drive_mask;
    wire                surv_crc_bad       = |surv_crc_err;
    wire [N_DRIVES-1:0] other_rec1_crc_err = vfy_err_vec & (~mask_bit_cur_fx);

    assign cmd_ready = (state == S_IDLE);

    // Read-drive DIF verification check
    wire [31:0]         rd_crc_final = ~r_crc;
    wire [DIF_BITS-1:0] rd_exp_dif   = {3'b000, cur_drive, cur_stripe, DIF_APP_TAG, rd_crc_final};
    wire                rd_crc_bad   = (rdif_reg != rd_exp_dif);

    // Verify-stripe summary flags & one-hot silent-corruption drive encoder
    wire                vfy_crc_any  = |vfy_err_vec;
    wire                vfy_pq_err   = p_err | q_err;
    wire                vfy_loc_ok   = p_err & q_err & (|loc_match);
    reg  [4:0]          loc_drive_enc;
    integer             le;
    always @(*) begin
        loc_drive_enc = 5'h1F;
        for (le = 0; le < N_DATA; le = le + 1) begin
            if (loc_match[le])
                loc_drive_enc = le[4:0];
        end
    end

    // -----------------------------------------------------------------------
    // Main Controller FSM
    // -----------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state          <= S_IDLE;
            rd_sub_done    <= 1'b0;
            cur_op         <= 3'd0;
            cur_stripe     <= {STRIPE_ADDR_W{1'b0}};
            cur_drive      <= 5'd0;
            cur_fx         <= 5'd0;
            cur_fy         <= 5'd0;
            cur_rec_mode   <= RMODE_ENC_PQ;
            cur_gf_case    <= 3'd3;
            cur_drive_mask <= {N_DRIVES{1'b1}};
            stripe_dirty   <= {CACHE_LINES{1'b0}};
            stripe_valid   <= {CACHE_LINES{1'b0}};
            wbuf           <= {STRIPE_BITS{1'b0}};
            w_beat         <= 3'd0;
            w_crc          <= 32'hFFFFFFFF;
            rbuf           <= {STRIPE_BITS{1'b0}};
            rdif_reg       <= {DIF_BITS{1'b0}};
            r_beat         <= 3'd0;
            r_crc          <= 32'hFFFFFFFF;
            coef_p_reg     <= 8'h00;
            coef_a_reg     <= 8'h01;
            rmw_delta      <= {STRIPE_BITS{1'b0}};
            rmw_p_new      <= {STRIPE_BITS{1'b0}};
            rmw_old_q      <= {STRIPE_BITS{1'b0}};
            rdata          <= 64'd0;
            rvalid         <= 1'b0;
            rlast          <= 1'b0;
            resp_valid     <= 1'b0;
            crc_err_mask   <= {N_DRIVES{1'b0}};
            loc_drive_id   <= 5'h1F;
            status         <= 8'd0;
        end else begin
            // Default pulse clears
            resp_valid <= 1'b0;
            rvalid     <= 1'b0;
            rlast      <= 1'b0;

            case (state)
                S_IDLE: begin
                    rd_sub_done <= 1'b0;
                    if (cmd_valid) begin
                        if (cmd_invalid) begin
                            resp_valid   <= 1'b1;
                            crc_err_mask <= {N_DRIVES{1'b0}};
                            loc_drive_id <= 5'h1F;
                            status       <= 8'b0100_0000; // op_err = 1, op_ok = 0
                        end else begin
                            cur_op     <= cmd_op;
                            cur_stripe <= cmd_stripe;
                            cur_drive  <= cmd_drive;

                            case (cmd_op)
                                OP_WRITE_DRIVE,
                                OP_WRITE_BAD_CRC: begin
                                    w_beat <= 3'd0;
                                    w_crc  <= 32'hFFFFFFFF;
                                    state  <= S_WR_STREAM;
                                end

                                OP_RMW_UPDATE: begin
                                    w_beat         <= 3'd0;
                                    w_crc          <= 32'hFFFFFFFF;
                                    cur_drive_mask <= 18'h30000 | mask_bit_drv;
                                    cur_rec_mode   <= RMODE_RMW;
                                    cur_gf_case    <= 3'd4;
                                    state          <= S_WR_STREAM;
                                end

                                OP_ENCODE_PQ: begin
                                    cur_drive_mask <= 18'h0FFFF; // data 0..15 only
                                    cur_rec_mode   <= RMODE_ENC_PQ;
                                    cur_gf_case    <= 3'd3;
                                    state          <= S_BRAM_RD;
                                end

                                OP_VERIFY_STRIPE: begin
                                    cur_drive_mask <= 18'h3FFFF; // all 18 drives
                                    cur_gf_case    <= 3'd3;
                                    state          <= S_BRAM_RD;
                                end

                                OP_RECOVER_1: begin
                                    cur_fx      <= cmd_fail_x;
                                    cur_gf_case <= 3'd3;
                                    if (cmd_fail_x < 5'd16) begin
                                        cur_drive_mask <= 18'h1FFFF & (~mask_bit_x1);
                                        cur_rec_mode   <= RMODE_REC1_P;
                                    end else if (cmd_fail_x == 5'd16) begin
                                        cur_drive_mask <= 18'h0FFFF;
                                        cur_rec_mode   <= RMODE_REC1_P;
                                    end else begin
                                        cur_drive_mask <= 18'h0FFFF;
                                        cur_rec_mode   <= RMODE_REC1_Q;
                                    end
                                    state <= S_BRAM_RD;
                                end

                                OP_RECOVER_2: begin
                                    cur_fx         <= sorted_fx;
                                    cur_fy         <= sorted_fy;
                                    cur_drive_mask <= 18'h3FFFF & (~mask_bit_fx) & (~mask_bit_fy);
                                    if ((sorted_fx < 5'd16) && (sorted_fy < 5'd16)) begin
                                        cur_rec_mode <= RMODE_REC2_DD;
                                        cur_gf_case  <= 3'd0;
                                    end else if ((sorted_fx < 5'd16) && (sorted_fy == 5'd16)) begin
                                        cur_rec_mode <= RMODE_REC2_DP;
                                        cur_gf_case  <= 3'd1;
                                    end else if ((sorted_fx < 5'd16) && (sorted_fy == 5'd17)) begin
                                        cur_rec_mode <= RMODE_REC2_DQ;
                                        cur_gf_case  <= 3'd2;
                                    end else begin
                                        cur_rec_mode <= RMODE_ENC_PQ;
                                        cur_gf_case  <= 3'd3;
                                    end
                                    state <= S_BRAM_RD;
                                end

                                OP_READ_DRIVE: begin
                                    state <= S_BRAM_RD;
                                end

                                default: begin
                                    state <= S_IDLE;
                                end
                            endcase
                        end
                    end
                end

                S_WR_STREAM: begin
                    if (wvalid) begin
                        case (w_beat)
                            3'd0: wbuf[ 63:  0] <= wdata;
                            3'd1: wbuf[127: 64] <= wdata;
                            3'd2: wbuf[191:128] <= wdata;
                            3'd3: wbuf[255:192] <= wdata;
                            3'd4: wbuf[319:256] <= wdata;
                            3'd5: wbuf[383:320] <= wdata;
                            3'd6: wbuf[447:384] <= wdata;
                            3'd7: wbuf[511:448] <= wdata;
                            default: ;
                        endcase
                        w_crc <= w_crc_next;

                        if (w_beat == 3'd7) begin
                            if (!wlast) begin
                                resp_valid   <= 1'b1;
                                crc_err_mask <= {N_DRIVES{1'b0}};
                                status       <= 8'b0100_0000; // framing error
                                state        <= S_IDLE;
                            end else if (cur_op == OP_RMW_UPDATE) begin
                                state <= S_BRAM_RD;
                            end else begin
                                state <= S_WR_COMMIT;
                            end
                        end else if (wlast) begin
                            // Premature wlast before 8 beats
                            resp_valid   <= 1'b1;
                            crc_err_mask <= {N_DRIVES{1'b0}};
                            status       <= 8'b0100_0000;
                            state        <= S_IDLE;
                        end else begin
                            w_beat <= w_beat + 3'd1;
                        end
                    end
                end

                S_WR_COMMIT: begin
                    // Drive BRAM write executes on this clock edge via we_w_en
                    stripe_dirty[cur_stripe] <= 1'b1;
                    resp_valid   <= 1'b1;
                    crc_err_mask <= {N_DRIVES{1'b0}};
                    status       <= {1'b1, 1'b0, 1'b0, 1'b1, 4'b0000};
                    state        <= S_IDLE;
                end

                S_BRAM_RD: begin
                    // Latch GF(2^8) coefficients cleanly while BRAMs perform synchronous read
                    coef_p_reg <= gf_coef_p_comb;
                    coef_a_reg <= gf_coef_a_comb;

                    if (cur_op == OP_READ_DRIVE) begin
                        rd_sub_done <= 1'b0;
                        state       <= S_RD_STREAM;
                    end else if (cur_op == OP_RMW_UPDATE) begin
                        state <= S_RMW_PREP;
                    end else begin
                        state <= S_PIPE_1;
                    end
                end

                S_PIPE_1: begin
                    // BRAM outputs valid: PQ Stage 1 + 18x CRC Stage 1 capture at this edge
                    state <= S_PIPE_2;
                end

                S_PIPE_2: begin
                    // PQ Stage 2 (p_syn/q_syn) + 18x CRC Stage 2 capture at this edge
                    if (cur_op == OP_VERIFY_STRIPE)
                        state <= S_PIPE_3;
                    else
                        state <= S_REC_1;
                end

                S_PIPE_3: begin
                    // PQ Stage 3 (p_err/q_err/loc_match) + 18x CRC Stage 3 capture at this edge
                    state <= S_VFY_DONE;
                end

                S_VFY_DONE: begin
                    crc_err_mask <= vfy_err_vec;
                    loc_drive_id <= vfy_loc_ok ? loc_drive_enc : 5'h1F;
                    status <= {
                        ~(vfy_crc_any | vfy_pq_err), // [7] op_ok
                        1'b0,                         // [6] op_err
                        vfy_loc_ok,                   // [5] pq_loc_valid
                        stripe_dirty[cur_stripe],     // [4] stripe_dirty
                        vfy_crc_any,                  // [3] crc_any_err
                        vfy_pq_err,                   // [2] pq_err
                        q_err,                        // [1] q_err
                        p_err                         // [0] p_err
                    };
                    resp_valid <= 1'b1;
                    state      <= S_IDLE;
                end

                S_RMW_PREP: begin
                    rmw_delta <= sel_drive_data ^ wbuf;
                    rmw_p_new <= bram_rdata_flat[16*STRIPE_BITS +: STRIPE_BITS] ^ sel_drive_data ^ wbuf;
                    rmw_old_q <= bram_rdata_flat[17*STRIPE_BITS +: STRIPE_BITS];
                    state     <= S_REC_1;
                end

                S_REC_1: begin
                    // Recovery pipe Stage 1 captures at this edge
                    state <= S_REC_2;
                end

                S_REC_2: begin
                    // Recovery pipe Stage 2 (rec_a, rec_b) captures at this edge
                    state <= S_GCRC_1;
                end

                S_GCRC_1: begin
                    // 2x CRC-512 generators Stage 1 capture at this edge.
                    // 18x parallel CRC-512 verifiers have completed (>= 3 cycles since BRAM read):
                    // abort recovery or RMW before writeback if any surviving input drive has a bad DIF/CRC.
                    if (((cur_op == OP_RECOVER_1) || (cur_op == OP_RECOVER_2) ||
                         (cur_op == OP_RMW_UPDATE)) && surv_crc_bad) begin
                        crc_err_mask <= surv_crc_err;
                        loc_drive_id <= 5'h1F;
                        status       <= {
                            1'b0,                     // [7] op_ok = 0
                            1'b1,                     // [6] op_err = 1
                            1'b0,                     // [5] pq_loc_valid
                            stripe_dirty[cur_stripe], // [4] stripe_dirty
                            1'b1,                     // [3] crc_any_err = 1
                            3'b000
                        };
                        resp_valid <= 1'b1;
                        state      <= S_IDLE;
                    end else begin
                        state <= S_GCRC_2;
                    end
                end

                S_GCRC_2: begin
                    // 2x CRC-512 generators Stage 2 capture at this edge
                    state <= S_GCRC_3;
                end

                S_GCRC_3: begin
                    // 2x CRC-512 generators Stage 3 (gen_crc_a, gen_crc_b) capture at this edge
                    state <= S_WRITEBACK;
                end

                S_WRITEBACK: begin
                    // Targeted drive BRAMs write on this clock edge
                    if (cur_op == OP_ENCODE_PQ) begin
                        stripe_dirty[cur_stripe] <= 1'b0;
                        stripe_valid[cur_stripe] <= 1'b1;
                        status                   <= 8'b1000_0000; // op_ok = 1, clean
                    end else if (cur_op == OP_RECOVER_2) begin
                        stripe_dirty[cur_stripe] <= 1'b0;
                        status                   <= 8'b1000_0000; // op_ok = 1, clean
                    end else if (cur_op == OP_RECOVER_1) begin
                        if (other_rec1_crc_err == {N_DRIVES{1'b0}}) begin
                            stripe_dirty[cur_stripe] <= 1'b0;
                            status                   <= 8'b1000_0000; // op_ok = 1, clean
                        end else begin
                            status <= {1'b1, 1'b0, 1'b0, stripe_dirty[cur_stripe], 4'b0000};
                        end
                    end else if (cur_op == OP_RMW_UPDATE) begin
                        // Incremental RMW only preserves parity consistency if stripe was already clean
                        status <= {1'b1, 1'b0, 1'b0, stripe_dirty[cur_stripe], 4'b0000};
                    end else begin
                        status <= 8'b1000_0000;
                    end
                    crc_err_mask <= {N_DRIVES{1'b0}};
                    loc_drive_id <= 5'h1F;
                    resp_valid   <= 1'b1;
                    state        <= S_IDLE;
                end

                S_RD_STREAM: begin
                    if (!rd_sub_done) begin
                        // First cycle in S_RD_STREAM latches selected drive from BRAM output
                        rbuf        <= sel_drive_data;
                        rdif_reg    <= sel_drive_dif;
                        r_beat      <= 3'd0;
                        r_crc       <= 32'hFFFFFFFF;
                        rd_sub_done <= 1'b1;
                    end else begin
                        if (r_beat < 3'd7) begin
                            rdata  <= r_word;
                            rvalid <= 1'b1;
                            rlast  <= 1'b0;
                            r_crc  <= r_crc_next;
                            r_beat <= r_beat + 3'd1;
                        end else if (!rlast) begin
                            // Beat 7 output cycle
                            rdata  <= r_word;
                            rvalid <= 1'b1;
                            rlast  <= 1'b1;
                            r_crc  <= r_crc_next;
                        end else begin
                            // Cycle after rlast: finalize T10-DIF check & issue completion
                            crc_err_mask <= rd_crc_bad ? (18'd1 << cur_drive) : {N_DRIVES{1'b0}};
                            status <= {
                                ~rd_crc_bad,              // [7] op_ok
                                1'b0,                     // [6] op_err
                                1'b0,                     // [5] pq_loc_valid
                                stripe_dirty[cur_stripe], // [4] stripe_dirty
                                rd_crc_bad,               // [3] crc_any_err
                                3'b000
                            };
                            resp_valid  <= 1'b1;
                            rd_sub_done <= 1'b0;
                            state       <= S_IDLE;
                        end
                    end
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
