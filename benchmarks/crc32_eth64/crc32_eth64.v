// Ethernet FCS (IEEE 802.3 CRC-32) generator / checker, 64-bit streaming datapath.
// AXI-Stream-like input: tdata (byte 0 in [7:0]), tkeep (contiguous from LSB),
// tvalid, tlast. Polynomial 0x04C11DB7, reflected, init 0xFFFFFFFF, final XOR.
//  - fcs      : CRC of the whole frame (valid with fcs_valid on the tlast beat)
//  - fcs_ok   : frame including its trailing 4-byte FCS has the magic residue
module crc32_eth64 (
    input  wire        clk,
    input  wire        rst,
    input  wire [63:0] s_tdata,
    input  wire [7:0]  s_tkeep,
    input  wire        s_tvalid,
    input  wire        s_tlast,
    output reg  [31:0] fcs,
    output reg         fcs_valid,
    output reg         fcs_ok,
    output reg  [31:0] frame_count,
    output reg  [31:0] error_count
);
    localparam [31:0] POLY_R  = 32'hEDB88320;   // reflected 0x04C11DB7
    localparam [31:0] RESIDUE = 32'hDEBB20E3;   // register value after data+FCS

    function [31:0] crc_byte(input [31:0] c, input [7:0] d);
        integer k;
        reg [31:0] r;
        begin
            r = c ^ {24'd0, d};
            for (k = 0; k < 8; k = k + 1)
                r = r[0] ? (r >> 1) ^ POLY_R : (r >> 1);
            crc_byte = r;
        end
    endfunction

    function [31:0] crc_beat(input [31:0] c, input [63:0] d, input [7:0] keep);
        integer i;
        reg [31:0] r;
        begin
            r = c;
            for (i = 0; i < 8; i = i + 1)
                if (keep[i]) r = crc_byte(r, d[8*i +: 8]);
            crc_beat = r;
        end
    endfunction

    reg  [31:0] crc;
    wire [31:0] crc_next = crc_beat(crc, s_tdata, s_tkeep);

    always @(posedge clk) begin
        if (rst) begin
            crc         <= 32'hFFFFFFFF;
            fcs         <= 32'd0;
            fcs_valid   <= 1'b0;
            fcs_ok      <= 1'b0;
            frame_count <= 32'd0;
            error_count <= 32'd0;
        end else begin
            fcs_valid <= 1'b0;
            if (s_tvalid) begin
                if (s_tlast) begin
                    crc         <= 32'hFFFFFFFF;
                    fcs         <= ~crc_next;
                    fcs_valid   <= 1'b1;
                    fcs_ok      <= (crc_next == RESIDUE);
                    frame_count <= frame_count + 1'b1;
                    if (crc_next != RESIDUE) error_count <= error_count + 1'b1;
                end else begin
                    crc <= crc_next;
                end
            end
        end
    end
endmodule
