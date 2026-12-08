// IEEE 1149.1 (JTAG) test access port with a boundary-scan register.
//
// TAP: the standard 16-state controller (TMS sampled on rising TCK, asynchronous TRST_N and
// five-TMS-high reset), 4-bit instruction register (Capture-IR loads 4'b0001), TDO driven on the
// falling edge of TCK and only in Shift-IR / Shift-DR (tdo_oe). Update registers (IR and the
// boundary-scan update stage) load on the falling TCK edge in Update-IR / Update-DR.
// Instructions:
//   0000 EXTEST          BSR selected; pads driven from the update stage
//   0001 SAMPLE/PRELOAD  BSR selected; capture system values, preload the update stage
//   0010 IDCODE          32-bit device ID (selected after reset)
//   0011 CLAMP           BYPASS selected; pads driven from the update stage
//   0100 HIGHZ           BYPASS selected; all output pads disabled
//   0101 USERCODE        32-bit user code
//   others (incl. 1111)  BYPASS
// Boundary-scan register, TDI -> ... -> TDO order: [oe control cell][NO output cells]
// [NI input cells] (bit 0 = last input cell, next to TDO). Input cells capture pad_in (observe
// only, core_in = pad_in); output cells capture core_out; the control cell captures core_oe.
module jtag_bscan #(
    parameter NI       = 64,
    parameter NO       = 64,
    parameter IDCODE   = 32'h1BE5_A0F3,   // version 1, part 0xBE5A, manufacturer 0x079, bit0 = 1
    parameter USERCODE = 32'hC0DE_2026
) (
    input  wire          tck,
    input  wire          trst_n,
    input  wire          tms,
    input  wire          tdi,
    output reg           tdo,
    output reg           tdo_oe,
    // system side
    input  wire [NI-1:0] pad_in,
    output wire [NI-1:0] core_in,
    input  wire [NO-1:0] core_out,
    input  wire          core_oe,
    output wire [NO-1:0] pad_out,
    output wire          pad_oe
);
    localparam NB = NI + NO + 1;

    // TAP states
    localparam [3:0] TLR = 4'h0, RTI = 4'h1, SDS = 4'h2, CDR = 4'h3, SHDR = 4'h4, E1DR = 4'h5,
                     PDR = 4'h6, E2DR = 4'h7, UDR = 4'h8, SIS = 4'h9, CIR = 4'hA, SHIR = 4'hB,
                     E1IR = 4'hC, PIR = 4'hD, E2IR = 4'hE, UIR = 4'hF;
    reg [3:0] st, nx;
    always @* begin
        case (st)
            TLR:  nx = tms ? TLR  : RTI;
            RTI:  nx = tms ? SDS  : RTI;
            SDS:  nx = tms ? SIS  : CDR;
            CDR:  nx = tms ? E1DR : SHDR;
            SHDR: nx = tms ? E1DR : SHDR;
            E1DR: nx = tms ? UDR  : PDR;
            PDR:  nx = tms ? E2DR : PDR;
            E2DR: nx = tms ? UDR  : SHDR;
            UDR:  nx = tms ? SDS  : RTI;
            SIS:  nx = tms ? TLR  : CIR;
            CIR:  nx = tms ? E1IR : SHIR;
            SHIR: nx = tms ? E1IR : SHIR;
            E1IR: nx = tms ? UIR  : PIR;
            PIR:  nx = tms ? E2IR : PIR;
            E2IR: nx = tms ? UIR  : SHIR;
            default: nx = tms ? SDS : RTI;   // UIR
        endcase
    end
    always @(posedge tck or negedge trst_n)
        if (!trst_n) st <= TLR; else st <= nx;

    // instruction register
    localparam [3:0] I_EXTEST = 4'b0000, I_SAMPLE = 4'b0001, I_IDCODE = 4'b0010,
                     I_CLAMP = 4'b0011, I_HIGHZ = 4'b0100, I_USER = 4'b0101;
    reg [3:0] ir_sh, ir;
    always @(posedge tck) begin
        if (st == CIR)  ir_sh <= 4'b0001;
        if (st == SHIR) ir_sh <= {tdi, ir_sh[3:1]};
    end
    always @(negedge tck or negedge trst_n)
        if (!trst_n)        ir <= I_IDCODE;
        else if (st == TLR) ir <= I_IDCODE;
        else if (st == UIR) ir <= ir_sh;

    wire sel_bsr  = (ir == I_EXTEST) || (ir == I_SAMPLE);
    wire sel_id   = (ir == I_IDCODE);
    wire sel_user = (ir == I_USER);
    wire drive    = (ir == I_EXTEST) || (ir == I_CLAMP);

    // data registers
    reg          bypass;
    reg [31:0]   idr;
    reg [NB-1:0] bsr, bsr_upd;
    always @(posedge tck) begin
        if (st == CDR) begin
            bypass <= 1'b0;
            idr    <= sel_user ? USERCODE : IDCODE;
            if (sel_bsr) bsr <= {core_oe, core_out, pad_in};
        end else if (st == SHDR) begin
            bypass <= tdi;
            idr    <= {tdi, idr[31:1]};
            if (sel_bsr) bsr <= {tdi, bsr[NB-1:1]};
        end
    end
    always @(negedge tck or negedge trst_n)
        if (!trst_n)                     bsr_upd <= {NB{1'b0}};
        else if (st == UDR && sel_bsr)   bsr_upd <= bsr;

    // TDO (falling edge)
    reg dr_out;
    always @* begin
        if (sel_bsr)                dr_out = bsr[0];
        else if (sel_id || sel_user) dr_out = idr[0];
        else                        dr_out = bypass;
    end
    always @(negedge tck or negedge trst_n)
        if (!trst_n) begin tdo <= 1'b0; tdo_oe <= 1'b0; end
        else begin
            tdo    <= (st == SHIR) ? ir_sh[0] : dr_out;
            tdo_oe <= (st == SHIR) || (st == SHDR);
        end

    // boundary cells
    assign core_in = pad_in;
    assign pad_out = drive ? bsr_upd[NI +: NO] : core_out;
    assign pad_oe  = (ir == I_HIGHZ) ? 1'b0 : drive ? bsr_upd[NB-1] : core_oe;
endmodule
