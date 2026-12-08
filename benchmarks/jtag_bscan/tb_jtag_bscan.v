// Self-checking TB for jtag_bscan: bit-banged JTAG host (TMS/TDI set while TCK is low, TDO
// sampled before the rising edge). Checks IDCODE after TRST and after a 5-TMS reset, IR capture
// value 0001, BYPASS (also for unused opcodes), USERCODE, SAMPLE/PRELOAD capture of
// {core_oe, core_out, pad_in} with preload, EXTEST pad drive from the update stage and a
// Pause-DR interrupted shift, CLAMP (bypass DR, pads held), HIGHZ, and tdo_oe.
`timescale 1ns/1ps
module tb_jtag_bscan;
    localparam NI = 64, NO = 64, NB = NI + NO + 1;
    localparam [31:0] IDC = 32'h1BE5_A0F3, UC = 32'hC0DE_2026;
    reg tck = 0, trst_n = 1, tms = 1, tdi = 0;
    wire tdo, tdo_oe, pad_oe;
    reg  [NI-1:0] pad_in;
    reg  [NO-1:0] core_out;
    reg           core_oe;
    wire [NI-1:0] core_in;
    wire [NO-1:0] pad_out;

    jtag_bscan #(.NI(NI), .NO(NO)) dut(.tck(tck), .trst_n(trst_n), .tms(tms), .tdi(tdi), .tdo(tdo),
        .tdo_oe(tdo_oe), .pad_in(pad_in), .core_in(core_in), .core_out(core_out), .core_oe(core_oe),
        .pad_out(pad_out), .pad_oe(pad_oe));

    integer errors, i, seed, oe_bad;
    reg s;
    reg [NB-1:0] din, dout, p1, p2, cap;
    reg [3:0] irout;

    task tick(input m, input d, output o);
        begin tms = m; tdi = d; #5; o = tdo; tck = 1; #5; tck = 0; end
    endtask
    // check tdo_oe: must be high exactly while in a shift state (sampled just after the falling edge)
    always @(negedge tck) #1 if (tdo_oe !== (dut.st == 4'h4 || dut.st == 4'hB)) oe_bad = oe_bad + 1;

    task reset5; begin repeat (5) tick(1, 0, s); tick(0, 0, s); end endtask   // -> RTI
    task shift_ir(input [3:0] code, output [3:0] cap_ir);
        integer k;
        begin
            tick(1, 0, s); tick(1, 0, s); tick(0, 0, s); tick(0, 0, s);    // SDS SIS CIR SHIR
            for (k = 0; k < 4; k = k + 1) tick(k == 3, code[k], cap_ir[k]);
            tick(1, 0, s); tick(0, 0, s);                                  // UIR RTI
        end
    endtask
    // shift n bits (LSB first); pause_at > 0 interrupts the shift through Pause-DR
    task shift_dr(input integer n, input [NB-1:0] d, input integer pause_at, output [NB-1:0] q);
        integer k;
        begin
            q = 0;
            tick(1, 0, s); tick(0, 0, s); tick(0, 0, s);                   // SDS CDR SHDR
            for (k = 0; k < n; k = k + 1) begin
                tick(k == n - 1 || k == pause_at - 1, d[k], q[k]);
                if (k == pause_at - 1 && k != n - 1) begin
                    tick(0, 0, s); tick(0, 0, s); tick(0, 0, s);           // PDR x3
                    tick(1, 0, s); tick(0, 0, s);                          // E2DR SHDR
                end
            end
            tick(1, 0, s); tick(0, 0, s);                                  // UDR RTI
        end
    endtask

    task chk(input cond, input [8*40-1:0] what);
        if (!cond) begin errors = errors + 1; $display("FAIL: %0s", what); end
    endtask

    initial begin
        errors = 0; oe_bad = 0; seed = 3;
        pad_in = {$random(seed), $random(seed)}; core_out = {$random(seed), $random(seed)}; core_oe = 1;
        #2 trst_n = 0; #20 trst_n = 1; #10;
        tick(0, 0, s);                                                     // TLR -> RTI
        // IDCODE after TRST
        shift_dr(32, 0, 0, dout);
        chk(dout[31:0] === IDC, "IDCODE after TRST");
        chk(pad_out === core_out && pad_oe === core_oe && core_in === pad_in, "functional mode");
        // IR capture, BYPASS
        shift_ir(4'b1111, irout);
        chk(irout === 4'b0001, "IR capture 0001");
        din = {$random(seed), $random(seed)};
        shift_dr(33, din, 0, dout);
        chk(dout[0] === 1'b0 && dout[32:1] === din[31:0], "BYPASS 1-bit delay");
        // 5-TMS reset restores IDCODE
        shift_ir(4'b1111, irout);
        reset5;
        shift_dr(32, 0, 0, dout);
        chk(dout[31:0] === IDC, "IDCODE after TMS reset");
        // unused opcode -> bypass
        shift_ir(4'b1010, irout);
        din = {$random(seed)};
        shift_dr(17, din, 0, dout);
        chk(dout[0] === 1'b0 && dout[16:1] === din[15:0], "unused opcode = BYPASS");
        // USERCODE
        shift_ir(4'b0101, irout);
        shift_dr(32, 0, 0, dout);
        chk(dout[31:0] === UC, "USERCODE");
        // SAMPLE/PRELOAD: capture system values, preload p1
        for (i = 0; i < 5; i = i + 1) begin
            pad_in = {$random(seed), $random(seed)}; core_out = {$random(seed), $random(seed)};
            core_oe = $random(seed);
            p1 = {$random(seed), $random(seed), $random(seed), $random(seed), $random(seed)};
            shift_ir(4'b0001, irout);
            shift_dr(NB, p1, 0, dout);
            chk(dout === {core_oe, core_out, pad_in}, "SAMPLE capture");
            chk(pad_out === core_out && pad_oe === core_oe, "SAMPLE keeps functional pads");
        end
        // EXTEST: pads take the preloaded values as soon as the instruction is updated
        shift_ir(4'b0000, irout);
        chk(pad_out === p1[NI +: NO] && pad_oe === p1[NB-1], "EXTEST drives preload");
        p2 = {$random(seed), $random(seed), $random(seed), $random(seed), $random(seed)};
        pad_in = {$random(seed), $random(seed)};
        cap = {core_oe, core_out, pad_in};
        shift_dr(NB, p2, 50, dout);                                        // with a Pause-DR
        chk(dout === cap, "EXTEST capture (paused shift)");
        chk(pad_out === p2[NI +: NO] && pad_oe === p2[NB-1], "EXTEST update");
        core_out = ~core_out;
        chk(pad_out === p2[NI +: NO], "EXTEST ignores core_out");
        // CLAMP: bypass DR, pads held from the update stage
        shift_ir(4'b0011, irout);
        din = {$random(seed)};
        shift_dr(9, din, 0, dout);
        chk(dout[0] === 1'b0 && dout[8:1] === din[7:0], "CLAMP selects BYPASS");
        chk(pad_out === p2[NI +: NO] && pad_oe === p2[NB-1], "CLAMP holds pads");
        // HIGHZ
        shift_ir(4'b0100, irout);
        chk(pad_oe === 1'b0, "HIGHZ disables pads");
        // back to functional through TRST
        trst_n = 0; #10; trst_n = 1; #10;
        chk(pad_out === core_out && pad_oe === core_oe, "functional after TRST");
        tick(0, 0, s);
        shift_dr(32, 0, 0, dout);
        chk(dout[31:0] === IDC, "IDCODE after second TRST");
        chk(oe_bad == 0, "tdo_oe only in shift states");
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
