`timescale 1ns/1ps
// Plays the scripts of gen_vectors.py (format there) into the solver and compares each read with the whole-grid model. In every clock busy must
// have exactly the documented length and cfg_ready must be its complement; read data must come two clocks after the transfer. While busy the port
// is offered writes, starts and reads, which must not be taken.
module tb_core #(parameter int P = 2, S = 1, WMAX = 8, RMAX = 32, parameter FILE = "") (
    input  logic go,
    output logic done,
    output int   errs, checks
);
    localparam int AW = $clog2(P) + $clog2(WMAX) + $clog2(RMAX), MAXW = 1 << 18;
    localparam logic [AW+1:0] START = {2'd1, AW'(9)};
    logic          clk = 0, rst = 1, cfg_valid = 0, cfg_ready, cfg_we = 0, rd_valid, busy;
    logic [AW+1:0] cfg_addr = '0;
    logic [47:0]   cfg_wdata = '0, rd_data;
    phase_field #(.P(P), .S(S), .WMAX(WMAX), .RMAX(RMAX)) dut (.*);
    always begin #5; if (go && !done) clk = !clk; end

    logic [71:0] mem [0:MAXW-1];
    int cyc = 0, line = 0, runs = 0, resets = 0, refused = 0, reads = 0, held_reads = 0;
    task automatic fail(input string s);
        errs = errs + 1;
        if (errs <= 10) $display("P=%0d S=%0d clock %0d line %0d: %s", P, S, cyc, line, s);
    endtask
    task automatic damaged(input int l);
        $display("FAIL %s damaged at line %0d", FILE, l);
        $finish;
    endtask

    // --- checks before each clock edge ---
    int          left = 0;                                   // clocks busy still has to be high
    int          len = 0;                                    // of the next start
    logic [1:0]  due = '0;
    logic [47:0] want [0:3];
    int          whead = 0, wtail = 0;
    logic [47:0] expect_v;                                   // for the read at the port
    always @(posedge clk) begin
        if (cyc != 0) begin
            checks = checks + 1;
            if (busy !== (left != 0)) fail($sformatf("busy is %b, %0d clocks to go", busy, left));
            if (cfg_ready !== (left == 0)) fail($sformatf("cfg_ready is %b", cfg_ready));
            if (rd_valid !== due[1]) fail($sformatf("rd_valid is %b", rd_valid));
            if (due[1]) begin
                checks = checks + 1; reads = reads + 1;
                if (rd_data !== want[whead % 4]) fail($sformatf("read %h, expected %h", rd_data, want[whead % 4]));
                whead = whead + 1;
            end
        end
        if (rst) begin left = 0; due = '0; whead = wtail; end
        else begin
            due = {due[0], cfg_valid && !cfg_we && left == 0};
            if (due[0]) begin want[wtail % 4] = expect_v; wtail = wtail + 1; end
            if (cfg_valid && left != 0) refused = refused + 1;
            if (left != 0) left = left - 1;
            else if (cfg_valid && cfg_we && cfg_addr == START) left = len;
        end
        cyc = cyc + 1;
    end

    // --- the port ---
    task automatic idle(input int n);
        cfg_valid = 0;
        repeat (n) begin @(posedge clk); #1; end
    endtask
    task automatic transfer(input logic [71:0] w, input bit hold_from_busy = 0);
        if (!hold_from_busy && $urandom_range(15) == 0) idle(1);
        len = 0;                                             // a start among the plain writes is one with passes = 0
        cfg_valid = 1; cfg_we = w[71:68] == 4'd1; cfg_addr = w[48 +: AW+2]; cfg_wdata = w[47:0]; expect_v = w[47:0];
        if (!cfg_we) cfg_wdata = {16'($urandom), $urandom};
        if (hold_from_busy) begin
            held_reads = held_reads + 1;
            @(posedge clk); #1;                              // last busy edge refuses the read
        end
        @(posedge clk); #1;                                  // first ready edge accepts it
        cfg_valid = 0;
    endtask
    // anything, starts and registers more often than their share of the addresses
    task automatic offer;
        cfg_valid = $urandom_range(3) != 0; cfg_we = $urandom_range(3) != 0; cfg_wdata = {16'($urandom), $urandom};
        case ($urandom_range(3))
            0: cfg_addr = START;
            1: cfg_addr = {2'd1, AW'($urandom_range(8))};
            2: cfg_addr = {2'd2, AW'($urandom_range(511))};
            default: cfg_addr = {2'd0, AW'($urandom)};
        endcase
        @(posedge clk); #1;
        cfg_valid = 0;
    endtask
    task automatic start(input int clocks);
        len = clocks; cfg_valid = 1; cfg_we = 1; cfg_addr = START; cfg_wdata = {16'($urandom), $urandom};
        @(posedge clk); #1;
        cfg_valid = 0; runs = runs + 1;
    endtask

    // one clock; the transfer offered in it must have no effect
    task automatic reset(input logic we, input logic [AW+1:0] addr);
        rst = 1; cfg_valid = 1; cfg_we = we; cfg_addr = addr; cfg_wdata = 48'h123456789ABC;
        @(posedge clk); #1;
        rst = 0; cfg_valid = 0; resets = resets + 1;
    endtask

    int n, k;
    logic [71:0] w;
    initial begin
        done = 0; errs = 0; checks = 0;
        wait (go);
        for (int i = 0; i < MAXW; i++) mem[i] = '0;
        $readmemh(FILE, mem);
        while (mem[line][71:68] >= 4'd1 && mem[line][71:68] <= 4'd6) line = line + 1;
        if (mem[line] !== {4'hF, 68'(line)} || line < 1000) damaged(line);
        n = line;
        @(posedge clk); #1 rst = 0;
        for (line = 0; line < n; line = line + 1) begin
            w = mem[line];
            case (w[71:68])
                4'd1, 4'd2: transfer(w);
                4'd3: begin
                    start(int'(w[31:0]));
                    while (left > 1) offer;
                    if (left == 1 && mem[line+1][71:68] == 4'd2) begin
                        line = line + 1;
                        transfer(mem[line], 1'b1);           // same address and valid across completion
                    end else if (left == 1) idle(1);
                end
                4'd4: begin
                    start(int'(w[31:0]));
                    for (k = 1; k < int'(w[47:32]); k = k + 1) if (left > 1) offer; else idle(1);
                    reset(w[67], w[48 +: AW+2]);
                end
                4'd6: begin
                    cfg_valid = 1; cfg_we = 0; cfg_addr = w[48 +: AW+2]; expect_v = w[47:0];
                    @(posedge clk); #1;
                    idle(int'(w[67:64]) - 1);
                    reset(1'b0, cfg_addr);
                end
                default: for (k = 0; k < int'(w[63:32]); k = k + 1) begin
                    if (mem[int'(w[31:0]) + k][71:68] > 4'd2) damaged(line);
                    transfer(mem[int'(w[31:0]) + k]);
                end
            endcase
        end
        idle(4);
        if (whead != wtail) fail("read data missing");
        if (held_reads == 0) fail("no read held through completion");
        $display("P=%0d S=%0d: %0d lines, %0d runs, %0d resets, %0d reads, %0d transfers refused, %0d completion reads, %0d checks, %0d errors, clock %0d",
                 P, S, n, runs, resets, reads, refused, held_reads, checks, errs, cyc);
        done = 1;
    end
endmodule

module tb_phase_field #(parameter bit FULL_SUITE = 0);
    localparam int K = FULL_SUITE ? 5 : 1;
    logic [K:0] go = 1;
    logic [K-1:0] done;
    int errs [K], checks [K];
    int e, c;
    if (FULL_SUITE) begin : extended
        tb_core #(.P(2), .S(1),  .WMAX(8),  .RMAX(32),  .FILE("vec_a.hex")) a (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
        tb_core #(.P(4), .S(3),  .WMAX(16), .RMAX(32),  .FILE("vec_b.hex")) b (.go(go[1]), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
        tb_core #(.P(8), .S(2),  .WMAX(4),  .RMAX(512), .FILE("vec_c.hex")) t (.go(go[2]), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
        tb_core #(.P(8), .S(16), .WMAX(64), .RMAX(512), .FILE("vec_d.hex")) d (.go(go[3]), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
        tb_core #(.P(2), .S(2),  .WMAX(64), .RMAX(4),   .FILE("vec_e.hex")) f (.go(go[4]), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    end else begin : quick
        tb_core #(.P(8), .S(16), .WMAX(64), .RMAX(512), .FILE("vec_quick.hex")) d (.go(go[0]), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    end
    always @(done) for (int i = 0; i < K; i++) if (done[i]) go[i+1] = 1;
    initial begin
        #20ms;
        $display("FAIL timeout");
        $finish;
    end
    initial begin
        wait (&done);
        e = 0; c = 0;
        for (int i = 0; i < K; i++) begin e += errs[i]; c += checks[i]; end
        if (e == 0) $display("PASS %0d checks", c); else $display("FAIL %0d errors in %0d checks", e, c);
        $finish;
    end
endmodule
