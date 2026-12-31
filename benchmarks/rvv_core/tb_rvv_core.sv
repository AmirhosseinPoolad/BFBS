// Self-checking bench. gen_rvv.py writes programs and the results that an instruction-level model expects; each environment
// loads them through the host port, runs them and compares cause, stop address and the memory (as hashes of 128-byte
// blocks). Programs end by storing all vector registers, scalar registers and vector CSRs. Checked in every clock: h_ready
// only while halted and never during a reset, no unknown handshake or status, read data only for reads, status stable while halted.
// The default run takes a few minutes: every instruction form, legality, resets and host gaps with 8 lanes (short.hex), the cold start and
// a strip-mined kernel at the default size (short_default.hex). EXTENDED = 1 adds the long directed, random, encoding and reset files; that takes hours:
//   iverilog -g2012 -s tb_rvv_core -Ptb_rvv_core.EXTENDED=1 -o /tmp/rvv.vvp tb_rvv_core.sv rvv_core.sv && vvp -n /tmp/rvv.vvp
`timescale 1ns/1ps

module rvv_env #(
    parameter int LANES = 8,
    parameter int DMEM_WORDS = 256,
    parameter string FILE = "random.hex",
    parameter int MAXW = 131072,
    parameter bit GAPS = 0,                                              // idle clocks between host transfers
    parameter int ID = 0
) (
    output logic   done,
    output integer errors,
    output integer checks
);
    logic        clk = 0, rst = 1, start = 0;
    logic [31:0] start_pc = 0, halt_pc, h_addr = 0, h_wdata = 0, h_rdata;
    logic [1:0]  cause;
    logic        halted, h_valid = 0, h_ready, h_we = 0, h_imem = 0, h_rvalid;
    always #5 if (!done) clk = ~clk;

    rvv_core #(.LANES(LANES), .DMEM_WORDS(DMEM_WORDS)) dut (.*);

    logic [31:0] vec [MAXW];
    integer      p, ncmd, runs, aborts, stops, timed;
    integer      outstanding;
    integer      seed;

    task automatic fail(input string what);
        errors = errors + 1;
        if (errors <= 20) $display("[%0d] ERROR t=%0t command %0d: %s", ID, $time, ncmd, what);
        if (errors == 20) begin
            $display("FAIL: stopped after 20 errors");
            $finish;
        end
    endtask

    // ---- every clock
    logic        was_halted;
    logic [33:0] was;
    logic        quiet;                                                  // halted for two clocks without start or reset
    initial begin
        quiet = 0; was_halted = 0; was = 0; outstanding = 0;
    end
    always @(posedge clk) begin
        if (^{halted, h_ready, h_rvalid} === 1'bx && !rst && ncmd > 0) fail("unknown status");
        if (h_ready === 1'b1 && halted !== 1'b1) fail("h_ready while running");
        if (rst && h_ready !== 1'b0) fail("h_ready during a reset");
        if (h_rvalid === 1'b1 && outstanding == 0) fail("read data without a read");
        outstanding = outstanding + (h_valid && h_ready && !h_we ? 1 : 0) - (h_rvalid === 1'b1 ? 1 : 0);
        if (quiet && {cause, halt_pc} !== was) fail("cause or halt_pc changed while halted");
        quiet = halted === 1'b1 && !start && !rst;
        was   = {cause, halt_pc};
    end

    // ---- host port
    task automatic host(input logic we, input logic im, input logic [31:0] addr, input logic [31:0] data);
        integer n;
        if (GAPS && $urandom(seed) % 4 == 0) begin
            h_valid <= 0;
            repeat (1 + $unsigned($urandom(seed)) % 3) @(posedge clk);
        end
        h_valid <= 1; h_we <= we; h_imem <= im; h_addr <= addr | ($urandom(seed) & 3); h_wdata <= data;
        n = 0;
        @(posedge clk);
        while (h_ready !== 1'b1 && n < 1000) begin
            n = n + 1;
            @(posedge clk);
        end
        if (n == 1000) fail("host transfer not taken");
    endtask

    function automatic logic [31:0] xs(input logic [31:0] s);
        s = s ^ (s << 13);
        s = s ^ (s >> 17);
        xs = s ^ (s << 5);
    endfunction

    task automatic fill(input logic [31:0] addr, input integer n, input logic [31:0] s0, input integer mode);
        logic [31:0] s, w;
        s = s0;
        for (int i = 0; i < n; i++) begin
            s = xs(s);
            w = s;
            s = xs(s);
            if (mode == 1) begin
                for (int k = 0; k < 4; k++)
                    if (((s >> (4*k)) & 3) == 0)
                        case ((s >> (4*k + 2)) & 3)
                            0:       w[8*k +: 8] = 8'h00;
                            1:       w[8*k +: 8] = 8'h7f;
                            2:       w[8*k +: 8] = 8'h80;
                            default: w[8*k +: 8] = 8'hff;
                        endcase
            end else if (mode == 2) begin
                case (s[1:0])
                    0:       w[31:16] = 16'h0000;
                    1:       w[31:16] = 16'h7fff;
                    2:       w[31:16] = 16'h8000;
                    default: w[31:16] = 16'hffff;
                endcase
                case (s[4:2])
                    0:       w[15:0] = 16'h0000;
                    1:       w[15:0] = 16'h7fff;
                    2:       w[15:0] = 16'h8000;
                    3:       w[15:0] = 16'hffff;
                    4:       w[15:0] = 16'h0001;
                    5:       w[15:0] = 16'hff00;
                    6:       w[15:0] = 16'h7f80;
                    default: w[15:0] = 16'h80ff;
                endcase
            end
            host(1, 0, addr + 4*i, w);
        end
        h_valid <= 0;
    endtask

    // ---- compare n blocks; reads and data overlap
    task automatic compare(input logic [31:0] addr, input integer n, input integer at);
        fork
            begin
                for (int i = 0; i < 32*n; i++) host(0, 0, addr + 4*i, 0);
                h_valid <= 0;
            end
            begin
                logic [31:0] h;
                integer      w;
                for (int k = 0; k < n; k++) begin
                    h = 32'h811c9dc5;
                    for (int i = 0; i < 32; i++) begin
                        w = 0;
                        @(posedge clk);
                        while (h_rvalid !== 1'b1 && w < 1000) begin
                            w = w + 1;
                            @(posedge clk);
                        end
                        h = {h[26:0], h[31:27]} ^ h_rdata;
                        h = h * 32'h9e3779b1;
                    end
                    checks = checks + 1;
                    if (h !== vec[at + k]) fail($sformatf("memory block %h: hash %h, expected %h", addr + 128*k, h, vec[at + k]));
                end
            end
        join
    endtask

    task automatic go(input logic [31:0] pc);
        start <= 1; start_pc <= pc | ($urandom(seed) & 3);
        @(posedge clk);
        start <= 0;
    endtask

    // one clock of reset with a transfer and a start offered; neither may be taken
    task automatic reset_clock;
        rst <= 1; start <= 1; start_pc <= 0;
        h_valid <= 1; h_we <= $urandom(seed); h_imem <= $urandom(seed); h_addr <= $urandom(seed); h_wdata <= $urandom(seed);
        @(posedge clk);
        rst <= 0; start <= 0; h_valid <= 0;
    endtask

    // d counts edges from the accepted host write. Check early cancellation,
    // reset on the commit edge, and reset one edge after commit.
    task automatic host_write_reset;
        localparam int COMMIT_DELAY = LANES <= 16 ? 2 : 3;
        logic [31:0] original, updated, expected;
        integer wait_cycles;
        for (int d = 1; d <= COMMIT_DELAY + 1; d++) begin
            original = 32'h5a00_0010 + d;
            updated = ~original;
            host(1, 0, 'h40, original);
            h_valid <= 0;
            repeat (COMMIT_DELAY) @(posedge clk);
            host(1, 0, 'h40, updated);
            h_valid <= 0;
            repeat (d - 1) @(posedge clk);
            reset_clock;
            repeat (COMMIT_DELAY + 1) @(posedge clk);
            host(0, 0, 'h40, 0);
            h_valid <= 0;
            wait_cycles = 0;
            while (h_rvalid !== 1'b1 && wait_cycles < 32) begin
                @(posedge clk);
                wait_cycles++;
            end
            expected = d < COMMIT_DELAY ? original : updated;
            checks++;
            if (h_rvalid !== 1'b1 || h_rdata !== expected)
                fail($sformatf("reset %0d edges after write: valid=%b data=%h expected=%h", d, h_rvalid, h_rdata, expected));
        end
    endtask

    integer n, clocks;
    initial begin
        errors = 0; checks = 0; done = 0; p = 0; ncmd = 0; runs = 0; aborts = 0; stops = 0; timed = 0; seed = 77 + ID;
        $readmemh(FILE, vec);
        @(posedge clk);
        rst <= 0;
        while (!done) begin
            ncmd = ncmd + 1;
            case (vec[p])
                1: begin
                    fill(vec[p+1], vec[p+2], vec[p+3], vec[p+4]);
                    p = p + 5;
                end
                2: begin
                    for (int i = 0; i < vec[p+2]; i++) host(1, 1, vec[p+1] + 4*i, vec[p+3+i]);
                    h_valid <= 0;
                    p = p + 3 + vec[p+2];
                end
                3: begin
                    h_we <= 0; h_imem <= 0;
                    go(vec[p+1]);
                    clocks = 0;
                    @(posedge clk);
                    if (GAPS) begin                                      // no effect while running
                        start <= 1; start_pc <= 32'h40;
                    end
                    n = vec[p+4] == 0 ? 400000 : vec[p+4] + 1;
                    while (halted !== 1'b1 && clocks < n) begin
                        clocks = clocks + 1;
                        @(posedge clk);
                        start <= 0;
                    end
                    checks = checks + 1;
                    runs   = runs + 1;
                    if (h_ready !== 1'b1) fail("memory not ready for reads when the program has ended");
                    if (halted !== 1'b1) begin
                        fail($sformatf("program does not end within %0d clocks", n));
                        $display("FAIL: timeout");
                        $finish;
                    end
                    if (cause !== vec[p+2][1:0] || halt_pc !== vec[p+3])
                        fail($sformatf("cause %0d at %h, expected %0d at %h", cause, halt_pc, vec[p+2], vec[p+3]));
                    if (vec[p+2] == 2) stops = stops + 1;
                    if (vec[p+4] != 0) begin
                        timed  = timed + 1;
                        checks = checks + 1;
                        if (clocks > vec[p+4]) fail($sformatf("%0d clocks, limit %0d", clocks, vec[p+4]));
                    end
                    if ($test$plusargs("clocks")) $display("[%0d] command %0d: %0d clocks, limit %0d", ID, ncmd, clocks, vec[p+4]);
                    p = p + 5;
                end
                4: begin
                    compare(vec[p+1], vec[p+2], p + 3);
                    p = p + 3 + vec[p+2];
                end
                5: begin
                    go(vec[p+1]);
                    repeat (vec[p+2]) @(posedge clk);
                    if (halted !== 1'b1) aborts = aborts + 1;
                    reset_clock;
                    #1;
                    outstanding = 0;
                    checks = checks + 1;
                    if (halted !== 1'b1 || cause !== 2'd0 || halt_pc !== 0) fail("not halted with cause 0 and halt_pc 0 after a reset");
                    p = p + 3;
                end
                6: begin
                    for (int k = 0; k < 8; k++) begin                    // k clocks after a read was taken: no data may follow
                        host(0, 0, 0, 0);
                        h_valid <= 0;
                        repeat (k) @(posedge clk);
                        reset_clock;
                        #1;
                        outstanding = 0;
                        repeat (12) @(posedge clk);
                    end
                    p = p + 1;
                end
                7: begin
                    host_write_reset;
                    p = p + 1;
                end
                15: begin
                    checks = checks + 1;
                    if (vec[p+1] !== ncmd - 1) fail("vector file damaged");
                    $display("[%0d] LANES=%0d %s: checks=%0d errors=%0d runs=%0d stopped by an instruction=%0d timed=%0d resets while running=%0d t=%0t",
                             ID, LANES, FILE, checks, errors, runs, stops, timed, aborts, $time);
                    done = 1;
                end
                default: begin
                    fail("unknown command in the vector file");
                    $display("FAIL: vector file");
                    $finish;
                end
            endcase
        end
    end
endmodule

module tb_rvv_core #(parameter bit EXTENDED = 0);
    localparam int N = EXTENDED ? 10 : 2;
    logic   [N-1:0] done;
    integer errors [N];
    integer checks [N];
    rvv_env #(.ID(8), .LANES(8), .FILE("short.hex"), .GAPS(1)) s0 (.done(done[0]), .errors(errors[0]), .checks(checks[0]));
    rvv_env #(.ID(9), .LANES(128), .DMEM_WORDS(2048), .MAXW(1024), .FILE("short_default.hex")) s1 (.done(done[1]), .errors(errors[1]), .checks(checks[1]));
    if (EXTENDED) begin : g_ext
        rvv_env #(.ID(0), .LANES(8), .FILE("directed.hex"), .GAPS(1)) e0 (.done(done[2]), .errors(errors[2]), .checks(checks[2]));
        rvv_env #(.ID(1), .LANES(8), .FILE("random.hex")) e1 (.done(done[3]), .errors(errors[3]), .checks(checks[3]));
        rvv_env #(.ID(2), .LANES(8), .FILE("encoding.hex")) e2 (.done(done[4]), .errors(errors[4]), .checks(checks[4]));
        rvv_env #(.ID(3), .LANES(16), .FILE("wide.hex")) e3 (.done(done[5]), .errors(errors[5]), .checks(checks[5]));
        rvv_env #(.ID(4), .LANES(8), .FILE("reset.hex")) e4 (.done(done[6]), .errors(errors[6]), .checks(checks[6]));
        rvv_env #(.ID(5), .LANES(128), .DMEM_WORDS(2048), .FILE("default.hex")) e5 (.done(done[7]), .errors(errors[7]), .checks(checks[7]));
        rvv_env #(.ID(6), .LANES(8),  .MAXW(32), .FILE("cold.hex")) e6 (.done(done[8]), .errors(errors[8]), .checks(checks[8]));
        rvv_env #(.ID(7), .LANES(32), .MAXW(32), .FILE("cold.hex")) e7 (.done(done[9]), .errors(errors[9]), .checks(checks[9]));
    end

    integer e, c;
    initial begin
        #1;
        wait (&done);
        #1;
        e = 0; c = 0;
        for (int i = 0; i < N; i++) begin
            e = e + errors[i];
            c = c + checks[i];
        end
        if (e == 0 && c > 0) $display("PASS: %0d checks", c);
        else                 $display("FAIL: %0d errors in %0d checks", e, c);
        $finish;
    end
    initial begin
        #1000000000;                                                     // 100M clocks
        $display("FAIL: timeout");
        $finish;
    end
endmodule
