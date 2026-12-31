// Bench for fp64_divsqrt: the operations of vectors.hex (see gen_vectors.py) with result, flags and latency, random operations
// against the simulator's own real arithmetic, and one-clock resets at every clock of an operation.
`timescale 1ns/1ps
module tb_fp64_divsqrt;
    logic        clk = 0, rst = 1, in_valid = 0, in_ready, in_op = 0, out_valid, out_ready = 0;
    logic [2:0]  in_rm = 0;
    logic [63:0] in_a = 0, in_b = 0, out_data;
    logic [4:0]  out_flags;
    always #5 clk = ~clk;
    fp64_divsqrt dut (.*);

    localparam int MAXN = 65536, LONG = 37, SHORT = 2;
    logic [207:0] mem [0:MAXN-1];
    int           n_vec = 0, errors = 0, checks = 0, now = 0;
    int           n_long = 0, n_short = 0, n_stall = 0, n_reset = 0, n_real = 0, n_taken = 0, n_dropped = 0;
    int           seen_flag [0:4], seen_rm [0:15];

    // ------------------------------------------------------------ expected results, in order
    typedef struct packed {
        logic        op, no_flags;
        logic [2:0]  rm;
        logic [4:0]  flags;
        logic [63:0] a, b, r;
    } exp_t;
    exp_t        want, cur;
    logic        busy = 0;                          // an operation is inside
    int          t_in = 0;
    logic        held = 0;
    logic [68:0] was;
    int          out_pct = 100;

    task automatic fail(input string what);
        errors++;
        if (errors <= 10)
            $display("FAIL %s: op %0d rm %0d a %h b %h, got %h %b, expected %h %b, clock %0d", what, cur.op, cur.rm, cur.a, cur.b,
                     out_data, out_flags, cur.r, cur.flags, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // operands that decide the result, from their classes
    function automatic logic decided(input exp_t x);
        logic ax, bx;
        ax = (x.a[62:52] == 11'h7ff) || (x.a[62:0] == 0);
        bx = (x.b[62:52] == 11'h7ff) || (x.b[62:0] == 0);
        decided = x.op ? ax || x.a[63] : ax || bx;
    endfunction

    always @(posedge clk) begin
        now       <= now + 1;
        out_ready <= ($urandom_range(99) < out_pct);
        if (rst) begin
            if (busy) n_dropped++;
            busy <= 0;
            held <= 0;
        end else begin
            if (in_ready !== !busy) fail("in_ready");
            if (in_valid && in_ready === 1'b1) begin
                cur  <= want;
                n_taken++;
                busy <= 1;
                t_in <= now;
            end
            if (out_valid !== 1'b0 && out_valid !== 1'b1) fail("out_valid unknown");
            if (busy && !held && out_valid !== (now - t_in >= (decided(cur) ? SHORT : LONG))) fail("latency");
            if (!busy && out_valid !== 1'b0) fail("result without an operation");
            if (held && (out_valid !== 1'b1 || {out_data, out_flags} !== was)) fail("result changed while stalled");
            held <= out_valid && !out_ready;
            was  <= {out_data, out_flags};
            if (out_valid === 1'b1 && !out_ready) n_stall++;
            if (out_valid === 1'b1 && out_ready) begin
                checks++;
                if (out_data !== cur.r) fail("result");
                if (!cur.no_flags && out_flags !== cur.flags) fail("flags");
                if (decided(cur)) n_short++;
                else n_long++;
                for (int k = 0; k < 5; k++) if (out_flags[k]) seen_flag[k]++;
                seen_rm[{cur.op, cur.rm}]++;
                busy <= 0;
            end
        end
    end

    // ------------------------------------------------------------ input side
    task automatic offer(input exp_t x);
        want     <= x;
        in_valid <= 1;
        in_op    <= x.op;
        in_rm    <= x.rm;
        in_a     <= x.a;
        in_b     <= x.b;
    endtask
    task automatic withdraw();                      // other values while nothing is offered
        in_valid <= 0;
        in_op    <= 1'($urandom);
        in_rm    <= 3'($urandom);
        in_a     <= {$urandom, $urandom};
        in_b     <= {$urandom, $urandom};
    endtask
    task automatic send(input exp_t x, input int gap);
        repeat (gap) @(posedge clk);
        offer(x);
        do @(posedge clk); while (in_ready !== 1'b1);
        withdraw();
    endtask
    task automatic drain();
        @(posedge clk);
        while (busy) @(posedge clk);
    endtask
    function automatic exp_t vec(input int k);
        logic [207:0] m;
        m = mem[k];
        vec.op       = m[204];
        vec.no_flags = 1'b0;
        vec.rm       = m[202:200];
        vec.flags    = m[196:192];
        vec.a        = m[191:128];
        vec.b        = m[127:64];
        vec.r        = m[63:0];
    endfunction
    function automatic exp_t real_case(input logic op);
        logic [63:0] a, b;
        a = {$urandom, $urandom};
        b = {$urandom, $urandom};
        a[62:52] = 11'($urandom_range(1500, 600));
        b[62:52] = 11'($urandom_range(1500, 600));
        if (op) a[63] = 1'b0;
        real_case.op       = op;
        real_case.no_flags = 1'b1;
        real_case.rm       = 3'd0;
        real_case.flags    = 5'd0;
        real_case.a        = a;
        real_case.b        = b;
        real_case.r        = op ? $realtobits($sqrt($bitstoreal(a))) : $realtobits($bitstoreal(a) / $bitstoreal(b));
    endfunction

    int idle = 0;
    always @(posedge clk) begin
        idle <= (out_valid === 1'b1 && out_ready) || rst ? 0 : idle + 1;
        if (idle == 5000) begin
            $display("FAIL timeout at clock %0d", now);
            $finish;
        end
    end

    exp_t x [0:3];
    initial begin
        for (int k = 0; k < 5; k++) seen_flag[k] = 0;
        for (int k = 0; k < 16; k++) seen_rm[k] = 0;
        $readmemh("vectors.hex", mem);
        while (n_vec < MAXN && mem[n_vec][207:204] !== 4'hf && ^mem[n_vec] !== 1'bx) n_vec++;
        if (n_vec == MAXN || mem[n_vec][207:192] !== 16'hf000 || mem[n_vec][191:0] !== 192'(n_vec) || n_vec < 1000) begin
            $display("FAIL: vectors.hex incomplete");
            $finish;
        end
        withdraw();
        repeat (2) @(posedge clk);
        rst <= 0;
        for (int k = 0; k < n_vec; k++) begin
            if (k % 64 == 0) out_pct = (k / 64) % 4 == 3 ? 15 : (k / 64) % 4 == 2 ? 60 : 100;
            send(vec(k), $urandom_range(3) == 0 ? $urandom_range(45) : 0);
        end
        drain();
        out_pct = 100;
        for (int k = 0; k < 6000; k++) begin
            send(real_case(k % 3 == 2), 0);
            n_real++;
        end
        drain();
        // reset after every number of clocks, then the next operation at once. x[0], x[1] long, x[2], x[3] short
        x[0] = real_case(0);
        x[1] = real_case(1);
        x[2] = vec(0);
        x[3] = vec(1);
        for (int k = 0; k < n_vec; k++) if (decided(vec(k)) && mem[k][196:192] == 5'd8) x[2] = vec(k);      // 1 / 0
        for (int k = 0; k < n_vec; k++) if (decided(vec(k)) && mem[k][196:192] == 5'd16) x[3] = vec(k);     // invalid
        for (int s = 0; s < 4; s++)
            for (int f = 0; f < 4; f++)
                for (int slow = 0; slow < 2; slow++)
                    for (int t = 0; t <= (s < 2 ? LONG : SHORT) + 6; t++) begin
                        out_pct = slow ? 0 : 100;                       // slow: the result is waiting
                        repeat (2) @(posedge clk);
                        send(x[s], 0);
                        repeat (t) @(posedge clk);
                        rst <= 1;
                        if (t % 2 == 1) offer(x[f ^ 1]);                 // an operation offered during the reset is not taken
                        @(posedge clk);
                        rst     <= 0;
                        out_pct = 100;
                        n_reset++;
                        send(x[f], 0);
                        drain();
                    end
        repeat (100) @(posedge clk);
        $display("%0d vectors, %0d real cases, %0d resets; %0d long and %0d short operations, %0d stalled clocks", n_vec, n_real,
                 n_reset, n_long, n_short, n_stall);
        $display("flags NV %0d DZ %0d OF %0d UF %0d NX %0d", seen_flag[4], seen_flag[3], seen_flag[2], seen_flag[1], seen_flag[0]);
        for (int k = 0; k < 5; k++) if (seen_flag[k] < 20) fail("flag not covered");
        for (int k = 0; k < 16; k++) if (seen_rm[k] < 20) fail("rounding mode not covered");
        if (n_taken != n_vec + n_real + 2 * n_reset || checks != n_taken - n_dropped) fail("number of results");
        if (errors == 0) $display("PASS %0d checks", checks);
        else $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
endmodule
