// Bench for kalman_nav: plays vectors.hex (see gen_vectors.py) twice, first without a pause, where the rate is checked too, then with
// random gaps and a slow output. After that one-clock resets at every clock of a series of commands, each followed at once by the first
// segment of the file, whose answers show every register that is not cleared.
`timescale 1ns/1ps
module tb_kalman_nav;
    localparam int MAX = 16384, W = 436;
    logic        clk = 0, rst = 1, in_valid = 0, in_ready, out_valid, out_ready = 0;
    logic [3:0]  in_op = 0, out_word;
    logic [1:0]  in_axis = 0, out_axis;
    logic [47:0] in_data = 0, out_data;
    logic [33:0] in_var = 0;
    logic [2:0]  out_flags;
    kalman_nav dut (.*);
    always #5 clk = ~clk;

    logic [W-1:0] vec [0:MAX-1];
    logic [W-1:0] cur;
    int           errors = 0, checks = 0, now = 0, lines = 0;
    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL %s, clock %0d", what, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // ------------------------------------------------------------ answers
    logic [W-1:0] due [0:15];                           // expected answers under way
    int           head = 0, tail = 0, word = 0, answers = 0, stalls = 0;
    bit           ignore = 0, held = 0;
    logic [56:0]  shown;
    int           slow = 0;                             // percent of clocks in which the output is blocked
    logic [W-1:0] e;
    logic [47:0]  want;
    always @(posedge clk) begin
        now <= now + 1;
        out_ready <= ($urandom_range(99) >= slow);
        if (rst) begin
            head <= tail;
            word <= 0;
            held <= 0;
        end else begin
            if (held && (out_valid !== 1'b1 || {out_data, out_axis, out_word, out_flags} !== shown)) fail("answer changed while blocked");
            held   <= out_valid && !out_ready;
            shown <= {out_data, out_axis, out_word, out_flags};
            if (out_valid && !out_ready) stalls++;
            if (out_valid !== 1'b0 && !ignore) begin
                if (head == tail) fail("answer without a command");
                else if (out_ready) begin
                    e    = due[head % 16];
                    want = (word == 0) ? e[339 -: 48] : 48'($signed(e[291 - 36*(word-1) -: 36]));
                    checks++;
                    if (out_data !== want || out_flags !== e[2:0] || out_word !== 4'(word) || out_axis !== e[425:424])
                        fail($sformatf("answer %0d word %0d: axis %0d word %0d %h flags %b, expected axis %0d %h flags %b", answers, word,
                                       out_axis, out_word, out_data, out_flags, e[425:424], want, e[2:0]));
                    word <= (word == 8) ? 0 : word + 1;
                    if (word == 8) begin
                        head <= head + 1;
                        answers++;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------ commands
    int  last = 0, spacing = 0, took;
    bit  timed = 0;
    task automatic offer(input logic [3:0] op, input logic [1:0] axis, input logic [47:0] data, input logic [33:0] v);
        in_valid <= 1;
        in_op    <= op;
        in_axis  <= axis;
        in_data  <= data;
        in_var   <= v;
    endtask
    task automatic idle();
        in_valid <= 0;
        in_op    <= 4'($urandom);
        in_axis  <= 2'($urandom);
        in_data  <= {$urandom, 16'($urandom)};
        in_var   <= {2'($urandom), $urandom};
    endtask
    task automatic send(input logic [W-1:0] l, input bit fast);
        if (!fast && $urandom_range(2) == 0) begin
            idle();
            repeat ($urandom_range(120)) @(posedge clk);
        end
        offer(l[431:428], l[425:424], l[423:376], l[373:340]);
        took = 0;
        @(posedge clk);
        while (in_ready !== 1'b1) begin
            took++;
            if (took > 3000) begin
                $display("FAIL input stuck at clock %0d", now);
                $finish;
            end
            @(posedge clk);
        end
        if (l[435:432] == 4'd1) begin
            due[tail % 16] = l;
            tail = tail + 1;
        end
        if (fast && timed && slow == 0 && now - last != spacing) fail($sformatf("%0d clocks since the last command, not %0d", now - last, spacing));
        last    = now;
        timed   = 1;
        spacing = (l[431:428] == 4'd3) ? 7 : (l[425:424] == 2'd3 || l[431:428] > 4'd2) ? 2 : (l[431:428] == 4'd0) ? 23 : 80;
    endtask
    task automatic drain();
        idle();
        took = 0;
        while (head != tail) begin
            @(posedge clk) #1;
            took++;
            if (took > 3000) begin
                $display("FAIL answer missing at clock %0d", now);
                $finish;
            end
        end
        timed = 0;
        repeat (3) @(posedge clk);
    endtask
    task automatic pulse();                             // one clock of reset; the next command may be offered in the clock after it
        rst <= 1;
        @(posedge clk);
        rst <= 0;
        timed = 0;
    endtask

    int first, k, resets = 0;
    initial begin
        $readmemh("vectors.hex", vec);
        while (lines < MAX && vec[lines][435:432] !== 4'd15 && ^vec[lines] !== 1'bx) lines++;
        if (lines == 0 || lines == MAX || vec[lines][435:432] !== 4'd15 || vec[lines][423:376] !== 48'(lines)) begin
            $display("FAIL: vectors.hex incomplete");
            $finish;
        end
        first = 0;
        while (vec[first][435:432] != 4'd2) first++;
        for (int pass = 0; pass < 2; pass++) begin
            slow = (pass == 0) ? 0 : 50;
            @(posedge clk);
            pulse();
            for (int i = 0; i < lines; i++) begin
                cur = vec[i];
                if (cur[435:432] == 4'd2) begin
                    drain();
                    pulse();
                end else send(cur, pass == 0);
            end
            drain();
            $display("pass %0d: %0d answers, clock %0d", pass + 1, answers, now);
        end
        for (k = 0; k < 170; k++) begin                 // k: clocks from the first command to the reset
            slow   = (k % 3 == 0) ? 100 : 0;
            ignore = 1;
            fork : series
                begin
                    send({4'd0, 4'd3, 4'd0, 48'd30000000, 36'd0, 340'd0}, 1);
                    for (int i = 4; i < 7; i++) send({4'd0, 4'(i), 4'd0, 48'd999999, 36'd0, 340'd0}, 1);
                    send({4'd0, 4'd7, 4'd0, 48'd1, 36'd0, 340'd0}, 1);
                    for (int a = 0; a < 3; a++) for (int i = 8; i < 11; i++)
                        send({4'd0, 4'(i), 4'(a), 48'd1234567890, 36'd987654321, 340'd0}, 1);
                    send({4'd0, 4'd0, 4'(k % 3), 48'd77777777, 36'd0, 340'd0}, 1);
                    send({4'd0, 4'(1 + k / 3 % 2), 4'd1, 48'd1234567890, 36'd987654, 340'd0}, 1);
                    idle();
                    forever @(posedge clk);
                end
                repeat (k) @(posedge clk);
            join_any
            disable series;
            if (k % 2 == 1) offer(4'(3 + k / 2 % 8), 2'(k % 3), 48'd55555555, 34'd4444444);   // lost, as rst is high
            else idle();
            pulse();
            ignore = 0;
            slow   = 0;
            resets++;
            for (int i = 0; i < first; i++) send(vec[i], 1);
            drain();
        end
        repeat (200) @(posedge clk);
        $display("%0d lines, %0d answers, %0d resets, %0d clocks with a blocked output", lines, answers, resets, stalls);
        if (answers != 2 * count_answers() + resets * 12) fail("number of answers");
        if (errors == 0) $display("PASS %0d checks", checks);
        else $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    function automatic int count_answers();
        count_answers = 0;
        for (int i = 0; i < lines; i++) if (vec[i][435:432] == 4'd1) count_answers++;
    endfunction
endmodule
