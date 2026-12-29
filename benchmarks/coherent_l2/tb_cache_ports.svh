// Directed tests using only the default cache's public ports. Backing words
// encode their addresses. All dirty L1 victims in these sequences fit in L2.
module cache_port_test(input logic go, output logic done = 0,
                       output integer checks = 0, errors = 0);
    localparam integer SETS = 1024, IDS = 16;
    logic clk = 0, rst = 1, req_valid = 0, req_ready, resp_valid, resp_ready = 1;
    always begin wait (go && !done); #5 clk = ~clk; end
    logic [3:0] req_core = 0, resp_core, req_be = 15, mem_ar_id, mem_r_id = 0;
    logic [29:0] req_addr = 0;
    logic [31:0] req_wdata = 0, resp_data, stat_data;
    logic [2:0] req_op = 0, stat_sel = 0;
    logic mem_ar_valid, mem_ar_ready = 1, mem_r_valid = 0, mem_r_ready;
    logic [25:0] mem_ar_line, mem_w_line;
    logic [63:0] mem_r_data = 0, mem_w_data;
    logic mem_w_valid, mem_w_ready = 1, mem_w_last, mem_b_valid = 0;
    coherent_l2 dut(.*);

    task automatic check(input logic ok, input string message);
        checks++;
        if (ok !== 1'b1) begin
            errors++;
            if (errors <= 12) $display("FAIL cache ports @%0t: %s", $time, message);
        end
    endtask
    function automatic logic [31:0] backing(input logic [25:0] line, input logic [3:0] word_index);
        backing = {2'b10, line, word_index};
    endfunction
    function automatic logic [25:0] last_set(input integer tag);
        last_set = {tag[15:0], 10'h3ff};
    endfunction

    logic [IDS-1:0] pending_reads = 0, pending_responses = 0;
    logic [25:0] read_line [0:IDS-1];
    logic [31:0] expected_response [0:IDS-1];
    integer beat [0:IDS-1], cursor, selected;
    integer responses = 0, total_reads = 0, reads_this_reset, counter_checks = 0, resets = 0;
    logic hold_refills = 0, first_request;

    always @(posedge clk) begin
        if (rst) begin
            pending_reads = 0;
            pending_responses = 0;
            reads_this_reset = 0;
            cursor = IDS-1;
            mem_r_valid <= 0;
        end else begin
            if (req_valid && req_ready) begin
                check(!pending_responses[req_core], "second request to a busy core");
                pending_responses[req_core] = 1;
            end
            if (resp_valid && resp_ready) begin
                responses++;
                check(pending_responses[resp_core] && resp_data === expected_response[resp_core],
                      $sformatf("core %0d returned %h, expected %h", resp_core, resp_data, expected_response[resp_core]));
                pending_responses[resp_core] = 0;
            end
            if (mem_ar_valid && mem_ar_ready) begin
                total_reads++;
                reads_this_reset++;
                check(!pending_reads[mem_ar_id], "read ID allocated twice");
                pending_reads[mem_ar_id] = 1;
                read_line[mem_ar_id] = mem_ar_line;
                beat[mem_ar_id] = 0;
            end
            if (mem_r_valid && mem_r_ready) begin
                beat[mem_r_id]++;
                if (beat[mem_r_id] == 8) pending_reads[mem_r_id] = 0;
            end
            if (!mem_r_valid || mem_r_ready) begin
                selected = -1;
                for (integer offset = 0; offset < IDS; offset++)
                    if (selected < 0 && pending_reads[(cursor-offset+IDS) % IDS])
                        selected = (cursor-offset+IDS) % IDS;
                mem_r_valid <= !hold_refills && selected >= 0;
                if (!hold_refills && selected >= 0) begin
                    mem_r_id <= selected;
                    mem_r_data <= {backing(read_line[selected], beat[selected]*2+1),
                                   backing(read_line[selected], beat[selected]*2)};
                    cursor = (selected+IDS-1) % IDS;
                end
            end
            if (mem_w_valid !== 1'b0) check(0, "unexpected external writeback");
        end
    end

    // Enter on a falling edge (or before the first clock). The memory and the
    // cache share one reset edge, including when a live refill is discarded.
    task automatic reset_cache;
        rst = 1;
        req_valid = 0;
        hold_refills = 0;
        @(negedge clk);
        rst = 0;
        first_request = 1;
        resets++;
    endtask
    task automatic send(input integer core_id, input logic [25:0] line, input logic [3:0] word_index,
                        input logic store_word, input logic [31:0] value, expected);
        req_valid = 1;
        req_core = core_id;
        req_addr = {line, word_index};
        req_op = store_word;
        req_wdata = value;
        expected_response[core_id] = expected;
        if (first_request) begin
            // Sample before the sequential update on each prospective handshake.
            repeat (SETS) begin
                @(posedge clk);
                check(req_ready === 1'b0, "accepted a request before clearing every set");
            end
            @(posedge clk);
            check(req_ready === 1'b1, "first request missed the first available cycle");
            first_request = 0;
        end else begin
            @(posedge clk);
            while (req_ready !== 1'b1) @(posedge clk);
        end
        @(negedge clk);
        req_valid = 0;
    endtask
    task automatic drain;
        while (pending_responses != 0) @(negedge clk);
        repeat (5) @(negedge clk);
    endtask
    task automatic transact(input integer core_id, tag, input logic store_word,
                            input logic [31:0] value, expected);
        send(core_id, last_set(tag), 15, store_word, value, expected);
        drain;
    endtask
    task automatic counters(input integer requests, hits, misses, upgrades, probes, dirty_acks, puts, writebacks);
        logic [0:7][31:0] expected;
        expected = {requests, hits, misses, upgrades, probes, dirty_acks, puts, writebacks};
        for (integer i = 0; i < 8; i++) begin
            stat_sel = i;
            @(negedge clk);
            check(stat_data === expected[i], $sformatf("counter %0d read %h, expected %0d", i, stat_data, expected[i]));
            counter_checks++;
        end
        check(reads_this_reset == misses, "memory reads disagree with predicted misses");
    endtask

    initial begin
        wait (go);
        reset_cache;
        hold_refills = 1;
        for (integer c = 0; c < IDS; c++)
            send(c, 26'h3ffffff-c, c, 0, 0, backing(26'h3ffffff-c, c));
        repeat (36) @(negedge clk);
        check(pending_reads === 16'hffff && reads_this_reset == IDS, "all sixteen read IDs must be live together");
        hold_refills = 0;
        drain;
        counters(16, 0, 16, 0, 0, 0, 0, 0);

        // Four dirty L1 ways. Touching tag 0 makes tag 2 the next victim.
        reset_cache;
        for (integer t = 0; t < 4; t++)
            transact(15, t, 1, 32'hdeed1000+t, backing(last_set(t), 15));
        transact(15, 0, 0, 0, 32'hdeed1000);
        transact(15, 4, 1, 32'h55, backing(last_set(4), 15));
        transact(15, 0, 0, 0, 32'hdeed1000);
        counters(5, 0, 5, 0, 0, 0, 1, 0);
        transact(15, 2, 0, 0, 32'hdeed1002);
        counters(6, 1, 5, 0, 0, 0, 2, 0);

        // Fill eight L2 ways, then touch tag 0 and evict tag 4.
        reset_cache;
        for (integer t = 0; t < 8; t++)
            transact(t, t, 0, 0, backing(last_set(t), 15));
        transact(15, 0, 0, 0, backing(last_set(0), 15));
        transact(8, 8, 0, 0, backing(last_set(8), 15));
        transact(0, 0, 0, 0, backing(last_set(0), 15));
        counters(10, 1, 9, 0, 2, 0, 0, 0);
        transact(4, 4, 0, 0, backing(last_set(4), 15));
        counters(11, 1, 10, 0, 3, 0, 0, 0);

        reset_cache;
        transact(0, 0, 1, 1, backing(last_set(0), 15));
        transact(1, 0, 0, 0, 1);
        transact(1, 0, 1, 2, 1);
        counters(3, 2, 1, 1, 2, 1, 0, 0);
        hold_refills = 1;
        send(3, 26'h3ffffff, 15, 0, 0, backing(26'h3ffffff, 15));
        repeat (18) @(negedge clk);
        check(pending_reads != 0 && pending_responses === 16'h0008, "reset needs a live refill from core 3");
        reset_cache;
        transact(1, 0, 0, 0, backing(last_set(0), 15));
        counters(1, 0, 1, 0, 0, 0, 0, 0);
        check(resets == 5 && responses == 40 && total_reads == 34 && counter_checks == 56,
              "incomplete port sequence");
        $display("cache ports: %0d checks, %0d counter reads, %0d responses, %0d memory reads, %0d resets, %0d errors",
                 checks, counter_checks, responses, total_reads, resets, errors);
        done = 1;
    end

    initial begin
        wait (go);
        repeat (15000) @(posedge clk);
        if (!done) $fatal(1, "FAIL cache port sequence timeout");
    end
endmodule
