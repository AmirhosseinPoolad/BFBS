// Self-checking testbench for fm_index. Vectors and expected results come from gen_vectors.py, which
// derives the results by searching the text itself, not from an FM-index.
//  - every record of every read is compared, in order within the read; missing, extra or unknown
//    records fail. Each clock checks busy against accepted headers and accepted end records.
//  - one read at a time: the clocks per read must match the number of passes the search needs
//  - streams: throughput limit; repeated with input gaps, random output stalls and long output blocks
//    that fill all FIFOs (passes are repeated then); the root merge must alternate; restarted after one-clock
//    resets at random times (index and registers must survive). A one-clock reset at each of the first 60
//    clocks of a stream of very short reads must leave nothing behind, and the whole stream must
//    then run (a thread credit too many or too few shows there)
//  - reads go to the engines in turn as long as another engine has a free thread
// Define FM_INDEX_EXTENDED to add u_small (2 engines, 32 buckets) and all of small.hex.
// Both modes run u_cfg at the two-bucket minimum and u_full at the default size with the largest text it holds;
// full.hex loads only the words those reads need, all others stay X.
`timescale 1ns/1ns

module fm_harness #(
    parameter int ENGINES = 2,
    parameter int BUCKETS = 32,
    parameter int COPIES  = 1,          // each read is sent this many times with different ids
    parameter int RESETS  = 4           // restarts per stream
) ();
    localparam int BW = $clog2(BUCKETS), RW = BW + 6, BEATS = (128 + 4*RW + 31) / 32;
    localparam int MAXB = 8192, MAXE = 32768;

    logic clk = 0, run = 0, rst = 1;
    always #5 if (run) clk = ~clk;

    logic          cfg_valid = 0;
    logic [1:0]    cfg_sel = 0;
    logic [BW+2:0] cfg_addr = 0;
    logic [31:0]   cfg_data = 0;
    logic          rd_valid = 0, rd_ready;
    logic [31:0]   rd_data = 0;
    logic          res_valid, res_ready = 1, res_done, res_strand, busy;
    logic [15:0]   res_id;
    logic [RW:0]   res_pos;
    logic [7:0]    res_len, res_aux, res_hits;
    fm_index #(.ENGINES(ENGINES), .BUCKETS(BUCKETS)) dut (.*);

    integer errors = 0, checks = 0, seed = 5, n_done = 0, cyc = 0;
    task fail(input [8*32-1:0] what, input [63:0] got, input [63:0] exp);
        begin
            errors = errors + 1;
            if (errors <= 20) $display("ERROR %m %0t: %0s got %0h expected %0h", $time, what, got, exp);
            if (errors == 200) begin $display("FAIL too many errors"); $finish; end
        end
    endtask

    // ------------------------------------------------------------ vectors of the current case
    logic [31:0]  beat   [0:MAXB-1];             // input stream
    logic [73:0]  want   [0:MAXE-1];             // done, id, strand, pos, len, aux, hits
    integer       r_beat [0:1023], r_exp [0:1023], r_pass [0:1023];   // first beat, first record, passes
    integer       n_beat, n_exp, n_read, sum_pass, max_pass;
    integer       nxt [0:65535];                  // next expected record of an id
    bit [65535:0] open_ids;

    // ------------------------------------------------------------ input driver
    integer bp = 0, blim = 0, gap = 0, stall = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (stall == 100) res_ready <= (cyc % 4500) >= 4000;       // long blocks
        else res_ready <= ($unsigned($random(seed)) % 100) >= stall;
        if (rst) rd_valid <= 0;
        else begin
            if (rd_valid && rd_ready === 1'b1) bp = bp + 1;
            if (rd_ready === 1'bx) fail("rd_ready unknown", 0, 1);
            if (!rd_valid || rd_ready) begin
                rd_valid <= (bp < blim) && ($unsigned($random(seed)) % 100) >= gap;
                rd_data  <= beat[bp];
            end
        end
    end

    // Parse the accepted input stream at the host port. A zero-length header consumes no body.
    // The level at this edge reflects the transfers and synchronous reset at the previous edge.
    integer body_words_left = 0, pending_reads = 0, busy_checks = 0, peak_pending = 0;
    bit busy_initialized = 0;
    always @(posedge clk) begin
        if (busy_initialized) begin
            busy_checks = busy_checks + 1;
            if (busy !== (pending_reads != 0)) fail("busy across read", busy, pending_reads != 0);
        end
        if (rst) begin
            body_words_left = 0;
            pending_reads = 0;
            busy_initialized = 1;
        end else begin
            if (res_valid && res_ready && res_done) begin
                if (pending_reads == 0) fail("end without accepted header", 0, 1);
                pending_reads = pending_reads - 1;
            end
            if (rd_valid && rd_ready) begin
                if (body_words_left == 0) begin
                    pending_reads = pending_reads + 1;
                    body_words_left = ($unsigned(rd_data[23:16]) + 15) / 16;
                end else body_words_left = body_words_left - 1;
            end
            if (pending_reads > peak_pending) peak_pending = pending_reads;
        end
    end

    // ------------------------------------------------------------ result checker
    logic        held = 0;
    logic [73:0] got, was, exp;
    integer      last_done = 0;
    always @(posedge clk) begin
        got = {res_done, res_id, res_strand, 32'($signed(res_pos)), res_len, res_aux, res_hits};
        if (rst) held <= 0;
        else begin
            if (held && (res_valid !== 1'b1 || got !== was)) fail("stalled record changed", got, was);
            held <= (res_valid === 1'b1) && !res_ready;
            was  <= got;
            if (res_valid !== 1'b0 && res_ready) begin
                checks = checks + 1;
                if (^res_id === 1'bx || !open_ids[res_id]) fail("record of a read not open", res_id, 0);
                else begin
                    exp = want[nxt[res_id]];
                    if (got !== exp) begin
                        fail("record", got[63:0], exp[63:0]);
                        $display("      id %0h done %0b/%0b strand %0b/%0b", res_id, res_done, exp[73], res_strand, exp[56]);
                    end
                    nxt[res_id] = nxt[res_id] + 1;
                    if (res_done) begin
                        open_ids[res_id] = 1'b0;
                        n_done = n_done + 1;
                        last_done = cyc;
                    end
                end
            end
        end
    end

    task cfg(input [1:0] sel, input integer a, input [31:0] d);
        begin
            cfg_valid <= 1; cfg_sel <= sel; cfg_addr <= (BW+3)'(a); cfg_data <= d;
            @(posedge clk);
            cfg_valid <= 0;
        end
    endtask

    task open_all;                               // all reads of the case become expected
        begin
            open_ids = '0;
            for (int i = 0; i < n_read; i++) begin
                nxt[beat[r_beat[i]][15:0]] = r_exp[i];
                open_ids[beat[r_beat[i]][15:0]] = 1'b1;
            end
            n_done = 0;
        end
    endtask

    task finish_reads(input integer n);          // wait for n reads, then make sure nothing else comes
        integer lim;
        begin
            lim = cyc + 20000 + 40 * sum_pass;
            while (n_done < n && cyc < lim) @(posedge clk);
            if (n_done != n) fail("reads finished", n_done, n);
        end
    endtask

    integer quiet = 0;                           // no throughput line
    task stream(input integer g, s);
        integer c0, bound;
        begin
            gap = g; stall = s;
            open_all;
            c0 = cyc; bp = 0; blim = n_beat;
            finish_reads(n_read);
            repeat (3) @(posedge clk);
            if (busy !== 1'b0) fail("busy after the last record", busy, 0);
            repeat (100) @(posedge clk);
            // One pass per engine and clock while enough reads wait, then the longest reads run out.
            if (g == 0 && s == 0) begin
                bound = n_beat + (sum_pass * 13) / (ENGINES * 10) + 16 * max_pass + 200;
                if (quiet == 0) $display("%m: %0d reads, %0d passes in %0d clocks (limit %0d)", n_read, sum_pass,
                         last_done - c0, bound);
                if (last_done - c0 > bound) fail("throughput", last_done - c0, bound);
            end
        end
    endtask

    task restart(input integer after);           // reset in full flight
        begin
            gap = 0; stall = 20 * (after % 4);
            open_all;
            bp = 0; blim = n_beat;
            repeat (after) @(posedge clk);
            rst <= 1; blim = 0;
            @(posedge clk);
            rst <= 0;
            open_ids = '0;
            @(posedge clk);
        end
    endtask

    task reset_sweep;                            // nothing may come out after the reset
        begin
            for (int d = 1; d <= 60; d++) begin
                restart(d);
                stall = 0;
                repeat (300) @(posedge clk);
                if (busy !== 1'b0) fail("busy after reset", busy, 0);
                quiet = 1;
                stream(0, 0);
                quiet = 0;
            end
        end
    endtask

    task single;                                 // one read at a time, clocks checked
        integer c0, t;
        begin
            gap = 0; stall = 0;
            open_all;
            blim = 0; bp = 0;
            for (int i = 0; i < n_read; i++) begin
                repeat ($unsigned($random(seed)) % 20) @(posedge clk);
                blim = (i + 1 < n_read) ? r_beat[i+1] : n_beat;
                while (bp < blim) @(posedge clk);
                c0 = cyc;
                finish_reads(i + 1);
                t = last_done - c0 - 16 * r_pass[i];
                if (t < 0 || t > 32) fail("clocks beyond 16 per pass", t, 32);
                @(posedge clk);
                if (busy !== 1'b0) fail("busy after the last record", busy, 0);
            end
        end
    endtask

    // In a text of 33 C bases, the suffixes are ordered by length. The first suffix matching
    // 32 C bases is row 32, at text position 1. Its sampled position is used directly. The
    // reverse complement has no match. Each engine must return a hit followed by the final record.
    task config_reset;
        logic [BEATS*32-1:0] bucket;
        logic [15:0] id;
        integer prior_checks;
        begin
            run = 1;
            rst <= 1; @(posedge clk); rst <= 0;
            bucket = '0;
            for (int row = 0; row < 33; row++) bucket[2*row +: 2] = 2'd1;
            cfg(0, 0, 1); cfg(0, 1, 1); cfg(0, 2, 34); cfg(0, 3, 34);
            cfg(0, 4, 34); cfg(0, 5, 33); cfg(0, 6, 32); cfg(0, 7, 1); cfg(0, 8, 1);
            cfg(2, 1, 1);
            n_read = 2; n_beat = 6; n_exp = 4; sum_pass = 132; max_pass = 66;
            for (int i = 0; i < n_read; i++) begin
                id = 16'(i+1);
                r_beat[i] = 3*i; r_exp[i] = 2*i;
                beat[3*i] = {8'd0, 8'd32, id};
                beat[3*i+1] = 32'h55555555; beat[3*i+2] = 32'h55555555;
                want[2*i]   = {1'b0, id, 1'b0, 32'd1, 8'd32, 8'd0, 8'd1};
                want[2*i+1] = {1'b1, id, 1'b0, 32'd1, 8'd32, 8'd0, 8'd1};
            end
            quiet = 1;
            for (int port = 1; port <= 2; port++) begin
                for (int delay_clks = 1; delay_clks <= 4; delay_clks++) begin
                    if (port == 1) begin
                        for (int i = 0; i < BEATS; i++) cfg(1, i, 0);
                        for (int i = 0; i < BEATS; i++) cfg(1, i, bucket[32*i +: 32]);
                    end else begin
                        cfg(2, 1, 7);
                        cfg(2, 1, 1);
                    end
                    repeat (delay_clks-1) @(posedge clk);
                    rst <= 1;
                    if (port == 1) cfg(0, 6, 128);     // reset must ignore this min_len
                    else           cfg(2, 1, 7);       // and this suffix-array write
                    rst <= 0;
                    prior_checks = checks;
                    stream(0, 0);
                    if (checks-prior_checks != 4) fail("config reset record count", checks-prior_checks, 4);
                end
            end
            // Attempt a bucket commit on a reset edge with poisoned staged data.
            for (int i = 0; i < BEATS-1; i++) cfg(1, i, 0);
            rst <= 1; cfg(1, BEATS-1, 0); rst <= 0;
            stream(0, 0);
            // An ignored fragment must also leave the previously accepted fragment in place.
            cfg(1, 0, bucket[31:0]);
            rst <= 1; cfg(1, 0, 0); rst <= 0;
            for (int i = 1; i < BEATS; i++) cfg(1, i, bucket[32*i +: 32]);
            stream(0, 0);
            if (checks != 40) fail("config reset total records", checks, 40);
            $display("%m: %0d configuration reset records, %0d errors", checks, errors);
            run = 0;
        end
    endtask

    // ------------------------------------------------------------ file interpreter
    logic [255:0] ln;
    task play(input [8*16-1:0] name);
        integer fd, kind, a, len, r, k, nb0, ne0, nr0;
        logic [219:0] d;
        begin
            fd = $fopen(name, "r");
            if (fd == 0) begin fail("vector file missing", 0, 1); kind = 0; end else kind = 7;
            run = 1;
            rst <= 1; @(posedge clk); rst <= 0; @(posedge clk);
            n_beat = 0; n_exp = 0; n_read = 0; sum_pass = 0; max_pass = 0;
            while (kind != 0) begin
                r = $fscanf(fd, "%h", ln);
                if (r != 1) begin fail("vector file", r, 1); ln = 0; end
                kind = ln[255:252]; a = ln[251:224]; d = ln[219:0];
                case (kind)
                    1: cfg(2'd0, a, d[31:0]);
                    2: for (int i = 0; i < BEATS; i++) cfg(2'd1, a * 8 + i, 32'(d >> (32 * i)));
                    3: cfg(2'd2, a, d[31:0]);
                    4: begin
                        r_beat[n_read] = n_beat; r_exp[n_read] = n_exp;
                        beat[n_beat] = d[31:0]; n_beat = n_beat + 1;
                        len = d[23:16];
                        n_read = n_read + 1;
                    end
                    5: for (int i = 0; i < 96 && len > 0; i = i + 16) begin
                        beat[n_beat] = 32'(d >> (2 * i)); n_beat = n_beat + 1;
                        len = len - 16;
                    end
                    6: begin
                        want[n_exp] = d[73:0]; n_exp = n_exp + 1;
                        if (d[73]) begin
                            r_pass[n_read-1] = d[105:74];
                            sum_pass = sum_pass + d[105:74];
                            if (r_pass[n_read-1] > max_pass) max_pass = r_pass[n_read-1];
                        end
                    end
                    7: begin
                        nb0 = n_beat; ne0 = n_exp; nr0 = n_read;
                        sum_pass = sum_pass * COPIES;
                        for (int c = 1; c < COPIES; c++) begin
                            for (int i = 0; i < nr0; i++) begin
                                r_beat[n_read] = r_beat[i] + c * nb0;
                                r_exp[n_read] = r_exp[i] + c * ne0;
                                r_pass[n_read] = r_pass[i];
                                n_read = n_read + 1;
                            end
                            for (int i = 0; i < nb0; i++) begin beat[n_beat] = beat[i]; n_beat = n_beat + 1; end
                            for (int i = 0; i < ne0; i++) begin
                                want[n_exp] = want[i];
                                want[n_exp][72:57] = want[i][72:57] ^ 16'(c << 8);
                                n_exp = n_exp + 1;
                            end
                            for (int i = 0; i < nr0; i++) beat[r_beat[i] + c * nb0][15:0] = beat[r_beat[i]][15:0] ^ 16'(c << 8);
                        end
                        if (n_beat > MAXB || n_exp > MAXE || n_read > 1024) fail("bench arrays too small", 0, 1);
                        repeat (20) @(posedge clk);
                        if (a != 0) begin
                            single;
                            if (a == 2) reset_sweep;
                        end else begin
                            stream(0, 0);
                            for (k = 0; k < RESETS; k++)
                                restart(1 + $unsigned($random(seed)) % ((k % 2) ? 120 : 2500));
                            if (n_read >= 30) begin
                                stream(40, 0);
                                stream(0, 85);
                            end
                            stream(0, 100);
                        end
                        n_beat = 0; n_exp = 0; n_read = 0; sum_pass = 0; max_pass = 0;
                    end
                    default: ;
                endcase
            end
            $fclose(fd);
            run = 0;
        end
    endtask

    // ------------------------------------------------------------ use of the engines, stalled passes
    integer sent [0:ENGINES-1], n_replay = 0, n_replay_end = 0, n_both = 0, used_min;
    integer credit_wait_clocks = 0;       // a pending header waits because all thread credits are in use
    logic   granted = 1;
    logic [ENGINES-1:0] avail_was = 0;           // engines with a free thread when pick was chosen
    initial for (int i = 0; i < ENGINES; i++) sent[i] = 0;
    always @(posedge clk) begin
        if (!rst && dut.head_go && dut.pick == dut.dst && (avail_was & ~(ENGINES'(1) << dut.dst)) != 0)
            fail("engine chosen twice in a row", dut.pick, avail_was);
        avail_was <= rst ? '0 : dut.avail;
    end
    always @(posedge clk) if (!rst) begin
        if (rd_valid && !dut.body && !rd_ready && dut.avail == '0) credit_wait_clocks = credit_wait_clocks + 1;
        if (dut.d_valid && dut.d_first) sent[dut.d_eng] = sent[dut.d_eng] + 1;
        if (dut.g_eng[0].u_eng.run && dut.g_eng[0].u_eng.rec_v && !dut.g_eng[0].u_eng.room)
            if (dut.g_eng[0].u_eng.rec_done) n_replay_end = n_replay_end + 1;
            else n_replay = n_replay + 1;
        if (dut.g_node[1].u_m.take && (|dut.g_node[1].u_m.i_valid)) begin
            if (&dut.g_node[1].u_m.i_valid) begin
                n_both = n_both + 1;
                if (dut.g_node[1].u_m.sel === granted) fail("merge does not alternate", granted, !granted);
            end
            granted = dut.g_node[1].u_m.sel;
        end
    end else granted = 1;
    task summary;
        begin
            used_min = sent[0];
            for (int i = 0; i < ENGINES; i++) if (sent[i] < used_min) used_min = sent[i];
            $display("%m: %0d records checked, %0d errors; every engine got at least %0d reads, %0d + %0d passes repeated in engine 0, %0d merges with both waiting",
                     checks, errors, used_min, n_replay, n_replay_end, n_both);
            if (used_min == 0) fail("engine never used", 0, 1);
            if (n_both == 0) fail("merge never contended", 0, 1);
        end
    endtask
endmodule

module tb_fm_index;
    fm_harness #(.ENGINES(2), .BUCKETS(2)) u_cfg ();
`ifdef FM_INDEX_EXTENDED
    fm_harness #(.ENGINES(2), .BUCKETS(32)) u_small ();
`endif
    fm_harness #(.ENGINES(16), .BUCKETS(73728), .COPIES(16), .RESETS(1)) u_full ();
    integer errors;
    initial begin
        u_cfg.config_reset;
        $display("Config busy checks %0d, peak outstanding %0d", u_cfg.busy_checks, u_cfg.peak_pending);
        u_full.play("full.hex");
        u_full.summary;
        $display("Default batch: %0d header wait clocks with all 256 credits issued", u_full.credit_wait_clocks);
        if (u_full.credit_wait_clocks == 0) u_full.fail("no wait for a thread", 0, 1);
        $display("Default busy checks %0d, peak outstanding %0d", u_full.busy_checks, u_full.peak_pending);
        errors = u_cfg.errors + u_full.errors;
`ifdef FM_INDEX_EXTENDED
        u_small.play("small.hex");
        u_small.summary;
        if (u_small.n_replay == 0 || u_small.n_replay_end == 0) u_small.fail("no pass was ever repeated", 0, 1);
        $display("Extended busy checks %0d, peak outstanding %0d", u_small.busy_checks, u_small.peak_pending);
        errors = errors + u_small.errors;
`endif
        if (errors == 0) $display("PASS");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
    initial begin
        #400000000;
        $display("FAIL timeout");
        $finish;
    end
endmodule
