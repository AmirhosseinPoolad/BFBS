// Bench for jpegls_codec: plays the images of images.hex (see gen_images.py) and compares every byte of the files, first at full speed, where the
// rate is checked too, then with gaps and a blocked output. After that one-clock resets at every clock of an image and its file, each followed
// at once by another image whose file is checked; the same inside a run.
`timescale 1ns/1ps
module tb_jpegls_codec #(parameter int MAXW = 4096);
    localparam int MAXL = 65536, MAXI = 64, XW = $clog2(MAXW + 1);
    logic          clk = 0, rst = 1, in_valid = 0, in_ready, out_valid, out_ready, out_last;
    logic [XW-1:0] in_width = 0;
    logic [15:0]   in_height = 0;
    logic [7:0]    in_pixel = 0, out_byte;
    jpegls_codec #(.MAXW(MAXW)) dut (.*);
    always #5 clk = ~clk;

    logic [19:0] vec [0:MAXL-1];
    int          at_image [0:MAXI-1], at_file [0:MAXI-1], file_len [0:MAXI-1];
    int          images = 0, lines = 0;
    int          now = 0, errors = 0, checks = 0, files = 0;
    task automatic fail(input string what);
        errors++;
        if (errors <= 10) $display("FAIL %s, clock %0d", what, now);
        if (errors == 1 && $test$plusargs("stop")) $finish;
    endtask

    // ------------------------------------------------------------ files
    logic       may_take = 0;
    bit         hold_last = 0;                          // the last byte of each file held back for 600 clocks
    int         last_age = 0;
    assign out_ready = may_take && !(hold_last && out_last && last_age < 600);
    always @(posedge clk) last_age <= (out_valid === 1'b1 && out_last === 1'b1 && !out_ready) ? last_age + 1 : 0;
    int         due [0:7];                              // images whose files are expected
    int         head = 0, tail = 0, pos = 0, slow = 0, blocked = 0, hold_until = 0, t_end = 0;
    bit         held = 0;
    logic [8:0] shown;
    logic [8:0] want;
    always @(posedge clk) begin
        now       <= now + 1;
        may_take  <= (now >= hold_until) && ($urandom_range(99) >= slow);
        if (rst) begin
            head <= tail;
            pos  <= 0;
            held <= 0;
        end else begin
            if (held && (out_valid !== 1'b1 || {out_last, out_byte} !== shown)) fail("output changed while blocked");
            held  <= out_valid && !out_ready;
            shown <= {out_last, out_byte};
            if (out_valid && !out_ready) blocked++;
            if (out_valid !== 1'b0) begin
                if (head == tail) fail("byte without an image");
                else if (out_ready) begin
                    want = vec[at_file[due[head % 8]] + pos][8:0];
                    checks++;
                    if ({out_last, out_byte} !== want)
                        fail($sformatf("image %0d byte %0d: %h last %b, expected %h last %b", due[head % 8], pos, out_byte, out_last, want[7:0], want[8]));
                    pos <= pos + 1;
                    if (pos == file_len[due[head % 8]] - 1) begin
                        pos   <= 0;
                        head  <= head + 1;
                        files <= files + 1;
                        t_end <= now;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------ images
    int waits, gap_seen = 0, w, h, l, rep, took, full = 0;
    task automatic quiet();
        in_valid  <= 0;
        in_width  <= XW'($urandom);
        in_height <= 16'($urandom);
        in_pixel  <= 8'($urandom);
    endtask
    task automatic send(input int n, input int gaps);
        w     = int'(vec[at_image[n]][15:0]);
        h     = int'(vec[at_image[n] + 1][15:0]);
        l     = at_image[n] + 2;
        rep   = 0;
        waits = 0;
        for (int i = 0; i < w * h; i++) begin
            while (gaps > 0 && $urandom_range(99) < gaps) begin
                quiet();
                @(posedge clk);
            end
            in_valid <= 1;
            in_pixel <= vec[l][7:0];
            in_width  <= (i == 0) ? XW'(w) : XW'($urandom);         // only the values with the first pixel count
            in_height <= (i == 0) ? 16'(h) : 16'($urandom);
            @(posedge clk);
            took = 0;
            while (in_ready !== 1'b1) begin
                took++;
                if (took > 200000) begin
                    $display("FAIL input stuck at clock %0d", now);
                    $finish;
                end
                @(posedge clk);
            end
            if (i > 0) waits += took;
            if (i == 0) begin
                due[tail % 8] = n;
                tail = tail + 1;
            end
            if (rep > 0) begin
                rep--;
                if (rep == 0) l += 2;
            end else if (vec[l+1][19:16] == 4'd5) rep = int'(vec[l+1][15:0]);
            else l++;
        end
        quiet();
    endtask
    task automatic drain();
        took = 0;
        while (head != tail) begin
            @(posedge clk) #1;
            took++;
            if (took > 200000) begin
                $display("FAIL file incomplete at clock %0d", now);
                $finish;
            end
        end
    endtask

    // the next pixel may come; gives up after a time no image needs
    task automatic wait_ready();
        took = 0;
        while (in_ready !== 1'b1) begin
            @(posedge clk);
            took++;
            if (took > 200000) begin
                $display("FAIL no in_ready at clock %0d", now);
                $finish;
            end
        end
    endtask
    // image n broken off by a one-clock reset k clocks after its first pixel (n < 0: no image), with a pixel at the port in that clock or
    // not; then image b
    task break_off(input int n, input int k, input bit offer);
        fork : some
            begin
                if (n >= 0) send(n, 0);
                forever @(posedge clk);
            end
            repeat (k + 1) @(posedge clk);
        join_any
        disable some;
        quiet();
        if (offer) begin                                        // lost
            in_valid  <= 1;
            in_width  <= XW'(5);
            in_height <= 16'd5;
        end
        rst <= 1;
        @(posedge clk);
        if (dut.in_run && dut.run_index != 0 && dut.run_cnt != 0) run_resets++;
        if (in_valid && in_ready && n < 0) idle_offers++;
        rst        <= 0;
        hold_until <= 0;
        quiet();
        resets++;
        t_rst = now;
        @(posedge clk);
        while (in_ready !== 1'b1 && now - t_rst < 2000) @(posedge clk);
        if (now - t_rst != 368) fail($sformatf("in_ready %0d clocks after a reset", now - t_rst));
        #1 send(b, 0);
        drain();
    endtask

    int behind = 0;                                             // clocks in which the next image was under way behind such a byte
    always @(posedge clk) if (hold_last && !rst && out_valid && out_last && !out_ready && tail - head > 1) behind++;

    int total, a, b, resets = 0, t_rst = 0, run_resets = 0, idle_offers = 0;
    initial begin
        $readmemh("images.hex", vec);
        while (lines < MAXL - 1 && vec[lines][19:16] !== 4'd15 && ^vec[lines] !== 1'bx) begin
            if (vec[lines][19:16] == 4'd1) begin
                at_image[images] = lines;
                images++;
            end
            if (vec[lines][19:16] == 4'd4 && vec[lines-1][19:16] != 4'd4) at_file[images-1] = lines;
            if (vec[lines][19:16] == 4'd4) file_len[images-1] = lines - at_file[images-1] + 1;
            lines++;
        end
        if (images < 3 || vec[lines] !== {4'd15, 16'(images)}) begin
            $display("FAIL: images.hex incomplete");
            $finish;
        end
        quiet();
        @(posedge clk);
        rst <= 0;
        for (int pass = 0; pass < 2; pass++) begin
            slow = 0;
            for (int n = 0; n < images; n++) begin
                if (pass == 1) begin
                    slow = (n % 3 == 0) ? 70 : 20;
                    if (n % 4 == 1) hold_until <= now + 4000;
                end
                if (pass == 0 || int'(vec[at_image[n] + 1][15:0]) < 60000) begin
                    send(n, (pass == 0 || n % 4 == 1) ? 0 : 25);
                    // little data: never a stop, although the pixels come at full speed
                    if (pass == 0 && 2 * file_len[n] < w * h && waits != 0) fail($sformatf("image %0d: %0d clocks without in_ready", n, waits));
                    if (waits > 0) full++;
                    if (n % 2 == 0) begin                           // the end of the file and the clearing; else the next image waits at the port
                        drain();
                        wait_ready();
                        if (pass == 0 && now - t_end != 367) fail($sformatf("in_ready %0d clocks after the last byte", now - t_end));
                    end
                end
            end
            drain();
            $display("pass %0d: %0d files, clock %0d", pass + 1, files, now);
        end
        slow = 50;                                      // the file whose data end with ff: every place of its last bytes blocked at some time
        repeat (20) send(images - 3, 0);
        drain();
        slow      = 0;
        hold_last = 1;
        for (int n = 0; n < 6; n++) send((n % 2) ? 1 : images - 2, 0);
        drain();
        hold_last = 0;
        if (behind < 300) fail("no image started behind a blocked last byte");
        a     = images - 2;
        b     = images - 1;
        total = int'(vec[at_image[a]][15:0]) * int'(vec[at_image[a] + 1][15:0]) + file_len[a] + 30;
        for (int i = 0; i < total + 12; i++) begin
            wait_ready();
            hold_until <= (i % 4 == 3) ? now + 10000 : 0;           // sometimes with bytes waiting
            break_off(a, (i < total) ? i : total + 31 * (i - total), i % 2 == 1);       // the last ones during the clearing
        end
        for (int i = 0; i < 60; i++) begin                          // a constant image: one run over all lines
            wait_ready();
            break_off(images - 4, 14 + i, i % 2 == 1);
        end
        for (int i = 0; i < 4; i++) begin                           // idle, with a first pixel at the port in the reset clock
            wait_ready();
            break_off(-1, i, 1);
        end
        repeat (600) @(posedge clk);
        $display("%0d images, %0d files, %0d bytes compared, %0d resets, %0d clocks with a blocked output, %0d images stopped by a full memory", images, files, checks,
                 resets, blocked, full);
        if (files < 2 * images - 1 + 20 + resets) fail("number of files");
        if (run_resets < 40 || idle_offers < 4) fail($sformatf("only %0d resets in a run, %0d with a first pixel", run_resets, idle_offers));
        if (full < 3) fail("the codeword memory was hardly ever full");
        if (errors == 0) $display("PASS %0d checks", checks);
        else $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
    initial begin
        #50ms;
        $display("FAIL timeout, %0d errors", errors);
        $finish;
    end
endmodule
