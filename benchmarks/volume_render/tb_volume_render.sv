// Self-checking bench for volume_render. gen_scenes.py computes the images; every pixel of every frame is compared.
// Define VOLUME_RENDER_FULL for both complete scene sets and the exhaustive reset and stall regression.
// The standard run checks the first 22 small scenes (parallel and perspective views, every highlight exponent, early ends of rays) and the
// last two, one of them with more rays than setup, queue and engines hold, miss-to-hit resets, and both host-loaded 24-engine views.
// Full regression, small size (N = 16, 2 engines): all scenes at full speed, with the first write of a scene in the clock after done and the start
// together with the last write; again with pauses, reads of the last image during the rendering, writes and starts offered while
// busy; then one-clock resets at every clock of a short frame, each followed at once by a checked frame.
// A separate sweep aborts a transparent pixel and immediately starts a nontransparent replacement at the same address.
// Full regression, default size: two frames of the volume built by shape().
// Ray setup alone at LN = 8, the largest volume: 1500 rays, one per clock or with gaps, against a search through all steps.
`timescale 1ns/1ps

module vr_env #(parameter int LN = 4, ENG = 2, SMALL = 1, FULL = 1, parameter FILE = "scenes_s.txt") (
    input  logic clk,
    input  logic go,
    output logic ended,
    output int   errors, checks
);
    localparam int AW = 3 * LN - 3;
    logic              rst = 1, wr_valid = 0, start = 0, rd_valid = 0;
    logic              wr_ready, busy, done, rd_dvalid;
    logic [1:0]        wr_sel  = '0;
    logic [AW-1:0]     wr_addr = '0;
    logic [63:0]       wr_data = '0;
    logic [15:0]       rd_addr = '0;
    logic [31:0]       rd_data;
    volume_render #(.LN(LN), .ENG(ENG)) dut (.*);

    int now = 0;
    always @(posedge clk) now <= now + 1;

    task automatic fail(input string what);
        errors = errors + 1;
        if (errors <= 10) $display("FAIL (N=%0d) %s, clock %0d", 1 << LN, what, now);
    endtask

    // ---- the scenes
    localparam int LINES = 40000;
    logic [7:0]  tag [LINES];
    logic [31:0] arg [LINES];
    logic [63:0] val [LINES];
    int          count = 0;
    task automatic load;
        int fd, r;
        logic [7:0]  t;
        logic [31:0] a;
        logic [63:0] v;
        fd = $fopen(FILE, "r");
        if (fd == 0) fail("no scene file");
        else begin
            r = $fscanf(fd, "%c %h %h\n", t, a, v);
            while (r == 3 && t != "E" && count < LINES) begin
                tag[count] = t;
                arg[count] = a;
                val[count] = v;
                count = count + 1;
                r = $fscanf(fd, "%c %h %h\n", t, a, v);
            end
            if (r != 3 || t != "E" || a != count) fail("scene file damaged");
            $fclose(fd);
        end
    endtask

    // ---- images: the one the host reads now and the one under way
    logic [31:0] shown [65536];
    logic [31:0] next  [65536];
    logic        shown_ok = 0;
    int          shown_n  = 0, next_n = 0, width = 1, height = 1, shown_w = 1, samples = 0;

    // ---- status and read port in every clock
    logic        busy_e = 0;                                    // expected busy, except for its end
    logic        now_done;
    logic [2:0]  rv_e = '0;
    logic [2:0]  ok_e = '0;
    logic [31:0] rd_e [3];
    int          idx;
    int          frames_done = 0, done_reads = 0, busy_reads = 0;
    logic        in_image;
    assign now_done = busy_e && !busy;
    logic seen_rst = 0;                                         // nothing is checked before the first reset
    always @(posedge clk) if (rst) seen_rst <= 1;
    always @(posedge clk) if (seen_rst) begin
        if (done !== (now_done && !rst_was)) fail("done");
        if (!busy_e && busy !== 1'b0) fail("busy without a frame");
        if (wr_ready !== !busy) fail("wr_ready");
        if (rd_dvalid !== rv_e[2]) fail("rd_dvalid");
        if (rv_e[2] && ok_e[2]) begin
            checks = checks + 1;
            if (rd_data !== rd_e[2]) fail($sformatf("pixel %h, expected %h", rd_data, rd_e[2]));
        end
        rv_e    <= rst ? 3'd0 : {rv_e[1:0], rd_valid};
        // the images change places in the clock of done
        if (done === 1'b1) begin
            for (int i = 0; i < next_n; i++) shown[i] = next[i];
            shown_n = next_n;
            shown_w = width;
            shown_ok = 1;
            frames_done <= frames_done + 1;
        end
        idx     = int'(rd_addr[15:8]) * shown_w + int'(rd_addr[7:0]);
        // an address chosen before the images changed places may lie outside the new one
        in_image = shown_ok && int'(rd_addr[7:0]) < shown_w && int'(rd_addr[15:8]) < shown_n / shown_w;
        ok_e    <= {ok_e[1:0], rd_valid && in_image};
        rd_e[0] <= shown[idx];
        rd_e[1] <= rd_e[0];
        rd_e[2] <= rd_e[1];
        if (rd_valid && in_image && done) done_reads <= done_reads + 1;
        if (rd_valid && in_image && busy) busy_reads <= busy_reads + 1;
        busy_e  <= !rst && (start && !busy || busy_e && busy);
        if (rst) shown_ok = 0;
    end
    logic rst_was = 1;
    always @(posedge clk) rst_was <= rst;

    // ---- host
    int  pause = 0, disturb = 0, refused = 0;
    task automatic idle(input int n);
        repeat (n) @(posedge clk);
    endtask
    task automatic put(input logic [1:0] sel, input logic [31:0] a, input logic [63:0] v);
        if (pause > 0 && $urandom % 100 < pause) begin
            wr_valid <= 0;
            idle(1 + $urandom % 3);
        end
        wr_valid <= 1;
        wr_sel   <= sel;
        wr_addr  <= AW'(a);
        wr_data  <= v;
    endtask
    task automatic taken;
        @(posedge clk);
        while (!wr_ready) @(posedge clk);
    endtask

    // the whole last image, one read per clock
    task automatic read_image;
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++) begin
                rd_valid <= 1;
                rd_addr  <= {8'(y), 8'(x)};
                @(posedge clk);
            end
        rd_valid <= 0;
    endtask

    int t0, clocks;
    // writes from line i on, the frame behind them with its image; gives the line after it. The last image is read meanwhile.
    task automatic play(inout int i, input logic with_read);
        int n;
        fork
            if (with_read) read_image();
            while (tag[i] != "N") begin
                case (tag[i])
                    "R": put(2'd0, arg[i], val[i]);
                    "T": put(2'd1, arg[i], val[i] | 64'hffff_ff00_0000_0000);
                    "V": put(2'd2, arg[i], val[i]);
                    "I": put(2'd3, arg[i], val[i]);
                    default: $fatal(1, "unknown write tag %c on line %0d", tag[i], i + 1);
                endcase
                i = i + 1;
                if (tag[i] != "N") taken();                     // the last write goes together with the start
            end
        join
        samples = arg[i];
        i = i + 1;
        start  <= 1;
        width   = arg[i];
        height  = int'(val[i]);
        i = i + 1;
        n = 0;
        while (n < width * height) begin
            for (int k = 0; k < int'(val[i]); k++) next[n + k] = arg[i];
            n = n + int'(val[i]);
            i = i + 1;
        end
        next_n = n;
        @(posedge clk);
        start    <= 0;
        wr_valid <= 0;
        t0 = now;
    endtask

    // the writes of a scene without its frame; later scenes build on them
    task automatic writes_only(inout int i);
        int n, area;
        while (tag[i] != "N") begin
            put((tag[i] == "R") ? 2'd0 : (tag[i] == "T") ? 2'd1 : (tag[i] == "V") ? 2'd2 : 2'd3, arg[i], val[i]);
            taken();
            i = i + 1;
        end
        wr_valid <= 0;
        area = int'(arg[i + 1]) * int'(val[i + 1]);
        i = i + 2;
        n = 0;
        while (n < area) begin
            n = n + int'(val[i]);
            i = i + 1;
        end
    endtask

    task automatic wait_done;
        int limit;
        limit = now + 60000 + samples * 3 + width * height * 3;     // one ray takes up to 48 * 1023 clocks
        while (done !== 1'b1 && now < limit) begin
            if (disturb != 0) begin
                // nothing of this may be taken: busy is high at the edge after next unless the frame ends
                wr_valid <= busy && !ending && $urandom % 2 == 0;
                wr_sel   <= 2'($urandom);
                wr_addr  <= AW'($urandom);
                wr_data  <= {$urandom, $urandom};
                start    <= busy && !ending && $urandom % 4 == 0;
                rd_valid <= shown_ok && $urandom % 3 != 0;
                rd_addr  <= {8'($urandom % (shown_n / shown_w)), 8'($urandom % shown_w)};
                if (wr_valid && !wr_ready) refused = refused + 1;
            end
            @(posedge clk);
        end
        wr_valid <= 0;
        start    <= 0;
        rd_valid <= 0;
        if (done !== 1'b1) begin                                    // the host port stays closed: nothing more can be checked
            fail("no end of the frame");
            $display("FAIL %0d errors", errors);
            $finish;
        end
        clocks = now - t0;
    endtask
    // the last pixels are under way: the bench then offers nothing more
    logic ending;
    assign ending = !dut.gen && dut.open < 17'd3;

    logic [ENG-1:0] returned = '0;
    always @(posedge clk) if (!rst) returned <= returned | dut.px_pop;

    int i, frame_line, pass_pixels, scene_count;
    initial begin
        ended  = 0;
        errors = 0;
        checks = 0;
        load();
        wait (go);
        idle(4);
        if (!SMALL && FULL) begin
            -> fill;
            rst <= 0;
            for (int k = 0; k < 2**AW; k += 29) begin
                logic [63:0] w;
                for (int b = 0; b < 8; b++)
                    w[8*b +: 8] = shape(2 * (k % 2**(LN-1)) + b % 2, 2 * ((k >> (LN-1)) % 2**(LN-1)) + (b / 2) % 2, 2 * (k >> (2*LN-2)) + b / 4);
                put(2'd2, k, w);
                taken();
            end
            wr_valid <= 0;
            $display("N=%0d: volume written, clock %0d", 1 << LN, now);
        end
        rst <= 0;
        @(posedge clk);
        for (int pass = 1; pass <= (SMALL && FULL ? 2 : 1); pass++) begin
            pause   = (pass == 1) ? 0 : 20;
            disturb = (pass == 1) ? 0 : 1;
            i     = 0;
            pass_pixels = 0;
            scene_count = 0;
            while (i < count) begin
                if (!FULL && SMALL && scene_count == 22)
                    for (int k = 22; k < 89; k++) writes_only(i);
                scene_count++;
                frame_line = i;
                play(i, frame_line != 0);
                pass_pixels += width * height;
                wait_done();
                if ($test$plusargs("trace")) $display("frame %0d: %0d x %0d, %0d samples, %0d clocks, %0d errors", frames_done, width, height, samples, clocks, errors);
                if (pass == 1 && !SMALL) $display("N=%0d: %0d x %0d pixels, %0d samples in %0d clocks", 1 << LN, width, height, samples, clocks);
                if (SMALL && pass == 1 && frame_line == 0) begin
                    reset_between_images();
                    offers_at_the_end();
                end
                if (pass == 2) idle($urandom % 5);
            end
            read_image();
            idle(8);
            // The default pass issues one read per pixel and has no random or reset reads.
            if (!SMALL && checks != pass_pixels)
                fail($sformatf("compared %0d default pixels, expected %0d", checks, pass_pixels));
            if (!FULL && (scene_count != (SMALL ? 24 : 2) || pass_pixels != (SMALL ? 2193 : 176))) fail("incomplete short scene set");
            if (!SMALL && returned !== {ENG{1'b1}}) fail("missing pixels from an engine");
            if (pass == 2 && (refused < 1000 || busy_reads < 1000 || done_reads < 10)) fail("too little offered while busy");
            $display("N=%0d pass %0d: %0d frames, %0d pixels compared, clock %0d", 1 << LN, pass, frames_done, checks, now);
        end
        if (SMALL && FULL) resets();
        ended = 1;
    end

    // Interrupt a miss at every clock, then render a hit at the same pixel address.
    // The first small scene has one pixel at y=7. With y=N the whole ray misses.
    task automatic reset_between_images;
        logic [31:0] hit_pixel;
        int miss_clocks, checks_before;
        checks_before = checks;
        hit_pixel = next[0];
        read_image();
        idle(4);
        put(0, 1, 64'd1 << (LN + 20));
        next[0] = 0;
        start <= 1;
        taken();
        wr_valid <= 0;
        start <= 0;
        t0 = now;
        wait_done();
        miss_clocks = clocks;
        read_image();
        idle(4);
        for (int offset = 0; offset < miss_clocks; offset++) begin
            put(0, 1, 64'd1 << (LN + 20));
            next[0] = 0;
            start <= 1;
            taken();
            wr_valid <= 0;
            start <= 0;
            idle(offset);
            rst <= 1;
            @(posedge clk);
            rst <= 0;
            put(0, 1, 64'd7 << 20);
            next[0] = hit_pixel;
            start <= 1;
            taken();
            wr_valid <= 0;
            start <= 0;
            t0 = now;
            while (done !== 1'b1 && now - t0 < 512) @(posedge clk);
            if (done !== 1'b1) fail($sformatf("replacement frame timed out after reset at offset %0d", offset));
            read_image();
            idle(4);
            if (errors != 0) begin
                $display("reset offset %0d", offset);
                disable reset_between_images;
            end
        end
        if (checks != checks_before + 2 + miss_clocks) fail("missing miss-to-hit pixel comparisons");
        $display("N=%0d: %0d miss-to-hit reset offsets", 1 << LN, miss_clocks);
    endtask

    // Offers held over the end of a frame. In the last 1, 2 or 3 busy clocks a start and a write that would blacken the image are
    // offered; in the clock of done a start and the write that moves the ray out of the volume. Only the latter two may be taken.
    // The pixel is read in every clock, so the change of images is seen from both sides.
    // The length of a frame depends on the turn of the engines at its start; with starts a multiple of 48 clocks apart it is constant.
    task automatic same_turn;
        while (now % 48 != 0) @(posedge clk);
    endtask
    task automatic one_pixel_frame(output int len);             // from the clock after the start to the clock of done
        len = 0;
        while (done !== 1'b1 && len < 512) begin
            @(posedge clk);
            len++;
        end
    endtask
    task automatic offers_at_the_end;
        logic [31:0] hit_pixel;
        int hit_len, miss_len, len, checks_before;
        hit_pixel = next[0];
        checks_before = checks;
        same_turn();
        put(0, 1, 64'd7 << 20);
        start <= 1;
        taken();
        wr_valid <= 0;
        start    <= 0;
        one_pixel_frame(hit_len);
        for (int early = 1; early <= 3; early++) begin
            idle(4);
            same_turn();
            put(0, 1, 64'd7 << 20);
            next[0] = hit_pixel;
            start <= 1;
            taken();
            wr_valid <= 0;
            start    <= 0;
            rd_valid <= 1;
            rd_addr  <= '0;
            idle(hit_len - early - 1);
            start <= 1;
            put(0, 21, 64'd0);                                  // no light
            repeat (early) begin
                @(posedge clk);
                if (busy !== 1'b1 || wr_ready !== 1'b0) fail("offer not made in a busy clock");
            end
            put(0, 1, 64'd1 << (LN + 20));
            @(posedge clk);
            if (done !== 1'b1 || busy !== 1'b0) fail("frame does not end in its clock");
            wr_valid <= 0;
            start    <= 0;
            #1 next[0] = 0;
            one_pixel_frame(miss_len);                          // the clock of done has passed: this is the second frame
            if (miss_len < 20 || miss_len >= 512) fail("no second frame");
            idle(4);
            same_turn();
            put(0, 1, 64'd7 << 20);
            next[0] = hit_pixel;
            start <= 1;
            taken();
            wr_valid <= 0;
            start    <= 0;
            one_pixel_frame(len);
            if (len != hit_len) fail("length of a repeated frame");
            idle(4);
            rd_valid <= 0;
        end
        idle(4);
        if (checks - checks_before < 6 * hit_len) fail("too few reads over the end of a frame");
        $display("N=%0d: offers over the end of 3 frames of %0d clocks", 1 << LN, hit_len);
    endtask

    // ---- a one-clock reset at every clock of the last scene, from the clock after its start to beyond its end. In the reset clock
    // a write, a start and a read are offered; the next frame starts in the clock after it.
    int full_len, sweeps = 0;
    task automatic resets;
        pause    = 0;
        disturb  = 0;
        full_len = clocks;
        idle(4);
        for (int d = 0; d < full_len + 8; d++) begin
            start <= 1;
            @(posedge clk);
            start <= 0;
            idle(d);
            rst      <= 1;
            wr_valid <= 1;
            wr_sel   <= 2'(d % 3);
            wr_addr  <= (d % 3 == 0) ? AW'((d / 3) % 24) : AW'($urandom);
            wr_data  <= {$urandom, $urandom};
            start    <= 1;
            rd_valid <= 1;
            @(posedge clk);
            rst      <= 0;
            wr_valid <= 0;
            rd_valid <= 0;
            @(posedge clk);
            start <= 0;
            t0 = now;
            wait_done();
            if (clocks > full_len + 60) fail("frame after a reset is slow");
            read_image();
            idle(d % 4);
            sweeps = sweeps + 1;
        end
        // the last write in front of a reset counts: a register, a table entry and voxels are spoilt and put right again
        for (int k = 0; k < 3; k++) begin
            int n;
            n = 0;
            for (int j = 0; j < count; j++) if (tag[j] == ((k == 0) ? "R" : (k == 1) ? "T" : "V") && (k != 0 || arg[j] == 9) && (k == 0 || arg[j] == 90)) n = j;
            put(2'(k), arg[n], ~val[n]);
            taken();
            put(2'(k), arg[n], val[n]);
            taken();
            wr_valid <= 0;
            rst      <= 1;
            @(posedge clk);
            rst   <= 0;
            start <= 1;
            @(posedge clk);
            start <= 0;
            t0 = now;
            wait_done();
            read_image();
            idle(4);
        end
        $display("N=%0d: %0d resets, frame of %0d clocks, %0d pixels compared, clock %0d", 1 << LN, sweeps, full_len, checks, now);
    endtask

    // ---- the volume of the default size: put into the copies directly, except that every 29th cell is wrong there and is
    // written through the port
    event fill;
    if (!SMALL && FULL) begin : g_fill
        for (genvar e = 0; e < ENG; e += 2) begin : g_copy
            for (genvar b = 0; b < 8; b++) begin : g_bank
                always @(fill)
                    for (int k = 0; k < 2**AW; k++)
                        dut.g_vol[e].u_vol.g_bank[b].mem[k] = shape(2 * (k % 2**(LN-1)) + b % 2, 2 * ((k >> (LN-1)) % 2**(LN-1)) + (b / 2) % 2,
                            2 * (k >> (2*LN-2)) + b / 4) ^ ((k % 29 == 0) ? 8'h5a : 8'h00);
            end
        end
    end

    function automatic logic [7:0] shape(input int x, input int y, input int z);
        int a, b, c, v, u;
        a = x - 64;
        b = y - 60;
        c = z - 66;
        v = 255 - ((a * a + 2 * b * b + c * c) >>> 4);
        u = 230 - (((a - 30) * (a - 30) + (b + 25) * (b + 25) + (c + 20) * (c + 20)) >>> 1);
        if (u > v) v = u;
        if (v < 0) v = 0;
        return 8'(v) ^ {6'd0, x[1:0] ^ y[1:0] ^ z[1:0]};
    endfunction
endmodule

// the range of steps of a ray: all steps are tried
module setup_env #(parameter int LN = 8) (
    input  logic clk,
    output logic ended,
    output int   errors, checks
);
    localparam int RAYS = 1500;
    logic                    rst = 1, in_valid = 0, out_valid;
    logic [2:0][31:0]        p = '0, d = '0;
    logic [15:0]             id = '0, out_id;
    logic [9:0]              steps = 10'd1023, out_n;
    logic [2:0][LN+19:0]     out_p, out_d;
    vr_setup #(.LN(LN)) dut (.*);
    logic [6*LN+145:0] want [RAYS];
    int                when_in [RAYS];
    int                now = 0, sent = 0, seen = 0, hits = 0, late = 0;
    always @(posedge clk) begin
        now <= now + 1;
        if (!rst && out_valid === 1'b1) begin
            checks = checks + 1;
            // the position of a ray that misses has no meaning
            if (seen >= sent || out_n !== want[seen][25:16] || out_id !== want[seen][15:0]
                || (out_n != 0 && {out_p, out_d} !== want[seen][6*LN+145:26]) || now != when_in[seen] + 17) begin
                errors = errors + 1;
                if (errors <= 10) $display("FAIL setup, ray %0d: %0d steps from %h, expected %0d from %h", seen, out_n, out_p, want[seen][25:16], want[seen][6*LN+145:3*LN+86]);
            end
            seen = seen + 1;
        end
    end
    longint pos;
    logic   all_in;
    int     first, n, j, m, seed = 5;
    logic [2:0][LN+19:0] fp, fd;
    initial begin
        ended  = 0;
        errors = 0;
        checks = 0;
        repeat (2) @(posedge clk);
        rst <= 0;
        for (int i = 0; i < RAYS; i++) begin
            if (i % 250 == 0) begin                     // steps is constant while rays are under way
                in_valid = 0;
                repeat (20) @(posedge clk);
                #1;
                steps = (i == 250) ? 10'd1 : (i == 500) ? 10'd1022 : (i == 750) ? 10'd90 : 10'd1023;
            end
            while (i % 500 > 250 && $urandom(seed) % 3 == 0) begin
                in_valid = 0;
                @(posedge clk);
                #1;
            end
            // through a point of the volume (or just beside it) at step j; every eighth ray is anything
            j = (i % 4 == 0) ? $urandom(seed) % 4 : $urandom(seed) % 1024;
            m = 8 + $urandom(seed) % 24;                // size of the step: up to 2048 voxels
            for (int a = 0; a < 3; a++) begin
                d[a] = $signed($urandom(seed)) >>> (32 - m);
                pos  = longint'($urandom(seed) % (2**(LN+20) + 2**19)) - 2**18 - longint'(j) * longint'($signed(d[a]));
                p[a] = (i % 8 == 7) ? $urandom(seed) : pos[31:0];
            end
            first = -1;
            n     = 0;
            for (int k = 0; k < int'(steps); k++) begin
                all_in = 1;
                for (int a = 0; a < 3; a++) begin
                    pos = longint'($signed(p[a])) + longint'(k) * longint'($signed(d[a]));
                    if (pos < 0 || pos >= longint'(2**LN - 1) << 20) all_in = 0;
                end
                if (all_in) begin
                    if (first < 0) first = k;
                    n = n + 1;
                end
            end
            for (int a = 0; a < 3; a++) begin
                pos   = longint'($signed(p[a])) + longint'((first < 0) ? 0 : first) * longint'($signed(d[a]));
                fp[a] = pos[LN+19:0];
                fd[a] = (LN+20)'(d[a]);
            end
            if (n > 0) hits = hits + 1;
            if (first > 511) late = late + 1;
            id         = 16'($urandom(seed));
            want[i]    = {fp, fd, 10'(n), id};
            in_valid   = 1;
            when_in[i] = now;
            sent       = i + 1;
            @(posedge clk);
            #1;
        end
        in_valid = 0;
        repeat (25) @(posedge clk);
        if (seen != RAYS || hits < 500 || late < 30) begin
            errors = errors + 1;
            $display("FAIL setup: %0d of %0d rays, %0d hits, %0d late ones", seen, RAYS, hits, late);
        end
        $display("setup N=%0d: %0d rays, %0d hit the volume, %0d of them after step 511", 1 << LN, seen, hits, late);
        ended = 1;
    end
endmodule

module tb_volume_render;
`ifdef VOLUME_RENDER_FULL
    localparam int FULL = 1;
    localparam LARGE_FILE = "scenes_l.txt";
`else
    localparam int FULL = 0;
    localparam LARGE_FILE = "tb_volume_quick.mem";
`endif
    logic clk = 0;
    always #5 clk = !clk;
    logic s_end, l_end;
    int   s_err, s_chk, l_err, l_chk, u_err, u_chk;
    logic u_end;
    setup_env #(.LN(8)) env_u (.clk(clk && !u_end), .ended(u_end), .errors(u_err), .checks(u_chk));
    // one size after the other; the clock of the one that waits stands still
    vr_env #(.LN(4), .ENG(2), .SMALL(1), .FULL(FULL), .FILE("scenes_s.txt")) env_s (.clk(clk && !s_end), .go(1'b1), .ended(s_end), .errors(s_err), .checks(s_chk));
`ifdef SMALL_ONLY
    assign l_end = s_end;
    assign l_err = 0;
    assign l_chk = 0;
`else
    vr_env #(.SMALL(0), .LN(7), .ENG(24), .FULL(FULL), .FILE(LARGE_FILE)) env_l (.clk(clk && s_end === 1'b1), .go(s_end), .ended(l_end), .errors(l_err), .checks(l_chk));
`endif
    initial begin
        wait (s_end === 1'b1 && l_end === 1'b1 && u_end === 1'b1);
        if (s_err + l_err + u_err == 0 && s_chk > 0 && u_chk > 0) $display("PASS %0d checks", s_chk + l_chk + u_chk);
        else $display("FAIL %0d errors", s_err + l_err + u_err);
        $finish;
    end
    initial begin
        #100ms;
        $display("FAIL timeout, %0d errors", s_err + l_err + u_err);
        $finish;
    end
endmodule
