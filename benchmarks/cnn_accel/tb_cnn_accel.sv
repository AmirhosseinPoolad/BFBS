// Self-checking testbench for cnn_accel.
// cnn_env wraps one DUT of any size. It keeps a copy of all four memories, fed by the accepted host writes only. At every accepted
// start a model executes the layer program on that copy, straight from the definition in the header of cnn_accel.sv
// (coordinates and word numbers by multiplication, one multiply-accumulate at a time). After the run the feature
// memory is read back through the port and compared, words the program must not touch included. The run
// time of every program is compared with the documented formula, the read latency with 4 clocks.
// While programs run, the host writes to and reads from places the program does not use.
// The default run takes the smallest environment through random programs of all four operations, stalls, extreme sums and one-clock
// resets at every third clock of a run, then checks two classifier outputs at the default widths, including address wrap and an aborted run.
// +extended runs all five smaller environments, the smallest with a reset at every clock, and the default-size network and random programs.
// +full=0 selects the original smaller-size regression only, and +full=1 selects the entire extended regression.
`timescale 1ns/1ps

module cnn_env #(
    parameter int CH = 16, BC = 8, FD = 512, WD = 128, QD = 32, ID = 0
) (
    input logic clk
);
    localparam int NB = CH/BC, NW = $clog2(NB), LW = $clog2(CH), FAW = $clog2(FD), WAW = $clog2(WD), QAW = $clog2(QD);
    localparam int H1 = (FAW > WAW + LW) ? FAW + NW : WAW + LW + NW, H2 = (QAW + LW > 8) ? QAW + LW : 8;
    localparam int HAW = (H1 > H2) ? H1 : H2;

    logic              rst = 1, h_valid = 0, rd_valid = 0, start = 0;
    logic [1:0]        h_sel = 0;
    logic [HAW-1:0]    h_addr = 0;
    logic [BC*8-1:0]   h_data = 0;
    logic [FAW+NW-1:0] rd_addr = 0;
    logic [5:0]        first = 0, last = 0;
    wire               h_ready, rd_ready, rd_dvalid, busy, done;
    wire [BC*8-1:0]    rd_data;
    cnn_accel #(.CH(CH), .BC(BC), .FD(FD), .WD(WD), .QD(QD)) dut (.*);

    int errors = 0, checks = 0;
    task automatic err(input string s);
        errors++;
        if (errors <= 20) $display("env %0d @%0t ERROR %s", ID, $time, s);
    endtask
    task automatic hang(input string s);
        err(s);
        $display("FAIL: env %0d stopped", ID);
        $finish;
    endtask

    // ------------------------------------------------------------ copies of the memories
    logic [BC*8-1:0]    fm [0:FD*NB-1];         // [word*NB + bank]
    logic [BC*8-1:0]    wm [0:WD*CH*NB-1];      // [(word*CH + output)*NB + bank], like h_addr
    // Dot products of the model, a bank at a time: with u = w + 128 and v = x + 128 in 24-bit fields, u ascending and v
    // descending, the top field of the product of the two long integers is sum u*v (no field exceeds 2^24).
    // Every 97th output is also computed with a plain loop over the bytes.
    logic [BC*24-1:0]   wu [0:WD*CH*NB-1];
    int                 wsum [0:WD*CH*NB-1];    // sum of u
    task automatic set_wm(input int a, input logic [BC*8-1:0] d);
        logic [BC*24-1:0] u;
        int n;
        u = '0; n = 0;
        for (int i = 0; i < BC; i++) begin
            u[24*i +: 8] = d[8*i +: 8] ^ 8'h80;
            n = n + u[24*i +: 8];
        end
        wm[a] = d; wu[a] = u; wsum[a] = n;
    endtask
    logic [53:0]        qm [0:QD*CH-1];
    logic [63:0]        dm [0:255];
    byte unsigned       fuse [0:FD-1];          // last program: bit 0 read, bit 1 written
    bit                 wuse [0:WD-1], quse [0:QD-1], duse [0:63];

    // ------------------------------------------------------------ model
    int     n_clk;                              // documented run time
    longint amax_seen = 0, amin_seen = 0;       // range of acc + bias
    int     n_dot = 0, n_lo = 0, n_hi = 0, n_mid = 0, n_pad = 0, n_layer [0:3];
    int     m_first, m_last;

    function automatic int fbyte(input int word, input int c);
        fbyte = $signed(fm[(word & (FD-1))*NB + c/BC][8*(c%BC) +: 8]);
    endfunction

    task automatic model_layer(input int l);
        logic [63:0] d0, d1, d2, d3;
        logic [53:0] q;
        logic [CH*8-1:0] res;
        logic [BC*8-1:0] wv;
        int  op, padv, zp, lo, hi, inb, outb, wb, qb, iw, ih, ow, oh, ig, og, kw, kh, sx, sy, dx, dy, pl, pt;
        int  y, x, w, ww, o, v, xw, nx;
        int  xs [0:CH-1];
        int  vsum, nu;
        logic [BC*24-1:0] xv [0:NB-1];
        logic [BC*24-1:0] pr;
        longint acc [0:CH-1];
        longint a, r;
        d0 = dm[4*l]; d1 = dm[4*l+1]; d2 = dm[4*l+2]; d3 = dm[4*l+3];
        op = d0[1:0]; padv = $signed(d0[15:8]); zp = $signed(d0[23:16]); lo = $signed(d0[31:24]); hi = $signed(d0[39:32]);
        inb = d1[15:0]; outb = d1[31:16]; wb = d1[47:32]; qb = d1[63:48];
        iw = d2[15:0]; ih = d2[31:16]; ow = d2[47:32]; oh = d2[63:48];
        ig = d3[7:0]; og = d3[15:8]; kw = d3[19:16]; kh = d3[23:20]; sx = d3[27:24]; sy = d3[31:28];
        dx = d3[35:32]; dy = d3[39:36]; pl = d3[43:40]; pt = d3[47:44];
        n_layer[op]++;
        duse[l] = 1;
        nx = (op == 0) ? ig : 1;
        n_clk += oh*ow*og*kh*kw*nx + 48 + $clog2(CH/8) + NB;
        for (int oy = 0; oy < oh; oy++) for (int ox = 0; ox < ow; ox++) for (int g = 0; g < og; g++) begin
            for (int i = 0; i < CH; i++) acc[i] = (op == 3) ? -1000 : 0;
            for (int ky = 0; ky < kh; ky++) for (int kx = 0; kx < kw; kx++) begin
                y = oy*sy - pt + ky*dy;
                x = ox*sx - pl + kx*dx;
                for (int i = 0; i < nx; i++) begin
                    xw = inb + (y*iw + x)*ig + (op == 0 ? i : g);
                    if (y < 0 || x < 0 || y >= ih || x >= iw) begin
                        for (int c = 0; c < CH; c++) xs[c] = padv;
                        n_pad++;
                    end else begin
                        for (int c = 0; c < CH; c++) xs[c] = fbyte(xw, c);
                        fuse[xw & (FD-1)] |= 1;
                    end
                    ww = (op == 0) ? wb + ((g*kh + ky)*kw + kx)*ig + i : wb + (g*kh + ky)*kw + kx;
                    ww = ww & (WD-1);
                    if (op < 2) begin
                        wuse[ww] = 1;
                        vsum = 0;
                        for (int k = 0; k < NB; k++) begin
                            pr = '0;
                            for (int j = 0; j < BC; j++) begin
                                pr[24*(BC-1-j) +: 8] = xs[k*BC + j] + 128;
                                vsum = vsum + xs[k*BC + j] + 128;
                            end
                            xv[k] = pr;
                        end
                        for (int c = 0; c < CH; c++) begin
                            nu = 0;
                            v  = CH*16384 - 128*vsum;
                            for (int k = 0; k < NB; k++) begin
                                pr = wu[(ww*CH + c)*NB + k] * xv[k];
                                nu = nu + wsum[(ww*CH + c)*NB + k];
                                v  = v + pr[BC*24-1 -: 24];
                            end
                            v = v - 128*nu;
                            a = acc[c];
                            acc[c] = a + v;
                            n_dot++;
                            if (n_dot % 97 == 0) begin
                            r = v;
                            v = 0;
                            for (int k = 0; k < NB; k++) begin
                                wv = wm[(ww*CH + c)*NB + k];
                                for (int j = 0; j < BC; j++) begin
                                    w = $signed(wv[8*j +: 8]);
                                    v = v + w*xs[k*BC + j];
                                end
                            end
                            if (r != v) err("model: the two dot products differ");
                            end
                        end
                    end else for (int c = 0; c < CH; c++) begin
                        a = acc[c];
                        if (op == 2) acc[c] = a + xs[c];
                        else if (xs[c] > a) acc[c] = xs[c];
                    end
                end
            end
            quse[(qb + g) & (QD-1)] = 1;
            for (int c = 0; c < CH; c++) begin
                q = qm[((qb + g) & (QD-1))*CH + c];
                a = acc[c] + $signed(q[31:0]);
                if (a > amax_seen) amax_seen = a;
                if (a < amin_seen) amin_seen = a;
                r = a * longint'(q[47:32]);
                if (q[53:48] != 0) r = (r + (64'sd1 <<< (q[53:48] - 1))) >>> q[53:48];
                r = r + zp;
                if (r < lo) begin r = lo; n_lo++; end
                else if (r > hi) begin r = hi; n_hi++; end
                else n_mid++;
                if (r > hi) r = hi;
                res[8*c +: 8] = r[7:0];
            end
            o = (outb + (oy*ow + ox)*og + g) & (FD-1);
            for (int k = 0; k < NB; k++) fm[o*NB + k] = res[k*BC*8 +: BC*8];
            fuse[o] |= 2;
        end
    endtask

    task automatic clear_use();
        for (int i = 0; i < FD; i++) fuse[i] = 0;
        for (int i = 0; i < WD; i++) wuse[i] = 0;
        for (int i = 0; i < QD; i++) quse[i] = 0;
        for (int i = 0; i < 64; i++) duse[i] = 0;
    endtask

    task automatic model_run();
        int l;
        clear_use();
        n_clk = 1;                              // done is sampled one clock after the last layer ends
        l = m_first;
        model_layer(l);
        while (l != m_last) begin l = (l + 1) % 64; model_layer(l); end
    endtask

    // ------------------------------------------------------------ monitor
    int              t = 0, t_start = 0, n_run = 0, n_hstall = 0, n_rstall = 0, n_rd = 0, n_live = 0;
    bit              running = 0, wpend = 0;
    int              waddr;                     // accepted feature write that is not in the memory yet
    logic [BC*8-1:0] wdat, rexp;
    logic [BC*8-1:0] rq [$];
    int              rt [$];
    int              ho;
    always @(posedge clk) begin
        t = t + 1;
        if (wpend && (h_ready || rst)) begin fm[waddr] = wdat; wpend = 0; end
        if (rst) begin
            if (h_ready !== 0 || rd_ready !== 0) err("ready during reset");
            rq.delete(); rt.delete();
            running = 0;
            t_start = 0;
        end else begin
            if (busy !== running) err($sformatf("busy is %b", busy));
            if (done !== (running == 0 && t_start != 0 && t == t_start + n_clk)) err($sformatf("done is %b, clock %0d of %0d", done, t - t_start, n_clk));
            if (h_valid && h_ready) begin
                if (running) n_live++;
                case (h_sel)
                    2'd0: begin wpend = 1; waddr = h_addr[FAW+NW-1:0]; wdat = h_data; end
                    2'd1: set_wm(h_addr[WAW+LW+NW-1:0], h_data);
                    2'd2: qm[h_addr[LW+QAW-1:0]] = h_data[53:0];
                    default: dm[h_addr[7:0]] = h_data[63:0];
                endcase
            end
            if (h_valid && !h_ready) n_hstall++;
            if (rd_valid && !rd_ready) n_rstall++;
            checks++;
            if (rd_dvalid !== (rt.size() != 0 && rt[0] + 4 == t)) err("rd_dvalid");
            if (rd_dvalid === 1'b1 && rq.size() != 0) begin
                rexp = rq.pop_front();
                void'(rt.pop_front());
                n_rd++;
                checks++;
                if (rd_data !== rexp) err($sformatf("read %0d got %h expected %h", n_rd - 1, rd_data, rexp));
            end
            if (rd_valid && rd_ready) begin
                rq.push_back(fm[rd_addr]);
                rt.push_back(t);
            end
            if (running && t == t_start + n_clk - 1) running = 0;
            if (start && !busy) begin
                m_first = first; m_last = last;
                model_run();
                t_start = t;
                running = 1;
                n_run++;
                checks++;
            end
        end
    end

    // ------------------------------------------------------------ host drivers, at the falling edge
    logic [HAW+BC*8+1:0] hq [$];                // {sel, addr, data}
    int   rdq [$];
    int   p_gap = 0, p_live = 0;                // percent: idle clocks, traffic of its own while a program runs
    bit   hacc = 1, racc = 1;
    int   ra;
    always @(posedge clk) begin hacc = h_ready || !h_valid; racc = rd_ready || !rd_valid; end
    always @(negedge clk) begin
        if (hacc || rst) begin
            h_valid = 0;
            if (hq.size() != 0 && ($urandom % 100) >= p_gap && !rst) begin
                {h_sel, h_addr, h_data} = hq.pop_front();
                h_valid = 1;
            end else if (running && !rst && ($urandom % 100) < p_live) begin
                h_valid = 1;
                h_sel   = $urandom;
                h_data  = {(BC/4){$urandom}} ^ (h_data << 5);
                case (h_sel)
                    2'd0: begin ho = $urandom % FD; h_addr = ho*NB + $urandom % NB; h_valid = (fuse[ho] == 0); end
                    2'd1: begin ho = $urandom % WD; h_addr = (ho*CH + $urandom % CH)*NB + $urandom % NB; h_valid = !wuse[ho]; end
                    2'd2: begin ho = $urandom % QD; h_addr = ho*CH + $urandom % CH; h_valid = !quse[ho]; end
                    default: begin ho = $urandom % 64; h_addr = ho*4 + $urandom % 4; h_valid = !duse[ho]; end
                endcase
                if (h_sel == 1) for (int i = 0; i < BC; i++) if (h_data[8*i +: 8] == 8'h80) h_data[8*i +: 8] = 8'h7f;
            end
        end
        if (racc || rst) begin
            rd_valid = 0;
            if (rdq.size() != 0 && ($urandom % 100) >= p_gap && !rst) begin
                rd_addr = rdq.pop_front();
                rd_valid = 1;
            end else if (running && !rst && ($urandom % 100) < p_live) begin
                ra = $urandom % FD;
                rd_addr  = ra*NB + $urandom % NB;
                rd_valid = (fuse[ra] < 2);
            end
        end
    end

    // ------------------------------------------------------------ helpers
    task automatic put(input int sel, input int a, input logic [BC*8-1:0] d);
        hq.push_back({sel[1:0], a[HAW-1:0], d});
    endtask
    task automatic flush();                     // everything queued has been accepted
        int n;
        n = 0;
        do begin
            @(posedge clk);
            #1 n++;
            if (n > 2000000) hang("host port stuck");
        end while (hq.size() != 0 || !hacc);
    endtask
    function automatic logic [BC*8-1:0] rnd();
        for (int i = 0; i < BC; i++) rnd[8*i +: 8] = $urandom;
    endfunction
    // weight byte patterns: 0 random, 1 all 127, 2 all -127, 3 sign by output channel (o + word), 4 by input channel, 5 small
    function automatic logic [7:0] wbyte(input int mode, input int word, input int o, input int i);
        int v;
        case (mode)
            0: v = $urandom % 255 - 127;
            1: v = 127;
            2: v = -127;
            3: v = (o % 2) ? 127 : -127;
            4: v = ((o + i) % 2) ? 127 : -127;
            default: v = $urandom % 15 - 7;
        endcase
        wbyte = v;
    endfunction
    task automatic load_w(input int mode, input int lo, input int n);
        logic [BC*8-1:0] d;
        for (int w = lo; w < lo + n; w++) for (int o = 0; o < CH; o++) for (int b = 0; b < NB; b++) begin
            for (int i = 0; i < BC; i++) d[8*i +: 8] = wbyte(mode, w, o, b*BC + i);
            put(1, ((w % WD)*CH + o)*NB + b, d);
        end
    endtask
    task automatic load_f(input int lo, input int n);
        for (int i = lo*NB; i < (lo + n)*NB; i++) put(0, i % (FD*NB), rnd());
    endtask
    task automatic load_q(input int lo, input int n, input int smin, input int smax);
        for (int i = lo*CH; i < (lo + n)*CH; i++)
            put(2, i % (QD*CH), {6'(smin + $urandom % (smax - smin + 1)), 16'($urandom), 32'($signed($urandom) >>> 14)});
    endtask
    task automatic layer(input int l, input int op, input int padv, input int zp, input int lo, input int hi, input int inb, input int outb,
                         input int wb, input int qb, input int iw, input int ih, input int ow, input int oh, input int ig, input int og,
                         input int kw, input int kh, input int sx, input int sy, input int dx, input int dy, input int pl, input int pt);
        put(3, 4*l,   64'({hi[7:0], lo[7:0], zp[7:0], padv[7:0], 6'd0, op[1:0]}));
        put(3, 4*l+1, 64'({qb[15:0], wb[15:0], outb[15:0], inb[15:0]}));
        put(3, 4*l+2, 64'({oh[15:0], ow[15:0], ih[15:0], iw[15:0]}));
        put(3, 4*l+3, 64'({pt[3:0], pl[3:0], dy[3:0], dx[3:0], sy[3:0], sx[3:0], kh[3:0], kw[3:0], og[7:0], ig[7:0]}));
    endtask
    task automatic go(input int f, input int l);    // start in the clock after the last accepted write
        while (busy) @(negedge clk);
        if (clk) @(negedge clk);
        start = 1; first = f; last = l;
        @(negedge clk) start = 0;
        first = $urandom; last = $urandom;
    endtask
    task automatic finish();
        int n;
        n = 0;
        while (running) begin
            @(posedge clk);
            #1 n++;
            if (n > n_clk + 100) hang("run does not end");
        end
        @(negedge clk);
    endtask
    task automatic compare(input int lo, input int n);  // read back words lo .. lo+n-1
        int m;
        for (int i = lo*NB; i < (lo + n)*NB; i++) rdq.push_back(i % (FD*NB));
        m = 0;
        while (rdq.size() != 0 || rd_valid || rq.size() != 0) begin
            @(negedge clk);
            #1 m++;
            if (m > 40*n*NB + 2000) hang("read port stuck");
        end
    endtask

    // random layer l reading from half h of the memory (relative to base) and writing to the other half
    task automatic random_layer(input int l, input int base, input int h, input int maxclk, input int fop);  // fop < 0: any operation
        int op, iw, ih, ow, oh, ig, og, kw, kh, lo, hi, a, b, nx;
        op = ($urandom % 2) ? 0 : $urandom % 4;
        if (fop >= 0) op = fop;
        do begin
            iw = 1 + $urandom % 9; ih = 1 + $urandom % 9; ow = 1 + $urandom % 7; oh = 1 + $urandom % 7;
            kw = 1 + $urandom % 5; kh = 1 + $urandom % 5;
            ig = 1 + $urandom % 4; og = (op == 0) ? 1 + $urandom % 4 : ig;
            nx = (op == 0) ? ig : 1;
        end while (iw*ih*ig > FD/2 || ow*oh*og > FD/2 || ow*oh*og*kw*kh*nx > maxclk || og > QD);
        a = $urandom % 256 - 128; b = $urandom % 256 - 128;
        if ($urandom % 2) begin a = -128; b = 127; end
        lo = (a < b) ? a : b; hi = (a < b) ? b : a;
        layer(l, op, $urandom, ($urandom % 2) ? $urandom : 0, lo, hi, (base + h*FD/2) % FD, (base + (1-h)*FD/2) % FD,
              $urandom % WD, $urandom % QD, iw, ih, ow, oh, ig, og, kw, kh,
              1 + $urandom % 3, 1 + $urandom % 3, 1 + $urandom % 3, 1 + $urandom % 3, $urandom % 5, $urandom % 5);
    endtask
    int n_prog = 0;                             // the first layer of the programs runs through the operations
    task automatic random_program(input int maxclk);
        int n, f, base;
        n = 1 + $urandom % 4; f = $urandom % 64; base = $urandom % FD;
        for (int i = 0; i < n; i++) random_layer((f + i) % 64, base, i % 2, maxclk, (i == 0) ? n_prog % 4 : -1);
        n_prog++;
        flush();
        go(f, (f + n - 1) % 64);
    endtask

    // the array reads, then writes, one word in each of 64 clocks in a row: host requests in that time have to wait
    task automatic stalls();
        int w0, r0;
        p_live = 0; p_gap = 0;
        layer(0, 3, 0, 0, -128, 127, 0, 64, 0, 0, 64, 1, 64, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        flush();
        w0 = n_hstall; r0 = n_rstall;
        go(0, 0);
        repeat (35) @(negedge clk);
        for (int i = 0; i < 2*NB; i++) rdq.push_back((FD - 2)*NB + i);
        repeat (35) @(negedge clk);
        for (int i = 0; i < 2*NB; i++) put(0, (FD - 2)*NB + i, rnd());
        finish();
        flush();
        @(negedge clk);
        compare(0, FD);
        checks++;
        if (n_hstall - w0 < 20 || n_rstall - r0 < 20) err($sformatf("coverage: %0d write %0d read stalls", n_hstall - w0, n_rstall - r0));
    endtask

    // both extremes of the accumulator: windows of 2^17/CH words with every product 127*128 and
    // |bias| = 2^24 - 1 give exactly 2^31 - 1
    task automatic extreme_sums();          // needs CH <= 64
        int kw, ig;
        ig = 128; kw = 131072/CH/8/ig;           // kh = 8
        for (int m = 1; m <= 4; m++) begin
            load_w(m, 0, WD);
            for (int i = 0; i < CH; i++)
                put(2, i, {6'd40, 16'hffff, (m == 2 || (m == 3 && i % 2 == 0)) ? 32'h00ff_ffff : 32'hff00_0001});
            // every coordinate lies left of the picture: pad value only
            layer(0, 0, -128, 0, -128, 127, 0, 1, 0, 0, 1, 1, 2, 1, ig, 1, kw, 8, 1, 1, 1, 1, 15, 0);
            flush();
            go(0, 0);
            finish();
            compare(0, 4);
        end
        checks++;
        if (amax_seen != 64'sd2147483647 || amin_seen != -64'sd2147483647)
            err($sformatf("coverage: acc + bias %0d .. %0d", amin_seen, amax_seen));
    endtask

    // one-clock reset at every clock (every step-th for the widest size) of a two-layer program A, in the next clock a program B1 or B2 with different results
    task automatic reset_sweep(input int step);
        int len, b;
        clear_use();
        load_f(0, 12); load_w(0, 0, 8); load_q(0, 3, 22, 24);
        layer(0, 0, 5, 3, -128, 127, 0, FD/2, 0, 0, 2, 2, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 0, 0);
        layer(1, 3, 5, 3, -128, 127, FD/2, FD/2 + 4, 0, 0, 2, 1, 2, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 0);
        layer(2, 1, 9, 0, -128, 127, 0, FD/2 + 8, 2, 1, 2, 2, 2, 2, 1, 1, 1, 2, 1, 1, 1, 1, 0, 0);
        layer(3, 1, 9, 1, -128, 127, 4, FD/2 + 8, 2, 2, 2, 2, 2, 2, 1, 1, 1, 2, 1, 1, 1, 1, 0, 0);
        flush();
        go(0, 1); finish(); compare(FD/2, 8);
        len = n_clk;
        for (int c = 1; c <= len + 2; c += step) for (int k = 0; k <= NB + 1; k++) begin
            b = 2 + (c + k) % 2;                    // the layer that follows
            go(0, 1);
            // reads and, for k = 0 and NB + 1, writes of weights and scales in every clock up to the reset: one in every stage
            for (int i = 1; i < c; i++) begin
                if (c - i < 8) rdq.push_back($urandom % (4*NB));
                if (c - i < NB + 8 && k == 0) put(1, ((2 + $urandom % 2)*CH + $urandom % CH)*NB + $urandom % NB, rnd7f());
                if (c - i < NB + 8 && k == NB + 1) put(2, (b - 1)*CH + $urandom % CH, rndq());
                @(negedge clk);
            end
            // a word that B uses, accepted in the clock before the reset, must be written: k = 0 weights, 1..NB feature bank k-1,
            // NB + 1 first descriptor word or a scale entry
            // (which has to wait if the array writes to the bank in that clock)
            if (k <= NB) put(k == 0, (k == 0) ? ((2*CH + c % CH)*NB + c % NB) : (4*NB + k - 1), rnd7f());
            else if (c % 4 < 2) put(2, (b - 1)*CH + c % CH, rndq());
            else put(3, 4*b, 64'({8'h7f, 8'h80, 8'($urandom % 100), 8'($urandom), 6'd0, 2'd1}));
            rdq.push_back($urandom % (4*NB));       // a read on its way is dropped
            @(negedge clk);
            #1;
            @(posedge clk);
            @(negedge clk) rst = 1;
            @(negedge clk) rst = 0;
            hq.delete(); rdq.delete();
            // new contents for A's output words while B runs: a late result of A would show
            for (int i = FD/2*NB; i < (FD/2 + 8)*NB; i++) put(0, i, rnd());
            start = 1; first = b; last = b;
            @(negedge clk) start = 0;
            finish();
            flush();
            @(negedge clk);
            compare(0, 12);
            compare(FD/2, 16);
        end
    endtask
    function automatic logic [BC*8-1:0] rndq();     // bias/scale entry that leaves most results inside the int8 range
        rndq = {6'(22 + $urandom % 3), 16'($urandom), 32'($signed($urandom) >>> 14)};
    endfunction
    function automatic logic [BC*8-1:0] rnd7f();
        for (int i = 0; i < BC; i++) rnd7f[8*i +: 8] = $urandom % 255 - 127;
    endfunction

    task automatic init();
        @(negedge clk) rst = 1;
        @(negedge clk) rst = 0;
        load_f(0, FD); load_w(0, 0, WD); load_q(0, QD, 20, 26);
        flush();
        @(negedge clk);
        compare(0, FD);
    endtask

    task automatic suite(input int programs, input int maxclk, input int step);
        init();
        for (int i = 0; i < programs; i++) begin
            p_gap  = (i % 4 == 3) ? 50 : 0;
            p_live = (i % 3) * 40;
            if (i % 10 == 9) load_q(0, QD, 0, 63);
            if (i % 10 == 4) load_q(0, QD, 14, 26);
            random_program(maxclk);
            finish();
            if (i % 2) compare(0, FD);          // otherwise the next program follows immediately
        end
        compare(0, FD);
        // start while busy is ignored
        p_live = 0; p_gap = 0;
        random_program(300);
        @(negedge clk) start = 1;
        repeat (20) begin first = $urandom; @(negedge clk); end
        start = 0;
        finish();
        compare(0, FD);
        stalls();
        extreme_sums();
        init();
        reset_sweep(step);
        $display("env %0d: CH=%0d BC=%0d FD=%0d WD=%0d QD=%0d: %0d checks %0d errors; %0d programs, layers %0d conv %0d grouped %0d sum %0d max; %0d words read, %0d writes during runs, host stalls %0d write %0d read; outputs %0d low %0d high %0d inside, %0d padded words",
                 ID, CH, BC, FD, WD, QD, checks, errors, n_run, n_layer[0], n_layer[1], n_layer[2], n_layer[3], n_rd, n_live, n_hstall, n_rstall,
                 n_lo, n_hi, n_mid, n_pad);
        if (n_layer[1] < 5 || n_layer[2] < 5 || n_layer[3] < 5 || n_hstall < 20 || n_rstall < 20 || n_live < 500 || n_lo < 500 || n_hi < 500
            || n_mid < 5000) err("coverage");
    endtask

    // One-clock reset at every clock of a four-word layer, in the next clock a program of one window and one word: the
    // shortest program ends soonest, so an end-of-layer mark that outlives the reset would end it early.
    // Needs 8 columns, where the last mark takes longest to leave.
    task automatic short_reset_sweep();
        int len;
        clear_use();
        layer(0, 3, 0, 0, -128, 127, 0, 16, 0, 0, 4, 1, 4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        layer(1, 0, 0, 0, -128, 127, 5, 24, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        flush();
        go(0, 0); finish(); compare(16, 4);
        len = n_clk;
        for (int c = 1; c <= len + 2; c++) begin
            for (int i = 16*NB; i < 25*NB; i++) put(0, i, rnd());
            flush();
            @(negedge clk);
            go(0, 0);
            // weights and scales of the second program and reads in every clock up to the reset
            for (int i = 1; i < c; i++) begin
                if (c - i < 8) rdq.push_back($urandom % (4*NB));
                if (c - i < NB + 8) begin
                    if ((c + i) % 2) put(1, ($urandom % CH)*NB + $urandom % NB, rnd7f());
                    else put(2, CH + $urandom % CH, rndq());
                end
                @(negedge clk);
            end
            rst = 1;
            @(negedge clk) rst = 0;
            hq.delete(); rdq.delete();
            start = 1; first = 1; last = 1;
            @(negedge clk) start = 0;
            finish();
            compare(24, 1);
        end
        $display("env %0d: CH=%0d BC=%0d: short program after a reset at %0d clocks, %0d checks %0d errors", ID, CH, BC, len + 2, checks, errors);
    endtask

    // random contents for the input words of a layer
    task automatic load_inputs(input int inb, input int iw, input int ih, input int ow, input int oh, input int ig,
                               input int kw, input int kh, input int sx, input int sy, input int dx, input int dy, input int pl, input int pt);
        int x, y;
        for (int oy = 0; oy < oh; oy++) for (int ky = 0; ky < kh; ky++) for (int ox = 0; ox < ow; ox++) for (int kx = 0; kx < kw; kx++) begin
            y = oy*sy - pt + ky*dy; x = ox*sx - pl + kx*dx;
            if (y >= 0 && y < ih && x >= 0 && x < iw) load_f((inb + (y*iw + x)*ig) % FD, ig);
        end
    endtask

    // largest values of the descriptor fields (needs FD >= 8192)
    task automatic field_limits();
        load_q(0, QD, 22, 26);
        for (int i = 0; i < CH; i++) put(2, i, {6'd0, 16'd1, 32'd0});
        // picture and output 4095 wide / high
        layer(60, 3, -128, 0, -128, 127, 0, 4096, 0, 0, 4095, 1, 4095, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        layer(61, 2, 77, 0, -128, 127, 4096, 0, 0, 0, 1, 4095, 1, 4095, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        // stride, dilation, padding and kernel 15; the last windows reach beyond the 4095th column / row
        layer(62, 0, 33, 5, -128, 127, 0, 4096, 3, 1, 4095, 1, 275, 1, 1, 1, 15, 1, 15, 1, 15, 1, 15, 0);
        layer(63, 0, -9, 5, -128, 127, 0, 4500, 3, 1, 1, 4095, 1, 275, 1, 1, 1, 15, 1, 15, 1, 15, 0, 15);
        layer(0,  1, -7, 5, -128, 127, 1000, 5000, 7, 2, 200, 9, 3, 3, 1, 1, 15, 15, 15, 15, 15, 15, 15, 15);
        // 255 input and output groups
        layer(1,  0, 0, 5, -128, 127, 100, 6000, 9, 3, 1, 1, 1, 1, 255, 255, 1, 1, 1, 1, 1, 1, 0, 0);
        layer(2,  2, 0, 0, -128, 127, 100, 7000, 9, 3, 3, 1, 3, 1, 255, 255, 1, 1, 1, 1, 1, 1, 0, 0);
        // the largest coordinates, 4094*15 = 61410 in both directions
        layer(3,  1, 11, 5, -128, 127, 0, 4096, 11, 4, 4095, 1, 4095, 1, 1, 1, 1, 1, 15, 1, 1, 1, 0, 0);
        layer(4,  1, 12, 5, -128, 127, 4096, 0, 11, 5, 1, 4095, 1, 4095, 1, 1, 1, 1, 1, 15, 1, 1, 0, 0);
        flush();
        go(60, 4);
        finish();
        compare(0, FD);
        $display("env %0d: field limits, %0d clocks, %0d checks %0d errors", ID, n_clk, checks, errors);
    endtask
endmodule


module tb_cnn_accel #(parameter bit EXTENDED = 0);
    logic clk = 0;
    always #5 clk = ~clk;

    // only the size under test is clocked
    logic [6:1] on = '0;
    wire clk1 = clk && on[1], clk2 = clk && on[2], clk3 = clk && on[3], clk4 = clk && on[4], clk5 = clk && on[5], clk6 = clk && on[6];
    cnn_env #(.ID(1), .CH(16),  .BC(8),  .FD(512),   .WD(64),  .QD(8))   e1 (.clk(clk1));
    cnn_env #(.ID(2), .CH(32),  .BC(8),  .FD(256),   .WD(32),  .QD(16))  e2 (.clk(clk2));
    cnn_env #(.ID(3), .CH(64),  .BC(32), .FD(256),   .WD(16),  .QD(8))   e3 (.clk(clk3));
    cnn_env #(.ID(4), .CH(16),  .BC(8),  .FD(8192),  .WD(16),  .QD(256)) e4 (.clk(clk4));
    cnn_env #(.ID(6), .CH(64),  .BC(8),  .FD(64),    .WD(4),   .QD(8))   e6 (.clk(clk6));
    cnn_env #(.ID(5), .CH(128), .BC(16), .FD(65536), .WD(512), .QD(256)) e5 (.clk(clk5));

    // back-door copy of the weights into the default-size DUT (59392 port writes otherwise)
    event copy, fcopy, clear_classifier;
    genvar c, i, j;
    generate for (c = 0; c < 8; c = c + 1) begin : g_c
        always @(fcopy) for (int w = 0; w < 256; w++) e5.dut.g_col[c].mem[w] = e5.fm[w*8 + c];
        for (i = 0; i < 8; i = i + 1) begin : g_i
            for (j = 0; j < 16; j = j + 1) begin : g_j
                // Known stale weights distinguish a dropped host write from uninitialized storage.
                always @(clear_classifier) begin
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem0[511] = 0;
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem1[511] = 0;
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem0[0] = 0;
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem1[0] = 0;
                end
                always @(copy) for (int w = 0; w < 512; w++) for (int k = 0; k < 8; k++) begin
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem0[w][8*k +: 8] = e5.wm[(w*128 + 16*c + 2*i)*8 + j/2][8*(8*(j%2) + k) +: 8];
                    e5.dut.g_col[c].u.g_pair[i].g_d[j].u.mem1[w][8*k +: 8] = e5.wm[(w*128 + 16*c + 2*i + 1)*8 + j/2][8*(8*(j%2) + k) +: 8];
                end
            end
        end
    end endgenerate

    int bad = 0, total = 0;
    logic [23:0] img [0:511];
    logic [63:0] fcw [0:255];
    logic [53:0] nq  [0:1159];
    logic [7:0]  nex [0:527];
    logic [31:0] xs = 32'h2545F491;
    function automatic int nextw();
        xs = xs ^ (xs << 13);
        xs = xs ^ (xs >> 17);
        xs = xs ^ (xs << 5);
        nextw = xs % 255 - 127;
    endfunction

    task automatic setw(input int word, input int o, input int i, input int v);
        logic [127:0] d;
        d = e5.wm[(word*128 + o)*8 + i/16];
        d[8*(i%16) +: 8] = v;
        e5.set_wm((word*128 + o)*8 + i/16, d);
    endtask

    task automatic load_classifier(input int base, first_lane);
        logic [127:0] data;
        for (int g = 0; g < 2; g++) for (int o = 0; o < 8; o++) for (int b = 0; b < 8; b++) begin
            for (int k = 0; k < 16; k++)
                data[8*k +: 8] = fcw[128*g + 16*b + k][8*o +: 8];
            e5.put(1, (((base + g) % 512)*128 + first_lane + o)*8 + b, data);
        end
    endtask

    int classifier_bytes = 0;
    task automatic classifier_boundary();
        logic [127:0] data;
        int expected, reads_before, runs_before;
        $readmemh("net_fc.hex", fcw);
        $readmemh("net_q.hex", nq);
        $readmemh("net_exp.hex", nex);
        @(negedge clk5) e5.rst = 1;
        @(negedge clk5) e5.rst = 0;
        reads_before = e5.n_rd;
        runs_before = e5.n_run;
        -> clear_classifier;
        for (int a = 0; a < 128*8; a++) begin
            e5.set_wm(511*128*8 + a, 0);
            e5.set_wm(a, 0);
        end
        load_classifier(511, 120);
        for (int o = 0; o < 128; o++) begin
            if (o < 120) e5.put(2, 255*128 + o, 0);
            else e5.put(2, 255*128 + o, nq[1152 + o - 120]);
        end
        // Each group advances one word. Both feature and weight addresses wrap to zero.
        e5.layer(63, 0, 0, 0, -128, 127, 65535, 32768, 511, 255,
                 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        for (int pic = 0; pic < 2; pic++) begin
            for (int b = 0; b < 16; b++) begin
                for (int k = 0; k < 16; k++) data[8*k +: 8] = nex[264*pic + 16*b + k];
                e5.put(0, (65535*8 + b) % (65536*8), data);
            end
            e5.flush();
            if (pic == 0) begin
                e5.go(63, 63);
                repeat (32) @(negedge clk5);
                if (e5.busy !== 1) e5.err("classifier must be busy before reset");
                e5.rst = 1;
                @(negedge clk5) e5.rst = 0;
                if (e5.busy !== 0 || e5.done !== 0) e5.err("classifier reset failed to abort");
            end
            e5.go(63, 63);
            e5.finish();
            e5.compare(32768, 1);  // port data vs. model, including validity and latency
            for (int o = 0; o < 128; o++) begin
                expected = 0;
                if (o >= 120) expected = $signed(nex[264*pic + 256 + o - 120]);
                if (e5.fbyte(32768, o) !== expected)
                    e5.err($sformatf("picture %0d channel %0d disagrees with Python (%0d)", pic, o, expected));
                classifier_bytes++;
            end
        end
        if (e5.n_rd - reads_before != 16 || e5.n_run - runs_before != 3)
            e5.err("classifier command or response count");
        $display("default classifier: %0d output bytes, %0d bank reads, %0d starts including one abort, %0d errors",
                 classifier_bytes, e5.n_rd - reads_before, e5.n_run - runs_before, e5.errors);
    endtask

    // the reference network: words 0..8 conv, 9..17 depthwise, 18..19 pointwise, 20..55 conv, 56..57 fully connected
    task automatic network();
        int e, got, top, v;
        $readmemh("net_img.hex", img);
        $readmemh("net_fc.hex", fcw);
        $readmemh("net_q.hex", nq);
        $readmemh("net_exp.hex", nex);
        @(negedge clk5) e5.rst = 1;
        @(negedge clk5) e5.rst = 0;
        for (int a = 0; a < 512*128*8; a++) e5.set_wm(a, 0);
        for (int p = 0; p < 9; p++) for (int o = 0; o < 128; o++) for (int n = 0; n < 3; n++) setw(p, o, n, nextw());
        for (int p = 0; p < 9; p++) for (int o = 0; o < 128; o++) setw(9 + p, o, o, nextw());
        for (int o = 0; o < 256; o++) for (int n = 0; n < 128; n++) setw(18 + o/128, o%128, n, nextw());
        for (int g = 0; g < 2; g++) for (int p = 0; p < 9; p++) for (int q = 0; q < 2; q++) for (int o = 0; o < 128; o++)
            for (int n = 0; n < 128; n++) setw(20 + (g*9 + p)*2 + q, o, n, nextw());
        @(negedge clk5);
        -> copy;
        @(negedge clk5);
        load_classifier(56, 0);
        // scales: entries 0; 1; 2; 3,4; 5,6; 7,8; 9 (outputs 8..127 of the last layer give 0)
        e = 0;
        for (int n = 0; n < 1160; n++) begin e5.put(2, e, nq[n]); e++; end
        for (int n = e; n < 1280; n++) e5.put(2, n, 0);
        //        l  op  pad  zp    lo   hi  in    out   w   q  iw  ih  ow  oh ig og kw kh sx sy dx dy pl pt
        e5.layer(10, 0,   0, -128, -128, 127,  0,  1000,  0, 0, 16, 16, 16, 16, 1, 1, 3, 3, 1, 1, 1, 1, 1, 1);
        e5.layer(11, 3, -128,   0, -128, 127, 1000, 2000,  0, 1, 16, 16,  8,  8, 1, 1, 2, 2, 2, 2, 1, 1, 0, 0);
        e5.layer(12, 1, -128, -128, -128, 127, 2000, 2100,  9, 2,  8,  8,  8,  8, 1, 1, 3, 3, 1, 1, 1, 1, 1, 1);
        e5.layer(13, 0, -128, -128, -128, 127, 2100, 2200, 18, 3,  8,  8,  8,  8, 1, 2, 1, 1, 1, 1, 1, 1, 0, 0);
        e5.layer(14, 0, -128, -128, -128, 127, 2200, 2400, 20, 5,  8,  8,  4,  4, 2, 2, 3, 3, 2, 2, 1, 1, 1, 1);
        e5.layer(15, 2, -128,   0, -128, 127, 2400, 2500,  0, 7,  4,  4,  1,  1, 2, 2, 4, 4, 1, 1, 1, 1, 0, 0);
        e5.layer(16, 0, -128,   0, -128, 127, 2500, 2502, 56, 9,  1,  1,  1,  1, 2, 1, 1, 1, 1, 1, 1, 1, 0, 0);
        // channels 16..127 of the picture words keep random values: their weights are 0
        for (int n = 0; n < 256; n++) for (int b = 1; b < 8; b++) e5.fm[n*8 + b] = {4{$urandom}};
        -> fcopy;
        @(negedge clk5);
        for (int p = 0; p < 2; p++) begin
            for (int n = 0; n < 256; n++) e5.put(0, n*8, img[p*256 + n]);
            e5.flush();
            e5.go(10, 16);
            e5.finish();
            if (p == 0) begin e5.compare(1000, 40); e5.compare(2030, 16); e5.compare(2100, 64); e5.compare(2250, 30); e5.compare(2400, 32); end
            e5.compare(2500, 3);
            // the monitor has compared the port with its copy; here the copy is compared with the Python results
            top = 0;
            for (int n = 0; n < 264; n++) begin
                got = e5.fbyte(2500, n % 128);
                if (n >= 128) got = e5.fbyte(2501, n % 128);
                if (n >= 256) got = e5.fbyte(2502, n % 128);
                v = $signed(nex[p*264 + n]);
                total++;
                if (got !== v) begin
                    bad++;
                    if (bad < 10) $display("network: picture %0d value %0d is %0d, Python has %0d", p, n, got, v);
                end
                if (n >= 256 && got > e5.fbyte(2502, top)) top = n - 256;
            end
            $display("network: picture %0d class %0d, %0d clocks, %0d errors", p, top, e5.n_clk, bad + e5.errors);
        end
    endtask

    task automatic default_random();
        for (int a = 0; a < 512*128*8; a++) e5.set_wm(a, e5.rnd7f());
        @(negedge clk5);
        -> copy;
        @(negedge clk5);
        e5.load_q(250, 8, 22, 27);              // entries 250..255, 0, 1
        // inputs: results of the first layer of the network; outputs: 6 x 36 words at the top of the memory, wrapping around
        e5.p_live = 30;
        for (int n = 0; n < 6; n++)
            e5.layer(n, (n == 3) ? 1 : (n == 4) ? 2 : (n == 5) ? 3 : 0, n - 3, n, -120 + n, 120 - n, 1000 + 30*n, (65400 + 36*n) % 65536,
                     100*n, 250 + n, 5, 6, 4, 3, 1 + n % 3, (n < 3) ? 3 - n : 1 + n % 3, 3, 2, 1 + n % 2, 2, 1 + n / 3, 1, 1, 1);
        e5.flush();
        e5.go(0, 5);
        e5.finish();
        e5.p_live = 0;
        e5.compare(65400, 216);
        // wide pictures: row, stride, dilation and padding steps use all 16 address bits
        e5.load_inputs( 3000, 2000, 16, 2, 2,   2, 2, 2, 15,  7,  9,  8,  0,  0);
        e5.load_inputs( 5000, 2000, 16, 2, 3,   2, 2, 2, 15, 15, 15, 15, 15, 15);
        e5.load_inputs(30000,  257,  2, 2, 1, 255, 1, 2, 15,  1,  1,  1,  0,  0);
        //       l op pad zp    lo   hi    in    out  w    q    iw  ih ow oh   ig og kw kh  sx  sy  dx  dy  pl  pt
        e5.layer(6, 0, 7, 3, -128, 127,  3000, 12000, 0, 250, 2000, 16, 2, 2,   2, 2, 2, 2, 15,  7,  9,  8,  0,  0);
        e5.layer(7, 0, 9, 4, -128, 127,  5000, 12100, 3, 252, 2000, 16, 2, 3,   2, 2, 2, 2, 15, 15, 15, 15, 15, 15);
        e5.layer(8, 0, 1, 5, -128, 127, 30000, 12200, 1, 254,  257,  2, 2, 1, 255, 1, 1, 2, 15,  1,  1,  1,  0,  0);
        e5.flush();
        e5.go(6, 8);
        e5.finish();
        e5.compare(12000, 8);
        e5.compare(12100, 12);
        e5.compare(12200, 2);
        // largest sums of one input word: both lanes of every multiplier, both signs
        for (int a = 0; a < 512*128*8; a++) e5.set_wm(a, (((a/1024) >> ((a/8) % 2)) & 1) ? {16{8'h7f}} : {16{8'h81}});
        @(negedge clk5);
        -> copy;
        @(negedge clk5);
        for (int n = 0; n < 128; n++) e5.put(2, n, {6'd14, 16'd1, 32'd0});
        e5.layer(20, 0, -128, 0, -128, 127, 100, 300, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0);
        e5.layer(21, 0, -128, 0, -128, 127, 100, 301, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0);
        e5.layer(22, 0, -128, 0, -128, 127, 100, 302, 2, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0);
        e5.layer(23, 0, -128, 0, -128, 127, 100, 303, 3, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0);
        e5.flush();
        e5.go(0, 5);                            // aborted in the middle of a layer
        repeat (600) @(negedge clk5);
        e5.rst = 1;
        @(negedge clk5) e5.rst = 0;
        e5.go(20, 23);
        e5.finish();
        e5.compare(300, 4);
        $display("env 5 (default size): %0d checks %0d errors, %0d programs, %0d words read, %0d writes during runs",
                 e5.checks, e5.errors, e5.n_run, e5.n_rd, e5.n_live);
    endtask

    int full = 1;
    bit extended_run;
    initial begin
        extended_run = $value$plusargs("full=%d", full);
        extended_run = extended_run || EXTENDED || $test$plusargs("extended");
        if (extended_run) begin
            on = 6'b000001; e1.suite(60, 3000, 1);
            on = 6'b000010; e2.suite(40, 1500, 1);
            on = 6'b000100; e3.suite(24, 500, 5);
            on = 6'b001000; e4.init(); e4.field_limits();
            on = 6'b100000; e6.init(); e6.short_reset_sweep();
            if (full != 0) begin on = 6'b010000; network(); default_random(); end
        end
        else begin on = 6'b000001; e1.suite(60, 3000, 3); end
        if (full != 0) begin on = 6'b010000; classifier_boundary(); end
        total += e1.checks + e2.checks + e3.checks + e4.checks + e6.checks + e5.checks;
        bad   += e1.errors + e2.errors + e3.errors + e4.errors + e6.errors + e5.errors;
        total += classifier_bytes;
        if (full != 0 && classifier_bytes != 256) bad++;
        if (bad == 0 && (!extended_run || total > 1000)) $display("PASS (%0d checks)", total);
        else $display("FAIL: %0d errors in %0d checks", bad, total);
        $finish;
    end
    initial begin
        #(64'd100_000_000);
        $display("FAIL: timeout");
        $finish;
    end
endmodule
