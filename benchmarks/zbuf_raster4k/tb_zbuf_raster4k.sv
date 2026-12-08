// Self-checking TB for zbuf_raster4k: clear, then 48 triangles (both windings, large and tiny,
// partly off-screen, degenerate, interpenetrating, coplanar duplicates for the LESS tie rule),
// then a full readback of all 8.3M pixels (depth and colour) compared with a reference
// rasterizer that evaluates the edge functions directly per pixel and the exact interpolated
// depth with 64-bit truncating division; also the written-pixel counter.
`timescale 1ns/1ps
module tb_zbuf_raster4k;
    localparam int W = 3840, H = 2160, NPIX = W * H, NT = 48;
    logic clk = 0, rst = 1, v_we = 0, tri_go = 0, clr = 0; logic [1:0] v_sel = 0;
    logic [11:0] v_x = 0, v_y = 0, rd_x = 0, rd_y = 0; logic [23:0] v_z = 0; logic [29:0] tri_color = 0, bg_color = 30'h0ABCDEF;
    logic busy; logic [23:0] rd_z; logic [29:0] rd_color; logic [31:0] pix_written;
    always #5 clk = ~clk;
    zbuf_raster4k dut(.*);

    int zm [NPIX]; int cm [NPIX];
    int tx [3], ty [3], tz [3];
    int errors = 0, nw = 0, ninside = 0;

    function automatic longint ef(int ax, int ay, int bx, int by, int px, int py);
        return longint'(bx - ax) * (py - ay) - longint'(by - ay) * (px - ax);
    endfunction

    task automatic model_tri(int col);
        longint area, w0, w1, w2, z; int bx0, bx1, by0, by1, a;
        area = ef(tx[0], ty[0], tx[1], ty[1], tx[2], ty[2]);
        if (area == 0) return;
        bx0 = tx[0] < tx[1] ? tx[0] : tx[1]; if (tx[2] < bx0) bx0 = tx[2];
        bx1 = tx[0] > tx[1] ? tx[0] : tx[1]; if (tx[2] > bx1) bx1 = tx[2]; if (bx1 > W - 1) bx1 = W - 1;
        by0 = ty[0] < ty[1] ? ty[0] : ty[1]; if (ty[2] < by0) by0 = ty[2];
        by1 = ty[0] > ty[1] ? ty[0] : ty[1]; if (ty[2] > by1) by1 = ty[2]; if (by1 > H - 1) by1 = H - 1;
        for (int y = by0; y <= by1; y++) for (int x = bx0; x <= bx1; x++) begin
            w0 = ef(tx[1], ty[1], tx[2], ty[2], x, y);
            w1 = ef(tx[2], ty[2], tx[0], ty[0], x, y);
            w2 = ef(tx[0], ty[0], tx[1], ty[1], x, y);
            if (area < 0) begin w0 = -w0; w1 = -w1; w2 = -w2; end
            if (w0 >= 0 && w1 >= 0 && w2 >= 0) begin
                ninside++;
                z = tz[0] + (w1 * (tz[1] - tz[0]) + w2 * (tz[2] - tz[0])) / (area < 0 ? -area : area);
                a = y * W + x;
                if (z < zm[a]) begin zm[a] = int'(z); cm[a] = col; nw++; end
            end
        end
    endtask

    task automatic draw(int col);
        for (int k = 0; k < 3; k++) begin
            @(negedge clk); v_we = 1; v_sel = k; v_x = tx[k]; v_y = ty[k]; v_z = tz[k];
        end
        @(negedge clk); v_we = 0; tri_go = 1; tri_color = col;
        @(negedge clk); tri_go = 0;
        while (busy) @(negedge clk);
        model_tri(col);
    endtask

    initial begin
        int cx, cy, sz;
        for (int i = 0; i < NPIX; i++) begin zm[i] = 24'hFFFFFF; cm[i] = bg_color; end
        repeat (3) @(negedge clk); rst = 0;
        @(negedge clk); clr = 1; @(negedge clk); clr = 0;
        while (busy) @(negedge clk);
        for (int t = 0; t < NT; t++) begin
            sz = (t % 8 == 0) ? 600 : (t % 3 == 0) ? 12 : 250;
            cx = (t == 5) ? 3800 : (t == 6) ? 100 : $urandom % W; cy = (t == 6) ? 2120 : $urandom % H;
            for (int k = 0; k < 3; k++) begin
                tx[k] = cx + int'($urandom % sz) - sz / 2; ty[k] = cy + int'($urandom % sz) - sz / 2;
                if (tx[k] < 0) tx[k] = 0; if (ty[k] < 0) ty[k] = 0;
                if (tx[k] > 4095) tx[k] = 4095; if (ty[k] > 4095) ty[k] = 4095;
                tz[k] = $urandom % (1 << 24);
            end
            if (t == 7) begin tx[2] = 2 * tx[1] - tx[0]; ty[2] = 2 * ty[1] - ty[0]; end   // degenerate (collinear) unless clamped
            if (t == 9 || t == 10) begin tx = '{1000, 1500, 1100}; ty = '{500, 600, 1000}; tz = '{3000000, 3000000, 3000000}; end  // coplanar duplicate
            if (t == 11) begin tx = '{1000, 1100, 1500}; ty = '{500, 1000, 600}; tz = '{100, 16000000, 9000000}; end // other winding, interpenetrates
            draw(t * 7919 + 12345);
        end
        // full readback
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
            @(negedge clk); rd_x = x; rd_y = y;
            @(posedge clk); #1;
            if (rd_z !== zm[y*W + x][23:0] || rd_color !== cm[y*W + x][29:0]) begin
                errors++; if (errors < 10) $display("(%0d,%0d): z %0d c %h exp %0d %h", x, y, rd_z, rd_color, zm[y*W+x], cm[y*W+x]);
            end
        end
        if (errors == 0 && pix_written == nw) $display("PASS (%0d triangles, %0d inside pixels, %0d written)", NT, ninside, nw);
        else $display("FAIL %0d errors, written %0d exp %0d", errors, pix_written, nw);
        $finish;
    end
endmodule
