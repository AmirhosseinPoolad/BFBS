// Self-checking TB for seismic_fdtd: 2 shots on a 16 x 12 grid, T = 3 cascaded time-step
// engines, 2 passes (6 time steps). Random initial wavefields p(t), p(t-1) and a random
// velocity model; 8th-order coefficients (Q3.14). A bit-exact behavioral model (same integer
// arithmetic, zero boundaries, saturation) advances the fields; every word of both
// wavefield RAMs is read back and compared after each run (two runs, the second continues).
`timescale 1ns/1ps
module tb_seismic_fdtd;
    localparam NCH = 2, T = 3, W = 16, H = 12, XW = 4, YW = 4, CW = 1, N = W * H;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg ld_we = 0, cfg_we = 0, start = 0;
    reg [CW-1:0] ld_ch = 0, rd_ch = 0;
    reg [XW+YW-1:0] ld_addr = 0, rd_addr = 0;
    reg [53:0] ld_data = 0;
    reg [2:0] cfg_sel = 0; reg [17:0] cfg_data = 0;
    wire busy; wire [53:0] rd_data;
    seismic_fdtd #(.NCH(NCH), .T(T), .W(W), .H(H), .XW(XW), .YW(YW), .CW(CW)) dut(.clk(clk), .rst(rst),
        .ld_we(ld_we), .ld_ch(ld_ch), .ld_addr(ld_addr), .ld_data(ld_data), .cfg_we(cfg_we),
        .cfg_sel(cfg_sel), .cfg_data(cfg_data), .start(start), .busy(busy), .rd_ch(rd_ch),
        .rd_addr(rd_addr), .rd_data(rd_data));

    integer p [0:NCH*N-1], pm [0:NCH*N-1], v2 [0:NCH*N-1], pn [0:NCH*N-1];
    integer co [0:4];
    integer seed, c, x, y, i, d, step, errors, run;
    reg signed [63:0] lap, up, q;
    reg [53:0] exp_w;

    function integer at(input integer c, input integer x, input integer y);
        at = (x < 0 || x >= W || y < 0 || y >= H) ? 0 : p[c*N + y*W + x];
    endfunction

    task ref_step;
        begin
            for (c = 0; c < NCH; c = c + 1)
                for (y = 0; y < H; y = y + 1)
                    for (x = 0; x < W; x = x + 1) begin
                        i = c*N + y*W + x;
                        lap = co[0] * p[i];
                        for (d = 1; d <= 4; d = d + 1)
                            lap = lap + co[d] * (at(c, x+d, y) + at(c, x-d, y) + at(c, x, y+d) + at(c, x, y-d));
                        q = lap >>> 14;
                        up = v2[i] * q;
                        q = 2 * p[i] - pm[i] + (up >>> 17);
                        pn[i] = (q > 131071) ? 131071 : (q < -131072) ? -131072 : q;
                    end
            for (i = 0; i < NCH*N; i = i + 1) begin pm[i] = p[i]; p[i] = pn[i]; end
        end
    endtask

    initial begin
        seed = 5; errors = 0;
        co[0] = -93294; co[1] = 26214; co[2] = -3277; co[3] = 416; co[4] = -29;
        for (i = 0; i < NCH*N; i = i + 1) begin
            p[i] = $random(seed) % 30000; pm[i] = p[i] + $random(seed) % 3000;
            v2[i] = {$random(seed)} % 52000;             // (v dt/dx)^2 up to ~0.4
        end
        p[5*W + 7] = 120000;                              // a strong source point (saturation path)
        repeat (3) @(negedge clk); rst = 0;
        for (i = 0; i < 5; i = i + 1) begin
            cfg_we = 1; cfg_sel = i; cfg_data = co[i]; @(negedge clk);
        end
        cfg_sel = 5; cfg_data = 2; @(negedge clk); cfg_we = 0;
        for (i = 0; i < NCH*N; i = i + 1) begin
            ld_we = 1; ld_ch = i / N; ld_addr = i % N;
            ld_data = {v2[i][17:0], pm[i][17:0], p[i][17:0]}; @(negedge clk);
        end
        ld_we = 0;
        for (run = 0; run < 2; run = run + 1) begin
            start = 1; @(negedge clk); start = 0;
            @(negedge clk); while (busy) @(negedge clk);
            for (step = 0; step < 2 * T; step = step + 1) ref_step;
            for (i = 0; i < NCH*N; i = i + 1) begin
                rd_ch = i / N; rd_addr = i % N; @(negedge clk); @(negedge clk);
                exp_w = {v2[i][17:0], pm[i][17:0], p[i][17:0]};
                if (rd_data !== exp_w) begin
                    errors = errors + 1;
                    if (errors < 10) $display("FAIL run %0d ch %0d (%0d,%0d): got p %0d pm %0d, exp p %0d pm %0d", run, i / N,
                        (i % N) % W, (i % N) / W, $signed(rd_data[17:0]), $signed(rd_data[35:18]), p[i], pm[i]);
                end
            end
            $display("run %0d: %0d time steps checked, centre p = %0d", run, 2*T*(run+1), p[6*W + 8]);
        end
        if (errors == 0) $display("PASS (%0d shots, %0dx%0d grid, %0d time steps)", NCH, W, H, 4*T);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
