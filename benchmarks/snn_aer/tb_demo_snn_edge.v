// =============================================================================
// tb_demo_snn_edge.v
// Neuromorphic spiking vision demo for snn_aer (TrueNorth-style multi-core
// neurosynaptic LIF accelerator on a shared AER spike bus).
//
// Configures 3 hardware neurosynaptic cores (NCORES=3, N=32 LIF neurons/core,
// 96 hardware LIF neurons total) as a 2-layer spiking 2D Sobel edge-detection
// network processing a 32x32 grayscale geometric scene (house with pitched
// roof & doorway + diamond + hollow square) in two 15-pixel horizontal tiles
// per row (16 input columns x 2 rows = 32 axons per tile):
//
//   Layer 1 (Retina -> Feature Cores, 2x2 Sobel receptive fields):
//     * Core 0 (H_EDGE): 15 ON-OFF (+Gx) & 15 OFF-ON (-Gx) LIF neurons using
//       4-type parity-multiplexed crossbar weights ([-8,+8; -8,+8]).
//       Spikes route over the hardware AER bus to Core 2 axons 0..14.
//     * Core 1 (V_EDGE): 15 ON-OFF (+Gy) & 15 OFF-ON (-Gy) LIF neurons using
//       row-typed crossbar weights ([-8,-8; +8,+8]).
//       Spikes route over the hardware AER bus to Core 2 axons 16..30.
//
//   Layer 2 (Inter-Core AER Integration -> Host Output):
//     * Core 2 (COMB_EDGE): receives routed |Gx| spikes (axons 0..14, type 0)
//       and |Gy| spikes (axons 16..30, type 1) with 1-tick synaptic delay,
//       integrating combined edge magnitude into LIF neurons 0..14 routed to
//       the host AER output port (out_valid/out_core/out_neuron).
//
// Outputs written in the current working directory:
//   - snn_input.bmp  : 32x32 24-bit grayscale BMP of the input test scene
//   - snn_edges.csv  : x,y,input_val,spikes_h,spikes_v,spikes_comb
//   - snn_raster.csv : tick,core,neuron,x,y (raw hardware AER spike events)
//
// Usage (from repo root):
//   iverilog -g2005 -o /tmp/demo_snn.vvp \
//     benchmarks/snn_aer/tb_demo_snn_edge.v \
//     benchmarks/snn_aer/snn_aer.v
//   mkdir -p demos/snn_aer
//   (cd demos/snn_aer && vvp -n /tmp/demo_snn.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_snn_edge;
    localparam NC  = 3;
    localparam N   = 32;
    localparam AW  = 5;
    localparam CW  = 2;
    localparam VW  = 20;
    localparam WW  = 9;
    localparam NCH = (N + 2 + VW - 1) / VW;  // 2 staging chunks for 34-bit row

    localparam W       = 32;
    localparam H       = 32;
    localparam TW      = 16;   // 16 input columns per tile (x 2 rows = 32 axons)
    localparam TOUT    = 15;   // 15 valid 2x2 Sobel outputs per tile (2 tiles cover x=0..29)
    localparam T_IN    = 10;   // rate-coding ticks per tile (Sigma-Delta photoreceptor)
    localparam T_TOTAL = T_IN + 1; // +1 tick to flush pipelined Core 2 AER spikes

    reg           clk = 0;
    reg           rst = 1;
    reg           cfg_we = 0;
    reg  [1:0]    cfg_kind = 0;
    reg  [CW-1:0] cfg_core = 0;
    reg  [AW-1:0] cfg_idx = 0;
    reg  [3:0]    cfg_sel = 0;
    reg  [VW-1:0] cfg_data = 0;
    reg           in_valid = 0;
    reg  [CW-1:0] in_core = 0;
    reg  [AW-1:0] in_axon = 0;
    reg           tick = 0;

    wire          busy;
    wire          out_valid;
    wire [CW-1:0] out_core;
    wire [AW-1:0] out_neuron;

    always #5 clk = ~clk;

    snn_aer #(
        .NCORES (NC),
        .N      (N),
        .AW     (AW),
        .CW     (CW),
        .VW     (VW),
        .WW     (WW)
    ) dut (
        .clk        (clk),
        .rst        (rst),
        .cfg_we     (cfg_we),
        .cfg_kind   (cfg_kind),
        .cfg_core   (cfg_core),
        .cfg_idx    (cfg_idx),
        .cfg_sel    (cfg_sel),
        .cfg_data   (cfg_data),
        .in_valid   (in_valid),
        .in_core    (in_core),
        .in_axon    (in_axon),
        .tick       (tick),
        .busy       (busy),
        .out_valid  (out_valid),
        .out_core   (out_core),
        .out_neuron (out_neuron)
    );

    // 32x32 grayscale scene and collected hardware spike counts
    integer img       [0:H-1][0:W-1];
    integer spikes_h  [0:H-1][0:W-1];
    integer spikes_v  [0:H-1][0:W-1];
    integer spikes_c  [0:H-1][0:W-1];

    // Sigma-Delta photoreceptor accumulators for the active 2x16 tile window
    integer acc_r0 [0:TW-1];
    integer acc_r1 [0:TW-1];
    reg     spk_r0 [0:TW-1];
    reg     spk_r1 [0:TW-1];

    integer fd_edges, fd_raster;
    integer cur_row, cur_x0, cur_tick;
    integer tot_h_spk, tot_v_spk, tot_c_spk, raster_cnt;
    reg     monitoring;

    // -------------------------------------------------------------------------
    // Monitor authentic hardware AER bus events:
    //   - Core 0 -> Core 2 (dut.grant && dut.g == 0): Horizontal Sobel |Gx|
    //   - Core 1 -> Core 2 (dut.grant && dut.g == 1): Vertical Sobel |Gy|
    //   - Core 2 -> Host   (out_valid && out_core == 2): Combined Edge |G|
    // -------------------------------------------------------------------------
    integer aer_src_n, aer_local_x, aer_gx;
    always @(posedge clk) begin
        if (monitoring) begin
            // Inter-core AER bus grants from Core 0 (H) and Core 1 (V)
            if (dut.grant && !dut.gdata[1 + CW + 2*AW - 1]) begin
                aer_src_n   = dut.gdata[AW-1:0];
                aer_local_x = (aer_src_n >= TW) ? (aer_src_n - TW) : aer_src_n;
                aer_gx      = cur_x0 + aer_local_x;
                if (dut.g == 0 && aer_local_x < TOUT && aer_gx < W) begin
                    spikes_h[cur_row][aer_gx] = spikes_h[cur_row][aer_gx] + 1;
                    tot_h_spk = tot_h_spk + 1;
                    if (cur_row == 10 || cur_row == 14 || cur_row == 22) begin
                        $fwrite(fd_raster, "%0d,0,%0d,%0d,%0d\n",
                                cur_tick, aer_src_n, aer_gx, cur_row);
                        raster_cnt = raster_cnt + 1;
                    end
                end else if (dut.g == 1 && aer_local_x < TOUT && aer_gx < W) begin
                    spikes_v[cur_row][aer_gx] = spikes_v[cur_row][aer_gx] + 1;
                    tot_v_spk = tot_v_spk + 1;
                    if (cur_row == 10 || cur_row == 14 || cur_row == 22) begin
                        $fwrite(fd_raster, "%0d,1,%0d,%0d,%0d\n",
                                cur_tick, aer_src_n, aer_gx, cur_row);
                        raster_cnt = raster_cnt + 1;
                    end
                end
            end

            // Host AER output port from Core 2 (Combined Edge Magnitude)
            if (out_valid && out_core == 2 && out_neuron < TOUT) begin
                aer_gx = cur_x0 + out_neuron;
                if (aer_gx < W) begin
                    spikes_c[cur_row][aer_gx] = spikes_c[cur_row][aer_gx] + 1;
                    tot_c_spk = tot_c_spk + 1;
                    if (cur_row == 10 || cur_row == 14 || cur_row == 22) begin
                        $fwrite(fd_raster, "%0d,2,%0d,%0d,%0d\n",
                                cur_tick, out_neuron, aer_gx, cur_row);
                        raster_cnt = raster_cnt + 1;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Fast 1-clock-per-write configuration helper
    // -------------------------------------------------------------------------
    task cfg_wr;
        input [1:0]   kind;
        input integer core;
        input integer idx;
        input integer sel;
        input integer data;
        begin
            @(negedge clk);
            cfg_we   = 1'b1;
            cfg_kind = kind;
            cfg_core = core[CW-1:0];
            cfg_idx  = idx[AW-1:0];
            cfg_sel  = sel[3:0];
            cfg_data = data[VW-1:0];
        end
    endtask

    task cfg_idle;
        begin
            @(negedge clk);
            cfg_we = 1'b0;
        end
    endtask

    task write_xbar_row;
        input integer core;
        input integer axon;
        input [N+1:0] row_bits;
        integer k;
        reg [NCH*VW-1:0] padded;
        begin
            padded = {{(NCH*VW - (N+2)){1'b0}}, row_bits};
            for (k = 0; k < NCH; k = k + 1)
                cfg_wr(2'd3, 0, 0, k, padded[k*VW +: VW]);
            cfg_wr(2'd1, core, axon, 0, 0);
            cfg_idle;
        end
    endtask

    task config_neuron;
        input integer core;
        input integer idx;
        input integer w0, w1, w2, w3, lk, th, fl, rs;
        input integer r_valid, r_host, r_core, r_axon;
        integer r_word;
        begin
            cfg_wr(2'd0, core, idx, 0, w0);
            cfg_wr(2'd0, core, idx, 1, w1);
            cfg_wr(2'd0, core, idx, 2, w2);
            cfg_wr(2'd0, core, idx, 3, w3);
            cfg_wr(2'd0, core, idx, 4, lk);
            cfg_wr(2'd0, core, idx, 5, th);
            cfg_wr(2'd0, core, idx, 6, fl);
            cfg_wr(2'd0, core, idx, 7, rs);
            cfg_wr(2'd0, core, idx, 8, 0);
            r_word = (r_valid << (1 + CW + AW)) | (r_host << (CW + AW)) | (r_core << AW) | r_axon;
            cfg_wr(2'd2, core, idx, 0, r_word);
        end
    endtask

    // -------------------------------------------------------------------------
    // Synthesize 32x32 geometric vision scene (fits inside x=2..28, y=4..27):
    //   - House with pitched roof & dark doorway (vertical, horizontal, diagonal)
    //   - Bright diamond/rhombus (pure 45-degree diagonals + flat interior)
    //   - Concentric hollow square (nested horizontal + vertical edges)
    // -------------------------------------------------------------------------
    task build_scene;
        integer y, x, dx, dy, v;
        begin
            for (y = 0; y < H; y = y + 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    v = 0; // dark background (event-driven neuromorphic sparsity!)

                    // House walls (flat bright interior)
                    if (x >= 4 && x <= 15 && y >= 14 && y <= 27)
                        v = 225;

                    // House pitched roof (triangle apex at (9.5, 6), base y=13)
                    if (y >= 6 && y <= 13) begin
                        dx = (x < 10) ? (9 - x) : (x - 10);
                        if (dx <= (y - 6))
                            v = 240;
                    end

                    // Dark doorway inside house
                    if (x >= 8 && x <= 11 && y >= 21 && y <= 27)
                        v = 0;

                    // Upper-right bright diamond (center (24, 9), radius 5)
                    dx = (x >= 24) ? (x - 24) : (24 - x);
                    dy = (y >= 9)  ? (y - 9)  : (9 - y);
                    if (dx + dy <= 5)
                        v = 235;

                    // Lower-right hollow square (outer 20..28 x 18..26, inner hole 23..25 x 21..23)
                    if (x >= 20 && x <= 28 && y >= 18 && y <= 26)
                        v = 220;
                    if (x >= 23 && x <= 25 && y >= 21 && y <= 23)
                        v = 0;

                    img[y][x]      = v;
                    spikes_h[y][x] = 0;
                    spikes_v[y][x] = 0;
                    spikes_c[y][x] = 0;
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Write 32x32 24-bit grayscale BMP (snn_input.bmp)
    // -------------------------------------------------------------------------
    task write_le16;
        input integer fd_h;
        input [15:0] val;
        begin
            $fwrite(fd_h, "%c%c", val[7:0], val[15:8]);
        end
    endtask

    task write_le32;
        input integer fd_h;
        input [31:0] val;
        begin
            $fwrite(fd_h, "%c%c%c%c", val[7:0], val[15:8], val[23:16], val[31:24]);
        end
    endtask

    task write_input_bmp;
        integer fd_b, y, x;
        reg [7:0] p;
        begin
            fd_b = $fopen("snn_input.bmp", "wb");
            $fwrite(fd_b, "BM");
            write_le32(fd_b, 54 + W * H * 3);
            write_le16(fd_b, 16'd0);
            write_le16(fd_b, 16'd0);
            write_le32(fd_b, 54);
            write_le32(fd_b, 40);
            write_le32(fd_b, W);
            write_le32(fd_b, H);
            write_le16(fd_b, 16'd1);
            write_le16(fd_b, 16'd24);
            write_le32(fd_b, 0);
            write_le32(fd_b, W * H * 3);
            write_le32(fd_b, 2835);
            write_le32(fd_b, 2835);
            write_le32(fd_b, 0);
            write_le32(fd_b, 0);
            for (y = H - 1; y >= 0; y = y - 1) begin
                for (x = 0; x < W; x = x + 1) begin
                    p = img[y][x][7:0];
                    $fwrite(fd_b, "%c%c%c", p, p, p);
                end
            end
            $fclose(fd_b);
        end
    endtask

    // -------------------------------------------------------------------------
    // Configure the 3 neurosynaptic cores (3 x 32 = 96 LIF neurons) once
    // -------------------------------------------------------------------------
    task configure_network;
        integer a, lx, y_off;
        reg [N+1:0] rbits;
        begin
            // ---- Core 0: Horizontal 2x2 Sobel Gradient (|Gx|) ----
            // Axons 0..15  = row y   (even->type 0, odd->type 1)
            // Axons 16..31 = row y+1 (even->type 2, odd->type 3)
            // Neurons 0..14 = H_POS (+Gx), Neurons 16..30 = H_NEG (-Gx)
            for (a = 0; a < N; a = a + 1) begin
                rbits = {(N+2){1'b0}};
                y_off = (a >= TW) ? 1 : 0;
                lx    = a % TW;
                rbits[N +: 2] = (y_off == 0) ? (lx[0] ? 2'd1 : 2'd0)
                                             : (lx[0] ? 2'd3 : 2'd2);
                if (lx < TOUT) begin
                    rbits[lx]      = 1'b1;
                    rbits[TW + lx] = 1'b1;
                end
                if (lx > 0) begin
                    rbits[lx - 1]      = 1'b1;
                    rbits[TW + lx - 1] = 1'b1;
                end
                write_xbar_row(0, a, rbits);
            end
            for (lx = 0; lx < TW; lx = lx + 1) begin
                if (lx < TOUT) begin
                    if (lx[0] == 1'b0) begin
                        config_neuron(0, lx,      -8, +8, -8, +8, -1, 12, 0, 0, 1, 0, 2, lx);
                        config_neuron(0, TW + lx, +8, -8, +8, -8, -1, 12, 0, 0, 1, 0, 2, lx);
                    end else begin
                        config_neuron(0, lx,      +8, -8, +8, -8, -1, 12, 0, 0, 1, 0, 2, lx);
                        config_neuron(0, TW + lx, -8, +8, -8, +8, -1, 12, 0, 0, 1, 0, 2, lx);
                    end
                end else begin
                    config_neuron(0, lx,      0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
                    config_neuron(0, TW + lx, 0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
                end
            end

            // ---- Core 1: Vertical 2x2 Sobel Gradient (|Gy|) ----
            // Axons 0..15 = row y (type 0), Axons 16..31 = row y+1 (type 1)
            // Neurons 0..14 = V_POS (+Gy), Neurons 16..30 = V_NEG (-Gy)
            for (a = 0; a < N; a = a + 1) begin
                rbits = {(N+2){1'b0}};
                y_off = (a >= TW) ? 1 : 0;
                lx    = a % TW;
                rbits[N +: 2] = (y_off == 0) ? 2'd0 : 2'd1;
                if (lx < TOUT) begin
                    rbits[lx]      = 1'b1;
                    rbits[TW + lx] = 1'b1;
                end
                if (lx > 0) begin
                    rbits[lx - 1]      = 1'b1;
                    rbits[TW + lx - 1] = 1'b1;
                end
                write_xbar_row(1, a, rbits);
            end
            for (lx = 0; lx < TW; lx = lx + 1) begin
                if (lx < TOUT) begin
                    config_neuron(1, lx,      -8, +8, 0, 0, -1, 12, 0, 0, 1, 0, 2, TW + lx);
                    config_neuron(1, TW + lx, +8, -8, 0, 0, -1, 12, 0, 0, 1, 0, 2, TW + lx);
                end else begin
                    config_neuron(1, lx,      0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
                    config_neuron(1, TW + lx, 0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
                end
            end

            // ---- Core 2: Combined Edge Magnitude -> Host AER Output ----
            // Axons 0..14  (type 0) = |Gx| routed from Core 0
            // Axons 16..30 (type 1) = |Gy| routed from Core 1
            // Neurons 0..14 = Combined LIF (w0=+12, w1=+12, leak=-1, thr=10) -> HOST
            for (a = 0; a < N; a = a + 1) begin
                rbits = {(N+2){1'b0}};
                lx    = a % TW;
                rbits[N +: 2] = (a < TW) ? 2'd0 : 2'd1;
                if (lx < TOUT) rbits[lx] = 1'b1;
                write_xbar_row(2, a, rbits);
            end
            for (lx = 0; lx < TW; lx = lx + 1) begin
                if (lx < TOUT)
                    config_neuron(2, lx, +12, +12, 0, 0, -1, 10, 0, 0, 1, 1, 0, 0);
                else
                    config_neuron(2, lx, 0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
                config_neuron(2, TW + lx, 0, 0, 0, 0, 0, 1000, 0, 0, 0, 0, 0, 0);
            end

            cfg_idle;
            repeat (4) @(negedge clk);
        end
    endtask

    integer y, x, lx, tx, t, y1, gx_idx;
    integer flat_cnt, flat_spk, edge_cnt, edge_spk, gx, gy, gmag;
    integer errors;

    initial begin
        $display("=== snn_aer Demo: 3-Core Neuromorphic Spiking Edge-Detection Network (32x32) ===");
        build_scene;
        write_input_bmp;

        fd_edges  = $fopen("snn_edges.csv", "w");
        fd_raster = $fopen("snn_raster.csv", "w");
        if (fd_edges == 0 || fd_raster == 0) begin
            $display("FAIL: could not open output CSV files");
            $finish;
        end
        $fwrite(fd_edges,  "x,y,input_val,spikes_h,spikes_v,spikes_comb\n");
        $fwrite(fd_raster, "tick,core,neuron,x,y\n");

        monitoring = 1'b0;
        tot_h_spk  = 0;
        tot_v_spk  = 0;
        tot_c_spk  = 0;
        raster_cnt = 0;

        // Initial reset + one-time hardware network configuration
        rst = 1'b1;
        repeat (3) @(negedge clk);
        rst = 1'b0;

        configure_network;
        $display("Configured 3 cores x 32 LIF neurons (96 neurons, 96 crossbar rows).");

        // Stream all 32 rows (2 horizontal tiles of 15 outputs per row = x=0..29)
        for (y = 0; y < H; y = y + 1) begin
            cur_row = y;
            y1 = (y + 1 < H) ? (y + 1) : (H - 1);

            for (tx = 0; tx < 2; tx = tx + 1) begin
                cur_x0 = tx * TOUT; // tile 0: x=0..14 (in 0..15), tile 1: x=15..29 (in 15..30)

                // 1-cycle membrane/buffer reset between tiles (preserves weights/xbar/routes!)
                monitoring = 1'b0;
                @(negedge clk); rst = 1'b1;
                @(negedge clk); rst = 1'b0;

                for (lx = 0; lx < TW; lx = lx + 1) begin
                    acc_r0[lx] = 0;
                    acc_r1[lx] = 0;
                end

                monitoring = 1'b1;
                for (t = 0; t < T_TOTAL; t = t + 1) begin
                    cur_tick = t;

                    if (t < T_IN) begin
                        for (lx = 0; lx < TW; lx = lx + 1) begin
                            gx_idx = cur_x0 + lx;
                            acc_r0[lx] = acc_r0[lx] + img[y][gx_idx];
                            if (acc_r0[lx] >= 256) begin
                                acc_r0[lx] = acc_r0[lx] - 256;
                                spk_r0[lx] = 1'b1;
                            end else spk_r0[lx] = 1'b0;

                            acc_r1[lx] = acc_r1[lx] + img[y1][gx_idx];
                            if (acc_r1[lx] >= 256) begin
                                acc_r1[lx] = acc_r1[lx] - 256;
                                spk_r1[lx] = 1'b1;
                            end else spk_r1[lx] = 1'b0;
                        end

                        for (lx = 0; lx < TW; lx = lx + 1) begin
                            if (spk_r0[lx]) begin
                                @(negedge clk); in_valid = 1'b1; in_core = 2'd0; in_axon = lx[AW-1:0];
                                @(negedge clk); in_valid = 1'b1; in_core = 2'd1; in_axon = lx[AW-1:0];
                            end
                            if (spk_r1[lx]) begin
                                @(negedge clk); in_valid = 1'b1; in_core = 2'd0; in_axon = (TW + lx);
                                @(negedge clk); in_valid = 1'b1; in_core = 2'd1; in_axon = (TW + lx);
                            end
                        end
                        @(negedge clk);
                        in_valid = 1'b0;
                    end

                    while (busy) @(negedge clk);
                    tick = 1'b1;
                    @(negedge clk);
                    tick = 1'b0;
                    while (busy) @(negedge clk);
                end
            end
        end
        monitoring = 1'b0;

        // Write per-pixel edge spike counts and run independent edge-selectivity check
        flat_cnt = 0; flat_spk = 0;
        edge_cnt = 0; edge_spk = 0;
        for (y = 0; y < H; y = y + 1) begin
            y1 = (y + 1 < H) ? (y + 1) : (H - 1);
            for (x = 0; x < W; x = x + 1) begin
                $fwrite(fd_edges, "%0d,%0d,%0d,%0d,%0d,%0d\n",
                        x, y, img[y][x], spikes_h[y][x], spikes_v[y][x], spikes_c[y][x]);
                if (x < W - 2 && y < H - 1) begin
                    gx = (img[y][x+1] + img[y1][x+1]) - (img[y][x] + img[y1][x]);
                    gy = (img[y1][x] + img[y1][x+1]) - (img[y][x] + img[y][x+1]);
                    if (gx < 0) gx = -gx;
                    if (gy < 0) gy = -gy;
                    gmag = gx + gy;
                    if (gmag == 0) begin
                        flat_cnt = flat_cnt + 1;
                        flat_spk = flat_spk + spikes_c[y][x];
                    end else if (gmag >= 350) begin
                        edge_cnt = edge_cnt + 1;
                        edge_spk = edge_spk + spikes_c[y][x];
                    end
                end
            end
        end

        $fclose(fd_edges);
        $fclose(fd_raster);

        $display("Total hardware AER spikes: Core0(H)=%0d Core1(V)=%0d Core2(Comb->Host)=%0d (raster logged=%0d)",
                 tot_h_spk, tot_v_spk, tot_c_spk, raster_cnt);
        $display("Selectivity: flat_pixels=%0d (comb_spikes=%0d), strong_edge_pixels=%0d (comb_spikes=%0d)",
                 flat_cnt, flat_spk, edge_cnt, edge_spk);

        errors = 0;
        if (flat_spk != 0) begin
            $display("FAIL: non-zero spikes (%0d) on flat regions!", flat_spk);
            errors = errors + 1;
        end
        if (edge_cnt == 0 || edge_spk < edge_cnt * 5) begin
            $display("FAIL: weak edge response (edge_spk=%0d for %0d strong edge pixels)", edge_spk, edge_cnt);
            errors = errors + 1;
        end
        if (tot_h_spk < 200 || tot_v_spk < 200 || tot_c_spk < 200) begin
            $display("FAIL: insufficient multi-core AER spike activity");
            errors = errors + 1;
        end

        if (errors == 0)
            $display("PASS: Verified 3-core spiking edge detection (0 false flat spikes, %0d combined edge spikes)!", tot_c_spk);
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end
endmodule
