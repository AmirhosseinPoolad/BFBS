// Self-checking TB for dds_nco: programs random FTW / phase offsets on 4 channels, runs with
// random en gaps, reprograms mid-run, applies sync_clr, and compares every output sample with
// a cycle-accurate model (phase history + a table rebuilt with $sin). Also checks every sample
// against the ideal 32767*sin/cos of the phase (|err| <= 52 LSB, the 12-bit phase-truncation bound).
`timescale 1ns/1ps
module tb_dds_nco;
    localparam NCH = 4;
    reg clk = 0, rst = 1, en = 0, sync_clr = 0, cfg_we = 0, cfg_sel = 0;
    reg [1:0] cfg_ch = 0; reg [31:0] cfg_data = 0;
    wire out_valid; wire [NCH*16-1:0] sin_out, cos_out;
    always #5 clk = ~clk;
    dds_nco dut(.clk(clk), .rst(rst), .en(en), .sync_clr(sync_clr), .cfg_we(cfg_we), .cfg_sel(cfg_sel),
                .cfg_ch(cfg_ch), .cfg_data(cfg_data), .out_valid(out_valid), .sin_out(sin_out), .cos_out(cos_out));

    reg [14:0] tbl [0:1023];
    reg [31:0] ftw [0:NCH-1], poff [0:NCH-1], acc [0:NCH-1];
    reg [31:0] ph1 [0:NCH-1], ph2 [0:NCH-1], ph3 [0:NCH-1];   // phase (acc+poff) seen by stages
    reg v1, v2, v3, v4;
    integer i, c, cyc, errors, checked, seed;
    real pi, ang, ideal; reg signed [15:0] es, ec, gs, gc;

    function signed [15:0] lut(input [31:0] p);
        reg [1:0] q; reg [9:0] a; begin
            q = p[31:30]; a = p[29:20];
            lut = q[1] ? -$signed({1'b0, tbl[q[0] ? ~a : a]}) : $signed({1'b0, tbl[q[0] ? ~a : a]});
        end
    endfunction

    initial begin
        pi = 3.14159265358979323846;
        for (i = 0; i < 1024; i = i + 1) tbl[i] = $rtoi(32767.0 * $sin((i + 0.5) * pi / 2048.0) + 0.5);
        seed = 7; errors = 0; checked = 0;
        for (c = 0; c < NCH; c = c + 1) begin ftw[c] = 0; poff[c] = 0; acc[c] = 0; end
        repeat (3) @(posedge clk); rst <= 0;
        @(posedge clk);
        for (cyc = 0; cyc < 6000; cyc = cyc + 1) begin
            // stimulus for the coming edge
            cfg_we <= 0; sync_clr <= 0;
            en <= ($random(seed) & 7) != 0;
            if (cyc < 8 || cyc % 1500 == 700) begin
                cfg_we <= 1; cfg_sel <= cyc[0]; cfg_ch <= cyc[2:1] ^ cyc[10:9]; cfg_data <= $random(seed);
                if (cyc == 0) cfg_data <= 32'h0000_0001;
            end
            if (cyc % 2000 == 1000) sync_clr <= 1;
            #1;
            @(posedge clk); #1;
            // advance model in the same order as the DUT (old values on RHS)
            for (c = 0; c < NCH; c = c + 1) begin
                ph3[c] = ph2[c]; ph2[c] = ph1[c]; ph1[c] = acc[c] + poff[c];
            end
            for (c = 0; c < NCH; c = c + 1) begin
                if (sync_clr) acc[c] = 0; else if (en) acc[c] = acc[c] + ftw[c];
            end
            v4 = v3; v3 = v2; v2 = v1; v1 = en;
            if (cfg_we) begin if (cfg_sel) poff[cfg_ch] = cfg_data; else ftw[cfg_ch] = cfg_data; end
            if (cyc >= 4) begin
                if (out_valid !== v4) begin errors = errors + 1; $display("valid mismatch cyc %0d", cyc); end
                for (c = 0; c < NCH; c = c + 1) begin
                    es = lut(ph3[c]); ec = lut(ph3[c] + 32'h4000_0000);
                    gs = sin_out[c*16 +: 16]; gc = cos_out[c*16 +: 16];
                    if (gs !== es || gc !== ec) begin
                        errors = errors + 1;
                        if (errors < 10) $display("cyc %0d ch %0d: sin %0d exp %0d cos %0d exp %0d", cyc, c, gs, es, gc, ec);
                    end
                    ang = 2.0 * pi * ph3[c] / 4294967296.0;
                    ideal = 32767.0 * $sin(ang);
                    if (gs - ideal > 52.0 || ideal - gs > 52.0) begin errors = errors + 1; $display("sin accuracy cyc %0d", cyc); end
                    ideal = 32767.0 * $cos(ang);
                    if (gc - ideal > 52.0 || ideal - gc > 52.0) begin errors = errors + 1; $display("cos accuracy cyc %0d", cyc); end
                    checked = checked + 1;
                end
            end
        end
        if (errors == 0) $display("PASS (%0d channel-samples checked)", checked);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
