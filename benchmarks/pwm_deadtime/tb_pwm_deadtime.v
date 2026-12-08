// Self-checking TB for pwm_deadtime: a cycle model written from the timer specification
// (triangle counter 0..P..0, shadow transfer at zero, per-phase compare with a dead band of dt
// counts centred on the duty value, trip and enable gating) is compared every clock with all
// 12 outputs; duty/period/dead-time are reprogrammed at random times (taking effect at the next
// zero), with edge cases duty = 0, duty >= period, dt = 0 and large dt. Also checks that the high
// and low side of a phase are never on together.
`timescale 1ns/1ps
module tb_pwm_deadtime;
    localparam NPH = 6, CW = 16;
    reg clk = 0, rst = 1, wr_en = 0, trip = 0; reg [3:0] wr_addr = 0; reg [CW-1:0] wr_data = 0;
    wire [NPH-1:0] pwm_h, pwm_l; wire cnt_zero, tripped;
    always #5 clk = ~clk;
    pwm_deadtime dut(.clk(clk), .rst(rst), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data), .trip(trip),
                     .pwm_h(pwm_h), .pwm_l(pwm_l), .cnt_zero(cnt_zero), .tripped(tripped));

    integer sh_d [0:NPH-1], d [0:NPH-1]; integer sh_p, sh_dt, P, DT, cnt, dn, en, trp, i, cyc, errors = 0, hs, ls;
    reg [NPH-1:0] eh, el;

    initial begin
        for (i = 0; i < NPH; i = i + 1) begin sh_d[i] = 0; d[i] = 0; end
        sh_p = 100; sh_dt = 0; P = 100; DT = 0; cnt = 0; dn = 0; en = 0; trp = 0;
        repeat (3) @(negedge clk); rst = 0;
        for (cyc = 0; cyc < 60000; cyc = cyc + 1) begin
            // stimulus
            wr_en = 0; trip = 0;
            if ($urandom % 50 == 0) begin
                wr_en = 1; wr_addr = $urandom % (NPH + 2);
                case ($urandom % 6)
                    0: wr_data = 0;
                    1: wr_data = 400;
                    default: wr_data = $urandom % 300;
                endcase
                if (wr_addr == NPH) wr_data = 50 + $urandom % 250;          // period
                if (wr_addr == NPH + 1) wr_data = $urandom % 12;            // dead time
            end
            if (cyc == 20) begin wr_en = 1; wr_addr = NPH + 2; wr_data = 1; end
            if (cyc == 30000) trip = 1;
            if (cyc == 31000) begin wr_en = 1; wr_addr = NPH + 2; wr_data = 1; end   // re-enable clears trip
            if (cyc == 45000) begin wr_en = 1; wr_addr = NPH + 2; wr_data = 0; end
            if (cyc == 46000) begin wr_en = 1; wr_addr = NPH + 2; wr_data = 1; end
            @(posedge clk);
            // model: outputs registered from state before this edge
            for (i = 0; i < NPH; i = i + 1) begin
                hs = (d[i] != 0) && (cnt < d[i] - DT / 2);
                ls = (cnt >= d[i] + (DT - DT / 2)) && (d[i] < P);
                eh[i] = (en && !trp && !trip) ? hs : 0;
                el[i] = (en && !trp && !trip) ? (ls && !hs) : 0;
            end
            // counter / shadow update
            if (!en) begin
                cnt = 0; dn = 0; P = sh_p; DT = sh_dt; for (i = 0; i < NPH; i = i + 1) d[i] = sh_d[i];
            end else if (!dn) begin
                if (cnt + 1 >= P) begin dn = 1; cnt = P; end else cnt = cnt + 1;
            end else begin
                if (cnt == 1) begin dn = 0; cnt = 0; P = sh_p; DT = sh_dt; for (i = 0; i < NPH; i = i + 1) d[i] = sh_d[i]; end
                else cnt = cnt - 1;
            end
            if (wr_en && wr_addr == NPH + 2) trp = 0; else if (trip) trp = 1;
            if (wr_en) begin
                if (wr_addr < NPH) sh_d[wr_addr] = wr_data;
                if (wr_addr == NPH) sh_p = wr_data;
                if (wr_addr == NPH + 1) sh_dt = wr_data;
                if (wr_addr == NPH + 2) en = wr_data[0];
            end
            #1;
            if (pwm_h !== eh || pwm_l !== el) begin
                errors = errors + 1;
                if (errors < 10) $display("cyc %0d cnt %0d: h %b l %b exp h %b l %b", cyc, cnt, pwm_h, pwm_l, eh, el);
            end
            if ((pwm_h & pwm_l) != 0) begin errors = errors + 1; $display("shoot-through at cyc %0d", cyc); end
            @(negedge clk);
        end
        if (errors == 0) $display("PASS (60000 cycles)");
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
