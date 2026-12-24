// Self-checking TB (8 channels, 8 templates): noisy synthetic recordings with embedded template
// spikes, against a reference that runs detection on stored traces and brute-force matching. Also
// checks that clean (non-overlapping) embedded units are recovered with the right identity.
`timescale 1ns/1ps
module tb_spike_sorter;
    localparam CH = 8, T = 8, F = 3000;
    logic clk = 0, rst = 1, iv = 0, tw = 0, pw = 0, ov, ou, ovf; logic signed [15:0] s = 0; logic [2:0] cc = 0, ct = 0, oc, un; logic [4:0] ci = 0; logic [31:0] cd = 0, ot; logic [39:0] od, rej = 40'd60000000;
    always #5 clk = ~clk;
    spike_sorter #(.CH(CH), .T(T)) dut(.clk(clk), .rst(rst), .in_valid(iv), .in_sample(s), .thr_we(tw), .tpl_we(pw), .cfg_ch(cc), .cfg_tpl(ct), .cfg_idx(ci), .cfg_data(cd), .reject(rej),
        .out_valid(ov), .out_ch(oc), .out_unit(un), .out_unsorted(ou), .out_dist(od), .out_time(ot), .overflow(ovf));
    int tr [0:CH*F-1]; int tp [0:CH*T*32-1]; int thr = 1500000;
    longint ed [0:4095]; int eu [0:4095], et [0:4095], ec [0:4095]; int ne = 0, no = 0, errors = 0, good = 0; int used [0:4095];
    int nxt, j; longint psi, d, best; int bu, busyt, found; real x;
    always @(posedge clk) if (ov) begin
        found = -1;
        for (int i = 0; i < ne; i++) if (!used[i] && ec[i] == oc && et[i] == ot) found = i;
        if (found < 0) begin errors++; if (errors < 8) $display("unexpected ch%0d t%0d", oc, ot); end
        else begin
            used[found] = 1;
            if (od !== ed[found] || un !== eu[found] || ou !== (ed[found] > 60000000)) begin errors++; if (errors < 8) $display("ch%0d t%0d unit %0d dist %0d exp %0d %0d", oc, ot, un, od, eu[found], ed[found]); end
        end
        no++; if (!ou) good++;
    end
    initial begin
        for (int i = 0; i < 4096; i++) used[i] = 0;
        for (int c = 0; c < CH; c++) for (int t = 0; t < T; t++) for (int k = 0; k < 32; k++) begin
            x = k - 7.0; tp[(c*T+t)*32+k] = $rtoi(-(3000.0+400*t+100*c) * $exp(-x*x/(1.0+0.3*t)) + (900.0+150*t) * $exp(-(x-6-0.5*t)*(x-6-0.5*t)/(6.0+t)));
        end
        for (int c = 0; c < CH; c++) begin
            for (int f = 0; f < F; f++) tr[c*F+f] = $random % 120;
            nxt = 20 + 3*c; j = 0;
            while (nxt < F - 60) begin for (int k = 0; k < 32; k++) tr[c*F+nxt+k] += tp[(c*T + (j*5+c)%T)*32+k]; j++; nxt += (j % 6 == 5) ? 12 : 40 + ($random & 31); end
            busyt = 0;
            for (int f = 2; f < F; f++) begin
                if (busyt > 0) busyt--;
                else begin
                    psi = longint'(tr[c*F+f-1])*tr[c*F+f-1] - longint'(tr[c*F+f-2])*tr[c*F+f];
                    if (psi > thr) begin
                        busyt = 23;
                        if (f + 23 < F) begin
                            best = -1; bu = 0;
                            for (int t = 0; t < T; t++) begin d = 0; for (int k = 0; k < 32; k++) d += longint'(tr[c*F+f-8+k] - tp[(c*T+t)*32+k]) * (tr[c*F+f-8+k] - tp[(c*T+t)*32+k]); if (best < 0 || d < best) begin best = d; bu = t; end end
                            ed[ne] = best; eu[ne] = bu; et[ne] = f - 1; ec[ne] = c; ne++;
                        end
                    end
                end
            end
        end
        repeat (4) @(negedge clk);
        for (int c = 0; c < CH; c++) begin tw = 1; cc = c; cd = thr; @(negedge clk); end tw = 0;
        for (int c = 0; c < CH; c++) for (int t = 0; t < T; t++) for (int k = 0; k < 32; k++) begin pw = 1; cc = c; ct = t; ci = k; cd = tp[(c*T+t)*32+k]; @(negedge clk); end pw = 0;
        rst = 0; repeat (20) @(negedge clk);
        for (int f = 0; f < F; f++) for (int c = 0; c < CH; c++) begin iv = 1; s = tr[c*F+f]; @(negedge clk); iv = 0; repeat (6) @(negedge clk); end
        repeat (600) @(negedge clk);
        if (errors == 0 && no == ne && ne > 200 && good > ne / 2 && !ovf) $display("PASS (%0d spikes, %0d sorted)", no, good); else $display("FAIL %0d errors, %0d of %0d spikes, %0d sorted ovf %b", errors, no, ne, good, ovf);
        $finish;
    end
endmodule
