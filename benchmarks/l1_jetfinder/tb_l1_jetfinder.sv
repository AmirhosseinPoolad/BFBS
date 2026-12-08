// Self-checking TB for l1_jetfinder: events with pile-up noise, several jets (some across the
// phi wrap and at the eta edges), equal-energy plateaus (tie-break must give one seed) and
// sub-threshold clusters; all 2304 jet flags (row masks) and jet ETs vs a reference model.
`timescale 1ns/1ps
module tb_l1_jetfinder;
    localparam int NE = 32, NP = 72;
    logic clk = 0, rst = 1, wr_en = 0, start = 0; logic [9:0] wr_addr = 0; logic [39:0] wr_data = 0;
    logic [9:0] seed_thr = 10'd20; logic [12:0] jet_thr = 13'd120;
    logic done, any_jet; logic [4:0] rd_eta = 0; logic [NP-1:0] rd_mask; logic [11:0] rd_tower = 0; logic [12:0] rd_et;
    always #5 clk = ~clk;
    l1_jetfinder dut(.*);

    int t [NE][NP]; int errors = 0, njets = 0;
    function automatic int tw(int e, int p);
        if (e < 0 || e >= NE) return 0;
        return t[e][(p % NP + NP) % NP];
    endfunction
    task automatic event_run(int ev);
        logic [NP-1:0] em; int s3, seed, any;
        for (int e = 0; e < NE; e++) for (int p = 0; p < NP; p++) t[e][p] = ($urandom % 10 < 7) ? 0 : $urandom % 12;
        for (int j = 0; j < 6; j++) begin
            int ce, cp, pk; ce = (j == 0) ? 0 : (j == 1) ? NE - 1 : $urandom % NE; cp = (j == 2) ? NP - 1 : $urandom % NP;
            pk = 40 + $urandom % 400;
            for (int de = -2; de <= 2; de++) for (int dp = -2; dp <= 2; dp++)
                if (ce + de >= 0 && ce + de < NE) begin
                    int v; v = pk / (1 + 2 * (de * de + dp * dp));
                    if (v > t[ce+de][(cp + dp + NP) % NP]) t[ce+de][(cp + dp + NP) % NP] = v;
                end
        end
        // plateau: 2x2 block of equal energy
        begin int pe, pp; pe = 10 + ev % 10; pp = 30 + ev; for (int de = 0; de < 2; de++) for (int dp = 0; dp < 2; dp++) t[pe+de][(pp+dp) % NP] = 300; end
        for (int g = 0; g < NE * NP / 4; g++) begin
            @(negedge clk); wr_en = 1; wr_addr = g;
            for (int q = 0; q < 4; q++) wr_data[q*10 +: 10] = 10'(t[(g*4+q) / NP][(g*4+q) % NP]);
        end
        @(negedge clk); wr_en = 0; start = 1; @(negedge clk); start = 0;
        any = 0;
        for (int e = 0; e < NE; e++) begin
            for (int p = 0; p < NP; p++) begin
                seed = tw(e, p) > seed_thr;
                for (int de = -2; de <= 2; de++) for (int dp = -2; dp <= 2; dp++) if (de != 0 || dp != 0) begin
                    if (de < 0 || (de == 0 && dp < 0)) seed = seed && (tw(e, p) > tw(e + de, p + dp));
                    else seed = seed && (tw(e, p) >= tw(e + de, p + dp));
                end
                s3 = 0; for (int de = -1; de <= 1; de++) for (int dp = -1; dp <= 1; dp++) s3 += tw(e + de, p + dp);
                em[p] = seed && s3 > jet_thr;
                if (em[p]) begin
                    njets++; any = 1;
                    @(negedge clk); rd_tower = e * NP + p; @(negedge clk); @(negedge clk);
                    if (rd_et !== 13'(s3)) begin errors++; if (errors < 10) $display("ev %0d jet (%0d,%0d) ET %0d exp %0d", ev, e, p, rd_et, s3); end
                end
            end
            @(negedge clk); rd_eta = e; @(negedge clk); @(negedge clk);
            if (rd_mask !== em) begin errors++; if (errors < 10) $display("ev %0d eta %0d mask %h exp %h", ev, e, rd_mask, em); end
        end
        if (any_jet !== any) begin errors++; $display("ev %0d any_jet", ev); end
    endtask

    initial begin
        repeat (3) @(negedge clk); rst = 0;
        for (int ev = 0; ev < 6; ev++) event_run(ev);
        if (errors == 0) $display("PASS (6 events, %0d jets)", njets);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
