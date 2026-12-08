// Self-checking TB for aabb_collide: random 3D boxes (incl. touching faces, degenerate flat
// boxes, negative coordinates, empty/reset slots), then many rounds where random boxes move;
// after each round all 64 overlap rows, a_hit and any_hit are compared with a reference AABB
// test in the TB.
`timescale 1ns/1ps
module tb_aabb_collide;
    localparam int NA = 64, NB = 64, CW = 16;
    logic clk = 0, rst = 1, box_we = 0, box_set = 0; logic [5:0] box_idx = 0, rd_idx = 0;
    logic [6*CW-1:0] box_data = 0; logic [NB-1:0] rd_row; logic [NA-1:0] a_hit; logic any_hit;
    always #5 clk = ~clk;
    aabb_collide dut(.*);

    int amn [2][64][3], amx [2][64][3]; logic valid [2][64];
    int errors = 0, nhit = 0;

    task automatic put(int s, int i, int lo0, int lo1, int lo2, int hi0, int hi1, int hi2);
        amn[s][i][0] = lo0; amn[s][i][1] = lo1; amn[s][i][2] = lo2;
        amx[s][i][0] = hi0; amx[s][i][1] = hi1; amx[s][i][2] = hi2; valid[s][i] = 1;
        @(negedge clk); box_we = 1; box_set = s; box_idx = i;
        box_data = {16'(hi2), 16'(hi1), 16'(hi0), 16'(lo2), 16'(lo1), 16'(lo0)};
        @(negedge clk); box_we = 0;
    endtask
    task automatic rand_box(int s, int i);
        int c [3], e [3];
        for (int k = 0; k < 3; k++) begin
            c[k] = $signed($urandom % 3000) - 1500;
            e[k] = ($urandom % 8 == 0) ? 0 : $urandom % 400;   // some flat boxes
        end
        put(s, i, c[0] - e[0], c[1] - e[1], c[2] - e[2], c[0] + e[0], c[1] + e[1], c[2] + e[2]);
    endtask
    function automatic bit ref_ov(int i, int j);
        if (!valid[0][i] || !valid[1][j]) return 0;
        for (int k = 0; k < 3; k++)
            if (!(amn[0][i][k] <= amx[1][j][k] && amn[1][j][k] <= amx[0][i][k])) return 0;
        return 1;
    endfunction
    task automatic check(string tag);
        logic [NB-1:0] er; logic any;
        repeat (3) @(negedge clk);
        any = 0;
        for (int i = 0; i < NA; i++) begin
            for (int j = 0; j < NB; j++) er[j] = ref_ov(i, j);
            rd_idx = i; @(negedge clk); @(negedge clk);
            if (rd_row !== er) begin errors++; if (errors < 10) $display("%s row %0d: %h exp %h", tag, i, rd_row, er); end
            if (a_hit[i] !== |er) begin errors++; if (errors < 10) $display("%s a_hit %0d", tag, i); end
            any |= |er; nhit += $countones(er);
        end
        if (any_hit !== any) begin errors++; $display("%s any_hit", tag); end
    endtask

    initial begin
        for (int s = 0; s < 2; s++) for (int i = 0; i < 64; i++) valid[s][i] = 0;
        repeat (3) @(negedge clk); rst = 0;
        check("reset");
        // a few hand-made cases: touching faces, nested, separated on one axis only
        put(0, 0, 0, 0, 0, 10, 10, 10);  put(1, 0, 10, 0, 0, 20, 10, 10);   // touch on x face
        put(1, 1, 2, 2, 2, 3, 3, 3);                                       // nested
        put(1, 2, 0, 0, 11, 10, 10, 20);                                   // separated on z
        put(0, 1, -32768, -32768, -32768, -32767, -32767, -32767);         // corner
        check("hand");
        for (int s = 0; s < 2; s++) for (int i = 0; i < 64; i++) if (!(s == 0 && i < 2) && !(s == 1 && i < 3)) rand_box(s, i);
        check("random");
        for (int r = 0; r < 20; r++) begin
            for (int k = 0; k < 10; k++) rand_box($urandom % 2, $urandom % 64);
            check("move");
        end
        if (errors == 0) $display("PASS (%0d overlapping pairs checked)", nhit);
        else $display("FAIL %0d errors", errors);
        $finish;
    end
endmodule
