// Self-checking bench for chess_movegen.
//   1. every position of vectors.txt (see gen_vectors.py): number of legal moves, each move with its own
//      subtree count (the order is free, each move must appear exactly once), five totals, check flag
//   2. longer runs against published perft totals; per-move counts must add up to the total
//   3. reset in the middle of a run, and writes and starts while busy, which must have no effect
// Prints PASS only if all records were read and nothing differed.
`timescale 1ns/1ps
module tb_chess_movegen;
    parameter int LONG = 1;                     // 0 skips part 2, 2 adds runs of 0.7 and 4.1 million nodes
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic        sq_we = 0, start = 0, btm = 0, epv = 0;
    logic [5:0]  sq_addr = 0;
    logic [3:0]  sq_piece = 0, castling = 0, depth = 1;
    logic [2:0]  epf = 0;
    logic        busy, done, in_check;
    logic [7:0]  n_moves;
    logic [8:0]  rd_addr = 0;
    logic [62:0] rd_data;
    chess_movegen dut (.clk(clk), .rst(rst), .sq_we(sq_we), .sq_addr(sq_addr), .sq_piece(sq_piece), .start(start),
        .black_to_move(btm), .castling(castling), .ep_valid(epv), .ep_file(epf), .depth(depth), .busy(busy), .done(done),
        .n_moves(n_moves), .in_check(in_check), .rd_addr(rd_addr), .rd_data(rd_data));

    integer errors = 0, checks = 0, positions = 0, moves = 0, dones = 0;
    integer cycles = 0;
    always @(posedge clk) begin cycles = cycles + 1; if (done) dones = dones + 1; end

    task check(input [63:0] got, input [63:0] want, input [8*12-1:0] what);
        begin
            checks = checks + 1;
            if (got !== want) begin
                errors = errors + 1;
                if (errors <= 40) $display("ERROR position %0d %0s: got %0d, expected %0d", positions, what, got, want);
            end
        end
    endtask

    task load(input [255:0] board);
        integer i;
        begin
            for (i = 0; i < 64; i = i + 1) begin
                @(negedge clk); sq_we = 1; sq_addr = i; sq_piece = board[4*i +: 4];
            end
            @(negedge clk); sq_we = 0;
        end
    endtask

    task kick;
        begin
            @(negedge clk); start = 1;
            @(negedge clk); start = 0;
            check(busy, 1, "busy");
        end
    endtask

    integer limit;
    task finish_run;
        begin
            limit = 0;
            while (!done && limit < 4000000) begin @(negedge clk); limit = limit + 1; end
            if (!done) begin $display("FAIL: timeout at position %0d", positions); $finish; end
            check(busy, 0, "busy at done");
            @(negedge clk);
        end
    endtask

    task rd(input [8:0] a);                     // result in rd_data
        begin rd_addr = a; @(negedge clk); @(negedge clk); end
    endtask

    // expected root moves, by {promotion, from, to}
    reg [48:0] exp_cnt [0:32767];               // {expected, count}
    reg [47:0] tot [0:4];
    reg [47:0] sum;

    task totals;
        integer i;
        begin
            for (i = 0; i < 5; i = i + 1) begin
                rd(9'h100 + i);
                check(rd_data[47:0], tot[i], i == 0 ? "nodes" : i == 1 ? "captures" : i == 2 ? "en passant" : i == 3 ? "castlings" : "promotions");
            end
        end
    endtask

    task read_moves(input integer listed);      // compares with exp_cnt if listed, always forms the sum
        integer i;
        reg [14:0] key;
        begin
            sum = 0;
            for (i = 0; i < n_moves; i = i + 1) begin
                rd(i);
                key = rd_data[62:48];
                sum = sum + rd_data[47:0];
                if (listed) begin
                    moves = moves + 1;
                    check({15'd0, 1'b1, rd_data[47:0]}, {15'd0, exp_cnt[key]}, "move");
                    exp_cnt[key] = 0;           // a second report of the same move is an error
                end
            end
            check(sum, tot[0], "sum of moves");
        end
    endtask

    integer fd, r, nm, k, chk, f, t, q, b0, c0, e0, f0, d0, nrec, i;
    reg [255:0] brd;
    reg [8*4-1:0] tagc;
    reg [63:0] v;
    integer seen_mate = 0, seen_chk = 0, seen_blk = 0;

    task long_run(input [255:0] board, input integer black, input [3:0] cr, input integer d, input integer want_moves,
                  input [47:0] n, input [47:0] c, input [47:0] e, input [47:0] ca, input [47:0] p);
        integer t0;
        begin
            positions = positions + 1;
            load(board); btm = black; castling = cr; epv = 0; depth = d;
            t0 = cycles;
            kick; finish_run;
            $display("long run depth %0d: %0d cycles", d, cycles - t0);
            tot[0] = n; tot[1] = c; tot[2] = e; tot[3] = ca; tot[4] = p;
            check(n_moves, want_moves, "root moves");
            totals; read_moves(0);
        end
    endtask

    localparam [255:0] B_START = 256'hcabedbac99999999000000000000000000000000000000001111111142365324;
    // r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R, h8 first
    localparam [255:0] B_KIWI  = 256'hc00e000c_0b9d9909_09a900ab_00021000_00010090_90500200_11133111_40060004;
    // 8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8
    // r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1
    localparam [255:0] B_POS4  = 256'hc00e000c_99909991_2ba000b0_0000001a_00010133_0020000d_11001091_06405004;
    localparam [255:0] B_POS3  = 256'h00000000_00000900_00009000_c0000016_e0900040_00000000_01010000_00000000;

    initial begin
        for (i = 0; i < 32768; i = i + 1) exp_cnt[i] = 0;
        repeat (4) @(negedge clk);
        rst = 0;
        fd = $fopen("vectors.txt", "r");
        if (fd == 0) begin $display("FAIL: vectors.txt missing"); $finish; end
        nrec = 0;
        r = $fscanf(fd, " %s", tagc);
        while (r == 1) begin
            if (tagc[7:0] != "P") begin $display("FAIL: bad vector file"); $finish; end
            r = $fscanf(fd, " %h %d %d %d %d %d %d %d", brd, b0, c0, e0, f0, d0, chk, nm);
            if (r != 8) begin $display("FAIL: short record"); $finish; end
            for (i = 0; i < 5; i = i + 1) begin r = $fscanf(fd, " %d", v); tot[i] = v[47:0]; end
            for (i = 0; i < nm; i = i + 1) begin
                r = $fscanf(fd, " %s %d %d %d %d", tagc, f, t, q, v);
                if (r != 5 || tagc[7:0] != "M") begin $display("FAIL: bad move record"); $finish; end
                k = (q << 12) | (f << 6) | t;
                exp_cnt[k] = {1'b1, v[47:0]};
            end
            positions = positions + 1; nrec = nrec + 1;
            if (nm == 0) seen_mate = seen_mate + 1;
            if (chk) seen_chk = seen_chk + 1;
            if (b0) seen_blk = seen_blk + 1;

            if (nrec % 40 == 3) begin           // abandon a long run (about 19000 cycles) first
                load(B_START); btm = 0; castling = 4'hf; epv = 0; depth = 4; kick;
                repeat (300 + 97 * (nrec % 11)) @(negedge clk);
                check(busy, 1, "busy before reset");
                rst = 1; @(negedge clk); if (nrec % 80 == 3) @(negedge clk);    // two clocks, one clock
                rst = 0;
                check(busy, 0, "busy after reset");
            end
            load(brd); btm = b0; castling = c0; epv = e0; epf = f0; depth = d0;
            kick;
            if (nrec % 7 == 2) begin            // all of this must be ignored
                btm = ~btm; castling = ~castling; epv = ~epv; depth = 3;
                for (i = 0; i < 64; i = i + 1) begin
                    sq_we = 1; sq_addr = i; sq_piece = 4'd5; start = i[0]; @(negedge clk);
                end
                sq_we = 0; start = 0;
                btm = b0; castling = c0; epv = e0; depth = d0;
            end
            finish_run;
            check(n_moves, nm, "root moves");
            check(in_check, chk, "in check");
            totals; read_moves(1);
            if (nrec % 7 == 2) begin            // same board again without loading it
                btm = b0; kick; finish_run;
                check(n_moves, nm, "again moves"); totals;
            end
            r = $fscanf(fd, " %s", tagc);
        end
        $fclose(fd);
        $display("%0d positions (%0d black to move, %0d in check, %0d without moves), %0d root moves, %0d cycles",
                 nrec, seen_blk, seen_chk, seen_mate, moves, cycles);
        check(nrec, 951, "records");
        check(moves, 18187, "move total");

        if (LONG != 0) begin                    // published totals
            long_run(B_POS4, 0, 4'hc, 4, 6, 422333, 131393, 0, 7795, 60032);
        end
        if (LONG == 2) begin
            long_run(B_KIWI, 0, 4'hf, 4, 48, 4085603, 757163, 1929, 128013, 15172);
            long_run(B_POS3, 0, 4'h0, 5, 14, 674624, 52051, 1165, 0, 0);
        end
        repeat (300) @(negedge clk);
        check(busy, 0, "idle at end");
        // one done per completed run: every record, the repeated ones, the long ones
        check(dones, nrec + (nrec + 5) / 7 + (LONG == 2 ? 3 : LONG != 0 ? 1 : 0), "done pulses");
        if (errors == 0) $display("PASS: %0d checks, %0d cycles", checks, cycles);
        else $display("FAIL: %0d errors in %0d checks", errors, checks);
        $finish;
    end
endmodule
