// =============================================================================
// tb_demo_chess.sv
// Hardware legal chess move generation & perft showcase for chess_movegen.
//
// Runs unmodified chess_movegen (NW parallel bitboard depth-first workers +
// splitter + round-robin collector) on 2 famous, rule-rich chess positions:
//   0. Kiwipete (d=3): 48 root moves, both castlings, pins, captures, en passant
//      Exact perft(3): 97,862 nodes | 17,102 caps | 45 ep | 3,162 castles | 0 promos
//   1. CPW Position 4 (d=3): root in check (6 legal evasions), pins, en passant,
//      promotions, captures
//      Exact perft(3):  9,467 nodes |  1,021 caps |  4 ep |     0 castles | 120 promos
//
// Verifies all 5 exact perft totals, in_check flag, n_moves, and per-move
// subtree sum against published exact chess perft values, and writes:
//   - chess_positions.csv : pos_id,name,fen,side_to_move,depth,total_nodes,
//                           captures,ep,castles,promotions,in_check,cycles
//   - chess_moves.csv     : pos_id,move_idx,from_sq,to_sq,promo,subtree_count
//
// Usage (from repo root, on Icarus Verilog 12; on Icarus 13+ apply the 4-line
// state_t'(...) enum-cast workaround on a temporary copy of chess_movegen.sv):
//   iverilog -g2012 -o /tmp/demo_chess.vvp \
//     benchmarks/chess_movegen/tb_demo_chess.sv \
//     benchmarks/chess_movegen/chess_movegen.sv
//   mkdir -p demos/chess_movegen
//   (cd demos/chess_movegen && vvp -n /tmp/demo_chess.vvp)
// =============================================================================
`timescale 1ns/1ps

module tb_demo_chess;
    parameter int NW = 12;

    logic        clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic        sq_we = 0, start = 0, btm = 0, epv = 0;
    logic [5:0]  sq_addr = 0;
    logic [3:0]  sq_piece = 0, castling = 0, depth = 1;
    logic [2:0]  epf = 0;
    logic        busy, done, in_check;
    logic [7:0]  n_moves;
    logic [8:0]  rd_addr = 0;
    logic [62:0] rd_data;

    chess_movegen #(.NW(NW)) dut (
        .clk           (clk),
        .rst           (rst),
        .sq_we         (sq_we),
        .sq_addr       (sq_addr),
        .sq_piece      (sq_piece),
        .start         (start),
        .black_to_move (btm),
        .castling      (castling),
        .ep_valid      (epv),
        .ep_file       (epf),
        .depth         (depth),
        .busy          (busy),
        .done          (done),
        .n_moves       (n_moves),
        .in_check      (in_check),
        .rd_addr       (rd_addr),
        .rd_data       (rd_data)
    );

    integer cycles = 0;
    always @(posedge clk) cycles = cycles + 1;

    integer fd_pos, fd_mv;
    integer errors = 0;

    // Published benchmark positions (encoding: h8 first, nibble = {black, type})
    // Kiwipete: r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq -
    localparam logic [255:0] B_KIWI =
        256'hc00e000c_0b9d9909_09a900ab_00021000_00010090_90500200_11133111_40060004;

    // CPW Position 4: r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq -
    localparam logic [255:0] B_POS4 =
        256'hc00e000c_99909991_2ba000b0_0000001a_00010133_0020000d_11001091_06405004;

    task load_board(input logic [255:0] board);
        integer i;
        begin
            for (i = 0; i < 64; i = i + 1) begin
                @(negedge clk);
                sq_we    = 1'b1;
                sq_addr  = i[5:0];
                sq_piece = board[4*i +: 4];
            end
            @(negedge clk);
            sq_we = 1'b0;
        end
    endtask

    task rd(input logic [8:0] a);
        begin
            rd_addr = a;
            @(negedge clk);
            @(negedge clk);
        end
    endtask

    function logic [15:0] sq_to_str(input logic [5:0] sq);
        logic [7:0] f_ch, r_ch;
        begin
            f_ch = 8'd97 + {5'd0, sq[2:0]}; // 'a'..'h'
            r_ch = 8'd49 + {5'd0, sq[5:3]}; // '1'..'8'
            sq_to_str = {f_ch, r_ch};
        end
    endfunction

    function logic [7:0] promo_to_ch(input logic [2:0] p);
        begin
            case (p)
                3'd2: promo_to_ch = "N";
                3'd3: promo_to_ch = "B";
                3'd4: promo_to_ch = "R";
                3'd5: promo_to_ch = "Q";
                default: promo_to_ch = "-";
            endcase
        end
    endfunction

    task run_position(
        input integer          pos_id,
        input string           name,
        input string           fen,
        input logic [255:0]    board,
        input logic            black,
        input logic [3:0]      cr,
        input logic            ep_v,
        input logic [2:0]      ep_f,
        input logic [3:0]      d,
        input integer          exp_nmoves,
        input logic            exp_chk,
        input logic [47:0]     exp_nodes,
        input logic [47:0]     exp_caps,
        input logic [47:0]     exp_ep,
        input logic [47:0]     exp_cast,
        input logic [47:0]     exp_prom
    );
        integer t0, elapsed, limit, i;
        logic [47:0] got_nodes, got_caps, got_ep, got_cast, got_prom, mv_sum, sub_cnt;
        logic [5:0]  f_sq, t_sq;
        logic [2:0]  pr;
        logic [15:0] f_str, t_str;
        logic [7:0]  p_ch;
        begin
            load_board(board);
            btm      = black;
            castling = cr;
            epv      = ep_v;
            epf      = ep_f;
            depth    = d;

            t0 = cycles;
            @(negedge clk); start = 1'b1;
            @(negedge clk); start = 1'b0;

            limit = 0;
            while (!done && limit < 2000000) begin
                @(negedge clk);
                limit = limit + 1;
            end
            if (!done) begin
                $display("FAIL: timeout on position %0d (%s)", pos_id, name);
                errors = errors + 1;
                $finish;
            end
            elapsed = cycles - t0;
            @(negedge clk);

            // Read 5 perft totals via hardware rd_addr/rd_data port
            rd(9'h100); got_nodes = rd_data[47:0];
            rd(9'h101); got_caps  = rd_data[47:0];
            rd(9'h102); got_ep    = rd_data[47:0];
            rd(9'h103); got_cast  = rd_data[47:0];
            rd(9'h104); got_prom  = rd_data[47:0];

            $display("Position %0d (%s) depth=%0d: moves=%0d in_check=%0d cycles=%0d",
                     pos_id, name, d, n_moves, in_check, elapsed);
            $display("  nodes=%0d caps=%0d ep=%0d castles=%0d promos=%0d",
                     got_nodes, got_caps, got_ep, got_cast, got_prom);

            if (n_moves !== exp_nmoves[7:0]) begin
                $display("  FAIL n_moves: got %0d expected %0d", n_moves, exp_nmoves);
                errors = errors + 1;
            end
            if (in_check !== exp_chk) begin
                $display("  FAIL in_check: got %0d expected %0d", in_check, exp_chk);
                errors = errors + 1;
            end
            if (got_nodes !== exp_nodes) begin
                $display("  FAIL nodes: got %0d expected %0d", got_nodes, exp_nodes);
                errors = errors + 1;
            end
            if (got_caps !== exp_caps) begin
                $display("  FAIL captures: got %0d expected %0d", got_caps, exp_caps);
                errors = errors + 1;
            end
            if (got_ep !== exp_ep) begin
                $display("  FAIL ep: got %0d expected %0d", got_ep, exp_ep);
                errors = errors + 1;
            end
            if (got_cast !== exp_cast) begin
                $display("  FAIL castles: got %0d expected %0d", got_cast, exp_cast);
                errors = errors + 1;
            end
            if (got_prom !== exp_prom) begin
                $display("  FAIL promotions: got %0d expected %0d", got_prom, exp_prom);
                errors = errors + 1;
            end

            $fwrite(fd_pos, "%0d,%s,%s,%s,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",
                    pos_id, name, fen, black ? "b" : "w", d,
                    got_nodes, got_caps, got_ep, got_cast, got_prom, in_check, elapsed);

            // Read back EVERY root legal move and its subtree count
            mv_sum = 48'd0;
            for (i = 0; i < n_moves; i = i + 1) begin
                rd(i[8:0]);
                pr      = rd_data[62:60];
                f_sq    = rd_data[59:54];
                t_sq    = rd_data[53:48];
                sub_cnt = rd_data[47:0];
                mv_sum  = mv_sum + sub_cnt;
                f_str   = sq_to_str(f_sq);
                t_str   = sq_to_str(t_sq);
                p_ch    = promo_to_ch(pr);
                $fwrite(fd_mv, "%0d,%0d,%s,%s,%c,%0d\n",
                        pos_id, i, f_str, t_str, p_ch, sub_cnt);
            end

            if (mv_sum !== got_nodes) begin
                $display("  FAIL move sum: %0d != total_nodes %0d", mv_sum, got_nodes);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        $display("=== chess_movegen Demo (NW=%0d parallel hardware walkers) ===", NW);

        fd_pos = $fopen("chess_positions.csv", "w");
        fd_mv  = $fopen("chess_moves.csv", "w");
        if (fd_pos == 0 || fd_mv == 0) begin
            $display("FAIL: could not open output CSV files");
            $finish;
        end

        $fwrite(fd_pos, "pos_id,name,fen,side_to_move,depth,total_nodes,captures,ep,castles,promotions,in_check,cycles\n");
        $fwrite(fd_mv,  "pos_id,move_idx,from_sq,to_sq,promo,subtree_count\n");

        repeat (4) @(negedge clk);
        rst = 1'b0;

        // Position 0: Kiwipete, depth 3 (97,862 nodes, 48 root moves)
        run_position(
            0, "Kiwipete",
            "r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq -",
            B_KIWI, 1'b0, 4'hf, 1'b0, 3'd0, 4'd3,
            48, 1'b0, 48'd97862, 48'd17102, 48'd45, 48'd3162, 48'd0
        );

        // Position 1: CPW Position 4, depth 3 (9,467 nodes, in_check=1, 6 root evasions, 120 promos, 4 ep)
        run_position(
            1, "CPW_Pos4_CheckPromo",
            "r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq -",
            B_POS4, 1'b0, 4'hc, 1'b0, 3'd0, 4'd3,
            6, 1'b1, 48'd9467, 48'd1021, 48'd4, 48'd0, 48'd120
        );

        $fclose(fd_pos);
        $fclose(fd_mv);

        if (errors == 0)
            $display("PASS: All chess perft totals and per-move subtree sums verified exact!");
        else
            $display("FAIL: %0d errors", errors);

        $finish;
    end
endmodule
