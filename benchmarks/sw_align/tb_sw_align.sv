// Self-checking TB for sw_align: 8 random 512-base queries, a database of sequences
// (lengths 1..700, some containing mutated copies of query segments, stream bubbles),
// run under two scoring configurations. Scores are checked against a Gotoh Smith-Waterman
// reference computed by gen_vectors.py (qry/db/dlen/exp.hex).
// The array length is TB_QLEN (default 64, so scripts/sim.sh stays within its time limit;
// the RTL default 512 is checked with: gen_vectors.py 512 and iverilog -DTB_QLEN=512).
`timescale 1ns/1ps
`ifndef TB_QLEN
`define TB_QLEN 64
`endif
module tb_sw_align;
    localparam ARRAYS = 8, QLEN = `TB_QLEN, SW = 16, NSEQ = 7, MAXL = 800;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg cfg_we, q_we, db_valid, db_first, db_last;
    reg [31:0] cfg_data;
    reg [2:0]  q_sel;
    reg [1:0]  q_base, db_base;
    wire       res_valid;
    wire [ARRAYS-1:0][SW-1:0] res_score;

    sw_align #(.ARRAYS(ARRAYS), .QLEN(QLEN), .SW(SW)) dut(.clk(clk), .rst(rst), .cfg_we(cfg_we), .cfg_data(cfg_data), .q_we(q_we), .q_sel(q_sel),
        .q_base(q_base), .db_valid(db_valid), .db_base(db_base), .db_first(db_first), .db_last(db_last),
        .res_valid(res_valid), .res_score(res_score));

    reg [1:0] qry [0:ARRAYS-1][0:QLEN-1];
    reg [1:0] db  [0:NSEQ-1][0:MAXL-1];
    integer   dlen [0:NSEQ-1];
    integer   expv [0:1][0:NSEQ-1][0:ARRAYS-1];
    reg [15:0] qflat [0:ARRAYS*QLEN-1];
    reg [15:0] dflat [0:NSEQ*MAXL-1];
    reg [15:0] lflat [0:NSEQ-1];
    reg [15:0] eflat [0:2*NSEQ*ARRAYS-1];
    integer   seed, a, i, j, s, errors, nres, pass;

    // collect results
    always @(posedge clk) if (res_valid) begin
        for (a = 0; a < ARRAYS; a = a + 1)
            if (res_score[a] !== expv[pass][nres][a]) begin
                errors = errors + 1;
                $display("FAIL cfg %0d seq %0d array %0d: got %0d exp %0d", pass, nres, a, res_score[a], expv[pass][nres][a]);
            end
        $display("cfg %0d seq %0d (len %0d): scores %0d %0d %0d %0d %0d %0d %0d %0d", pass, nres, dlen[nres],
            res_score[0], res_score[1], res_score[2], res_score[3], res_score[4], res_score[5], res_score[6], res_score[7]);
        nres = nres + 1;
    end

    initial begin
        seed = 99; errors = 0;
        cfg_we = 0; q_we = 0; db_valid = 0; db_first = 0; db_last = 0; cfg_data = 0; q_sel = 0; q_base = 0; db_base = 0;
        // vectors and expected scores from gen_vectors.py
        $readmemh($sformatf("vec%0d/qry.hex", QLEN), qflat); $readmemh($sformatf("vec%0d/db.hex", QLEN), dflat);
        $readmemh($sformatf("vec%0d/dlen.hex", QLEN), lflat); $readmemh($sformatf("vec%0d/exp.hex", QLEN), eflat);
        for (a = 0; a < ARRAYS; a = a + 1) for (i = 0; i < QLEN; i = i + 1) qry[a][i] = qflat[a*QLEN + i];
        for (s = 0; s < NSEQ; s = s + 1) begin
            dlen[s] = lflat[s];
            for (j = 0; j < MAXL; j = j + 1) db[s][j] = dflat[s*MAXL + j];
            for (pass = 0; pass < 2; pass = pass + 1)
                for (a = 0; a < ARRAYS; a = a + 1) expv[pass][s][a] = eflat[(pass*NSEQ + s)*ARRAYS + a];
        end
        repeat (3) @(posedge clk); @(negedge clk); rst = 0;
        // load queries, last base first
        for (a = 0; a < ARRAYS; a = a + 1)
            for (i = QLEN - 1; i >= 0; i = i - 1) begin
                q_we = 1; q_sel = a; q_base = qry[a][i]; @(negedge clk);
            end
        q_we = 0;
        for (pass = 0; pass < 2; pass = pass + 1) begin
            nres = 0;
            cfg_we = 1; cfg_data = (pass == 0) ? {8'd2, 8'd3, 8'd5, 8'd2} : {8'd1, 8'd1, 8'd2, 8'd1};
            @(negedge clk); cfg_we = 0;
            for (s = 0; s < NSEQ; s = s + 1)
                for (j = 0; j < dlen[s]; j = j + 0) begin
                    if (($random(seed) & 7) == 0) begin db_valid = 0; end
                    else begin
                        db_valid = 1; db_base = db[s][j]; db_first = (j == 0); db_last = (j == dlen[s] - 1);
                        j = j + 1;
                    end
                    @(negedge clk);
                end
            db_valid = 0;
            repeat (QLEN + 10) @(negedge clk);
            if (nres != NSEQ) begin errors = errors + 1; $display("FAIL: %0d results", nres); end
        end
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
