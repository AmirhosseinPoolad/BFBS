// Full-search block-matching motion estimation (video encoder integer-pel ME, H.264/HEVC style).
//
// A BS x BS current block is matched against every position of a (BS+2R) x (BS+2R) reference
// search window (motion vectors -R..+R in x and y, (2R+1)^2 candidates, SAD criterion).
// Architecture: the window rows stream from a row-wide BRAM into a BS-row vertical shift array;
// once BS rows are in, every cycle evaluates one vertical offset dy for all 2R+1 horizontal
// offsets in parallel: (2R+1) SAD engines of BS*BS absolute differences each, a registered
// per-row adder stage, a block-sum stage, a 2R+1 -> 1 minimum chain and a running minimum over
// dy. One block takes 2R+BS rows + pipeline latency (~55 cycles for BS = 16, R = 16).
// Ties keep the first candidate in raster order (smallest dy, then smallest dx).
//
// Host interface:
//   cur_wr_en/addr/data : current block, PX pixels per word, raster order (word a = pixels a*PX..)
//   ref_wr_en/row/word/data : search window, row 0..BS+2R-1, word 0..(BS+2R)/PX-1
//   start (idle only) -> done pulse with best_mvx, best_mvy (two's complement) and best_sad.
module motion_est #(
    parameter int BS = 16,              // block size
    parameter int R  = 16,              // search range
    parameter int PX = 8                // pixels per host word (64-bit bus)
) (
    input  logic                    clk,
    input  logic                    rst,
    input  logic                    cur_wr_en,
    input  logic [$clog2(BS*BS/PX)-1:0] cur_wr_addr,
    input  logic [8*PX-1:0]         cur_wr_data,
    input  logic                    ref_wr_en,
    input  logic [$clog2(BS+2*R)-1:0]   ref_wr_row,
    input  logic [$clog2((BS+2*R)/PX)-1:0] ref_wr_word,
    input  logic [8*PX-1:0]         ref_wr_data,
    input  logic                    start,
    output logic                    busy,
    output logic                    done,
    output logic signed [7:0]       best_mvx,
    output logic signed [7:0]       best_mvy,
    output logic [15:0]             best_sad
);
    localparam int WS  = BS + 2 * R;            // window size
    localparam int NC  = 2 * R + 1;             // candidates per row
    localparam int NW  = WS / PX;               // host words per window row
    localparam int RW  = $clog2(BS * 255 + 1);  // row-sum width
    localparam int SW  = $clog2(BS * BS * 255 + 1);
    localparam int CW  = $clog2(BS * BS / PX);
    localparam int RAW = $clog2(WS);

    // ------------------------------------------------------------ current block registers
    logic [BS*BS-1:0][7:0] cur;
    always_ff @(posedge clk)
        for (int a = 0; a < BS * BS / PX; a++)
            if (cur_wr_en && cur_wr_addr == CW'(a))
                for (int p = 0; p < PX; p++) cur[a*PX + p] <= cur_wr_data[8*p +: 8];

    // ------------------------------------------------------------ reference window BRAM (word banks)
    logic [WS-1:0][7:0] rd_row;
    logic [RAW-1:0]     rd_addr;
    for (genvar w = 0; w < NW; w++) begin : g_bank
        logic [8*PX-1:0] mem [WS];
        logic [8*PX-1:0] rd_q;
        always_ff @(posedge clk) begin
            if (ref_wr_en && ref_wr_word == ($bits(ref_wr_word))'(w)) mem[ref_wr_row] <= ref_wr_data;
            rd_q <= mem[rd_addr];
        end
        for (genvar p = 0; p < PX; p++) begin : g_px
            assign rd_row[w*PX + p] = rd_q[8*p +: 8];
        end
    end

    // ------------------------------------------------------------ control + vertical shift array
    // read of row k: rd_addr = k (cycle 1), rd_row = row k (cycle 2, shifted in at its end);
    // after the shift that brings in row k >= BS-1, win holds rows dy = k-BS+1 .. k.
    logic [RAW:0]           issue;          // rows read so far
    logic                   rd_v1, rd_v;    // rd_row valid this cycle (2-cycle read latency)
    logic [RAW:0]           filled;         // rows shifted into the array
    logic [BS-1:0][WS-1:0][7:0] win;        // win[r] = window row (dy + r)
    logic                   cv;             // candidate row dy = cdy valid this cycle
    logic [5:0]             cdy;
    always_ff @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; issue <= '0; rd_v1 <= 1'b0; rd_v <= 1'b0; filled <= '0; cv <= 1'b0;
        end else begin
            rd_v1 <= busy && issue < (RAW+1)'(WS);
            rd_v  <= rd_v1;
            if (!busy) begin
                if (start) begin busy <= 1'b1; issue <= '0; filled <= '0; end
            end else if (issue < (RAW+1)'(WS)) issue <= issue + 1'b1;
            if (rd_v) filled <= filled + 1'b1;
            cv <= rd_v && filled >= (RAW+1)'(BS - 1);
            if (done) busy <= 1'b0;
        end
        cdy     <= 6'(filled - (RAW+1)'(BS - 1));
        rd_addr <= RAW'(issue);
        if (rd_v) begin
            for (int r = 0; r < BS - 1; r++) win[r] <= win[r+1];
            win[BS-1] <= rd_row;
        end
    end

    // ------------------------------------------------------------ SAD engines
    // stage A: absolute differences, stage B: row sums, stage C: block sums
    logic [NC-1:0][BS-1:0][BS-1:0][7:0] ad;
    logic [NC-1:0][BS-1:0][RW-1:0]      rs;
    logic [NC-1:0][SW-1:0]              bsum;
    logic       va, vb, vc;
    logic [5:0] dya, dyb, dyc;
    for (genvar d = 0; d < NC; d++) begin : g_cand
        for (genvar r = 0; r < BS; r++) begin : g_row
            for (genvar c = 0; c < BS; c++) begin : g_px
                wire [7:0] a = cur[r*BS + c], b = win[r][d + c];
                always_ff @(posedge clk) ad[d][r][c] <= (a > b) ? a - b : b - a;
            end
            always_ff @(posedge clk) begin
                logic [RW-1:0] s;
                s = '0;
                for (int c = 0; c < BS; c++) s += RW'(ad[d][r][c]);
                rs[d][r] <= s;
            end
        end
        always_ff @(posedge clk) begin
            logic [SW-1:0] s;
            s = '0;
            for (int r = 0; r < BS; r++) s += SW'(rs[d][r]);
            bsum[d] <= s;
        end
    end
    always_ff @(posedge clk) begin
        va <= !rst && cv;  dya <= cdy;
        vb <= !rst && va;  dyb <= dya;
        vc <= !rst && vb;  dyc <= dyb;
    end

    // ------------------------------------------------------------ minimum over dx, then over dy
    logic             vm;
    logic [5:0]       dym, dxm;
    logic [SW-1:0]    sm;
    always_ff @(posedge clk) begin
        logic [SW-1:0] s; logic [5:0] x;
        s = bsum[0]; x = '0;
        for (int d = 1; d < NC; d++) if (bsum[d] < s) begin s = bsum[d]; x = 6'(d); end
        sm <= s; dxm <= x; dym <= dyc;
        vm <= !rst && vc;
    end

    logic [SW-1:0] run_s;
    logic [5:0]    run_x, run_y;
    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            run_s <= '1; run_x <= '0; run_y <= '0; best_sad <= '0; best_mvx <= '0; best_mvy <= '0;
        end else if (vm) begin
            logic [SW-1:0] s; logic [5:0] x, y;
            s = run_s; x = run_x; y = run_y;
            if (dym == 0 || sm < run_s) begin s = sm; x = dxm; y = dym; end
            run_s <= s; run_x <= x; run_y <= y;
            if (dym == 6'(NC - 1)) begin
                done     <= 1'b1;
                best_sad <= 16'(s);
                best_mvx <= 8'(x) - 8'(R);
                best_mvy <= 8'(y) - 8'(R);
            end
        end
    end
endmodule
