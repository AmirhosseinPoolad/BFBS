// Memory of 2^AW words of 64 bits, protected by a SECDED code, with a background scrubber, an error log
// and error injection.
//
// Code: Hsiao (72,64). Every column of the check matrix has odd weight: the 8 check bits have the
// columns of weight 1, data bits 0..55 the 56 columns of weight 3 (in the order of their three row numbers,
// 012 013 .. 567), data bits 56..63 the column 00011111 rotated left by 0..7. All rows have 27 ones. The syndrome
// of one wrong bit is its column and the bit is corrected; that of two wrong bits has even weight and is
// reported as uncorrectable. Three or more wrong bits may be miscorrected, as with every such code.
// A stored word is {check[7:0], data[63:0]}.
//
// Host port: a request is taken when req_valid && req_ready. req_strb selects the bytes of a write. A read answers
// with rd_valid 4 clocks after it was taken, and in order; answers cannot be stalled. rd_ce: one bit was
// corrected; rd_ue: uncorrectable, rd_data is then the stored data as it is.
//
// All operations (reads, writes, scrubs, initialisation) go through one pipeline in the order in which they are
// taken, one per clock:
//   s1  read address          s2  stored word          s3  syndrome          s4  corrected and merged word;
//                                                                                it is encoded and written
// - A corrected word is always written back, for host reads and scrubs alike.
// - A write of all 8 bytes ignores the old word. Any other write reads, corrects and merges it (a write
//   without strobes only corrects). If the old word is uncorrectable, the merged word is stored with check bits 0
//   and 1 inverted, so that it still reads as uncorrectable.
// - An operation that needs the stored word waits in s1 while a write to the same address is in s2..s4. It is
//   the only stall; req_ready is low meanwhile, and the answer of a waiting read is up to 3 clocks later.
// - A correction in s2..s4 is not waited for: the next read of the word corrects, and counts, the error again.
//
// Scrubber: a scrub becomes due when the scrubber is switched on and every interval + 1 clocks from then
// on; a new interval counts from the next one. It takes the first clock in which s1 is
// free and there is no request. After PATIENCE clocks of waiting req_ready goes low and the scrub goes first. A
// scrub falling due while another one waits is dropped. A scrub reads the next address and corrects the word; an
// uncorrectable word is left alone, and logged in every sweep.
//
// Registers: cfg_we writes cfg_wdata to cfg_addr; cfg_rdata is the value of register cfg_addr one clock earlier.
//   0  control    bit 0: scrubber on; bits 31..16: interval. Writing 1 to bit 1 clears register 4 and the
//                 overflow flag; an event in the same clock still counts
//   1  mask[31:0]     2  mask[63:32]     3  bits 7..0: mask[71:64]; bit 8: arm
//                 If armed, the stored word of the next host write taken is XORed with the mask. The arm bit falls when
//                 the word is written; until then writes to registers 1..3 are ignored
//   4  counters   bits 15..0: corrected; bits 31..16: uncorrectable. They stop at 65535
//   5  scrubber   bits 15..0: next address; bits 31..16: completed sweeps (modulo 65536)
//   6  log        oldest entry: bit 31: valid; bit 30: uncorrectable; bits 29..28: 0 read, 1 write, 2 scrub;
//                 bits 23..16: syndrome; bits 15..0: address. Any write removes the entry
//   7  status     bit 0: initialising; bit 1: log overflow, at least one entry was dropped; bits 12..8: entries
// log_valid shows that the log holds an entry. The log is a FIFO of 16 entries, a small distributed RAM with
// asynchronous read.
//
// Reset (synchronous) clears all registers and drops everything in the pipeline. Then all words are written with
// zero, 2^AW clocks during which req_ready is low and the scrubber waits. A request or register write in the
// reset clock is lost, although req_ready may be high.
//
// Parameters: AW 4..16, PATIENCE 1..255. Not covered: errors in the address or in the pipeline registers.

module ecc_scrubber #(
    parameter int AW       = 13,
    parameter int PATIENCE = 16
) (
    input  logic          clk,
    input  logic          rst,

    input  logic          req_valid,
    output logic          req_ready,
    input  logic          req_we,
    input  logic [AW-1:0] req_addr,
    input  logic [63:0]   req_wdata,
    input  logic [7:0]    req_strb,
    output logic          rd_valid,
    output logic [63:0]   rd_data,
    output logic          rd_ce,
    output logic          rd_ue,

    input  logic          cfg_we,
    input  logic [2:0]    cfg_addr,
    input  logic [31:0]   cfg_wdata,
    output logic [31:0]   cfg_rdata,
    output logic          log_valid
);
    // ---- code ----
    // Column b of the check matrix in bits 8 b + 7 .. 8 b, for data bit b.
    function automatic logic [511:0] make_cols();
        int n;
        n = 0;
        make_cols = '0;
        for (int i = 0; i < 8; i++)
            for (int j = i + 1; j < 8; j++)
                for (int k = j + 1; k < 8; k++) begin
                    make_cols[8*n +: 8] = 8'((1 << i) | (1 << j) | (1 << k));
                    n++;
                end
        for (int r = 0; r < 8; r++) make_cols[8*(56 + r) +: 8] = 8'((32'h1F1F << r) >> 8);
    endfunction
    localparam logic [511:0] COLS = make_cols();

    // The same matrix by rows: the data bits in check bit r are bits 64 r + 63 .. 64 r.
    function automatic logic [511:0] make_rows();
        for (int b = 0; b < 64; b++)
            for (int r = 0; r < 8; r++) make_rows[64*r + b] = COLS[8*b + r];
    endfunction
    localparam logic [511:0] ROWS = make_rows();

    function automatic logic [7:0] encode(input logic [63:0] d);
        for (int r = 0; r < 8; r++) encode[r] = ^(d & ROWS[64*r +: 64]);
    endfunction

    localparam logic [1:0] READ = 2'd0, WRITE = 2'd1, SCRUB = 2'd2;

    // ---- registers of the configuration port ----
    logic        scrub_on, inj_arm, inj_taken;
    logic [15:0] interval;
    logic [71:0] mask;
    logic [15:0] n_ce, n_ue, sweeps;

    // ---- s1: arbitration, wait for writes to the same address ----
    logic          init;
    logic [AW-1:0] init_addr, scrub_addr;
    logic [15:0]   timer;
    logic          due;
    logic [7:0]    waited;

    logic          v1, v2, v3, v4;
    logic [1:0]    op1, op2, op3, op4;
    logic [AW-1:0] a1, a2, a3, a4;
    logic [63:0]   d1, d2, d3, d4;          // write data; in s4 the merged word
    logic [7:0]    st1, st2, st3;           // 0 for reads and scrubs
    logic          inj1, inj2, inj3, inj4;

    wire full1   = &st1;
    wire stall   = v1 && !full1 && ((v2 && op2 == WRITE && a2 == a1) || (v3 && op3 == WRITE && a3 == a1) ||
                                    (v4 && op4 == WRITE && a4 == a1));
    wire urgent  = scrub_on && waited == 8'(PATIENCE);
    assign req_ready = !init && !stall && !urgent;
    wire take_host   = req_valid && req_ready;
    wire take_scrub  = scrub_on && due && !init && !stall && (urgent || !req_valid);
    wire take_inj    = take_host && req_we && inj_arm && !inj_taken;

    always_ff @(posedge clk) begin
        if (!stall) begin
            v1   <= init || take_host || take_scrub;
            op1  <= (init || (take_host && req_we)) ? WRITE : take_host ? READ : SCRUB;
            a1   <= init ? init_addr : take_host ? req_addr : scrub_addr;
            d1   <= init ? '0 : req_wdata;
            st1  <= init ? '1 : (take_host && req_we) ? req_strb : '0;
            inj1 <= take_inj;
        end
        if (init) begin
            init_addr <= init_addr + 1'b1;
            if (&init_addr) init <= 1'b0;
        end

        if (!scrub_on || init) begin
            timer  <= '0;
            due    <= 1'b0;
            waited <= '0;
        end else begin
            timer <= (timer == '0) ? interval : timer - 1'b1;
            if (take_scrub) begin
                due    <= timer == '0;
                waited <= '0;
            end else if (due) waited <= waited + 8'(!urgent);
            else              due <= timer == '0;
        end
        if (take_scrub) begin
            scrub_addr <= scrub_addr + 1'b1;
            if (&scrub_addr) sweeps <= sweeps + 1'b1;
        end

        if (rst) begin
            v1         <= 1'b0;
            init       <= 1'b1;
            init_addr  <= '0;
            scrub_addr <= '0;
            sweeps     <= '0;
        end
    end

    // ---- memory ----
    logic [71:0] mem [2**AW];
    logic [71:0] q2, code4;
    logic        we4;
    always_ff @(posedge clk) begin
        if (we4) mem[a4] <= code4;
        q2 <= mem[a1];
    end

    // ---- s2: syndrome;  s3: correction and merge ----
    logic [7:0]  syn3, syn4;
    logic [63:0] q3, fixed;
    logic        need3, one, ce4, ue4;

    always_comb begin
        one   = 1'b0;
        fixed = q3;
        for (int b = 0; b < 64; b++)
            if (syn3 == COLS[8*b +: 8]) begin
                fixed[b] = !q3[b];
                one      = 1'b1;
            end
        for (int r = 0; r < 8; r++) if (syn3 == 8'(1 << r)) one = 1'b1;
    end
    assign need3 = !(&st3);

    always_ff @(posedge clk) begin
        v2   <= v1 && !stall;
        op2  <= op1;
        a2   <= a1;
        d2   <= d1;
        st2  <= st1;
        inj2 <= inj1;

        v3   <= v2;
        op3  <= op2;
        a3   <= a2;
        d3   <= d2;
        st3  <= st2;
        inj3 <= inj2;
        q3   <= q2[63:0];
        syn3 <= encode(q2[63:0]) ^ q2[71:64];

        v4   <= v3;
        op4  <= op3;
        a4   <= a3;
        inj4 <= inj3;
        syn4 <= syn3;
        ce4  <= need3 && one;
        ue4  <= need3 && !one && syn3 != '0;
        for (int i = 0; i < 8; i++) d4[8*i +: 8] <= st3[i] ? d3[8*i +: 8] : fixed[8*i +: 8];

        if (rst) begin
            v2 <= 1'b0;
            v3 <= 1'b0;
            v4 <= 1'b0;
        end
    end

    // ---- s4: write back, answer ----
    assign we4   = v4 && (op4 == WRITE || ce4);
    assign code4 = {encode(d4) ^ {6'd0, {2{ue4}}}, d4} ^ (inj4 ? mask : 72'd0);

    assign rd_valid = v4 && op4 == READ;
    assign rd_data  = d4;
    assign rd_ce    = ce4;
    assign rd_ue    = ue4;

    // ---- error log ----
    logic [AW+10:0] fifo [16];              // {uncorrectable, operation, syndrome, address}
    logic [AW+10:0] head;
    logic [3:0]     wp, rp;
    logic [4:0]     fill;
    logic           overflow;
    wire event4 = v4 && (ce4 || ue4);
    wire pop    = cfg_we && cfg_addr == 3'd6 && fill != '0;
    wire push   = event4 && (!fill[4] || pop);
    wire clear  = cfg_we && cfg_addr == 3'd0 && cfg_wdata[1];

    assign head      = fifo[rp];
    assign log_valid = fill != '0;
    always_ff @(posedge clk) if (push) fifo[wp] <= {ue4, op4, syn4, a4};

    always_ff @(posedge clk) begin
        wp       <= wp + 4'(push);
        rp       <= rp + 4'(pop);
        fill     <= fill + 5'(push) - 5'(pop);
        overflow <= (overflow && !clear) || (event4 && !push);
        n_ce     <= (clear ? 16'd0 : n_ce) + 16'(v4 && ce4 && (clear || n_ce != '1));
        n_ue     <= (clear ? 16'd0 : n_ue) + 16'(v4 && ue4 && (clear || n_ue != '1));
        if (rst) begin
            wp       <= '0;
            rp       <= '0;
            fill     <= '0;
            overflow <= 1'b0;
            n_ce     <= '0;
            n_ue     <= '0;
        end
    end

    // ---- configuration port ----
    always_ff @(posedge clk) begin
        if (cfg_we && cfg_addr == 3'd0) begin
            scrub_on <= cfg_wdata[0];
            interval <= cfg_wdata[31:16];
        end
        if (cfg_we && !inj_arm)
            case (cfg_addr)
                3'd1:    mask[31:0]  <= cfg_wdata;
                3'd2:    mask[63:32] <= cfg_wdata;
                3'd3:    {inj_arm, mask[71:64]} <= cfg_wdata[8:0];
                default: ;
            endcase
        if (take_inj) inj_taken <= 1'b1;
        if (v4 && inj4) begin
            inj_arm   <= 1'b0;
            inj_taken <= 1'b0;
        end

        case (cfg_addr)
            3'd0:    cfg_rdata <= {interval, 15'd0, scrub_on};
            3'd1:    cfg_rdata <= mask[31:0];
            3'd2:    cfg_rdata <= mask[63:32];
            3'd3:    cfg_rdata <= {23'd0, inj_arm, mask[71:64]};
            3'd4:    cfg_rdata <= {n_ue, n_ce};
            3'd5:    cfg_rdata <= {sweeps, 16'(scrub_addr)};
            3'd6:    cfg_rdata <= log_valid ? {1'b1, head[AW+10 -: 3], 4'd0, head[AW +: 8], 16'(head[AW-1:0])} : 32'd0;
            default: cfg_rdata <= {19'd0, fill, 6'd0, overflow, init};
        endcase

        if (rst) begin
            scrub_on  <= 1'b0;
            interval  <= '0;
            mask      <= '0;
            inj_arm   <= 1'b0;
            inj_taken <= 1'b0;
        end
    end
endmodule
