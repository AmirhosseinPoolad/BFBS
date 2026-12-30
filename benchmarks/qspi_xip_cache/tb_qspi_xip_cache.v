`timescale 1ns/1ps

// =============================================================================
// Behavioral JEDEC SPI/QSPI NOR Flash Chip Model (64 KB, 16 x 4 KB sectors)
// Implements:
//   0x9F RDID (1-1-1)
//   0x05 RDSR (1-1-1) with realistic WIP busy timer
//   0x06 WREN (1-1-1)
//   0x20 Sector Erase 4 KB (1-1-1)
//   0x02 Page Program (1-1-1, 256-byte page wrap, NOR AND semantics)
//   0x6B Quad Output Fast Read (1-1-4, configurable dummy clocks)
//   0xEB Quad I/O Fast Read (1-4-4, CRM mode byte 0xA5 skipping opcode!)
// =============================================================================
module qspi_nor_flash_model #(
    parameter MEM_BYTES      = 65536,
    parameter DUMMY_114      = 8,
    parameter DUMMY_144      = 4,
    parameter PROG_BUSY_CYCS = 60,
    parameter ERASE_BUSY_CYCS= 140
) (
    input  wire       sys_clk,
    input  wire       sck,
    input  wire       cs_n,
    input  wire [3:0] io_in,    // driven by master
    input  wire [3:0] io_oe,    // master output enable
    output reg  [3:0] io_out    // driven by flash to master
);

    localparam [23:0] JEDEC_ID = 24'h1840EF; // byte0=EF, byte1=40, byte2=18

    reg [7:0] mem [0:MEM_BYTES-1];

    // Flash internal status
    reg        wel;
    reg        wip;
    reg        crm_mode;
    reg [15:0] busy_timer;

    // Instrumentation counters for self-checking testbench
    integer cnt_rdid;
    integer cnt_rdsr;
    integer cnt_wren;
    integer cnt_prog;
    integer cnt_erase;
    integer cnt_6b_reads;
    integer cnt_eb_with_cmd;
    integer cnt_eb_crm_skip;
    integer cnt_crm_exit;
    integer cnt_wip_busy_polls;

    // Transaction state
    localparam [3:0] FS_CMD     = 4'd0;
    localparam [3:0] FS_ADDR1   = 4'd1;
    localparam [3:0] FS_ADDR4   = 4'd2;
    localparam [3:0] FS_MODE4   = 4'd3;
    localparam [3:0] FS_DUMMY   = 4'd4;
    localparam [3:0] FS_RX_PROG = 4'd5;
    localparam [3:0] FS_TX_1B   = 4'd6;
    localparam [3:0] FS_TX_4B   = 4'd7;
    localparam [3:0] FS_DONE    = 4'd8;

    reg [3:0]  fstate;
    reg [7:0]  opcode;
    reg [23:0] addr_cur;
    reg [7:0]  mode_byte;
    reg [7:0]  sh_in;
    reg [7:0]  sh_out;
    reg [5:0]  cnt;
    reg [1:0]  rdid_idx;
    reg        pending_wren;
    reg        pending_prog;
    reg        pending_erase;
    reg [23:0] erase_addr;
    reg [7:0]  prog_page_buf [0:255];
    reg        prog_page_dirty [0:255];
    reg [23:0] prog_base_addr;
    reg        prog_had_data;

    integer i;
    initial begin
        wel                = 1'b0;
        wip                = 1'b0;
        crm_mode           = 1'b0;
        busy_timer         = 16'd0;
        io_out             = 4'hF;
        fstate             = FS_CMD;
        cnt_rdid           = 0;
        cnt_rdsr           = 0;
        cnt_wren           = 0;
        cnt_prog           = 0;
        cnt_erase          = 0;
        cnt_6b_reads       = 0;
        cnt_eb_with_cmd    = 0;
        cnt_eb_crm_skip    = 0;
        cnt_crm_exit       = 0;
        cnt_wip_busy_polls = 0;
        pending_wren       = 1'b0;
        pending_prog       = 1'b0;
        pending_erase      = 1'b0;
        prog_had_data      = 1'b0;
        for (i = 0; i < 256; i = i + 1) begin
            prog_page_buf[i]   = 8'hFF;
            prog_page_dirty[i] = 1'b0;
        end
    end

    // Realistic WIP busy countdown on system clock
    always @(posedge sys_clk) begin
        if (wip) begin
            if (busy_timer == 16'd0) begin
                wip <= 1'b0;
                wel <= 1'b0;
            end else begin
                busy_timer <= busy_timer - 16'd1;
            end
        end
    end

    // CS_N falling edge: begin new SPI/QSPI frame
    always @(negedge cs_n) begin
        io_out        <= 4'hF;
        sh_in         <= 8'd0;
        cnt           <= 6'd0;
        rdid_idx      <= 2'd0;
        pending_wren  <= 1'b0;
        pending_prog  <= 1'b0;
        pending_erase <= 1'b0;
        prog_had_data <= 1'b0;
        if (crm_mode) begin
            opcode   <= 8'hEB;
            addr_cur <= 24'd0;
            fstate   <= FS_ADDR4;
        end else begin
            opcode <= 8'h00;
            fstate <= FS_CMD;
        end
    end

    // CS_N rising edge: commit write/erase commands
    always @(posedge cs_n) begin
        io_out <= 4'hF;
        if (pending_wren && !wip) begin
            wel      <= 1'b1;
            cnt_wren <= cnt_wren + 1;
        end
        if (pending_erase && wel && !wip) begin
            for (i = 0; i < 4096; i = i + 1) begin
                mem[{erase_addr[15:12], i[11:0]}] = 8'hFF;
            end
            wip        <= 1'b1;
            busy_timer <= ERASE_BUSY_CYCS[15:0];
            cnt_erase  <= cnt_erase + 1;
        end
        if (pending_prog && prog_had_data && wel && !wip) begin
            for (i = 0; i < 256; i = i + 1) begin
                if (prog_page_dirty[i]) begin
                    mem[{prog_base_addr[15:8], i[7:0]}] =
                        mem[{prog_base_addr[15:8], i[7:0]}] & prog_page_buf[i];
                    prog_page_dirty[i] = 1'b0;
                end
            end
            wip        <= 1'b1;
            busy_timer <= PROG_BUSY_CYCS[15:0];
            cnt_prog   <= cnt_prog + 1;
        end
    end

    // SPI Mode 0: sample input on rising edge of SCK
    reg [7:0]  next_byte;
    reg [23:0] next_addr;
    reg [7:0]  next_mode;

    always @(posedge sck) begin
        if (!cs_n) begin
            case (fstate)
                FS_CMD: begin
                    next_byte = {sh_in[6:0], io_in[0]};
                    sh_in     <= next_byte;
                    if (cnt == 6'd7) begin
                        opcode <= next_byte;
                        cnt    <= 6'd0;
                        case (next_byte)
                            8'h06: begin
                                pending_wren <= 1'b1;
                                fstate       <= FS_DONE;
                            end
                            8'h05: begin
                                cnt_rdsr <= cnt_rdsr + 1;
                                if (wip)
                                    cnt_wip_busy_polls <= cnt_wip_busy_polls + 1;
                                sh_out   <= {6'd0, wel, wip};
                                fstate   <= FS_TX_1B;
                            end
                            8'h9F: begin
                                cnt_rdid <= cnt_rdid + 1;
                                rdid_idx <= 2'd0;
                                sh_out   <= JEDEC_ID[7:0];
                                fstate   <= FS_TX_1B;
                            end
                            8'h02: begin
                                addr_cur <= 24'd0;
                                fstate   <= FS_ADDR1;
                            end
                            8'h20: begin
                                addr_cur <= 24'd0;
                                fstate   <= FS_ADDR1;
                            end
                            8'h6B: begin
                                addr_cur     <= 24'd0;
                                cnt_6b_reads <= cnt_6b_reads + 1;
                                fstate       <= FS_ADDR1;
                            end
                            8'hEB: begin
                                addr_cur        <= 24'd0;
                                cnt_eb_with_cmd <= cnt_eb_with_cmd + 1;
                                fstate          <= FS_ADDR4;
                            end
                            default: begin
                                fstate <= FS_DONE;
                            end
                        endcase
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                FS_ADDR1: begin
                    next_addr = {addr_cur[22:0], io_in[0]};
                    addr_cur  <= next_addr;
                    if (cnt == 6'd23) begin
                        cnt <= 6'd0;
                        if (opcode == 8'h20) begin
                            erase_addr    <= next_addr;
                            pending_erase <= 1'b1;
                            fstate        <= FS_DONE;
                        end else if (opcode == 8'h02) begin
                            prog_base_addr <= next_addr;
                            pending_prog   <= 1'b1;
                            fstate         <= FS_RX_PROG;
                        end else if (opcode == 8'h6B) begin
                            if (DUMMY_114 == 0) begin
                                sh_out <= mem[next_addr[15:0]];
                                fstate <= FS_TX_4B;
                            end else begin
                                fstate <= FS_DUMMY;
                            end
                        end else begin
                            fstate <= FS_DONE;
                        end
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                FS_ADDR4: begin
                    next_addr = {addr_cur[19:0], io_in[3:0]};
                    addr_cur  <= next_addr;
                    if (cnt == 6'd5) begin
                        cnt    <= 6'd0;
                        sh_in  <= 8'd0;
                        fstate <= FS_MODE4;
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                FS_MODE4: begin
                    next_mode = {sh_in[3:0], io_in[3:0]};
                    sh_in     <= next_mode;
                    if (cnt == 6'd1) begin
                        mode_byte <= next_mode;
                        cnt       <= 6'd0;
                        if (next_mode[5:4] == 2'b10) begin
                            if (crm_mode)
                                cnt_eb_crm_skip <= cnt_eb_crm_skip + 1;
                            crm_mode <= 1'b1;
                        end else begin
                            if (crm_mode)
                                cnt_crm_exit <= cnt_crm_exit + 1;
                            crm_mode <= 1'b0;
                        end
                        if (DUMMY_144 == 0) begin
                            sh_out <= mem[addr_cur[15:0]];
                            fstate <= FS_TX_4B;
                        end else begin
                            fstate <= FS_DUMMY;
                        end
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                FS_DUMMY: begin
                    if ((opcode == 8'h6B && cnt == (DUMMY_114 - 1)) ||
                        (opcode == 8'hEB && cnt == (DUMMY_144 - 1))) begin
                        cnt    <= 6'd0;
                        sh_out <= mem[addr_cur[15:0]];
                        fstate <= FS_TX_4B;
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                FS_RX_PROG: begin
                    next_byte = {sh_in[6:0], io_in[0]};
                    sh_in     <= next_byte;
                    if (cnt == 6'd7) begin
                        prog_page_buf[addr_cur[7:0]]   <= next_byte;
                        prog_page_dirty[addr_cur[7:0]] <= 1'b1;
                        prog_had_data                  <= 1'b1;
                        addr_cur[7:0]                  <= addr_cur[7:0] + 8'd1; // 256B page wrap
                        cnt                            <= 6'd0;
                    end else begin
                        cnt <= cnt + 6'd1;
                    end
                end

                default: begin
                    // FS_TX_1B, FS_TX_4B, FS_DONE handled on negedge sck
                end
            endcase
        end
    end

    // SPI Mode 0: launch output data on falling edge of SCK
    always @(negedge sck) begin
        if (!cs_n) begin
            case (fstate)
                FS_TX_1B: begin
                    io_out <= {2'b11, sh_out[7], 1'b1};
                    if (cnt == 6'd7) begin
                        cnt <= 6'd0;
                        if (opcode == 8'h05) begin
                            sh_out <= {6'd0, wel, wip};
                        end else if (opcode == 8'h9F) begin
                            rdid_idx <= rdid_idx + 2'd1;
                            if (rdid_idx == 2'd0)
                                sh_out <= JEDEC_ID[15:8];
                            else if (rdid_idx == 2'd1)
                                sh_out <= JEDEC_ID[23:16];
                            else
                                sh_out <= 8'h00;
                        end
                    end else begin
                        cnt    <= cnt + 6'd1;
                        sh_out <= {sh_out[6:0], 1'b0};
                    end
                end

                FS_TX_4B: begin
                    io_out <= sh_out[7:4];
                    if (cnt == 6'd1) begin
                        cnt      <= 6'd0;
                        addr_cur <= addr_cur + 24'd1;
                        sh_out   <= mem[(addr_cur + 24'd1) & 24'h00FFFF];
                    end else begin
                        cnt    <= 6'd1;
                        sh_out <= {sh_out[3:0], 4'd0};
                    end
                end

                default: begin
                    io_out <= 4'hF;
                end
            endcase
        end
    end

endmodule


// =============================================================================
// Self-Checking Testbench for qspi_xip_cache
// =============================================================================
module tb_qspi_xip_cache;

    localparam SETS       = 64;
    localparam LINE_WORDS = 4;
    localparam MEM_BYTES  = 65536;

    // Register & command constants
    localparam [7:0] REG_CTRL         = 8'h00;
    localparam [7:0] REG_PROG_ADDR    = 8'h04;
    localparam [7:0] REG_PROG_LEN     = 8'h08;
    localparam [7:0] REG_CMD          = 8'h0C;
    localparam [7:0] REG_PROG_DATA0   = 8'h10;
    localparam [7:0] REG_PROG_DATA1   = 8'h14;
    localparam [7:0] REG_PROG_DATA2   = 8'h18;
    localparam [7:0] REG_PROG_DATA3   = 8'h1C;
    localparam [7:0] REG_POLL_TIMEOUT = 8'h20;

    localparam [3:0] CMD_RDID         = 4'h1;
    localparam [3:0] CMD_RDSR         = 4'h2;
    localparam [3:0] CMD_PAGE_PROG    = 4'h3;
    localparam [3:0] CMD_SECTOR_ERASE = 4'h4;
    localparam [3:0] CMD_INV_ALL      = 4'h5;
    localparam [3:0] CMD_INV_LINE     = 4'h6;
    localparam [3:0] CMD_EXIT_CRM     = 4'h7;

    reg         clk;
    reg         rst_n;
    reg         req_valid;
    wire        req_ready;
    reg         req_we;
    reg  [23:0] addr;
    reg  [31:0] wdata;
    wire [31:0] rdata;
    wire        resp_valid;
    wire        resp_err;
    wire [15:0] hit_count;
    wire [15:0] miss_count;

    wire        sck;
    wire        cs_n;
    wire [3:0]  io_out;
    wire [3:0]  io_oe;
    wire [3:0]  flash_io_out;
    wire [3:0]  io_in;

    // Multiplex IO bus: master sees flash output on undriven pins
    assign io_in[0] = io_oe[0] ? io_out[0] : flash_io_out[0];
    assign io_in[1] = io_oe[1] ? io_out[1] : flash_io_out[1];
    assign io_in[2] = io_oe[2] ? io_out[2] : flash_io_out[2];
    assign io_in[3] = io_oe[3] ? io_out[3] : flash_io_out[3];

    qspi_xip_cache #(
        .SETS       (SETS),
        .LINE_WORDS (LINE_WORDS)
    ) dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .req_valid  (req_valid),
        .req_ready  (req_ready),
        .req_we     (req_we),
        .addr       (addr),
        .wdata      (wdata),
        .rdata      (rdata),
        .resp_valid (resp_valid),
        .resp_err   (resp_err),
        .hit_count  (hit_count),
        .miss_count (miss_count),
        .sck        (sck),
        .cs_n       (cs_n),
        .io_out     (io_out),
        .io_oe      (io_oe),
        .io_in      (io_in)
    );

    qspi_nor_flash_model #(
        .MEM_BYTES       (MEM_BYTES),
        .DUMMY_114       (8),
        .DUMMY_144       (4),
        .PROG_BUSY_CYCS  (60),
        .ERASE_BUSY_CYCS (140)
    ) u_flash (
        .sys_clk (clk),
        .sck     (sck),
        .cs_n    (cs_n),
        .io_in   (io_out),
        .io_oe   (io_oe),
        .io_out  (flash_io_out)
    );

    // Independent golden shadow flash memory
    reg [7:0] golden_mem [0:MEM_BYTES-1];

    integer errors;
    integer exp_hits;
    integer exp_misses;
    reg [31:0] got_data;
    reg        got_err;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Helper tasks
    // -------------------------------------------------------------------------
    task wait_ready;
        integer wd;
        begin
            wd = 0;
            while (!req_ready) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 50000) begin
                    $display("FAIL: timeout waiting for req_ready");
                    $finish;
                end
            end
        end
    endtask

    task bus_txn;
        input        we;
        input [23:0] a;
        input [31:0] wd_in;
        output [31:0] rd_out;
        output        err_out;
        integer wd;
        begin
            wait_ready();
            @(negedge clk);
            req_valid = 1'b1;
            req_we    = we;
            addr      = a;
            wdata     = wd_in;
            @(posedge clk);
            @(negedge clk);
            req_valid = 1'b0;

            wd = 0;
            while (!resp_valid) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 100000) begin
                    $display("FAIL: timeout waiting for resp_valid (we=%0d addr=0x%06x)", we, a);
                    $finish;
                end
            end
            rd_out  = rdata;
            err_out = resp_err;
            @(posedge clk);
        end
    endtask

    function [31:0] golden_word;
        input [23:0] a;
        reg [15:0] base;
        begin
            base = {a[15:2], 2'b00};
            golden_word = {golden_mem[base + 16'd3],
                           golden_mem[base + 16'd2],
                           golden_mem[base + 16'd1],
                           golden_mem[base + 16'd0]};
        end
    endfunction

    task xip_read_check;
        input [23:0] a;
        input        expect_hit;
        input        count_en;
        reg [31:0] rd;
        reg        er;
        reg [31:0] exp;
        integer prev_hits, prev_misses;
        begin
            prev_hits   = hit_count;
            prev_misses = miss_count;
            bus_txn(1'b0, a, 32'd0, rd, er);
            exp = golden_word(a);
            if (er) begin
                $display("FAIL: unexpected resp_err on XIP read addr=0x%06x", a);
                errors = errors + 1;
            end
            if (rd !== exp) begin
                $display("FAIL: XIP read mismatch addr=0x%06x got=0x%08x exp=0x%08x", a, rd, exp);
                errors = errors + 1;
            end
            if (count_en) begin
                if (expect_hit) begin
                    exp_hits = exp_hits + 1;
                    if (hit_count != prev_hits + 1 || miss_count != prev_misses) begin
                        $display("FAIL: expected cache HIT at addr=0x%06x (hits %0d->%0d, misses %0d->%0d)",
                                 a, prev_hits, hit_count, prev_misses, miss_count);
                        errors = errors + 1;
                    end
                end else begin
                    exp_misses = exp_misses + 1;
                    if (miss_count != prev_misses + 1 || hit_count != prev_hits) begin
                        $display("FAIL: expected cache MISS at addr=0x%06x (hits %0d->%0d, misses %0d->%0d)",
                                 a, prev_hits, hit_count, prev_misses, miss_count);
                        errors = errors + 1;
                    end
                end
            end else begin
                if (hit_count != prev_hits || miss_count != prev_misses) begin
                    $display("FAIL: bypass read modified hit/miss counters at addr=0x%06x", a);
                    errors = errors + 1;
                end
            end
        end
    endtask

    task reg_write;
        input [7:0]  reg_off;
        input [31:0] val;
        begin
            bus_txn(1'b1, {16'd0, reg_off}, val, got_data, got_err);
            if (got_err) begin
                $display("FAIL: unexpected resp_err on reg_write 0x%02x val=0x%08x", reg_off, val);
                errors = errors + 1;
            end
        end
    endtask

    task golden_erase_sector;
        input [23:0] a;
        integer k;
        begin
            for (k = 0; k < 4096; k = k + 1)
                golden_mem[{a[15:12], k[11:0]}] = 8'hFF;
        end
    endtask

    task golden_prog_bytes;
        input [23:0] a;
        input [4:0]  len;
        input [127:0] data_flat;
        integer k;
        reg [15:0] pa;
        begin
            pa = a[15:0];
            for (k = 0; k < len; k = k + 1) begin
                golden_mem[{pa[15:8], pa[7:0]}] =
                    golden_mem[{pa[15:8], pa[7:0]}] & data_flat[k*8 +: 8];
                pa[7:0] = pa[7:0] + 8'd1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer idx;
    reg [31:0] cfg_val;
    integer prev_eb_cmd, prev_eb_crm, prev_6b, prev_crm_exit, prev_wip_polls;

    initial begin
        errors     = 0;
        exp_hits   = 0;
        exp_misses = 0;
        rst_n      = 1'b0;
        req_valid  = 1'b0;
        req_we     = 1'b0;
        addr       = 24'd0;
        wdata      = 32'd0;

        // Initialize flash model & independent golden array identically
        for (idx = 0; idx < MEM_BYTES; idx = idx + 1) begin
            golden_mem[idx]  = ((idx * 37) ^ (idx >> 5) ^ 8'h5A) & 8'hFF;
            u_flash.mem[idx] = golden_mem[idx];
        end

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        wait_ready(); // waits for hardware reset cache-tag clear sweep (64 cycles)

        // =====================================================================
        // Test 1: Standard 1-1-1 RDID (0x9F) and RDSR (0x05)
        // =====================================================================
        reg_write(REG_CMD, {28'd0, CMD_RDID});
        if (got_data !== 32'h001840EF) begin
            $display("FAIL: RDID mismatch got=0x%08x exp=0x001840EF", got_data);
            errors = errors + 1;
        end

        reg_write(REG_CMD, {28'd0, CMD_RDSR});
        if (got_data !== 32'h00000000) begin
            $display("FAIL: initial RDSR mismatch got=0x%08x exp=0x00000000", got_data);
            errors = errors + 1;
        end

        // =====================================================================
        // Test 2: Cold XIP reads in 1-4-4 mode (0xEB) + CRM opcode skipping
        // =====================================================================
        // Default config: read_mode=0 (1-4-4), crm_en=1, cache_en=1, dummy=4, clk_div=0
        xip_read_check(24'h000000, 1'b0, 1'b1); // Cold miss -> fills 0x00..0x0F, enters CRM
        if (u_flash.cnt_eb_with_cmd != 1 || u_flash.cnt_eb_crm_skip != 0) begin
            $display("FAIL: expected 1st 0xEB with opcode (with_cmd=%0d, crm_skip=%0d)",
                     u_flash.cnt_eb_with_cmd, u_flash.cnt_eb_crm_skip);
            errors = errors + 1;
        end

        // Hits on all 4 words of line 0
        xip_read_check(24'h000004, 1'b1, 1'b1);
        xip_read_check(24'h000008, 1'b1, 1'b1);
        xip_read_check(24'h00000C, 1'b1, 1'b1);
        xip_read_check(24'h000000, 1'b1, 1'b1);

        // Next cold miss must skip opcode via CRM (0xA5 mode byte)
        xip_read_check(24'h000018, 1'b0, 1'b1); // word 2 of line 1
        if (u_flash.cnt_eb_with_cmd != 1 || u_flash.cnt_eb_crm_skip != 1) begin
            $display("FAIL: expected CRM opcode skip on 2nd miss (with_cmd=%0d, crm_skip=%0d)",
                     u_flash.cnt_eb_with_cmd, u_flash.cnt_eb_crm_skip);
            errors = errors + 1;
        end
        // Verify remaining words of line 1 hit in cache
        xip_read_check(24'h000010, 1'b1, 1'b1);
        xip_read_check(24'h000014, 1'b1, 1'b1);
        xip_read_check(24'h00001C, 1'b1, 1'b1);

        // =====================================================================
        // Test 3: 2-Way Set-Associative LRU Eviction (3 conflicting addresses)
        // Set stride = SETS * LINE_WORDS * 4 = 64 * 16 = 0x400 bytes
        // A = 0x000100, B = 0x000500, C = 0x000900 all map to set 16!
        // =====================================================================
        xip_read_check(24'h000100, 1'b0, 1'b1); // Miss A -> way 0
        xip_read_check(24'h000500, 1'b0, 1'b1); // Miss B -> way 1
        xip_read_check(24'h000108, 1'b1, 1'b1); // Hit A  -> B is now LRU!
        xip_read_check(24'h000904, 1'b0, 1'b1); // Miss C -> must evict B (way 1), keep A!
        xip_read_check(24'h00010C, 1'b1, 1'b1); // Hit A  (proves A was retained)
        xip_read_check(24'h000900, 1'b1, 1'b1); // Hit C  (proves C is resident)
        xip_read_check(24'h000504, 1'b0, 1'b1); // Miss B (proves B was evicted -> evicts A)
        xip_read_check(24'h00090C, 1'b1, 1'b1); // Hit C  (C was MRU before B, so C stayed)

        // =====================================================================
        // Test 4: Mode Switch to 1-1-4 Quad Output Read (0x6B) + Bypass Read
        // =====================================================================
        prev_crm_exit = u_flash.cnt_crm_exit;
        prev_6b       = u_flash.cnt_6b_reads;
        // read_mode=1 (1-1-4), crm_en=0, cache_en=1, dummy=8, clk_div=1, cs_setup=2, cs_hold=2, cs_desel=4
        cfg_val = {4'd0, 4'd4, 4'd2, 4'd2, 8'd1, 4'd8, 1'b0, 1'b1, 1'b0, 1'b1};
        reg_write(REG_CTRL, cfg_val);

        xip_read_check(24'h002000, 1'b0, 1'b1); // Cold miss -> auto CRM exit + 0x6B read
        if (u_flash.cnt_crm_exit != prev_crm_exit + 1) begin
            $display("FAIL: expected automatic CRM exit on switch to 1-1-4");
            errors = errors + 1;
        end
        if (u_flash.cnt_6b_reads != prev_6b + 1) begin
            $display("FAIL: expected 0x6B 1-1-4 read");
            errors = errors + 1;
        end
        xip_read_check(24'h002004, 1'b1, 1'b1);
        xip_read_check(24'h002008, 1'b1, 1'b1);
        xip_read_check(24'h00200C, 1'b1, 1'b1);

        // Cache bypass test (cache_en = 0) in 1-1-4 mode
        cfg_val = {4'd0, 4'd4, 4'd2, 4'd2, 8'd0, 4'd8, 1'b0, 1'b0, 1'b0, 1'b1};
        reg_write(REG_CTRL, cfg_val);
        xip_read_check(24'h002000, 1'b0, 1'b0); // Bypass: hits flash directly, counters unchanged
        if (u_flash.cnt_6b_reads != prev_6b + 2) begin
            $display("FAIL: expected bypass read to issue 0x6B directly");
            errors = errors + 1;
        end

        // Switch back to 1-4-4 CRM mode with cache enabled
        cfg_val = {4'd0, 4'd4, 4'd2, 4'd2, 8'd0, 4'd4, 1'b0, 1'b1, 1'b1, 1'b0};
        reg_write(REG_CTRL, cfg_val);

        // =====================================================================
        // Test 5: Sector Erase (0x20) + Page Program (0x02) + WIP Polling +
        //         Selective Cache Invalidation (sector & unaligned cross-line)
        // =====================================================================
        // Pre-warm cache with Sector 1 (0x001000, 0x001010, 0x001020) and Sector 3 (0x003000)
        xip_read_check(24'h001000, 1'b0, 1'b1); // Miss (re-enters 1-4-4 CRM)
        xip_read_check(24'h001010, 1'b0, 1'b1); // Miss (CRM skip)
        xip_read_check(24'h001020, 1'b0, 1'b1); // Miss (CRM skip)
        xip_read_check(24'h003000, 1'b0, 1'b1); // Miss (Sector 3)

        // Erase 4 KB Sector 1 (0x001000..0x001FFF)
        prev_wip_polls = u_flash.cnt_wip_busy_polls;
        reg_write(REG_PROG_ADDR, 32'h00001000);
        reg_write(REG_CMD, {28'd0, CMD_SECTOR_ERASE});
        golden_erase_sector(24'h001000);

        if (u_flash.cnt_erase != 1 || u_flash.cnt_wren != 1) begin
            $display("FAIL: sector erase did not execute WREN+ERASE (wren=%0d erase=%0d)",
                     u_flash.cnt_wren, u_flash.cnt_erase);
            errors = errors + 1;
        end
        if (u_flash.cnt_wip_busy_polls <= prev_wip_polls) begin
            $display("FAIL: sector erase did not observe WIP busy polling");
            errors = errors + 1;
        end

        // Sector 3 must STILL be a cache HIT (selective invalidation!)
        xip_read_check(24'h003004, 1'b1, 1'b1);

        // Sector 1 must have been invalidated -> MISS and read all 0xFFFFFFFF!
        xip_read_check(24'h001000, 1'b0, 1'b1);
        xip_read_check(24'h001004, 1'b1, 1'b1);
        xip_read_check(24'h00101C, 1'b0, 1'b1); // pre-cache line 0x001010 (all FF)
        xip_read_check(24'h001020, 1'b0, 1'b1); // pre-cache line 0x001020 (all FF)

        // Page Program 16 bytes (full line) at 0x001000
        prev_wip_polls = u_flash.cnt_wip_busy_polls;
        reg_write(REG_PROG_ADDR,  32'h00001000);
        reg_write(REG_PROG_LEN,   32'd16);
        reg_write(REG_PROG_DATA0, 32'hCAFE_BABE);
        reg_write(REG_PROG_DATA1, 32'hDEAD_BEEF);
        reg_write(REG_PROG_DATA2, 32'h1234_5678);
        reg_write(REG_PROG_DATA3, 32'hA5A5_5A5A);
        reg_write(REG_CMD,        {28'd0, CMD_PAGE_PROG});
        golden_prog_bytes(24'h001000, 5'd16, {32'hA5A5_5A5A, 32'h1234_5678, 32'hDEAD_BEEF, 32'hCAFE_BABE});

        if (u_flash.cnt_prog != 1 || u_flash.cnt_wren != 2) begin
            $display("FAIL: page program did not execute WREN+PROG (wren=%0d prog=%0d)",
                     u_flash.cnt_wren, u_flash.cnt_prog);
            errors = errors + 1;
        end
        if (u_flash.cnt_wip_busy_polls <= prev_wip_polls) begin
            $display("FAIL: page program did not observe WIP busy polling");
            errors = errors + 1;
        end

        // Line 0x001000 was selectively invalidated -> MISS, returns new data, then 3 HITS
        xip_read_check(24'h001000, 1'b0, 1'b1);
        xip_read_check(24'h001004, 1'b1, 1'b1);
        xip_read_check(24'h001008, 1'b1, 1'b1);
        xip_read_check(24'h00100C, 1'b1, 1'b1);

        // Unaligned 8-byte Page Program spanning two cached lines (0x00101C..0x001023)
        reg_write(REG_PROG_ADDR,  32'h0000101C);
        reg_write(REG_PROG_LEN,   32'd8);
        reg_write(REG_PROG_DATA0, 32'h1122_3344);
        reg_write(REG_PROG_DATA1, 32'h5566_7788);
        reg_write(REG_CMD,        {28'd0, CMD_PAGE_PROG});
        golden_prog_bytes(24'h00101C, 5'd8, {64'd0, 32'h5566_7788, 32'h1122_3344});

        // Both lines (0x001010 and 0x001020) must have been invalidated -> MISS & match!
        xip_read_check(24'h00101C, 1'b0, 1'b1);
        xip_read_check(24'h001020, 1'b0, 1'b1);
        // Line 0x001000 must still HIT!
        xip_read_check(24'h001008, 1'b1, 1'b1);

        // =====================================================================
        // Test 6: Single-Line Invalidate, Full Invalidate, Error & Counters
        // =====================================================================
        reg_write(REG_PROG_ADDR, 32'h00001000);
        reg_write(REG_CMD,       {28'd0, CMD_INV_LINE});
        xip_read_check(24'h001000, 1'b0, 1'b1); // Invalidated -> MISS
        xip_read_check(24'h001020, 1'b1, 1'b1); // Untouched -> HIT

        reg_write(REG_CMD, {28'd0, CMD_INV_ALL});
        xip_read_check(24'h001000, 1'b0, 1'b1); // All invalidated -> MISS
        xip_read_check(24'h001020, 1'b0, 1'b1); // All invalidated -> MISS

        // Invalid command code must set resp_err = 1
        bus_txn(1'b1, {16'd0, REG_CMD}, 32'h0000_000F, got_data, got_err);
        if (!got_err) begin
            $display("FAIL: invalid command did not assert resp_err");
            errors = errors + 1;
        end

        // Invalid prog_len=0 on Page Program must set resp_err = 1
        reg_write(REG_PROG_LEN, 32'd0);
        bus_txn(1'b1, {16'd0, REG_CMD}, {28'd0, CMD_PAGE_PROG}, got_data, got_err);
        if (!got_err) begin
            $display("FAIL: prog_len=0 did not assert resp_err");
            errors = errors + 1;
        end

        // Dynamic CRM disable mid-CRM: next 0xEB skips opcode & sends mode=0x00,
        // and the following 0xEB must send opcode 0xEB again.
        prev_eb_cmd   = u_flash.cnt_eb_with_cmd;
        prev_crm_exit = u_flash.cnt_crm_exit;
        cfg_val = {4'd0, 4'd4, 4'd2, 4'd2, 8'd0, 4'd4, 1'b0, 1'b1, 1'b0, 1'b0}; // 1-4-4, crm_en=0
        reg_write(REG_CTRL, cfg_val);
        xip_read_check(24'h004000, 1'b0, 1'b1); // skips opcode, exits CRM with mode 0x00
        if (u_flash.cnt_eb_with_cmd != prev_eb_cmd || u_flash.cnt_crm_exit != prev_crm_exit + 1) begin
            $display("FAIL: dynamic CRM disable failed (eb_cmd %0d->%0d, crm_exit %0d->%0d)",
                     prev_eb_cmd, u_flash.cnt_eb_with_cmd, prev_crm_exit, u_flash.cnt_crm_exit);
            errors = errors + 1;
        end
        xip_read_check(24'h004010, 1'b0, 1'b1); // must send 0xEB opcode again
        if (u_flash.cnt_eb_with_cmd != prev_eb_cmd + 1) begin
            $display("FAIL: post-CRM-disable 0xEB did not re-send opcode");
            errors = errors + 1;
        end

        // =====================================================================
        // Test 7: 256-Byte Page Wrap Program Invalidation (0x55FC -> 0x5500)
        // =====================================================================
        // Erase Sector 5 (0x005000..0x005FFF) so all bytes in page 0x55xx start at 0xFF
        reg_write(REG_PROG_ADDR, 32'h00005000);
        reg_write(REG_CMD,       {28'd0, CMD_SECTOR_ERASE});
        golden_erase_sector(24'h005000);

        // Cache start-of-page line (0x5500), end-of-page line (0x55F0), and next-page line (0x5600)
        xip_read_check(24'h005500, 1'b0, 1'b1); // Miss -> caches 0x5500..0x550F
        xip_read_check(24'h005504, 1'b1, 1'b1); // Hit
        xip_read_check(24'h0055FC, 1'b0, 1'b1); // Miss -> caches 0x55F0..0x55FF
        xip_read_check(24'h0055F0, 1'b1, 1'b1); // Hit
        xip_read_check(24'h005600, 1'b0, 1'b1); // Miss -> caches 0x5600..0x560F (untouched page)

        // Issue 8-byte Page Program at 0x0055FC: writes 0x55FC..0x55FF and wraps to 0x5500..0x5503
        reg_write(REG_PROG_ADDR,  32'h000055FC);
        reg_write(REG_PROG_LEN,   32'd8);
        reg_write(REG_PROG_DATA0, 32'h1357_2468);
        reg_write(REG_PROG_DATA1, 32'h9BDF_ACE0);
        reg_write(REG_CMD,        {28'd0, CMD_PAGE_PROG});
        golden_prog_bytes(24'h0055FC, 5'd8, {64'd0, 32'h9BDF_ACE0, 32'h1357_2468});

        // Both 0x5500 (wrapped start of page) and 0x55FC (end of page) MUST miss and return new data!
        xip_read_check(24'h005500, 1'b0, 1'b1);
        xip_read_check(24'h0055FC, 1'b0, 1'b1);
        // Line 0x5600 in the adjacent page MUST remain cached (HIT)!
        xip_read_check(24'h005600, 1'b1, 1'b1);

        // =====================================================================
        // Test 8: Busy-Poll Timeout Must Still Invalidate Cache Lines / Sectors
        // =====================================================================
        // Pre-cache line 0x005510 (currently 0xFFFFFFFF)
        xip_read_check(24'h005510, 1'b0, 1'b1);
        xip_read_check(24'h005514, 1'b1, 1'b1);

        // Force immediate WIP poll timeout (timeout = 0, flash PROG_BUSY_CYCS = 60)
        reg_write(REG_POLL_TIMEOUT, 32'd0);
        reg_write(REG_PROG_ADDR,    32'h00005510);
        reg_write(REG_PROG_LEN,     32'd4);
        reg_write(REG_PROG_DATA0,   32'hBEEF_4321);
        bus_txn(1'b1, {16'd0, REG_CMD}, {28'd0, CMD_PAGE_PROG}, got_data, got_err);
        if (!got_err || !got_data[0]) begin
            $display("FAIL: Page Program timeout did not report resp_err=1 & WIP=1 (err=%0d data=0x%08x)",
                     got_err, got_data);
            errors = errors + 1;
        end
        golden_prog_bytes(24'h005510, 5'd4, {96'd0, 32'hBEEF_4321});

        // Wait for flash internal program busy timer to finish, then read 0x005510:
        // line MUST have been invalidated despite timeout -> MISS and return NEW data!
        repeat (100) @(posedge clk);
        xip_read_check(24'h005510, 1'b0, 1'b1);
        xip_read_check(24'h005510, 1'b1, 1'b1); // now cached with 0xBEEF_4321

        // Also verify Sector Erase busy-poll timeout invalidates the entire sector!
        reg_write(REG_PROG_ADDR, 32'h00005000);
        bus_txn(1'b1, {16'd0, REG_CMD}, {28'd0, CMD_SECTOR_ERASE}, got_data, got_err);
        if (!got_err || !got_data[0]) begin
            $display("FAIL: Sector Erase timeout did not report resp_err=1 & WIP=1 (err=%0d data=0x%08x)",
                     got_err, got_data);
            errors = errors + 1;
        end
        golden_erase_sector(24'h005000);

        // Wait for flash internal erase timer to finish, then read 0x005510:
        // sector MUST have been invalidated despite timeout -> MISS and return 0xFFFFFFFF!
        repeat (200) @(posedge clk);
        xip_read_check(24'h005510, 1'b0, 1'b1);

        // Restore normal poll timeout
        reg_write(REG_POLL_TIMEOUT, 32'd1024);

        // Final hit/miss counter check
        if (hit_count != exp_hits || miss_count != exp_misses) begin
            $display("FAIL: counter mismatch hits=%0d (exp %0d), misses=%0d (exp %0d)",
                     hit_count, exp_hits, miss_count, exp_misses);
            errors = errors + 1;
        end

        // Test clr_counters bit in REG_CTRL
        cfg_val = {3'd0, 1'b1, 4'd4, 4'd2, 4'd2, 8'd0, 4'd4, 1'b0, 1'b1, 1'b1, 1'b0};
        reg_write(REG_CTRL, cfg_val);
        if (hit_count != 16'd0 || miss_count != 16'd0) begin
            $display("FAIL: clr_counters did not zero hit/miss counters");
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS (hits=%0d misses=%0d eb_cmd=%0d eb_crm_skip=%0d r6b=%0d prog=%0d erase=%0d wip_polls=%0d)",
                     exp_hits, exp_misses, u_flash.cnt_eb_with_cmd, u_flash.cnt_eb_crm_skip,
                     u_flash.cnt_6b_reads, u_flash.cnt_prog, u_flash.cnt_erase, u_flash.cnt_wip_busy_polls);
        end else begin
            $display("FAIL: %0d errors", errors);
        end
        $finish;
    end

endmodule
