`timescale 1ns/1ps

// Quad-SPI NOR Flash Execute-in-Place (XIP) Controller with 2-Way Set-Associative Cache
// Pure Verilog-2005, portable BRAM inference, JEDEC SPI/QSPI protocol engine.

module qspi_xip_cache #(
    parameter SETS       = 64,
    parameter LINE_WORDS = 4
) (
    input  wire        clk,
    input  wire        rst_n,

    // Host bus interface
    input  wire        req_valid,
    output wire        req_ready,
    input  wire        req_we,      // 0 = XIP cached read, 1 = reg/cmd write
    input  wire [23:0] addr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,
    output reg         resp_valid,
    output reg         resp_err,

    // Performance counters
    output reg  [15:0] hit_count,
    output reg  [15:0] miss_count,

    // QSPI flash interface
    output wire        sck,
    output wire        cs_n,
    output wire [3:0]  io_out,
    output wire [3:0]  io_oe,
    input  wire [3:0]  io_in
);

    // -------------------------------------------------------------------------
    // Cache geometry localparams
    // -------------------------------------------------------------------------
    localparam SET_BITS   = (SETS <= 2)       ? 1 : $clog2(SETS);
    localparam WORD_BITS  = (LINE_WORDS <= 2) ? 1 : $clog2(LINE_WORDS);
    localparam BYTE_OFF_W = WORD_BITS + 2;
    localparam TAG_BITS   = 24 - SET_BITS - BYTE_OFF_W;
    localparam DATA_DEPTH = SETS * LINE_WORDS;
    localparam DATA_AW    = SET_BITS + WORD_BITS;
    localparam LINE_BYTES = LINE_WORDS * 4;

    // -------------------------------------------------------------------------
    // Register & command definitions (req_we == 1)
    // -------------------------------------------------------------------------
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

    // QSPI engine transaction types
    localparam [2:0] TX_CMD_ONLY  = 3'd0;
    localparam [2:0] TX_READ_111  = 3'd1;
    localparam [2:0] TX_ERASE_111 = 3'd2;
    localparam [2:0] TX_PROG_111  = 3'd3;
    localparam [2:0] TX_READ_114  = 3'd4;
    localparam [2:0] TX_READ_144  = 3'd5;
    localparam [2:0] TX_EXIT_CRM  = 3'd6;

    // JEDEC NOR flash opcodes
    localparam [7:0] OPC_WREN         = 8'h06;
    localparam [7:0] OPC_RDSR         = 8'h05;
    localparam [7:0] OPC_RDID         = 8'h9F;
    localparam [7:0] OPC_PAGE_PROG    = 8'h02;
    localparam [7:0] OPC_SECTOR_ERASE = 8'h20;
    localparam [7:0] OPC_READ_114     = 8'h6B;
    localparam [7:0] OPC_READ_144     = 8'hEB;
    localparam [7:0] CRM_MODE_ON      = 8'hA5;
    localparam [7:0] CRM_MODE_OFF     = 8'h00;

    // -------------------------------------------------------------------------
    // Controller FSM states
    // -------------------------------------------------------------------------
    localparam [4:0] ST_INV_ALL          = 5'd0;
    localparam [4:0] ST_IDLE             = 5'd1;
    localparam [4:0] ST_LOOKUP_RD        = 5'd2;
    localparam [4:0] ST_LOOKUP_CMP       = 5'd3;
    localparam [4:0] ST_MISS_START       = 5'd4;
    localparam [4:0] ST_MISS_WAIT        = 5'd5;
    localparam [4:0] ST_MISS_TAG_WR      = 5'd6;
    localparam [4:0] ST_BYPASS_START     = 5'd7;
    localparam [4:0] ST_BYPASS_WAIT      = 5'd8;
    localparam [4:0] ST_CRM_EXIT_WAIT    = 5'd9;
    localparam [4:0] ST_CRM_EXIT_DONE    = 5'd10;
    localparam [4:0] ST_CMD_RDID_START   = 5'd11;
    localparam [4:0] ST_CMD_RDSR_START   = 5'd12;
    localparam [4:0] ST_CMD_SINGLE_WAIT  = 5'd13;
    localparam [4:0] ST_WREN_START       = 5'd14;
    localparam [4:0] ST_WREN_WAIT        = 5'd15;
    localparam [4:0] ST_PROG_ERASE_START = 5'd16;
    localparam [4:0] ST_PROG_ERASE_WAIT  = 5'd17;
    localparam [4:0] ST_WIP_POLL_START   = 5'd18;
    localparam [4:0] ST_WIP_POLL_WAIT    = 5'd19;
    localparam [4:0] ST_INV_LINE_RD      = 5'd20;
    localparam [4:0] ST_INV_LINE_WR      = 5'd21;
    localparam [4:0] ST_INV_SECTOR_RD    = 5'd22;
    localparam [4:0] ST_INV_SECTOR_WR    = 5'd23;

    reg [4:0] state;
    reg [4:0] post_exit_state;

    // -------------------------------------------------------------------------
    // Configuration & command registers
    // -------------------------------------------------------------------------
    reg        cfg_read_mode;   // 0 = 1-4-4 (0xEB), 1 = 1-1-4 (0x6B)
    reg        cfg_crm_en;      // 1 = Continuous Read Mode (0xA5) in 1-4-4
    reg        cfg_cache_en;    // 1 = Cache enabled
    reg [3:0]  cfg_dummy;       // Dummy SCK cycles
    reg [7:0]  cfg_clk_div;     // SCK half-period divider (0 => clk/2)
    reg [3:0]  cfg_cs_setup;    // CS_N setup cycles
    reg [3:0]  cfg_cs_hold;     // CS_N hold cycles
    reg [3:0]  cfg_cs_desel;    // CS_N deselect turnaround cycles
    reg [15:0] cfg_poll_timeout;

    reg [23:0] prog_addr;
    reg [4:0]  prog_len;        // 1..16 bytes
    reg [31:0] prog_buf0;
    reg [31:0] prog_buf1;
    reg [31:0] prog_buf2;
    reg [31:0] prog_buf3;

    reg        crm_active;
    reg        is_erase;
    reg        is_cmd_inv_line;
    reg        cmd_resp_pending;
    reg        poll_timed_out;
    reg [7:0]  last_status;
    reg [15:0] poll_cnt;

    // Request / fill / invalidation bookkeeping
    reg [23:0]            req_addr_r;
    reg                   fill_way;
    reg [WORD_BITS-1:0]   fill_word_idx;
    reg [31:0]            miss_rdata;
    reg [SET_BITS-1:0]    scan_idx;
    reg [23:0]            inv_addr_r;
    reg [23:0]            inv_addr_end;

    // LRU register vector (1 bit per set: 0 => way 0 is LRU victim, 1 => way 1 is LRU)
    reg [SETS-1:0] lru_vec;

    // Address field slices
    wire [TAG_BITS-1:0]  req_tag  = req_addr_r[23 : SET_BITS + BYTE_OFF_W];
    wire [SET_BITS-1:0]  req_set  = req_addr_r[SET_BITS + BYTE_OFF_W - 1 : BYTE_OFF_W];
    wire [WORD_BITS-1:0] req_word = req_addr_r[BYTE_OFF_W - 1 : 2];

    wire [TAG_BITS-1:0]  inv_tag  = inv_addr_r[23 : SET_BITS + BYTE_OFF_W];
    wire [SET_BITS-1:0]  inv_set  = inv_addr_r[SET_BITS + BYTE_OFF_W - 1 : BYTE_OFF_W];

    // -------------------------------------------------------------------------
    // Synchronous BRAMs: 2-way Data RAMs and 2-way Tag+Valid RAMs
    // -------------------------------------------------------------------------
    reg [31:0]       data_ram_w0 [0:DATA_DEPTH-1];
    reg [31:0]       data_ram_w1 [0:DATA_DEPTH-1];
    reg [TAG_BITS:0] tag_ram_w0  [0:SETS-1];
    reg [TAG_BITS:0] tag_ram_w1  [0:SETS-1];

    reg [31:0]       data_rd_w0;
    reg [31:0]       data_rd_w1;
    reg [TAG_BITS:0] tag_rd_w0;
    reg [TAG_BITS:0] tag_rd_w1;

    reg [DATA_AW-1:0]  data_addr;
    reg [31:0]         data_wdata;
    reg                data_we_w0;
    reg                data_we_w1;

    reg [SET_BITS-1:0] tag_addr;
    reg [TAG_BITS:0]   tag_wdata;
    reg                tag_we_w0;
    reg                tag_we_w1;

    always @(posedge clk) begin
        if (data_we_w0)
            data_ram_w0[data_addr] <= data_wdata;
        data_rd_w0 <= data_ram_w0[data_addr];
    end

    always @(posedge clk) begin
        if (data_we_w1)
            data_ram_w1[data_addr] <= data_wdata;
        data_rd_w1 <= data_ram_w1[data_addr];
    end

    always @(posedge clk) begin
        if (tag_we_w0)
            tag_ram_w0[tag_addr] <= tag_wdata;
        tag_rd_w0 <= tag_ram_w0[tag_addr];
    end

    always @(posedge clk) begin
        if (tag_we_w1)
            tag_ram_w1[tag_addr] <= tag_wdata;
        tag_rd_w1 <= tag_ram_w1[tag_addr];
    end

    // -------------------------------------------------------------------------
    // QSPI Engine signals
    // -------------------------------------------------------------------------
    reg         qspi_start;
    reg  [2:0]  qspi_tx_type;
    reg  [7:0]  qspi_cmd;
    reg  [23:0] qspi_addr;
    reg  [7:0]  qspi_mode_byte;
    reg         qspi_skip_cmd;
    reg  [7:0]  qspi_len;

    wire        qspi_done;
    wire        qspi_rx_word_valid;
    wire [31:0] qspi_rx_word;
    wire [31:0] qspi_rx_last_word;

    wire [127:0] prog_buf_flat = {prog_buf3, prog_buf2, prog_buf1, prog_buf0};

    qspi_proto_engine u_qspi (
        .clk           (clk),
        .rst_n         (rst_n),
        .start         (qspi_start),
        .tx_type       (qspi_tx_type),
        .cmd           (qspi_cmd),
        .addr          (qspi_addr),
        .mode_byte     (qspi_mode_byte),
        .skip_cmd      (qspi_skip_cmd),
        .data_len      (qspi_len),
        .tx_buf        (prog_buf_flat),
        .dummy_cycles  (cfg_dummy),
        .clk_div       (cfg_clk_div),
        .cs_setup      (cfg_cs_setup),
        .cs_hold       (cfg_cs_hold),
        .cs_desel      (cfg_cs_desel),
        .done          (qspi_done),
        .rx_word_valid (qspi_rx_word_valid),
        .rx_word       (qspi_rx_word),
        .rx_last_word  (qspi_rx_last_word),
        .sck           (sck),
        .cs_n          (cs_n),
        .io_out        (io_out),
        .io_oe         (io_oe),
        .io_in         (io_in)
    );

    // -------------------------------------------------------------------------
    // Combinational BRAM control & hit/sector match logic
    // -------------------------------------------------------------------------
    wire hit_w0 = tag_rd_w0[TAG_BITS] && (tag_rd_w0[TAG_BITS-1:0] == req_tag);
    wire hit_w1 = tag_rd_w1[TAG_BITS] && (tag_rd_w1[TAG_BITS-1:0] == req_tag);

    wire inv_hit_w0 = tag_rd_w0[TAG_BITS] && (tag_rd_w0[TAG_BITS-1:0] == inv_tag);
    wire inv_hit_w1 = tag_rd_w1[TAG_BITS] && (tag_rd_w1[TAG_BITS-1:0] == inv_tag);

    wire [23:0] scan_addr_w0 = {tag_rd_w0[TAG_BITS-1:0], scan_idx, {BYTE_OFF_W{1'b0}}};
    wire [23:0] scan_addr_w1 = {tag_rd_w1[TAG_BITS-1:0], scan_idx, {BYTE_OFF_W{1'b0}}};
    wire        sec_hit_w0   = tag_rd_w0[TAG_BITS] && (scan_addr_w0[23:12] == prog_addr[23:12]);
    wire        sec_hit_w1   = tag_rd_w1[TAG_BITS] && (scan_addr_w1[23:12] == prog_addr[23:12]);

    // JEDEC Page Program wraps within the 256-byte page boundary
    wire [7:0]  prog_end_off  = prog_addr[7:0] + {3'd0, prog_len} - 8'd1;
    wire [23:0] prog_end_addr = {prog_addr[23:8], prog_end_off};

    assign req_ready = (state == ST_IDLE);

    always @(*) begin
        data_addr  = {req_set, req_word};
        data_wdata = qspi_rx_word;
        data_we_w0 = 1'b0;
        data_we_w1 = 1'b0;

        tag_addr   = req_set;
        tag_wdata  = {(TAG_BITS + 1){1'b0}};
        tag_we_w0  = 1'b0;
        tag_we_w1  = 1'b0;

        case (state)
            ST_INV_ALL: begin
                tag_addr  = scan_idx;
                tag_wdata = {(TAG_BITS + 1){1'b0}};
                tag_we_w0 = 1'b1;
                tag_we_w1 = 1'b1;
            end

            ST_LOOKUP_RD: begin
                tag_addr  = req_set;
                data_addr = {req_set, req_word};
            end

            ST_MISS_WAIT: begin
                data_addr  = {req_set, fill_word_idx};
                data_wdata = qspi_rx_word;
                if (qspi_rx_word_valid) begin
                    data_we_w0 = ~fill_way;
                    data_we_w1 = fill_way;
                end
            end

            ST_MISS_TAG_WR: begin
                tag_addr  = req_set;
                tag_wdata = {1'b1, req_tag};
                tag_we_w0 = ~fill_way;
                tag_we_w1 = fill_way;
            end

            ST_INV_LINE_RD: begin
                tag_addr = inv_set;
            end

            ST_INV_LINE_WR: begin
                tag_addr  = inv_set;
                tag_wdata = {(TAG_BITS + 1){1'b0}};
                tag_we_w0 = inv_hit_w0;
                tag_we_w1 = inv_hit_w1;
            end

            ST_INV_SECTOR_RD: begin
                tag_addr = scan_idx;
            end

            ST_INV_SECTOR_WR: begin
                tag_addr  = scan_idx;
                tag_wdata = {(TAG_BITS + 1){1'b0}};
                tag_we_w0 = sec_hit_w0;
                tag_we_w1 = sec_hit_w1;
            end

            default: begin
                tag_addr  = req_set;
                data_addr = {req_set, req_word};
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Main Controller Sequential Logic
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= ST_INV_ALL;
            post_exit_state  <= ST_IDLE;
            rdata            <= 32'd0;
            resp_valid       <= 1'b0;
            resp_err         <= 1'b0;
            hit_count        <= 16'd0;
            miss_count       <= 16'd0;

            cfg_read_mode    <= 1'b0;      // 1-4-4 Quad I/O Fast Read (0xEB)
            cfg_crm_en       <= 1'b1;      // Continuous Read Mode enabled
            cfg_cache_en     <= 1'b1;      // Cache enabled
            cfg_dummy        <= 4'd4;      // 4 dummy cycles (after 2 mode clocks)
            cfg_clk_div      <= 8'd0;      // SCK = clk / 2
            cfg_cs_setup     <= 4'd2;
            cfg_cs_hold      <= 4'd2;
            cfg_cs_desel     <= 4'd4;
            cfg_poll_timeout <= 16'd1024;

            prog_addr        <= 24'd0;
            prog_len         <= 5'd4;
            prog_buf0        <= 32'd0;
            prog_buf1        <= 32'd0;
            prog_buf2        <= 32'd0;
            prog_buf3        <= 32'd0;

            crm_active       <= 1'b0;
            is_erase         <= 1'b0;
            is_cmd_inv_line  <= 1'b0;
            cmd_resp_pending <= 1'b0;
            poll_timed_out   <= 1'b0;
            last_status      <= 8'd0;
            poll_cnt         <= 16'd0;

            req_addr_r       <= 24'd0;
            fill_way         <= 1'b0;
            fill_word_idx    <= {WORD_BITS{1'b0}};
            miss_rdata       <= 32'd0;
            scan_idx         <= {SET_BITS{1'b0}};
            inv_addr_r       <= 24'd0;
            inv_addr_end     <= 24'd0;
            lru_vec          <= {SETS{1'b0}};

            qspi_start       <= 1'b0;
            qspi_tx_type     <= TX_CMD_ONLY;
            qspi_cmd         <= 8'd0;
            qspi_addr        <= 24'd0;
            qspi_mode_byte   <= 8'd0;
            qspi_skip_cmd    <= 1'b0;
            qspi_len         <= 8'd0;
        end else begin
            // Default pulse clears
            resp_valid <= 1'b0;
            resp_err   <= 1'b0;
            qspi_start <= 1'b0;

            case (state)
                // -------------------------------------------------------------
                // Full tag BRAM clear (runs on reset and CMD_INV_ALL)
                // -------------------------------------------------------------
                ST_INV_ALL: begin
                    lru_vec <= {SETS{1'b0}};
                    if (scan_idx == (SETS - 1)) begin
                        scan_idx <= {SET_BITS{1'b0}};
                        if (cmd_resp_pending) begin
                            cmd_resp_pending <= 1'b0;
                            rdata            <= 32'd0;
                            resp_valid       <= 1'b1;
                            resp_err         <= 1'b0;
                        end
                        state <= ST_IDLE;
                    end else begin
                        scan_idx <= scan_idx + {{(SET_BITS-1){1'b0}}, 1'b1};
                    end
                end

                // -------------------------------------------------------------
                // Idle: accept XIP read or register/command write
                // -------------------------------------------------------------
                ST_IDLE: begin
                    if (req_valid) begin
                        if (!req_we) begin
                            // XIP Flash Read
                            req_addr_r <= addr;
                            if (cfg_cache_en) begin
                                state <= ST_LOOKUP_RD;
                            end else begin
                                // Uncached single-word read
                                if (crm_active && cfg_read_mode) begin
                                    qspi_start      <= 1'b1;
                                    qspi_tx_type    <= TX_EXIT_CRM;
                                    qspi_cmd        <= 8'h00;
                                    qspi_addr       <= 24'd0;
                                    qspi_mode_byte  <= CRM_MODE_OFF;
                                    qspi_skip_cmd   <= 1'b1;
                                    qspi_len        <= 8'd0;
                                    post_exit_state <= ST_BYPASS_START;
                                    state           <= ST_CRM_EXIT_WAIT;
                                end else begin
                                    state <= ST_BYPASS_START;
                                end
                            end
                        end else begin
                            // Register / Command Write
                            case (addr[7:0])
                                REG_CTRL: begin
                                    cfg_read_mode <= wdata[0];
                                    cfg_crm_en    <= wdata[1];
                                    cfg_cache_en  <= wdata[2];
                                    cfg_dummy     <= wdata[7:4];
                                    cfg_clk_div   <= wdata[15:8];
                                    cfg_cs_setup  <= wdata[19:16];
                                    cfg_cs_hold   <= wdata[23:20];
                                    cfg_cs_desel  <= wdata[27:24];
                                    if (wdata[28]) begin
                                        hit_count  <= 16'd0;
                                        miss_count <= 16'd0;
                                    end
                                    rdata      <= wdata;
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_ADDR: begin
                                    prog_addr  <= wdata[23:0];
                                    rdata      <= {8'd0, wdata[23:0]};
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_LEN: begin
                                    prog_len   <= wdata[4:0];
                                    rdata      <= {27'd0, wdata[4:0]};
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_DATA0: begin
                                    prog_buf0  <= wdata;
                                    rdata      <= wdata;
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_DATA1: begin
                                    prog_buf1  <= wdata;
                                    rdata      <= wdata;
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_DATA2: begin
                                    prog_buf2  <= wdata;
                                    rdata      <= wdata;
                                    resp_valid <= 1'b1;
                                end

                                REG_PROG_DATA3: begin
                                    prog_buf3  <= wdata;
                                    rdata      <= wdata;
                                    resp_valid <= 1'b1;
                                end

                                REG_POLL_TIMEOUT: begin
                                    cfg_poll_timeout <= wdata[15:0];
                                    rdata            <= {16'd0, wdata[15:0]};
                                    resp_valid       <= 1'b1;
                                end

                                REG_CMD: begin
                                    case (wdata[3:0])
                                        CMD_RDID: begin
                                            if (crm_active) begin
                                                qspi_start      <= 1'b1;
                                                qspi_tx_type    <= TX_EXIT_CRM;
                                                qspi_addr       <= 24'd0;
                                                qspi_mode_byte  <= CRM_MODE_OFF;
                                                qspi_skip_cmd   <= 1'b1;
                                                qspi_len        <= 8'd0;
                                                post_exit_state <= ST_CMD_RDID_START;
                                                state           <= ST_CRM_EXIT_WAIT;
                                            end else begin
                                                state <= ST_CMD_RDID_START;
                                            end
                                        end

                                        CMD_RDSR: begin
                                            if (crm_active) begin
                                                qspi_start      <= 1'b1;
                                                qspi_tx_type    <= TX_EXIT_CRM;
                                                qspi_addr       <= 24'd0;
                                                qspi_mode_byte  <= CRM_MODE_OFF;
                                                qspi_skip_cmd   <= 1'b1;
                                                qspi_len        <= 8'd0;
                                                post_exit_state <= ST_CMD_RDSR_START;
                                                state           <= ST_CRM_EXIT_WAIT;
                                            end else begin
                                                state <= ST_CMD_RDSR_START;
                                            end
                                        end

                                        CMD_PAGE_PROG: begin
                                            if ((prog_len == 5'd0) || (prog_len > 5'd16)) begin
                                                rdata      <= 32'd0;
                                                resp_valid <= 1'b1;
                                                resp_err   <= 1'b1;
                                            end else begin
                                                is_erase        <= 1'b0;
                                                is_cmd_inv_line <= 1'b0;
                                                if (crm_active) begin
                                                    qspi_start      <= 1'b1;
                                                    qspi_tx_type    <= TX_EXIT_CRM;
                                                    qspi_addr       <= 24'd0;
                                                    qspi_mode_byte  <= CRM_MODE_OFF;
                                                    qspi_skip_cmd   <= 1'b1;
                                                    qspi_len        <= 8'd0;
                                                    post_exit_state <= ST_WREN_START;
                                                    state           <= ST_CRM_EXIT_WAIT;
                                                end else begin
                                                    state <= ST_WREN_START;
                                                end
                                            end
                                        end

                                        CMD_SECTOR_ERASE: begin
                                            is_erase        <= 1'b1;
                                            is_cmd_inv_line <= 1'b0;
                                            if (crm_active) begin
                                                qspi_start      <= 1'b1;
                                                qspi_tx_type    <= TX_EXIT_CRM;
                                                qspi_addr       <= 24'd0;
                                                qspi_mode_byte  <= CRM_MODE_OFF;
                                                qspi_skip_cmd   <= 1'b1;
                                                qspi_len        <= 8'd0;
                                                post_exit_state <= ST_WREN_START;
                                                state           <= ST_CRM_EXIT_WAIT;
                                            end else begin
                                                state <= ST_WREN_START;
                                            end
                                        end

                                        CMD_INV_ALL: begin
                                            scan_idx         <= {SET_BITS{1'b0}};
                                            cmd_resp_pending <= 1'b1;
                                            state            <= ST_INV_ALL;
                                        end

                                        CMD_INV_LINE: begin
                                            inv_addr_r      <= prog_addr;
                                            inv_addr_end    <= prog_addr;
                                            poll_timed_out  <= 1'b0;
                                            is_cmd_inv_line <= 1'b1;
                                            state           <= ST_INV_LINE_RD;
                                        end

                                        CMD_EXIT_CRM: begin
                                            if (crm_active) begin
                                                qspi_start      <= 1'b1;
                                                qspi_tx_type    <= TX_EXIT_CRM;
                                                qspi_addr       <= 24'd0;
                                                qspi_mode_byte  <= CRM_MODE_OFF;
                                                qspi_skip_cmd   <= 1'b1;
                                                qspi_len        <= 8'd0;
                                                post_exit_state <= ST_CRM_EXIT_DONE;
                                                state           <= ST_CRM_EXIT_WAIT;
                                            end else begin
                                                rdata      <= 32'd0;
                                                resp_valid <= 1'b1;
                                            end
                                        end

                                        default: begin
                                            rdata      <= 32'd0;
                                            resp_valid <= 1'b1;
                                            resp_err   <= 1'b1;
                                        end
                                    endcase
                                end

                                default: begin
                                    rdata      <= 32'd0;
                                    resp_valid <= 1'b1;
                                    resp_err   <= 1'b1;
                                end
                            endcase
                        end
                    end
                end

                // -------------------------------------------------------------
                // Cache 1-cycle synchronous BRAM read & tag compare
                // -------------------------------------------------------------
                ST_LOOKUP_RD: begin
                    state <= ST_LOOKUP_CMP;
                end

                ST_LOOKUP_CMP: begin
                    if (hit_w0 || hit_w1) begin
                        rdata            <= hit_w0 ? data_rd_w0 : data_rd_w1;
                        resp_valid       <= 1'b1;
                        resp_err         <= 1'b0;
                        hit_count        <= hit_count + 16'd1;
                        lru_vec[req_set] <= hit_w0 ? 1'b1 : 1'b0;
                        state            <= ST_IDLE;
                    end else begin
                        miss_count    <= miss_count + 16'd1;
                        fill_word_idx <= {WORD_BITS{1'b0}};
                        if (!tag_rd_w0[TAG_BITS])
                            fill_way <= 1'b0;
                        else if (!tag_rd_w1[TAG_BITS])
                            fill_way <= 1'b1;
                        else
                            fill_way <= lru_vec[req_set];

                        if (crm_active && cfg_read_mode) begin
                            qspi_start      <= 1'b1;
                            qspi_tx_type    <= TX_EXIT_CRM;
                            qspi_addr       <= 24'd0;
                            qspi_mode_byte  <= CRM_MODE_OFF;
                            qspi_skip_cmd   <= 1'b1;
                            qspi_len        <= 8'd0;
                            post_exit_state <= ST_MISS_START;
                            state           <= ST_CRM_EXIT_WAIT;
                        end else begin
                            state <= ST_MISS_START;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Cache Line Fill over QSPI
                // -------------------------------------------------------------
                ST_MISS_START: begin
                    qspi_start <= 1'b1;
                    qspi_addr  <= {req_tag, req_set, {BYTE_OFF_W{1'b0}}};
                    qspi_len   <= LINE_BYTES[7:0];
                    if (!cfg_read_mode) begin
                        qspi_tx_type   <= TX_READ_144;
                        qspi_cmd       <= OPC_READ_144;
                        qspi_skip_cmd  <= crm_active;
                        qspi_mode_byte <= cfg_crm_en ? CRM_MODE_ON : CRM_MODE_OFF;
                        crm_active     <= cfg_crm_en;
                    end else begin
                        qspi_tx_type   <= TX_READ_114;
                        qspi_cmd       <= OPC_READ_114;
                        qspi_skip_cmd  <= 1'b0;
                        qspi_mode_byte <= CRM_MODE_OFF;
                    end
                    state <= ST_MISS_WAIT;
                end

                ST_MISS_WAIT: begin
                    if (qspi_rx_word_valid) begin
                        if (fill_word_idx == req_word)
                            miss_rdata <= qspi_rx_word;
                        fill_word_idx <= fill_word_idx + {{(WORD_BITS-1){1'b0}}, 1'b1};
                    end
                    if (qspi_done) begin
                        state <= ST_MISS_TAG_WR;
                    end
                end

                ST_MISS_TAG_WR: begin
                    lru_vec[req_set] <= ~fill_way;
                    rdata            <= miss_rdata;
                    resp_valid       <= 1'b1;
                    resp_err         <= 1'b0;
                    state            <= ST_IDLE;
                end

                // -------------------------------------------------------------
                // Uncached Single-Word Read Bypass
                // -------------------------------------------------------------
                ST_BYPASS_START: begin
                    qspi_start <= 1'b1;
                    qspi_addr  <= {req_addr_r[23:2], 2'b00};
                    qspi_len   <= 8'd4;
                    if (!cfg_read_mode) begin
                        qspi_tx_type   <= TX_READ_144;
                        qspi_cmd       <= OPC_READ_144;
                        qspi_skip_cmd  <= crm_active;
                        qspi_mode_byte <= cfg_crm_en ? CRM_MODE_ON : CRM_MODE_OFF;
                        crm_active     <= cfg_crm_en;
                    end else begin
                        qspi_tx_type   <= TX_READ_114;
                        qspi_cmd       <= OPC_READ_114;
                        qspi_skip_cmd  <= 1'b0;
                        qspi_mode_byte <= CRM_MODE_OFF;
                    end
                    state <= ST_BYPASS_WAIT;
                end

                ST_BYPASS_WAIT: begin
                    if (qspi_done) begin
                        rdata      <= qspi_rx_last_word;
                        resp_valid <= 1'b1;
                        resp_err   <= 1'b0;
                        state      <= ST_IDLE;
                    end
                end

                // -------------------------------------------------------------
                // Continuous Read Mode Exit Wait
                // -------------------------------------------------------------
                ST_CRM_EXIT_WAIT: begin
                    if (qspi_done) begin
                        crm_active <= 1'b0;
                        state      <= post_exit_state;
                    end
                end

                ST_CRM_EXIT_DONE: begin
                    rdata      <= 32'd0;
                    resp_valid <= 1'b1;
                    resp_err   <= 1'b0;
                    state      <= ST_IDLE;
                end

                // -------------------------------------------------------------
                // Standard 1-1-1 Read Commands (RDID / RDSR)
                // -------------------------------------------------------------
                ST_CMD_RDID_START: begin
                    qspi_start     <= 1'b1;
                    qspi_tx_type   <= TX_READ_111;
                    qspi_cmd       <= OPC_RDID;
                    qspi_addr      <= 24'd0;
                    qspi_mode_byte <= 8'd0;
                    qspi_skip_cmd  <= 1'b0;
                    qspi_len       <= 8'd3;
                    state          <= ST_CMD_SINGLE_WAIT;
                end

                ST_CMD_RDSR_START: begin
                    qspi_start     <= 1'b1;
                    qspi_tx_type   <= TX_READ_111;
                    qspi_cmd       <= OPC_RDSR;
                    qspi_addr      <= 24'd0;
                    qspi_mode_byte <= 8'd0;
                    qspi_skip_cmd  <= 1'b0;
                    qspi_len       <= 8'd1;
                    state          <= ST_CMD_SINGLE_WAIT;
                end

                ST_CMD_SINGLE_WAIT: begin
                    if (qspi_done) begin
                        rdata      <= qspi_rx_last_word;
                        resp_valid <= 1'b1;
                        resp_err   <= 1'b0;
                        state      <= ST_IDLE;
                    end
                end

                // -------------------------------------------------------------
                // Automatic WREN -> Program / Erase -> WIP Polling Sequencer
                // -------------------------------------------------------------
                ST_WREN_START: begin
                    qspi_start     <= 1'b1;
                    qspi_tx_type   <= TX_CMD_ONLY;
                    qspi_cmd       <= OPC_WREN;
                    qspi_addr      <= 24'd0;
                    qspi_mode_byte <= 8'd0;
                    qspi_skip_cmd  <= 1'b0;
                    qspi_len       <= 8'd0;
                    poll_cnt       <= 16'd0;
                    poll_timed_out <= 1'b0;
                    state          <= ST_WREN_WAIT;
                end

                ST_WREN_WAIT: begin
                    if (qspi_done) begin
                        state <= ST_PROG_ERASE_START;
                    end
                end

                ST_PROG_ERASE_START: begin
                    qspi_start     <= 1'b1;
                    qspi_mode_byte <= 8'd0;
                    qspi_skip_cmd  <= 1'b0;
                    if (is_erase) begin
                        qspi_tx_type <= TX_ERASE_111;
                        qspi_cmd     <= OPC_SECTOR_ERASE;
                        qspi_addr    <= {prog_addr[23:12], 12'd0};
                        qspi_len     <= 8'd0;
                    end else begin
                        qspi_tx_type <= TX_PROG_111;
                        qspi_cmd     <= OPC_PAGE_PROG;
                        qspi_addr    <= prog_addr;
                        qspi_len     <= {3'd0, prog_len};
                    end
                    state <= ST_PROG_ERASE_WAIT;
                end

                ST_PROG_ERASE_WAIT: begin
                    if (qspi_done) begin
                        state <= ST_WIP_POLL_START;
                    end
                end

                ST_WIP_POLL_START: begin
                    qspi_start     <= 1'b1;
                    qspi_tx_type   <= TX_READ_111;
                    qspi_cmd       <= OPC_RDSR;
                    qspi_addr      <= 24'd0;
                    qspi_mode_byte <= 8'd0;
                    qspi_skip_cmd  <= 1'b0;
                    qspi_len       <= 8'd1;
                    state          <= ST_WIP_POLL_WAIT;
                end

                ST_WIP_POLL_WAIT: begin
                    if (qspi_done) begin
                        last_status <= qspi_rx_last_word[7:0];
                        if (!qspi_rx_last_word[0] || (poll_cnt >= cfg_poll_timeout)) begin
                            // WIP cleared or poll timeout: always invalidate affected cache entries
                            // since flash contents may already have been modified.
                            poll_timed_out <= qspi_rx_last_word[0];
                            if (is_erase) begin
                                scan_idx <= {SET_BITS{1'b0}};
                                state    <= ST_INV_SECTOR_RD;
                            end else begin
                                inv_addr_r   <= {prog_addr[23:BYTE_OFF_W], {BYTE_OFF_W{1'b0}}};
                                inv_addr_end <= prog_end_addr;
                                state        <= ST_INV_LINE_RD;
                            end
                        end else begin
                            poll_cnt <= poll_cnt + 16'd1;
                            state    <= ST_WIP_POLL_START;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Selective Cache Line Invalidation (handles 256B page wrap)
                // -------------------------------------------------------------
                ST_INV_LINE_RD: begin
                    state <= ST_INV_LINE_WR;
                end

                ST_INV_LINE_WR: begin
                    if (!is_cmd_inv_line && (inv_addr_r[23:BYTE_OFF_W] != inv_addr_end[23:BYTE_OFF_W])) begin
                        inv_addr_r <= {inv_addr_r[23:8], inv_addr_r[7:0] + LINE_BYTES[7:0]};
                        state      <= ST_INV_LINE_RD;
                    end else begin
                        rdata          <= is_cmd_inv_line ? 32'd0 : {24'd0, last_status};
                        resp_valid     <= 1'b1;
                        resp_err       <= is_cmd_inv_line ? 1'b0 : poll_timed_out;
                        poll_timed_out <= 1'b0;
                        state          <= ST_IDLE;
                    end
                end

                // -------------------------------------------------------------
                // Selective 4 KB Sector Invalidation (sweeps all sets)
                // -------------------------------------------------------------
                ST_INV_SECTOR_RD: begin
                    state <= ST_INV_SECTOR_WR;
                end

                ST_INV_SECTOR_WR: begin
                    if (scan_idx == (SETS - 1)) begin
                        scan_idx       <= {SET_BITS{1'b0}};
                        rdata          <= {24'd0, last_status};
                        resp_valid     <= 1'b1;
                        resp_err       <= poll_timed_out;
                        poll_timed_out <= 1'b0;
                        state          <= ST_IDLE;
                    end else begin
                        scan_idx <= scan_idx + {{(SET_BITS-1){1'b0}}, 1'b1};
                        state    <= ST_INV_SECTOR_RD;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule


// =============================================================================
// QSPI Low-Level Protocol Engine (SPI Mode 0: CPOL=0, CPHA=0)
// Supports 1-1-1, 1-1-4 (0x6B), 1-4-4 (0xEB + CRM mode byte), and CRM exit.
// =============================================================================
module qspi_proto_engine (
    input  wire         clk,
    input  wire         rst_n,

    input  wire         start,
    input  wire [2:0]   tx_type,
    input  wire [7:0]   cmd,
    input  wire [23:0]  addr,
    input  wire [7:0]   mode_byte,
    input  wire         skip_cmd,
    input  wire [7:0]   data_len,
    input  wire [127:0] tx_buf,

    input  wire [3:0]   dummy_cycles,
    input  wire [7:0]   clk_div,
    input  wire [3:0]   cs_setup,
    input  wire [3:0]   cs_hold,
    input  wire [3:0]   cs_desel,

    output reg          done,
    output reg          rx_word_valid,
    output reg  [31:0]  rx_word,
    output reg  [31:0]  rx_last_word,

    output reg          sck,
    output reg          cs_n,
    output reg  [3:0]   io_out,
    output reg  [3:0]   io_oe,
    input  wire [3:0]   io_in
);

    localparam [2:0] TX_CMD_ONLY  = 3'd0;
    localparam [2:0] TX_READ_111  = 3'd1;
    localparam [2:0] TX_ERASE_111 = 3'd2;
    localparam [2:0] TX_PROG_111  = 3'd3;
    localparam [2:0] TX_READ_114  = 3'd4;
    localparam [2:0] TX_READ_144  = 3'd5;
    localparam [2:0] TX_EXIT_CRM  = 3'd6;

    localparam [3:0] PH_IDLE    = 4'd0;
    localparam [3:0] PH_SETUP   = 4'd1;
    localparam [3:0] PH_CMD     = 4'd2;
    localparam [3:0] PH_ADDR    = 4'd3;
    localparam [3:0] PH_MODE    = 4'd4;
    localparam [3:0] PH_DUMMY   = 4'd5;
    localparam [3:0] PH_TX_DATA = 4'd6;
    localparam [3:0] PH_RX_DATA = 4'd7;
    localparam [3:0] PH_HOLD    = 4'd8;
    localparam [3:0] PH_DESEL   = 4'd9;

    reg [3:0]  phase;
    reg [2:0]  type_r;
    reg [7:0]  cmd_r;
    reg [23:0] addr_r;
    reg [7:0]  mode_r;
    reg        skip_cmd_r;
    reg [7:0]  len_r;
    reg [3:0]  dummy_r;
    reg [7:0]  div_r;
    reg [3:0]  hold_r;
    reg [3:0]  desel_r;

    reg [7:0]  div_cnt;
    reg [4:0]  step_cnt;
    reg [7:0]  byte_cnt;
    reg [23:0] shift_out;
    reg [7:0]  rx_shift;

    // Clamped minimum CS timing (at least 1 cycle each)
    wire [3:0] eff_setup = (cs_setup == 4'd0) ? 4'd1 : cs_setup;
    wire [3:0] eff_hold  = (cs_hold  == 4'd0) ? 4'd1 : cs_hold;
    wire [3:0] eff_desel = (cs_desel == 4'd0) ? 4'd1 : cs_desel;

    // Next TX byte selector (for seamless transition to next byte in 1-1-1 Page Program)
    wire [3:0] next_byte_idx = byte_cnt[3:0] + 4'd1;
    reg  [7:0] next_tx_byte;
    always @(*) begin
        case (next_byte_idx)
            4'd0:  next_tx_byte = tx_buf[7:0];
            4'd1:  next_tx_byte = tx_buf[15:8];
            4'd2:  next_tx_byte = tx_buf[23:16];
            4'd3:  next_tx_byte = tx_buf[31:24];
            4'd4:  next_tx_byte = tx_buf[39:32];
            4'd5:  next_tx_byte = tx_buf[47:40];
            4'd6:  next_tx_byte = tx_buf[55:48];
            4'd7:  next_tx_byte = tx_buf[63:56];
            4'd8:  next_tx_byte = tx_buf[71:64];
            4'd9:  next_tx_byte = tx_buf[79:72];
            4'd10: next_tx_byte = tx_buf[87:80];
            4'd11: next_tx_byte = tx_buf[95:88];
            4'd12: next_tx_byte = tx_buf[103:96];
            4'd13: next_tx_byte = tx_buf[111:104];
            4'd14: next_tx_byte = tx_buf[119:112];
            4'd15: next_tx_byte = tx_buf[127:120];
        endcase
    end

    wire is_quad_addr = (type_r == TX_READ_144) || (type_r == TX_EXIT_CRM);
    wire is_quad_rx   = (type_r == TX_READ_114) || (type_r == TX_READ_144);

    // Combinational next RX byte when finishing a byte
    wire [7:0] rx_byte_1b = {rx_shift[6:0], io_in[1]};
    wire [7:0] rx_byte_4b = {rx_shift[3:0], io_in[3:0]};
    wire [7:0] rx_byte_done = is_quad_rx ? rx_byte_4b : rx_byte_1b;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase         <= PH_IDLE;
            type_r        <= TX_CMD_ONLY;
            cmd_r         <= 8'd0;
            addr_r        <= 24'd0;
            mode_r        <= 8'd0;
            skip_cmd_r    <= 1'b0;
            len_r         <= 8'd0;
            dummy_r       <= 4'd4;
            div_r         <= 8'd0;
            hold_r        <= 4'd2;
            desel_r       <= 4'd4;
            div_cnt       <= 8'd0;
            step_cnt      <= 5'd0;
            byte_cnt      <= 8'd0;
            shift_out     <= 24'd0;
            rx_shift      <= 8'd0;
            done          <= 1'b0;
            rx_word_valid <= 1'b0;
            rx_word       <= 32'd0;
            rx_last_word  <= 32'd0;
            sck           <= 1'b0;
            cs_n          <= 1'b1;
            io_out        <= 4'b1100;
            io_oe         <= 4'b0000;
        end else begin
            done          <= 1'b0;
            rx_word_valid <= 1'b0;

            case (phase)
                // -------------------------------------------------------------
                // Idle
                // -------------------------------------------------------------
                PH_IDLE: begin
                    sck   <= 1'b0;
                    cs_n  <= 1'b1;
                    io_oe <= 4'b0000;
                    if (start) begin
                        type_r       <= tx_type;
                        cmd_r        <= cmd;
                        addr_r       <= addr;
                        mode_r       <= mode_byte;
                        skip_cmd_r   <= skip_cmd;
                        len_r        <= data_len;
                        dummy_r      <= dummy_cycles;
                        div_r        <= clk_div;
                        hold_r       <= eff_hold;
                        desel_r      <= eff_desel;
                        rx_last_word <= 32'd0;
                        byte_cnt     <= 8'd0;
                        cs_n         <= 1'b0;
                        sck          <= 1'b0;
                        step_cnt     <= {1'b0, eff_setup} - 5'd1;

                        // Pre-drive first bit/nibble during CS setup
                        if ((tx_type == TX_EXIT_CRM) || ((tx_type == TX_READ_144) && skip_cmd)) begin
                            shift_out <= (tx_type == TX_EXIT_CRM) ? 24'd0 : addr;
                            io_oe     <= 4'b1111;
                            io_out    <= (tx_type == TX_EXIT_CRM) ? 4'b0000 : addr[23:20];
                        end else begin
                            shift_out <= {cmd, 16'd0};
                            io_oe     <= 4'b1101; // WP#=1, HOLD#=1, IO0=MOSI
                            io_out    <= {2'b11, 1'b0, cmd[7]};
                        end
                        phase <= PH_SETUP;
                    end
                end

                // -------------------------------------------------------------
                // CS_N Setup Timer
                // -------------------------------------------------------------
                PH_SETUP: begin
                    if (step_cnt == 5'd0) begin
                        div_cnt <= div_r;
                        if ((type_r == TX_EXIT_CRM) || ((type_r == TX_READ_144) && skip_cmd_r)) begin
                            step_cnt <= 5'd5; // 6 quad address nibbles (0..5)
                            phase    <= PH_ADDR;
                        end else begin
                            step_cnt <= 5'd7; // 8 command bits (0..7)
                            phase    <= PH_CMD;
                        end
                    end else begin
                        step_cnt <= step_cnt - 5'd1;
                    end
                end

                // -------------------------------------------------------------
                // 1-bit Opcode Phase (8 SCK cycles)
                // -------------------------------------------------------------
                PH_CMD: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt  <= step_cnt - 5'd1;
                                shift_out <= {shift_out[22:0], 1'b0};
                                io_out    <= {2'b11, 1'b0, shift_out[22]};
                            end else begin
                                // Finished 8-bit opcode; transition to next phase
                                case (type_r)
                                    TX_CMD_ONLY: begin
                                        io_oe    <= 4'b0000;
                                        step_cnt <= {1'b0, hold_r} - 5'd1;
                                        phase    <= PH_HOLD;
                                    end

                                    TX_READ_111: begin
                                        io_oe    <= 4'b1101;
                                        io_out   <= 4'b1100;
                                        step_cnt <= 5'd7;
                                        byte_cnt <= 8'd0;
                                        rx_shift <= 8'd0;
                                        phase    <= PH_RX_DATA;
                                    end

                                    TX_READ_144: begin
                                        shift_out <= addr_r;
                                        io_oe     <= 4'b1111;
                                        io_out    <= addr_r[23:20];
                                        step_cnt  <= 5'd5; // 6 quad nibbles
                                        phase     <= PH_ADDR;
                                    end

                                    default: begin
                                        // TX_ERASE_111, TX_PROG_111, TX_READ_114 (24-bit 1-bit addr)
                                        shift_out <= addr_r;
                                        io_oe     <= 4'b1101;
                                        io_out    <= {2'b11, 1'b0, addr_r[23]};
                                        step_cnt  <= 5'd23;
                                        phase     <= PH_ADDR;
                                    end
                                endcase
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // 24-bit Address Phase (24 cycles in 1-bit or 6 cycles in 4-bit)
                // -------------------------------------------------------------
                PH_ADDR: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt <= step_cnt - 5'd1;
                                if (is_quad_addr) begin
                                    shift_out <= {shift_out[19:0], 4'd0};
                                    io_out    <= shift_out[19:16];
                                end else begin
                                    shift_out <= {shift_out[22:0], 1'b0};
                                    io_out    <= {2'b11, 1'b0, shift_out[22]};
                                end
                            end else begin
                                // Finished 24-bit address
                                case (type_r)
                                    TX_ERASE_111: begin
                                        io_oe    <= 4'b0000;
                                        step_cnt <= {1'b0, hold_r} - 5'd1;
                                        phase    <= PH_HOLD;
                                    end

                                    TX_PROG_111: begin
                                        byte_cnt  <= 8'd0;
                                        shift_out <= {tx_buf[7:0], 16'd0};
                                        io_oe     <= 4'b1101;
                                        io_out    <= {2'b11, 1'b0, tx_buf[7]};
                                        step_cnt  <= 5'd7;
                                        phase     <= PH_TX_DATA;
                                    end

                                    TX_READ_114: begin
                                        io_oe    <= 4'b0000;
                                        byte_cnt <= 8'd0;
                                        rx_shift <= 8'd0;
                                        if (dummy_r != 4'd0) begin
                                            step_cnt <= {1'b0, dummy_r} - 5'd1;
                                            phase    <= PH_DUMMY;
                                        end else begin
                                            step_cnt <= 5'd1;
                                            phase    <= PH_RX_DATA;
                                        end
                                    end

                                    default: begin
                                        // TX_READ_144 or TX_EXIT_CRM: 8-bit mode byte (2 quad clocks)
                                        shift_out <= {mode_r, 16'd0};
                                        io_oe     <= 4'b1111;
                                        io_out    <= mode_r[7:4];
                                        step_cnt  <= 5'd1;
                                        phase     <= PH_MODE;
                                    end
                                endcase
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // 8-bit Mode Byte Phase (2 Quad SCK cycles)
                // -------------------------------------------------------------
                PH_MODE: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt  <= step_cnt - 5'd1;
                                shift_out <= {shift_out[19:0], 4'd0};
                                io_out    <= shift_out[19:16];
                            end else begin
                                io_oe <= 4'b0000;
                                if (type_r == TX_EXIT_CRM) begin
                                    step_cnt <= {1'b0, hold_r} - 5'd1;
                                    phase    <= PH_HOLD;
                                end else if (dummy_r != 4'd0) begin
                                    step_cnt <= {1'b0, dummy_r} - 5'd1;
                                    phase    <= PH_DUMMY;
                                end else begin
                                    byte_cnt <= 8'd0;
                                    rx_shift <= 8'd0;
                                    step_cnt <= 5'd1;
                                    phase    <= PH_RX_DATA;
                                end
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // Programmable Dummy Cycles (Hi-Z)
                // -------------------------------------------------------------
                PH_DUMMY: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt <= step_cnt - 5'd1;
                            end else begin
                                byte_cnt <= 8'd0;
                                rx_shift <= 8'd0;
                                step_cnt <= is_quad_rx ? 5'd1 : 5'd7;
                                phase    <= PH_RX_DATA;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // 1-bit TX Data Phase (Page Program, 1..16 bytes)
                // -------------------------------------------------------------
                PH_TX_DATA: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt  <= step_cnt - 5'd1;
                                shift_out <= {shift_out[22:0], 1'b0};
                                io_out    <= {2'b11, 1'b0, shift_out[22]};
                            end else if ((byte_cnt + 8'd1) < len_r) begin
                                byte_cnt  <= byte_cnt + 8'd1;
                                shift_out <= {next_tx_byte, 16'd0};
                                io_out    <= {2'b11, 1'b0, next_tx_byte[7]};
                                step_cnt  <= 5'd7;
                            end else begin
                                io_oe    <= 4'b0000;
                                step_cnt <= {1'b0, hold_r} - 5'd1;
                                phase    <= PH_HOLD;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // RX Data Phase (1-bit on IO1 or 4-bit on IO[3:0])
                // -------------------------------------------------------------
                PH_RX_DATA: begin
                    if (div_cnt != 8'd0) begin
                        div_cnt <= div_cnt - 8'd1;
                    end else begin
                        div_cnt <= div_r;
                        if (!sck) begin
                            sck <= 1'b1;
                        end else begin
                            sck <= 1'b0;
                            if (step_cnt != 5'd0) begin
                                step_cnt <= step_cnt - 5'd1;
                                if (is_quad_rx)
                                    rx_shift <= {rx_shift[3:0], io_in[3:0]};
                                else
                                    rx_shift <= {rx_shift[6:0], io_in[1]};
                            end else begin
                                // Completed 1 byte (little-endian word packing)
                                case (byte_cnt[1:0])
                                    2'd0: rx_last_word[7:0]   <= rx_byte_done;
                                    2'd1: rx_last_word[15:8]  <= rx_byte_done;
                                    2'd2: rx_last_word[23:16] <= rx_byte_done;
                                    2'd3: begin
                                        rx_last_word[31:24] <= rx_byte_done;
                                        rx_word             <= {rx_byte_done, rx_last_word[23:0]};
                                        rx_word_valid       <= 1'b1;
                                    end
                                endcase

                                if ((byte_cnt + 8'd1) < len_r) begin
                                    byte_cnt <= byte_cnt + 8'd1;
                                    step_cnt <= is_quad_rx ? 5'd1 : 5'd7;
                                end else begin
                                    io_oe    <= 4'b0000;
                                    step_cnt <= {1'b0, hold_r} - 5'd1;
                                    phase    <= PH_HOLD;
                                end
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // CS_N Hold Timer
                // -------------------------------------------------------------
                PH_HOLD: begin
                    sck <= 1'b0;
                    if (step_cnt == 5'd0) begin
                        cs_n     <= 1'b1;
                        step_cnt <= {1'b0, desel_r} - 5'd1;
                        phase    <= PH_DESEL;
                    end else begin
                        step_cnt <= step_cnt - 5'd1;
                    end
                end

                // -------------------------------------------------------------
                // CS_N Deselect Turnaround Timer
                // -------------------------------------------------------------
                PH_DESEL: begin
                    sck  <= 1'b0;
                    cs_n <= 1'b1;
                    if (step_cnt == 5'd0) begin
                        done  <= 1'b1;
                        phase <= PH_IDLE;
                    end else begin
                        step_cnt <= step_cnt - 5'd1;
                    end
                end

                default: begin
                    phase <= PH_IDLE;
                end
            endcase
        end
    end

endmodule
