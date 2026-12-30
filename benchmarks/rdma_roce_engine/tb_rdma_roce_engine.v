// ============================================================================
// tb_rdma_roce_engine.v
// Independent Self-Checking Testbench for rdma_roce_engine (RoCEv2 Offload)
// ============================================================================
`timescale 1ns/1ps

module tb_rdma_roce_engine;

    reg         clk;
    reg         rst_n;
    reg         timer_tick;

    wire [63:0] tx_tdata;
    wire [7:0]  tx_tkeep;
    wire        tx_tvalid;
    reg         tx_tready;
    wire        tx_tlast;

    reg  [63:0] rx_tdata;
    reg  [7:0]  rx_tkeep;
    reg         rx_tvalid;
    wire        rx_tready;
    reg         rx_tlast;

    reg         cfg_wr;
    reg         cfg_rd;
    reg  [5:0]  cfg_addr;
    reg  [15:0] cfg_wdata;
    wire [15:0] cfg_rdata;
    wire        cfg_rvalid;
    wire        cqe_avail;

    // Instantiate DUT with full default parameters (1024 QPs, 1024 MRs, 512KB DMA/RTX)
    rdma_roce_engine dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .timer_tick (timer_tick),
        .tx_tdata   (tx_tdata),
        .tx_tkeep   (tx_tkeep),
        .tx_tvalid  (tx_tvalid),
        .tx_tready  (tx_tready),
        .tx_tlast   (tx_tlast),
        .rx_tdata   (rx_tdata),
        .rx_tkeep   (rx_tkeep),
        .rx_tvalid  (rx_tvalid),
        .rx_tready  (rx_tready),
        .rx_tlast   (rx_tlast),
        .cfg_wr     (cfg_wr),
        .cfg_rd     (cfg_rd),
        .cfg_addr   (cfg_addr),
        .cfg_wdata  (cfg_wdata),
        .cfg_rdata  (cfg_rdata),
        .cfg_rvalid (cfg_rvalid),
        .cqe_avail  (cqe_avail)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    initial begin
        #1200000;
        $display("FAIL: simulation timeout at t=%0t! tx_state=%0d rx_state=%0d tx_tvalid=%b rx_tready=%b",
                 $time, dut.tx_state, dut.rx_state, tx_tvalid, rx_tready);
        $finish;
    end

    // Packet byte buffers (sized for full 4KB MTU + headers + ICRC)
    reg [7:0] tx_pkt   [0:4351];
    reg [7:0] exp_pkt  [0:4351];
    reg [7:0] rx_pkt   [0:4351];
    reg [7:0] save_pkt [0:4351];
    integer   tx_len;
    integer   save_len;
    integer   errors;

    // ------------------------------------------------------------------------
    // Independent Golden Mathematical References (RFC 1071 & RoCEv2 ICRC-32)
    // ------------------------------------------------------------------------
    function [31:0] golden_crc32_byte;
        input [31:0] crc;
        input [7:0]  b;
        reg   [31:0] c;
        integer k;
        begin
            c = crc ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1) begin
                if (c[0]) c = (c >> 1) ^ 32'hEDB88320;
                else      c = (c >> 1);
            end
            golden_crc32_byte = c;
        end
    endfunction

    // Compute exact IBTA Annex A17 RoCEv2 ICRC-32 over pkt[0..pkt_len-5]
    // Literally feeds 8 virtual 0xFF bytes into 0xFFFFFFFF first!
    function [31:0] golden_roce_icrc_tx;
        input integer total_len; // includes 4-byte ICRC at end
        reg [31:0] crc;
        reg [7:0]  b;
        integer idx;
        begin
            crc = 32'hFFFFFFFF;
            for (idx = 0; idx < 8; idx = idx + 1)
                crc = golden_crc32_byte(crc, 8'hFF);
            for (idx = 14; idx < total_len - 4; idx = idx + 1) begin
                b = tx_pkt[idx];
                if (idx == 15 || idx == 22 || idx == 24 || idx == 25 ||
                    idx == 40 || idx == 41 || idx == 46)
                    b = 8'hFF;
                crc = golden_crc32_byte(crc, b);
            end
            golden_roce_icrc_tx = crc ^ 32'hFFFFFFFF;
        end
    endfunction

    function [31:0] golden_roce_icrc_rx;
        input integer total_len; // includes 4-byte ICRC at end
        reg [31:0] crc;
        reg [7:0]  b;
        integer idx;
        begin
            crc = 32'hFFFFFFFF;
            for (idx = 0; idx < 8; idx = idx + 1)
                crc = golden_crc32_byte(crc, 8'hFF);
            for (idx = 14; idx < total_len - 4; idx = idx + 1) begin
                b = rx_pkt[idx];
                if (idx == 15 || idx == 22 || idx == 24 || idx == 25 ||
                    idx == 40 || idx == 41 || idx == 46)
                    b = 8'hFF;
                crc = golden_crc32_byte(crc, b);
            end
            golden_roce_icrc_rx = crc ^ 32'hFFFFFFFF;
        end
    endfunction

    function [15:0] golden_ipv4_csum_rx;
        input integer dummy;
        reg [31:0] s;
        integer idx;
        begin
            s = 32'd0;
            for (idx = 14; idx < 34; idx = idx + 2) begin
                if (idx != 24)
                    s = s + {16'd0, rx_pkt[idx], rx_pkt[idx+1]};
            end
            while (s[31:16] != 16'd0)
                s = {16'd0, s[15:0]} + {16'd0, s[31:16]};
            golden_ipv4_csum_rx = ~s[15:0];
        end
    endfunction

    function [15:0] golden_ipv4_csum_tx;
        input integer dummy;
        reg [31:0] s;
        integer idx;
        begin
            s = 32'd0;
            for (idx = 14; idx < 34; idx = idx + 2) begin
                if (idx != 24)
                    s = s + {16'd0, tx_pkt[idx], tx_pkt[idx+1]};
            end
            while (s[31:16] != 16'd0)
                s = {16'd0, s[15:0]} + {16'd0, s[31:16]};
            golden_ipv4_csum_tx = ~s[15:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // CSR & DMA Helper Tasks
    // ------------------------------------------------------------------------
    task csr_wr;
        input [5:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            cfg_wr    = 1'b1;
            cfg_addr  = addr;
            cfg_wdata = data;
            @(posedge clk);
            @(negedge clk);
            cfg_wr    = 1'b0;
        end
    endtask

    task csr_rd;
        input  [5:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            cfg_rd   = 1'b1;
            cfg_addr = addr;
            @(posedge clk);
            @(negedge clk);
            cfg_rd   = 1'b0;
            data     = cfg_rdata;
        end
    endtask

    task dma_write64;
        input [15:0] waddr;
        input [63:0] wdata;
        begin
            csr_wr(6'h1D, waddr);
            csr_wr(6'h20, wdata[15:0]);
            csr_wr(6'h21, wdata[31:16]);
            csr_wr(6'h22, wdata[47:32]);
            csr_wr(6'h23, wdata[63:48]);
            csr_wr(6'h07, 16'h0005); // DMA_WRITE_WORD
            repeat (2) @(posedge clk);
        end
    endtask

    task dma_read64;
        input  [15:0] raddr;
        output [63:0] rdata;
        reg    [15:0] w0, w1, w2, w3;
        begin
            csr_wr(6'h1D, raddr);
            csr_wr(6'h07, 16'h0006); // DMA_READ_WORD
            repeat (3) @(posedge clk);
            csr_rd(6'h20, w0);
            csr_rd(6'h21, w1);
            csr_rd(6'h22, w2);
            csr_rd(6'h23, w3);
            rdata = {w3, w2, w1, w0};
        end
    endtask

    task config_qp;
        input [9:0]  qpn;
        input [2:0]  qstate;
        input [3:0]  max_retry;
        input [7:0]  cred;
        input [15:0] pd;
        input [23:0] rem_qpn;
        input [31:0] rem_ip;
        input [47:0] rem_mac;
        input [23:0] init_sq_psn;
        input [23:0] init_rq_epsn;
        begin
            csr_wr(6'h08, {6'd0, qpn});
            csr_wr(6'h09, {cred, 1'b1, max_retry, qstate});
            csr_wr(6'h0A, pd);
            csr_wr(6'h0B, rem_qpn[15:0]);
            csr_wr(6'h0C, {8'd0, rem_qpn[23:16]});
            csr_wr(6'h0D, rem_ip[15:0]);
            csr_wr(6'h0E, rem_ip[31:16]);
            csr_wr(6'h0F, rem_mac[15:0]);
            csr_wr(6'h10, rem_mac[31:16]);
            csr_wr(6'h11, rem_mac[47:32]);
            csr_wr(6'h12, init_sq_psn[15:0]);
            csr_wr(6'h13, {init_rq_epsn[23:16], init_sq_psn[23:16]});
            csr_wr(6'h14, init_rq_epsn[15:0]);
            csr_wr(6'h07, 16'h0001); // COMMIT_QP_CFG
            repeat (2) @(posedge clk);
        end
    endtask

    task config_mr;
        input [1:0]  way;
        input        valid;
        input [3:0]  perm;
        input [15:0] pd;
        input [31:0] rkey;
        input [47:0] base_va;
        input [31:0] length;
        input [15:0] dma_base;
        begin
            csr_wr(6'h08, {4'd0, way, 10'd0});
            csr_wr(6'h0A, pd);
            csr_wr(6'h15, base_va[15:0]);
            csr_wr(6'h16, base_va[31:16]);
            csr_wr(6'h17, base_va[47:32]);
            csr_wr(6'h18, 16'd0);
            csr_wr(6'h19, rkey[15:0]);
            csr_wr(6'h1A, rkey[31:16]);
            csr_wr(6'h1B, length[15:0]);
            csr_wr(6'h1C, length[31:16]);
            csr_wr(6'h1D, dma_base);
            csr_wr(6'h1E, {8'd0, 3'd0, perm, valid});
            csr_wr(6'h07, 16'h0003); // COMMIT_MR_ENTRY
            repeat (2) @(posedge clk);
        end
    endtask

    task push_wqe;
        input [9:0]  qpn;
        input [7:0]  opcode;
        input [15:0] local_dma;
        input [47:0] rem_va;
        input [31:0] rkey;
        input [15:0] dmalen;
        input [23:0] wr_id;
        begin
            csr_wr(6'h08, {6'd0, qpn});
            csr_wr(6'h0C, {opcode, 8'd0});
            csr_wr(6'h1D, local_dma);
            csr_wr(6'h15, rem_va[15:0]);
            csr_wr(6'h16, rem_va[31:16]);
            csr_wr(6'h17, rem_va[47:32]);
            csr_wr(6'h18, 16'd0);
            csr_wr(6'h19, rkey[15:0]);
            csr_wr(6'h1A, rkey[31:16]);
            csr_wr(6'h1B, dmalen);
            csr_wr(6'h1C, 16'd0);
            csr_wr(6'h1E, {wr_id[7:0], 8'd0});
            csr_wr(6'h1F, wr_id[23:8]);
            csr_wr(6'h07, 16'h0004); // PUSH_WQE
        end
    endtask

    task read_qp_state;
        input  [9:0]  qpn;
        output [23:0] sq_psn;
        output [23:0] sq_una;
        output [23:0] rq_epsn;
        output [23:0] rq_msn;
        output [2:0]  qstate;
        output [3:0]  rcnt;
        output        tmr_act;
        reg    [15:0] r0, r1, r2, r3, r4, r5, r6;
        begin
            csr_wr(6'h08, {6'd0, qpn});
            csr_wr(6'h07, 16'h0002); // READ_QP_STATE
            repeat (4) @(posedge clk);
            csr_rd(6'h28, r0);
            csr_rd(6'h29, r1);
            csr_rd(6'h2A, r2);
            csr_rd(6'h2B, r3);
            csr_rd(6'h2C, r4);
            csr_rd(6'h2D, r5);
            csr_rd(6'h2E, r6);
            sq_psn  = {r1[7:0],  r0};
            sq_una  = {r1[15:8], r2};
            rq_epsn = {r4[7:0],  r3};
            rq_msn  = {r4[15:8], r5};
            qstate  = r6[2:0];
            rcnt    = r6[6:3];
            tmr_act = r6[7];
        end
    endtask

    task pop_cqe;
        output [9:0]  qpn;
        output [5:0]  status;
        output [7:0]  opcode;
        output [7:0]  syndrome;
        output [23:0] psn;
        output [23:0] wr_id;
        output [15:0] dmalen;
        reg    [15:0] c0, c1, c2, c3, c4, c5;
        begin
            csr_wr(6'h07, 16'h0007); // POP_CQE
            @(posedge clk);
            csr_rd(6'h30, c0);
            csr_rd(6'h31, c1);
            csr_rd(6'h32, c2);
            csr_rd(6'h33, c3);
            csr_rd(6'h34, c4);
            csr_rd(6'h35, c5);
            qpn      = c0[9:0];
            status   = c0[15:10];
            opcode   = c1[7:0];
            syndrome = c1[15:8];
            psn      = {c3[7:0], c2};
            wr_id    = {c4, c3[15:8]};
            dmalen   = c5;
        end
    endtask

    // ------------------------------------------------------------------------
    // TX Capture & RX Inject Helpers (with optional TX backpressure testing!)
    // ------------------------------------------------------------------------
    task capture_tx_packet;
        input        apply_backpressure;
        input integer timeout_cycles;
        output integer got_pkt;
        integer cyc, b, stall_cnt;
        begin
            got_pkt   = 0;
            tx_len    = 0;
            cyc       = 0;
            stall_cnt = 0;

            while (cyc < timeout_cycles) begin
                @(negedge clk);
                if (apply_backpressure && got_pkt) begin
                    tx_tready = ((stall_cnt % 3) != 1);
                    stall_cnt = stall_cnt + 1;
                end else begin
                    tx_tready = 1'b1;
                end

                @(posedge clk);
                if (tx_tvalid && tx_tready) begin
                    got_pkt = 1;
                    for (b = 0; b < 8; b = b + 1) begin
                        if (tx_tkeep[b]) begin
                            tx_pkt[tx_len] = tx_tdata[b*8 +: 8];
                            tx_len = tx_len + 1;
                        end
                    end
                    if (tx_tlast) begin
                        @(negedge clk);
                        tx_tready = 1'b1;
                        disable capture_tx_packet;
                    end
                end
                cyc = cyc + 1;
            end
            @(negedge clk);
            tx_tready = 1'b1;
        end
    endtask

    task inject_rx_packet;
        input integer plen;
        integer pos, b;
        reg [63:0] beat_d;
        reg [7:0]  beat_k;
        begin
            pos = 0;
            while (pos < plen) begin
                beat_d = 64'd0;
                beat_k = 8'd0;
                for (b = 0; b < 8; b = b + 1) begin
                    if (pos + b < plen) begin
                        beat_d[b*8 +: 8] = rx_pkt[pos + b];
                        beat_k[b]        = 1'b1;
                    end
                end
                @(negedge clk);
                rx_tdata  = beat_d;
                rx_tkeep  = beat_k;
                rx_tvalid = 1'b1;
                rx_tlast  = ((pos + 8) >= plen);
                @(posedge clk);
                while (!rx_tready) @(posedge clk);
                pos = pos + 8;
            end
            @(negedge clk);
            rx_tvalid = 1'b0;
            rx_tlast  = 1'b0;
            rx_tkeep  = 8'd0;
            rx_tdata  = 64'd0;
        end
    endtask

    // Verify TX packet's IPv4 checksum & exact RoCEv2 ICRC-32 against golden reference
    task verify_tx_checksums;
        input [255:0] label;
        reg [15:0] exp_ip_csum, got_ip_csum;
        reg [31:0] exp_icrc, got_icrc;
        begin
            exp_ip_csum = golden_ipv4_csum_tx(0);
            got_ip_csum = {tx_pkt[24], tx_pkt[25]};
            if (exp_ip_csum !== got_ip_csum) begin
                $display("FAIL [%0s]: IPv4 csum mismatch exp=%04x got=%04x", label, exp_ip_csum, got_ip_csum);
                errors = errors + 1;
            end
            exp_icrc = golden_roce_icrc_tx(tx_len);
            got_icrc = {tx_pkt[tx_len-1], tx_pkt[tx_len-2], tx_pkt[tx_len-3], tx_pkt[tx_len-4]};
            if (exp_icrc !== got_icrc) begin
                $display("FAIL [%0s]: RoCEv2 ICRC-32 mismatch exp=%08x got=%08x (len=%0d)", label, exp_icrc, got_icrc, tx_len);
                errors = errors + 1;
            end
        end
    endtask

    // Build an independent golden RDMA_WRITE_ONLY packet in rx_pkt[]
    task build_rx_write_pkt;
        input [23:0] dst_qp;
        input [23:0] psn;
        input [47:0] va;
        input [31:0] rkey;
        input [15:0] dmalen;
        input [7:0]  seed;
        output integer out_len;
        integer i, padcnt, padded_len;
        reg [15:0] udp_len, ip_len, ip_cs;
        reg [31:0] icrc;
        begin
            padcnt     = (4 - (dmalen % 4)) % 4;
            padded_len = dmalen + padcnt;
            udp_len    = 8 + 12 + 16 + padded_len + 4;
            ip_len     = 20 + udp_len;
            out_len    = 14 + ip_len;

            // Eth (14B)
            rx_pkt[0]=8'h02; rx_pkt[1]=8'h00; rx_pkt[2]=8'h00; rx_pkt[3]=8'h00; rx_pkt[4]=8'h00; rx_pkt[5]=8'h01;
            rx_pkt[6]=8'hAA; rx_pkt[7]=8'hBB; rx_pkt[8]=8'hCC; rx_pkt[9]=8'hDD; rx_pkt[10]=8'hEE; rx_pkt[11]=8'hFF;
            rx_pkt[12]=8'h08; rx_pkt[13]=8'h00;
            // IPv4 (20B)
            rx_pkt[14]=8'h45; rx_pkt[15]=8'h18; // non-zero ToS to test invariance
            rx_pkt[16]=ip_len[15:8]; rx_pkt[17]=ip_len[7:0];
            rx_pkt[18]=8'h55; rx_pkt[19]=8'hAA;
            rx_pkt[20]=8'h40; rx_pkt[21]=8'h00;
            rx_pkt[22]=8'h33; rx_pkt[23]=8'h11; // TTL=51, Proto=UDP
            rx_pkt[24]=8'h00; rx_pkt[25]=8'h00;
            rx_pkt[26]=8'h0A; rx_pkt[27]=8'h00; rx_pkt[28]=8'h00; rx_pkt[29]=8'h02;
            rx_pkt[30]=8'h0A; rx_pkt[31]=8'h00; rx_pkt[32]=8'h00; rx_pkt[33]=8'h01;
            ip_cs = golden_ipv4_csum_rx(0);
            rx_pkt[24]=ip_cs[15:8]; rx_pkt[25]=ip_cs[7:0];
            // UDP (8B)
            rx_pkt[34]=8'hC0; rx_pkt[35]=8'h01;
            rx_pkt[36]=8'h12; rx_pkt[37]=8'hB7; // 4791
            rx_pkt[38]=udp_len[15:8]; rx_pkt[39]=udp_len[7:0];
            rx_pkt[40]=8'h00; rx_pkt[41]=8'h00;
            // BTH (12B)
            rx_pkt[42]=8'h0A; // RDMA_WRITE_ONLY
            rx_pkt[43]={2'b00, padcnt[1:0], 4'b0000};
            rx_pkt[44]=8'hFF; rx_pkt[45]=8'hFF;
            rx_pkt[46]=8'h00;
            rx_pkt[47]=dst_qp[23:16]; rx_pkt[48]=dst_qp[15:8]; rx_pkt[49]=dst_qp[7:0];
            rx_pkt[50]=8'h80;
            rx_pkt[51]=psn[23:16]; rx_pkt[52]=psn[15:8]; rx_pkt[53]=psn[7:0];
            // RETH (16B)
            rx_pkt[54]=8'h00; rx_pkt[55]=8'h00;
            rx_pkt[56]=va[47:40]; rx_pkt[57]=va[39:32]; rx_pkt[58]=va[31:24];
            rx_pkt[59]=va[23:16]; rx_pkt[60]=va[15:8];  rx_pkt[61]=va[7:0];
            rx_pkt[62]=rkey[31:24]; rx_pkt[63]=rkey[23:16]; rx_pkt[64]=rkey[15:8]; rx_pkt[65]=rkey[7:0];
            rx_pkt[66]=8'h00; rx_pkt[67]=8'h00; rx_pkt[68]=dmalen[15:8]; rx_pkt[69]=dmalen[7:0];
            // Payload + zero pad
            for (i = 0; i < padded_len; i = i + 1) begin
                if (i < dmalen) rx_pkt[70 + i] = seed + i[7:0];
                else            rx_pkt[70 + i] = 8'h00;
            end
            // Append RoCEv2 ICRC-32 LSB-first
            icrc = golden_roce_icrc_rx(out_len);
            rx_pkt[out_len-4] = icrc[7:0];
            rx_pkt[out_len-3] = icrc[15:8];
            rx_pkt[out_len-2] = icrc[23:16];
            rx_pkt[out_len-1] = icrc[31:24];
        end
    endtask

    // Build an independent golden OP_ACK / NAK packet in rx_pkt[]
    task build_rx_ack_pkt;
        input [23:0] dst_qp;
        input [23:0] psn;
        input [7:0]  syndrome;
        input [23:0] msn;
        output integer out_len;
        reg [15:0] udp_len, ip_len, ip_cs;
        reg [31:0] icrc;
        begin
            udp_len = 16'd28; // 8 UDP + 12 BTH + 4 AETH + 4 ICRC
            ip_len  = 16'd48; // 20 IP + 28 UDP
            out_len = 62;     // 14 Eth + 48 IP

            // Eth (14B)
            rx_pkt[0]=8'h02; rx_pkt[1]=8'h00; rx_pkt[2]=8'h00; rx_pkt[3]=8'h00; rx_pkt[4]=8'h00; rx_pkt[5]=8'h01;
            rx_pkt[6]=8'hAA; rx_pkt[7]=8'hBB; rx_pkt[8]=8'hCC; rx_pkt[9]=8'hDD; rx_pkt[10]=8'hEE; rx_pkt[11]=8'hFF;
            rx_pkt[12]=8'h08; rx_pkt[13]=8'h00;
            // IPv4 (20B)
            rx_pkt[14]=8'h45; rx_pkt[15]=8'h00;
            rx_pkt[16]=ip_len[15:8]; rx_pkt[17]=ip_len[7:0];
            rx_pkt[18]=8'h12; rx_pkt[19]=8'h34;
            rx_pkt[20]=8'h40; rx_pkt[21]=8'h00;
            rx_pkt[22]=8'h40; rx_pkt[23]=8'h11;
            rx_pkt[24]=8'h00; rx_pkt[25]=8'h00;
            rx_pkt[26]=8'h0A; rx_pkt[27]=8'h00; rx_pkt[28]=8'h00; rx_pkt[29]=8'h02;
            rx_pkt[30]=8'h0A; rx_pkt[31]=8'h00; rx_pkt[32]=8'h00; rx_pkt[33]=8'h01;
            ip_cs = golden_ipv4_csum_rx(0);
            rx_pkt[24]=ip_cs[15:8]; rx_pkt[25]=ip_cs[7:0];
            // UDP (8B)
            rx_pkt[34]=8'hC0; rx_pkt[35]=8'h02;
            rx_pkt[36]=8'h12; rx_pkt[37]=8'hB7;
            rx_pkt[38]=udp_len[15:8]; rx_pkt[39]=udp_len[7:0];
            rx_pkt[40]=8'h00; rx_pkt[41]=8'h00;
            // BTH (12B)
            rx_pkt[42]=8'h11; // OP_ACK
            rx_pkt[43]=8'h00;
            rx_pkt[44]=8'hFF; rx_pkt[45]=8'hFF;
            rx_pkt[46]=8'h00;
            rx_pkt[47]=dst_qp[23:16]; rx_pkt[48]=dst_qp[15:8]; rx_pkt[49]=dst_qp[7:0];
            rx_pkt[50]=8'h00;
            rx_pkt[51]=psn[23:16]; rx_pkt[52]=psn[15:8]; rx_pkt[53]=psn[7:0];
            // AETH (4B)
            rx_pkt[54]=syndrome;
            rx_pkt[55]=msn[23:16]; rx_pkt[56]=msn[15:8]; rx_pkt[57]=msn[7:0];
            // Append RoCEv2 ICRC-32 LSB-first
            icrc = golden_roce_icrc_rx(out_len);
            rx_pkt[58]=icrc[7:0]; rx_pkt[59]=icrc[15:8]; rx_pkt[60]=icrc[23:16]; rx_pkt[61]=icrc[31:24];
        end
    endtask

    task pulse_ticks;
        input integer n;
        integer t;
        begin
            for (t = 0; t < n; t = t + 1) begin
                @(negedge clk);
                timer_tick = 1'b1;
                @(posedge clk);
                @(negedge clk);
                timer_tick = 1'b0;
                repeat (2) @(posedge clk);
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Verification Sequence
    // ------------------------------------------------------------------------
    integer got, i, plen;
    reg [15:0] stat_r, cnt_r, ip_cs_new;
    reg [63:0] dma_q;
    reg [23:0] q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn;
    reg [2:0]  q_state;
    reg [3:0]  q_rcnt;
    reg        q_tmr_act;
    reg [9:0]  c_qp;
    reg [5:0]  c_stat;
    reg [7:0]  c_op, c_syn;
    reg [23:0] c_psn, c_wrid;
    reg [15:0] c_len;

    initial begin
        errors     = 0;
        rst_n      = 1'b0;
        timer_tick = 1'b0;
        tx_tready  = 1'b1;
        rx_tdata   = 64'd0;
        rx_tkeep   = 8'd0;
        rx_tvalid  = 1'b0;
        rx_tlast   = 1'b0;
        cfg_wr     = 1'b0;
        cfg_rd     = 1'b0;
        cfg_addr   = 6'd0;
        cfg_wdata  = 16'd0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        // Wait for BRAM reset clear sweep (init_done = STATUS_REG[4])
        stat_r = 16'd0;
        i = 0;
        while (!stat_r[4] && i < 3000) begin
            csr_rd(6'h06, stat_r);
            i = i + 1;
        end
        if (!stat_r[4]) begin
            $display("FAIL: init_done never asserted! stat_r=%04x tw=%b mr=%b", stat_r, dut.tw_init_done, dut.mr_init_done);
            $finish;
        end

        // Configure Local NIC identity & timer parameters
        csr_wr(6'h00, 16'h0001);
        csr_wr(6'h01, 16'h0000);
        csr_wr(6'h02, 16'h0200); // local_mac = 02:00:00:00:00:01
        csr_wr(6'h03, 16'h0001);
        csr_wr(6'h04, 16'h0A00); // local_ip  = 10.0.0.1
        csr_wr(6'h05, {3'd0, 1'b0, 4'd3, 8'd8}); // rtx_timeout=8 ticks, max_retry=3

        // Configure QP 1 (requester) and QP 2 (responder)
        config_qp(10'd1, 3'd3, 4'd3, 8'd8, 16'h0042, 24'h000002, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'h001000, 24'h002000);
        config_qp(10'd2, 3'd3, 4'd3, 8'd8, 16'h0042, 24'h000001, 32'h0A00_0001, 48'h0200_0000_0001,
                  24'h002000, 24'h001000);

        // Register MR 0 (way 0): RW MR at base_va=0x1000_0000_0000, len=4096, dma_base=0x0100
        config_mr(2'd0, 1'b1, 4'b1111, 16'h0042, 32'hCAFE_BABE, 48'h1000_0000_0000, 32'd4096, 16'h0100);
        // Register MR 1 (way 1): Read-Only MR (remote_read=1, remote_write=0) at dma_base=0x0200
        config_mr(2'd1, 1'b1, 4'b0101, 16'h0042, 32'h1122_3344, 48'h2000_0000_0000, 32'd4096, 16'h0200);
        // Register MR 2 (way 2): Different PD (0x9999)
        config_mr(2'd2, 1'b1, 4'b1111, 16'h9999, 32'h5566_7788, 48'h3000_0000_0000, 32'd4096, 16'h0280);

        // ====================================================================
        // TEST 1: RDMA_WRITE_ONLY (24B) TX + Backpressure + Exact Wire Check
        // ====================================================================
        dma_write64(16'h0010, 64'h0706_0504_0302_0100);
        dma_write64(16'h0011, 64'h0F0E_0D0C_0B0A_0908);
        dma_write64(16'h0012, 64'h1716_1514_1312_1110);

        push_wqe(10'd1, 8'h0A, 16'h0010, 48'h1000_0000_0000, 32'hCAFE_BABE, 16'd24, 24'h010001);
        capture_tx_packet(1'b1, 200, got);
        if (!got || tx_len !== 98) begin
            $display("FAIL [T1]: expected 98B RDMA_WRITE_ONLY, got=%0d len=%0d", got, tx_len);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T1_WRITE24");
            // Check exact wire header bytes (Eth, IPv4, UDP 4791, BTH, RETH, Payload)
            if (tx_pkt[0] !== 8'hAA || tx_pkt[5] !== 8'hFF || tx_pkt[12] !== 8'h08 || tx_pkt[13] !== 8'h00 ||
                tx_pkt[14] !== 8'h45 || tx_pkt[23] !== 8'h11 || tx_pkt[36] !== 8'h12 || tx_pkt[37] !== 8'hB7 ||
                tx_pkt[42] !== 8'h0A || tx_pkt[43] !== 8'h00 || tx_pkt[49] !== 8'h02 ||
                tx_pkt[51] !== 8'h00 || tx_pkt[52] !== 8'h10 || tx_pkt[53] !== 8'h00 ||
                tx_pkt[62] !== 8'hCA || tx_pkt[65] !== 8'hBE || tx_pkt[69] !== 8'd24) begin
                $display("FAIL [T1]: header field mismatch in TX RDMA_WRITE_ONLY");
                errors = errors + 1;
            end
            for (i = 0; i < 24; i = i + 1) begin
                if (tx_pkt[70 + i] !== i[7:0]) begin
                    $display("FAIL [T1]: payload byte %0d exp=%02x got=%02x", i, i[7:0], tx_pkt[70+i]);
                    errors = errors + 1;
                end
            end
        end

        // ====================================================================
        // TEST 2: Loopback TX -> RX with Modified ToS & TTL (ICRC Invariance!)
        // ====================================================================
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        // Mutate IPv4 ToS (byte 15) and TTL (byte 22), recompute IPv4 csum ONLY
        rx_pkt[15] = 8'h2A;
        rx_pkt[22] = 8'h37;
        ip_cs_new  = golden_ipv4_csum_rx(0);
        rx_pkt[24] = ip_cs_new[15:8];
        rx_pkt[25] = ip_cs_new[7:0];

        inject_rx_packet(tx_len);

        // Expect automatic 62-byte ACK on TX!
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62) begin
            $display("FAIL [T2]: expected 62B ACK, got=%0d len=%0d", got, tx_len);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T2_ACK");
            if (tx_pkt[42] !== 8'h11 || tx_pkt[49] !== 8'h01 || tx_pkt[52] !== 8'h10 ||
                tx_pkt[53] !== 8'h00 || tx_pkt[54] !== 8'h1F || tx_pkt[57] !== 8'h01) begin
                $display("FAIL [T2]: ACK fields wrong op=%02x dqp=%02x psn=%02x%02x syn=%02x msn=%02x",
                         tx_pkt[42], tx_pkt[49], tx_pkt[52], tx_pkt[53], tx_pkt[54], tx_pkt[57]);
                errors = errors + 1;
            end
        end

        // Verify Host DMA BRAM at 0x0100..0x0102 received exact payload
        dma_read64(16'h0100, dma_q);
        if (dma_q !== 64'h0706_0504_0302_0100) begin
            $display("FAIL [T2]: DMA[0x0100] mismatch got=%016x", dma_q); errors = errors + 1;
        end
        dma_read64(16'h0101, dma_q);
        if (dma_q !== 64'h0F0E_0D0C_0B0A_0908) begin
            $display("FAIL [T2]: DMA[0x0101] mismatch got=%016x", dma_q); errors = errors + 1;
        end
        dma_read64(16'h0102, dma_q);
        if (dma_q !== 64'h1716_1514_1312_1110) begin
            $display("FAIL [T2]: DMA[0x0102] mismatch got=%016x", dma_q); errors = errors + 1;
        end

        // Check QP 2 rq_epsn == 0x001001 & rq_msn == 1, and pop RX CQE
        read_qp_state(10'd2, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_rq_epsn !== 24'h001001 || q_rq_msn !== 24'd1) begin
            $display("FAIL [T2]: QP2 rq_epsn=%06x rq_msn=%06x", q_rq_epsn, q_rq_msn); errors = errors + 1;
        end
        if (!cqe_avail) begin
            $display("FAIL [T2]: expected CQE available after RX write"); errors = errors + 1;
        end else begin
            pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
            if (c_qp !== 10'd2 || c_stat !== 6'd0 || c_op !== 8'h0A || c_psn !== 24'h001000 || c_len !== 16'd24) begin
                $display("FAIL [T2]: CQE mismatch qp=%0d stat=%0d op=%02x psn=%06x len=%0d",
                         c_qp, c_stat, c_op, c_psn, c_len);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 3: Feed ACK Back into RX -> Advance sq_una_psn & Cancel Timer
        // ====================================================================
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (20) @(posedge clk);

        read_qp_state(10'd1, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_sq_psn !== 24'h001001 || q_sq_una !== 24'h001001 || q_tmr_act !== 1'b0) begin
            $display("FAIL [T3]: QP1 sq_psn=%06x sq_una=%06x tmr_act=%0d", q_sq_psn, q_sq_una, q_tmr_act);
            errors = errors + 1;
        end
        if (!cqe_avail) begin
            $display("FAIL [T3]: expected completion CQE on ACK"); errors = errors + 1;
        end else begin
            pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
            if (c_qp !== 10'd1 || c_stat !== 6'd0 || c_wrid !== 24'h010001 || c_psn !== 24'h001000) begin
                $display("FAIL [T3]: ACK CQE mismatch qp=%0d stat=%0d wrid=%06x psn=%06x",
                         c_qp, c_stat, c_wrid, c_psn);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 4: Non-4B-Multiple Payload (29B, padcnt=3) End-to-End Write
        // ====================================================================
        // Pre-fill target DMA[0x0113] with sentinel 0xAABBCCDD_EEFF0011 to verify tail byte-enable masking!
        dma_write64(16'h0113, 64'hAABB_CCDD_EEFF_0011);
        dma_write64(16'h0020, 64'hA7A6_A5A4_A3A2_A1A0);
        dma_write64(16'h0021, 64'hAFAF_ADAC_ABAA_A9A8);
        dma_write64(16'h0022, 64'hB7B6_B5B4_B3B2_B1B0);
        dma_write64(16'h0023, 64'hFF_EE_DD_BC_BB_BA_B9_B8); // only lower 5 bytes (B8..BC) valid!

        push_wqe(10'd1, 8'h0A, 16'h0020, 48'h1000_0000_0080, 32'hCAFE_BABE, 16'd29, 24'h010002);
        capture_tx_packet(1'b0, 200, got);
        // 14+20+8+12+16 + (29+3=32) + 4 = 106 bytes!
        if (!got || tx_len !== 106) begin
            $display("FAIL [T4]: expected 106B Write(29B+3pad), got=%0d len=%0d", got, tx_len);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T4_WRITE29");
            if (tx_pkt[43] !== 8'h30) begin // PadCnt = 3 in bits [5:4]
                $display("FAIL [T4]: BTH padcnt byte exp=30 got=%02x", tx_pkt[43]); errors = errors + 1;
            end
            // Verify 3 zero pad bytes before ICRC
            if (tx_pkt[99] !== 8'h00 || tx_pkt[100] !== 8'h00 || tx_pkt[101] !== 8'h00) begin
                $display("FAIL [T4]: IB pad bytes not zero"); errors = errors + 1;
            end
        end
        // Loopback Write(29B) -> RX (QP 2, psn=0x001001) and ACK back -> RX (QP 1)
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62) begin
            $display("FAIL [T4]: expected ACK for 29B write"); errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (20) @(posedge clk);
        // Pop both CQEs (RX write CQE + TX ACK CQE)
        pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
        pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);

        // Verify DMA[0x0113] preserved upper 3 sentinel bytes (0xAABBCC) while updating lower 5 bytes!
        dma_read64(16'h0113, dma_q);
        if (dma_q !== 64'hAABB_CCBC_BBBA_B9B8) begin
            $display("FAIL [T4]: partial word mask mismatch got=%016x exp=AABBCCBCBBBAB9B8", dma_q);
            errors = errors + 1;
        end

        // ====================================================================
        // TEST 5: Error & Protocol Corner Cases (QP2 rq_epsn is now 0x001002)
        // ====================================================================
        // Pre-seed sentinel in DMA[0x0120] to confirm NONE of the rejected packets write to DMA!
        dma_write64(16'h0120, 64'hDEAD_BEEF_CAFE_0000);

        // 5a. Out-of-sequence PSN (psn = epsn + 2 = 0x001004) -> expect NAK_SEQ with psn=0x001002
        build_rx_write_pkt(24'd2, 24'h001004, 48'h1000_0000_0100, 32'hCAFE_BABE, 16'd8, 8'h55, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[42] !== 8'h11 || tx_pkt[54] !== 8'h60 ||
            tx_pkt[52] !== 8'h10 || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T5a]: expected NAK_SEQ(psn=001002), got=%0d len=%0d syn=%02x psn=%02x%02x",
                     got, tx_len, tx_pkt[54], tx_pkt[52], tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T5a_NAK_SEQ");
        end
        csr_rd(6'h39, cnt_r);
        if (cnt_r !== 16'd1) begin
            $display("FAIL [T5a]: cnt_seq_err exp=1 got=%0d", cnt_r); errors = errors + 1;
        end

        // 5b. Duplicate PSN (psn = epsn - 1 = 0x001001) -> expect dup ACK(psn=0x001001)
        build_rx_write_pkt(24'd2, 24'h001001, 48'h1000_0000_0100, 32'hCAFE_BABE, 16'd8, 8'h77, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[54] !== 8'h1F || tx_pkt[53] !== 8'h01) begin
            $display("FAIL [T5b]: expected dup ACK(psn=001001), got=%0d syn=%02x psn_lo=%02x",
                     got, tx_pkt[54], tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T5b_DUP_ACK");
        end
        csr_rd(6'h3D, cnt_r);
        if (cnt_r !== 16'd1) begin
            $display("FAIL [T5b]: cnt_dup_pkts exp=1 got=%0d", cnt_r); errors = errors + 1;
        end

        // 5c. Corrupted ICRC bit flip on valid PSN (0x001002) -> silent drop, NO TX packet!
        build_rx_write_pkt(24'd2, 24'h001002, 48'h1000_0000_0100, 32'hCAFE_BABE, 16'd8, 8'h99, plen);
        rx_pkt[plen - 2] = rx_pkt[plen - 2] ^ 8'h04; // flip 1 bit in ICRC!
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 60, got);
        if (got) begin
            $display("FAIL [T5c]: corrupted ICRC packet should be dropped silently, but TX emitted!");
            errors = errors + 1;
        end
        csr_rd(6'h38, cnt_r);
        if (cnt_r !== 16'd1) begin
            $display("FAIL [T5c]: cnt_icrc_err exp=1 got=%0d", cnt_r); errors = errors + 1;
        end

        // 5d. MR Protection Violations (Invalid RKey, OOB VA, Missing Write Perm, PD Mismatch)
        // (i) Invalid RKey
        build_rx_write_pkt(24'd2, 24'h001002, 48'h1000_0000_0100, 32'hDEAD_BEEF, 16'd8, 8'h11, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T5d-i]: invalid rkey expected NAK_REM_ACC(62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end
        // (ii) Out-of-bounds VA (base_va + 4096 - 8 with len=16)
        build_rx_write_pkt(24'd2, 24'h001002, 48'h1000_0000_0FF8, 32'hCAFE_BABE, 16'd16, 8'h22, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T5d-ii]: OOB VA expected NAK_REM_ACC(62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end
        // (iii) Missing remote_write permission (Read-Only MR 0x11223344)
        build_rx_write_pkt(24'd2, 24'h001002, 48'h2000_0000_0000, 32'h1122_3344, 16'd8, 8'h33, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T5d-iii]: read-only MR write expected NAK_REM_ACC(62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end
        // (iv) PD mismatch (MR 0x55667788 has PD 0x9999 != QP2 PD 0x0042)
        build_rx_write_pkt(24'd2, 24'h001002, 48'h3000_0000_0000, 32'h5566_7788, 16'd8, 8'h44, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T5d-iv]: PD mismatch expected NAK_REM_ACC(62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        csr_rd(6'h3A, cnt_r);
        if (cnt_r !== 16'd4) begin
            $display("FAIL [T5d]: cnt_mr_err exp=4 got=%0d", cnt_r); errors = errors + 1;
        end
        // Verify sentinel DMA[0x0120] is completely untouched!
        dma_read64(16'h0120, dma_q);
        if (dma_q !== 64'hDEAD_BEEF_CAFE_0000) begin
            $display("FAIL [T5]: rejected packet corrupted DMA[0x0120]=%016x!", dma_q);
            errors = errors + 1;
        end

        // ====================================================================
        // TEST 6: RDMA_READ_REQ -> Auto RDMA_READ_RESP -> Host DMA Completion
        // ====================================================================
        // Populate Read-Only MR's backing memory at DMA[0x0200..0x0203] (32 bytes)
        dma_write64(16'h0200, 64'h1122_3344_5566_7788);
        dma_write64(16'h0201, 64'h99AA_BBCC_DDEE_FF00);
        dma_write64(16'h0202, 64'h0123_4567_89AB_CDEF);
        dma_write64(16'h0203, 64'hFEDC_BA98_7654_3210);

        // Issue RDMA_READ_REQ on QP 1 (psn=0x001002) targeting QP 2's Read-Only MR -> local DMA 0x0300
        push_wqe(10'd1, 8'h0C, 16'h0300, 48'h2000_0000_0000, 32'h1122_3344, 16'd32, 24'h020002);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 74 || tx_pkt[42] !== 8'h0C) begin
            $display("FAIL [T6]: expected 74B RDMA_READ_REQ, got=%0d len=%0d op=%02x", got, tx_len, tx_pkt[42]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T6_READ_REQ");
        end

        // Loop RDMA_READ_REQ into RX (QP 2) -> expect 94-byte RDMA_READ_RESP on TX!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b1, 200, got); // with backpressure!
        // 14+20+8+12+4 + 32 + 4 = 94 bytes
        if (!got || tx_len !== 94 || tx_pkt[42] !== 8'h10 || tx_pkt[54] !== 8'h1F) begin
            $display("FAIL [T6]: expected 94B RDMA_READ_RESP, got=%0d len=%0d op=%02x", got, tx_len, tx_pkt[42]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T6_READ_RESP");
        end

        // Loop RDMA_READ_RESP into RX (QP 1) -> verify payload lands in DMA[0x0300..0x0303] & CQE fires!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (30) @(posedge clk);

        dma_read64(16'h0300, dma_q);
        if (dma_q !== 64'h1122_3344_5566_7788) begin
            $display("FAIL [T6]: DMA[0x0300]=%016x", dma_q); errors = errors + 1;
        end
        dma_read64(16'h0301, dma_q);
        if (dma_q !== 64'h99AA_BBCC_DDEE_FF00) begin
            $display("FAIL [T6]: DMA[0x0301]=%016x", dma_q); errors = errors + 1;
        end
        dma_read64(16'h0302, dma_q);
        if (dma_q !== 64'h0123_4567_89AB_CDEF) begin
            $display("FAIL [T6]: DMA[0x0302]=%016x", dma_q); errors = errors + 1;
        end
        dma_read64(16'h0303, dma_q);
        if (dma_q !== 64'hFEDC_BA98_7654_3210) begin
            $display("FAIL [T6]: DMA[0x0303]=%016x", dma_q); errors = errors + 1;
        end

        if (!cqe_avail) begin
            $display("FAIL [T6]: expected RDMA_READ completion CQE"); errors = errors + 1;
        end else begin
            pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
            if (c_qp !== 10'd1 || c_stat !== 6'd0 || c_op !== 8'h0C || c_wrid !== 24'h020002 || c_len !== 16'd32) begin
                $display("FAIL [T6]: Read CQE mismatch qp=%0d stat=%0d op=%02x wrid=%06x len=%0d",
                         c_qp, c_stat, c_op, c_wrid, c_len);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 7: Retransmission Timer Wheel -> Go-Back-N Replay & Max Retry ERR
        // ====================================================================
        dma_write64(16'h0040, 64'h4241_403F_3E3D_3C3B);
        dma_write64(16'h0041, 64'h4A49_4847_4645_4443);

        push_wqe(10'd1, 8'h0A, 16'h0040, 48'h1000_0000_0200, 32'hCAFE_BABE, 16'd16, 24'h030003);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 90) begin
            $display("FAIL [T7]: initial write expected 90B, got=%0d len=%0d", got, tx_len);
            errors = errors + 1;
        end
        save_len = tx_len;
        for (i = 0; i < tx_len; i = i + 1) save_pkt[i] = tx_pkt[i];

        // Confirm timer is armed for QP 1
        repeat (10) @(posedge clk);
        read_qp_state(10'd1, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (!q_tmr_act) begin
            $display("FAIL [T7]: expected timer_active=1 after unacked WQE"); errors = errors + 1;
        end

        // Pulse 8 timer ticks without ACK -> expect automatic Go-Back-N retransmission!
        pulse_ticks(8);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== save_len) begin
            $display("FAIL [T7]: expected 90B retransmission, got=%0d len=%0d", got, tx_len);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T7_RTX1");
            // Verify BTH + RETH + Payload (bytes 42..85) are IDENTICAL to original packet!
            for (i = 42; i < save_len - 4; i = i + 1) begin
                if (tx_pkt[i] !== save_pkt[i]) begin
                    $display("FAIL [T7]: RTX byte %0d mismatch orig=%02x rtx=%02x", i, save_pkt[i], tx_pkt[i]);
                    errors = errors + 1;
                end
            end
        end
        csr_rd(6'h3B, cnt_r);
        if (cnt_r !== 16'd1) begin
            $display("FAIL [T7]: cnt_rtx_pkts exp=1 got=%0d", cnt_r); errors = errors + 1;
        end

        // Trigger 2 more retries (retry_cnt 1->2->3) then 4th timeout -> QP_ERR + error CQE!
        pulse_ticks(8);
        capture_tx_packet(1'b0, 200, got);
        if (!got) begin $display("FAIL [T7]: missing RTX #2"); errors = errors + 1; end
        pulse_ticks(8);
        capture_tx_packet(1'b0, 200, got);
        if (!got) begin $display("FAIL [T7]: missing RTX #3"); errors = errors + 1; end
        pulse_ticks(8);
        repeat (30) @(posedge clk);

        read_qp_state(10'd1, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_state !== 3'd4) begin
            $display("FAIL [T7]: expected QP1 state=ERR(4) after max_retry, got=%0d", q_state);
            errors = errors + 1;
        end
        if (!cqe_avail) begin
            $display("FAIL [T7]: expected CQE_RETRY_EXC after max_retry"); errors = errors + 1;
        end else begin
            pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
            if (c_qp !== 10'd1 || c_stat !== 6'd2) begin
                $display("FAIL [T7]: expected CQE_RETRY_EXC(2) for QP1, got qp=%0d stat=%0d", c_qp, c_stat);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 8: 24-bit PSN Wrap-Around (0xFFFFFF -> 0x000000) & QP Cache Hits
        // ====================================================================
        config_qp(10'd10, 3'd3, 4'd3, 8'd8, 16'h0042, 24'd11, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'hFFFFFF, 24'h000000);
        config_qp(10'd11, 3'd3, 4'd3, 8'd8, 16'h0042, 24'd10, 32'h0A00_0001, 48'h0200_0000_0001,
                  24'h000000, 24'hFFFFFF);

        // Send PSN 0xFFFFFF then PSN 0x000000 across 24-bit wrap boundary!
        push_wqe(10'd10, 8'h0A, 16'h0010, 48'h1000_0000_0300, 32'hCAFE_BABE, 16'd8, 24'h080001);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[51] !== 8'hFF || tx_pkt[52] !== 8'hFF || tx_pkt[53] !== 8'hFF) begin
            $display("FAIL [T8]: wrap packet #1 PSN mismatch"); errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 200, got); // ACK for 0xFFFFFF
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (15) @(posedge clk);

        push_wqe(10'd10, 8'h0A, 16'h0010, 48'h1000_0000_0308, 32'hCAFE_BABE, 16'd8, 24'h080002);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[51] !== 8'h00 || tx_pkt[52] !== 8'h00 || tx_pkt[53] !== 8'h00) begin
            $display("FAIL [T8]: wrap packet #2 PSN mismatch"); errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 200, got); // ACK for 0x000000
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (15) @(posedge clk);

        read_qp_state(10'd11, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_rq_epsn !== 24'h000001) begin
            $display("FAIL [T8]: QP11 rq_epsn after wrap exp=000001 got=%06x", q_rq_epsn);
            errors = errors + 1;
        end

        // ====================================================================
        // TEST 9: Multi-Packet Go-Back-N Replay Driven by NAK_SEQ (Drop Pkt 1)
        // ====================================================================
        // QP 10 sq_psn=0x000001, QP 11 rq_epsn=0x000001. Send 2 back-to-back writes:
        // Drop packet #1 (PSN 1), deliver packet #2 (PSN 2) -> QP 11 emits NAK_SEQ(PSN 1)
        // -> Feed NAK_SEQ to QP 10 -> QP 10 automatically replays BOTH PSN 1 and PSN 2!
        // Hold tx_tready=0 briefly while queuing 2 back-to-back WQEs in wqe_fifo
        @(negedge clk); tx_tready = 1'b0;
        push_wqe(10'd10, 8'h0A, 16'h0010, 48'h1000_0000_0400, 32'hCAFE_BABE, 16'd8, 24'h090001);
        push_wqe(10'd10, 8'h0A, 16'h0011, 48'h1000_0000_0408, 32'hCAFE_BABE, 16'd8, 24'h090002);
        capture_tx_packet(1'b0, 200, got); // PSN 1 (simulated network drop!)
        if (!got || tx_pkt[53] !== 8'h01) begin
            $display("FAIL [T9]: expected PSN 1"); errors = errors + 1;
        end
        capture_tx_packet(1'b0, 200, got); // PSN 2 (arrives out-of-order at QP 11!)
        if (!got || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T9]: expected PSN 2"); errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        // Capture NAK_SEQ(psn=1) emitted by QP 11
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[54] !== 8'h60 || tx_pkt[53] !== 8'h01) begin
            $display("FAIL [T9]: expected NAK_SEQ(psn=1), got=%0d syn=%02x psn=%02x",
                     got, tx_pkt[54], tx_pkt[53]);
            errors = errors + 1;
        end
        // Feed NAK_SEQ(psn=1) into QP 10 -> expect Go-Back-N replay of PSN 1 AND PSN 2!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);

        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 82 || tx_pkt[53] !== 8'h01) begin
            $display("FAIL [T9]: expected GBN replay PSN 1, got=%0d len=%0d psn=%02x",
                     got, tx_len, tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T9_GBN_PSN1");
        end
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 82 || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T9]: expected GBN replay PSN 2, got=%0d len=%0d psn=%02x",
                     got, tx_len, tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T9_GBN_PSN2");
        end

        csr_rd(6'h3E, cnt_r);
        if (cnt_r == 16'd0) begin
            $display("FAIL [T8]: expected L1 QP cache hits > 0"); errors = errors + 1;
        end

        // ====================================================================
        // TEST 10: Regression Suite — 4KB Full-MTU Write, Unaligned VA,
        //          >4KB Length NAK_INV, L1 MR Eviction Coherence, & SQ Window
        // ====================================================================
        // Configure QP 20 <-> QP 21 with credit_win = 2
        config_qp(10'd20, 3'd3, 4'd3, 8'd2, 16'h0042, 24'd21, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'h000100, 24'h000100);
        config_qp(10'd21, 3'd3, 4'd3, 8'd2, 16'h0042, 24'd20, 32'h0A00_0001, 48'h0200_0000_0001,
                  24'h000100, 24'h000100);
        // MR for 4KB write: dma_base=0x0400 (words 0x400..0x5FF), len=4096
        config_mr(2'd3, 1'b1, 4'b1111, 16'h0042, 32'h4096_0001, 48'h4000_0000_0000, 32'd4096, 16'h0400);

        // 10a: Full 4096-byte MTU RDMA_WRITE_ONLY (exercises 10-bit rx_words_needed == 512)
        dma_write64(16'h0800, 64'h1122_3344_5566_7788);
        dma_write64(16'h09FF, 64'hCAFE_F00D_DEAD_C0DE); // word 511 (last 8 bytes of 4096B)
        dma_write64(16'h0400, 64'h0000_0000_0000_0000);
        dma_write64(16'h05FF, 64'h0000_0000_0000_0000);
        push_wqe(10'd20, 8'h0A, 16'h0800, 48'h4000_0000_0000, 32'h4096_0001, 16'd4096, 24'h0A0001);
        capture_tx_packet(1'b0, 1200, got);
        if (!got || tx_len !== 4170) begin
            $display("FAIL [T10a]: 4KB TX write len exp=4170 got=%0d (got=%0d)", tx_len, got);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T10a_4KB_WRITE");
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 1200, got); // ACK from QP 21
        if (!got || tx_pkt[54] !== 8'h1F) begin
            $display("FAIL [T10a]: expected positive ACK for 4KB write, got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end
        // Verify both first and 512th (last) 64-bit word committed cleanly into Host DMA BRAM!
        begin : check_t10a_dma
            reg [63:0] rd64;
            dma_read64(16'h0400, rd64);
            if (rd64 !== 64'h1122_3344_5566_7788) begin
                $display("FAIL [T10a]: 4KB DMA word 0 exp=1122334455667788 got=%016x", rd64); errors = errors + 1;
            end
            dma_read64(16'h05FF, rd64);
            if (rd64 !== 64'hCAFE_F00D_DEAD_C0DE) begin
                $display("FAIL [T10a]: 4KB DMA word 511 exp=CAFEF00DDEADC0DE got=%016x", rd64); errors = errors + 1;
            end
        end
        // Feed ACK back to QP 20
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (15) @(posedge clk);

        // 10b: Unaligned VA (va_offset[2:0] != 0) must be rejected with NAK_ACC (0x62)
        build_rx_write_pkt(24'd21, 24'h000101, 48'h4000_0000_0003, 32'h4096_0001, 16'd8, 8'hAA, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T10b]: unaligned VA expected NAK_ACC(0x62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        // 10c: >4KB RETH dmalen must be rejected with NAK_INV (0x61)
        build_rx_write_pkt(24'd21, 24'h000101, 48'h4000_0000_0000, 32'h4096_0001, 16'd8, 8'hBB, plen);
        // Patch RETH dmalen (bytes 66..69) to 32'h0000_2000 (8192 bytes) and recompute ICRC
        rx_pkt[66] = 8'h00; rx_pkt[67] = 8'h00; rx_pkt[68] = 8'h20; rx_pkt[69] = 8'h00;
        begin : patch_t10c
            reg [31:0] new_icrc;
            new_icrc = golden_roce_icrc_rx(plen);
            rx_pkt[plen-4] = new_icrc[7:0];
            rx_pkt[plen-3] = new_icrc[15:8];
            rx_pkt[plen-2] = new_icrc[23:16];
            rx_pkt[plen-1] = new_icrc[31:24];
        end
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h61) begin
            $display("FAIL [T10c]: >4KB dmalen expected NAK_INV(0x61), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        // 10d: L1 MR cache coherence on way eviction (overwrite way 3 in same hash set with new rkey)
        // rkey_hash(32'h4096_0001) == rkey_hash(32'h4096_0100) since (0x4096^0x0001) vs (0x4196^0x0101)
        // Use rkey 32'h4097_0000 which hashes to exact same 8-bit set: (0x00^0x00^0x97^0x40)==(0x01^0x00^0x96^0x40)
        config_mr(2'd3, 1'b1, 4'b1111, 16'h0042, 32'h4097_0000, 48'h5000_0000_0000, 32'd4096, 16'h0600);
        // Old rkey 32'h4096_0001 was cached in L1 during 10a/10b; it MUST now be invalidated -> NAK_ACC!
        build_rx_write_pkt(24'd21, 24'h000101, 48'h4000_0000_0000, 32'h4096_0001, 16'd8, 8'hCC, plen);
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[54] !== 8'h62) begin
            $display("FAIL [T10d]: evicted L1 MR rkey expected NAK_ACC(0x62), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        // 10e: SQ window/credit enforcement (credit_win=2) + cumulative ACK draining 3rd queued WQE
        @(negedge clk); tx_tready = 1'b0;
        push_wqe(10'd20, 8'h0A, 16'h0800, 48'h5000_0000_0000, 32'h4097_0000, 16'd8, 24'h0A0010);
        push_wqe(10'd20, 8'h0A, 16'h0800, 48'h5000_0000_0008, 32'h4097_0000, 16'd8, 24'h0A0011);
        push_wqe(10'd20, 8'h0A, 16'h0800, 48'h5000_0000_0010, 32'h4097_0000, 16'd8, 24'h0A0012);
        // First 2 WQEs (PSN 0x101, 0x102) transmit immediately
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[53] !== 8'h01) begin
            $display("FAIL [T10e]: expected WQE1 PSN 0x101, got=%0d psn=%02x", got, tx_pkt[53]); errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) save_pkt[i] = tx_pkt[i];
        save_len = tx_len;
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T10e]: expected WQE2 PSN 0x102, got=%0d psn=%02x", got, tx_pkt[53]); errors = errors + 1;
        end
        // 3rd WQE MUST stall while 2 packets are unacked (credit_win=2)!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i]; // hold pkt2 in rx_pkt
        begin : check_win_stall
            integer p2_len;
            p2_len = tx_len;
            capture_tx_packet(1'b0, 40, got);
            if (got) begin
                $display("FAIL [T10e]: 3rd WQE transmitted despite credit_win=2 full!"); errors = errors + 1;
            end
            // Now deliver pkt1 then pkt2 to QP 21, capture QP 21's ACK for PSN 0x102 (cumulative!)
            for (i = 0; i < save_len; i = i + 1) exp_pkt[i] = rx_pkt[i]; // save pkt2
            for (i = 0; i < save_len; i = i + 1) rx_pkt[i] = save_pkt[i];
            inject_rx_packet(save_len);
            capture_tx_packet(1'b0, 200, got); // discard ACK(0x101) to test cumulative ACK(0x102)
            for (i = 0; i < p2_len; i = i + 1) rx_pkt[i] = exp_pkt[i];
            inject_rx_packet(p2_len);
            capture_tx_packet(1'b0, 200, got); // ACK(0x102)
            if (!got || tx_pkt[54] !== 8'h1F || tx_pkt[53] !== 8'h02) begin
                $display("FAIL [T10e]: expected ACK(0x102), got=%0d syn=%02x psn=%02x", got, tx_pkt[54], tx_pkt[53]);
                errors = errors + 1;
            end
            // Feed cumulative ACK(0x102) to QP 20 -> frees both slots & unblocks 3rd WQE (PSN 0x103)!
            for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
            inject_rx_packet(tx_len);
            capture_tx_packet(1'b0, 200, got);
            if (!got || tx_pkt[53] !== 8'h03) begin
                $display("FAIL [T10e]: 3rd WQE (PSN 0x103) failed to unblock after cumulative ACK, got=%0d psn=%02x",
                         got, tx_pkt[53]);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 11: Lost READ Response Retry & Plain ACK Rejection on READ
        // ====================================================================
        // Put earlier test QPs with unacked packets (QP 10, QP 20) into RESET so
        // their stale retransmission timers do not emit packets during T11 ticks.
        config_qp(10'd10, 3'd0, 4'd3, 8'd8, 16'h0042, 24'd11, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'd0, 24'd0);
        config_qp(10'd20, 3'd0, 4'd3, 8'd2, 16'h0042, 24'd21, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'd0, 24'd0);
        // Drain any remaining CQEs from earlier tests
        while (cqe_avail) pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);

        // Configure QP 30 (requester) <-> QP 31 (responder)
        config_qp(10'd30, 3'd3, 4'd3, 8'd8, 16'h0042, 24'd31, 32'h0A00_0002, 48'hAABB_CCDD_EEFF,
                  24'h000500, 24'h000500);
        config_qp(10'd31, 3'd3, 4'd3, 8'd8, 16'h0042, 24'd30, 32'h0A00_0001, 48'h0200_0000_0001,
                  24'h000500, 24'h000500);

        // Populate Read-Only MR backing memory (dma_base 0x0200) and sentinel destination (0x0700)
        dma_write64(16'h0200, 64'hA1A2_A3A4_A5A6_A7A8);
        dma_write64(16'h0201, 64'hB1B2_B3B4_B5B6_B7B8);
        dma_write64(16'h0202, 64'hC1C2_C3C4_C5C6_C7C8);
        dma_write64(16'h0203, 64'hD1D2_D3D4_D5D6_D7D8);
        dma_write64(16'h0700, 64'h0000_0000_DEAD_F00D);
        dma_write64(16'h0701, 64'h0000_0000_DEAD_F00D);
        dma_write64(16'h0702, 64'h0000_0000_DEAD_F00D);
        dma_write64(16'h0703, 64'h0000_0000_DEAD_F00D);

        // Issue RDMA_READ_REQ (PSN 0x000500, 32B) on QP 30 -> deliver to QP 31
        push_wqe(10'd30, 8'h0C, 16'h0700, 48'h2000_0000_0000, 32'h1122_3344, 16'd32, 24'h0B0001);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 74 || tx_pkt[42] !== 8'h0C) begin
            $display("FAIL [T11]: expected 74B RDMA_READ_REQ, got=%0d len=%0d op=%02x", got, tx_len, tx_pkt[42]);
            errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);

        // Capture QP 31's initial RDMA_READ_RESP (94B) and SIMULATE NETWORK DROP!
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 94 || tx_pkt[42] !== 8'h10) begin
            $display("FAIL [T11]: expected initial 94B RDMA_READ_RESP, got=%0d len=%0d op=%02x", got, tx_len, tx_pkt[42]);
            errors = errors + 1;
        end

        // 11a: Inject a stray plain OP_ACK(PSN=0x000500) into QP 30 -> MUST NOT complete the READ!
        build_rx_ack_pkt(24'd30, 24'h000500, 8'h1F, 24'd1, plen);
        inject_rx_packet(plen);
        repeat (20) @(posedge clk);
        if (cqe_avail) begin
            $display("FAIL [T11a]: plain ACK falsely completed an in-flight RDMA_READ_REQ!");
            errors = errors + 1;
        end
        read_qp_state(10'd30, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_sq_una !== 24'h000500 || !q_tmr_act) begin
            $display("FAIL [T11a]: plain ACK mutated QP30 state sq_una=%06x tmr_act=%0d", q_sq_una, q_tmr_act);
            errors = errors + 1;
        end
        dma_read64(16'h0700, dma_q);
        if (dma_q !== 64'h0000_0000_DEAD_F00D) begin
            $display("FAIL [T11a]: destination DMA corrupted on plain ACK"); errors = errors + 1;
        end

        // 11b: Trigger timeout retry on QP 30 -> retransmits RDMA_READ_REQ(PSN 0x000500)
        pulse_ticks(8);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 74 || tx_pkt[42] !== 8'h0C || tx_pkt[52] !== 8'h05 || tx_pkt[53] !== 8'h00) begin
            $display("FAIL [T11b]: expected retried 74B RDMA_READ_REQ(000500), got=%0d len=%0d op=%02x psn=%02x%02x",
                     got, tx_len, tx_pkt[42], tx_pkt[52], tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T11b_RTX_READ_REQ");
        end

        // Deliver retried (duplicate) RDMA_READ_REQ to QP 31 -> responder MUST re-send RDMA_READ_RESP, NOT ACK!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 94 || tx_pkt[42] !== 8'h10 || tx_pkt[52] !== 8'h05 || tx_pkt[53] !== 8'h00) begin
            $display("FAIL [T11b]: duplicate READ_REQ must return 94B RDMA_READ_RESP(000500), got=%0d len=%0d op=%02x psn=%02x%02x",
                     got, tx_len, tx_pkt[42], tx_pkt[52], tx_pkt[53]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T11b_RESENT_READ_RESP");
        end

        // Confirm QP 31 did not double-advance rq_epsn or rq_msn on duplicate READ_REQ
        read_qp_state(10'd31, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_rq_epsn !== 24'h000501 || q_rq_msn !== 24'd1) begin
            $display("FAIL [T11b]: QP31 rq_epsn=%06x rq_msn=%06x mutated on duplicate READ_REQ", q_rq_epsn, q_rq_msn);
            errors = errors + 1;
        end

        // Deliver re-sent RDMA_READ_RESP to QP 30 -> destination DMA receives exact data & CQE is OK!
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (30) @(posedge clk);

        dma_read64(16'h0700, dma_q);
        if (dma_q !== 64'hA1A2_A3A4_A5A6_A7A8) begin $display("FAIL [T11b]: DMA[0x0700]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h0701, dma_q);
        if (dma_q !== 64'hB1B2_B3B4_B5B6_B7B8) begin $display("FAIL [T11b]: DMA[0x0701]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h0702, dma_q);
        if (dma_q !== 64'hC1C2_C3C4_C5C6_C7C8) begin $display("FAIL [T11b]: DMA[0x0702]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h0703, dma_q);
        if (dma_q !== 64'hD1D2_D3D4_D5D6_D7D8) begin $display("FAIL [T11b]: DMA[0x0703]=%016x", dma_q); errors = errors + 1; end

        if (!cqe_avail) begin
            $display("FAIL [T11b]: expected CQE_OK after re-sent READ_RESP"); errors = errors + 1;
        end else begin
            pop_cqe(c_qp, c_stat, c_op, c_syn, c_psn, c_wrid, c_len);
            if (c_qp !== 10'd30 || c_stat !== 6'd0 || c_op !== 8'h0C || c_psn !== 24'h000500 ||
                c_wrid !== 24'h0B0001 || c_len !== 16'd32) begin
                $display("FAIL [T11b]: CQE mismatch qp=%0d stat=%0d op=%02x psn=%06x wrid=%06x len=%0d",
                         c_qp, c_stat, c_op, c_psn, c_wrid, c_len);
                errors = errors + 1;
            end
        end

        // ====================================================================
        // TEST 12: Concurrent TX WRITE While RX READ Response Commits
        //          (Must NOT Roll Back sq_psn or Cancel Armed Timer!)
        // ====================================================================
        // Populate 512B (64 words) at MR 0x11223344 offset 0x80 (DMA 0x0210..0x024F)
        dma_write64(16'h0210, 64'h5120_0000_AAAA_BBBB);
        dma_write64(16'h024F, 64'h5120_003F_CCCC_DDDD);
        dma_write64(16'h0710, 64'd0);
        dma_write64(16'h074F, 64'd0);
        // Prepare two distinct 8B WRITE payloads & clear targets in MR 0x40970000 (dma_base 0x0600)
        dma_write64(16'h0060, 64'h1111_2222_3333_4444);
        dma_write64(16'h0061, 64'h5555_6666_7777_8888);
        dma_write64(16'h0610, 64'd0);
        dma_write64(16'h0611, 64'd0);

        // Issue 512B RDMA_READ_REQ on QP 30 (PSN 0x000501) -> get 574B RDMA_READ_RESP from QP 31
        push_wqe(10'd30, 8'h0C, 16'h0710, 48'h2000_0000_0080, 32'h1122_3344, 16'd512, 24'h0C0001);
        capture_tx_packet(1'b0, 200, got);
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        capture_tx_packet(1'b0, 400, got);
        if (!got || tx_len !== 574 || tx_pkt[42] !== 8'h10) begin
            $display("FAIL [T12]: expected 574B RDMA_READ_RESP, got=%0d len=%0d op=%02x", got, tx_len, tx_pkt[42]);
            errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];

        // Inject 574B READ_RESP into QP 30 RX (its RX_COMMIT_DMA takes ~65 cycles!)
        inject_rx_packet(tx_len);

        // IMMEDIATELY post WRITE #1 on QP 30 so TX_COMMIT_SQ commits sq_psn=0x000503 WHILE RX is committing DMA!
        push_wqe(10'd30, 8'h0A, 16'h0060, 48'h5000_0000_0080, 32'h4097_0000, 16'd8, 24'h0C0002);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 82 || tx_pkt[42] !== 8'h0A || tx_pkt[52] !== 8'h05 || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T12]: WRITE #1 expected PSN 0x000502, got=%0d len=%0d psn=%02x%02x",
                     got, tx_len, tx_pkt[52], tx_pkt[53]);
            errors = errors + 1;
        end
        save_len = tx_len;
        for (i = 0; i < tx_len; i = i + 1) save_pkt[i] = tx_pkt[i];

        // Confirm RX is STILL in RX_COMMIT_DMA (state 5) after TX committed WRITE #1,
        // guaranteeing RX commits AFTER TX's sq_psn update (exact RMW race window!)
        if (dut.rx_state !== 4'd5) begin
            $display("FAIL [T12]: expected RX still in RX_COMMIT_DMA during overlap test, got rx_state=%0d", dut.rx_state);
            errors = errors + 1;
        end

        // Wait for RX's 512B READ_RESP DMA commit to complete AFTER TX_COMMIT_SQ!
        repeat (90) @(posedge clk);

        // Verify sq_psn did NOT roll back to 0x000502 and timer stayed ARMED for in-flight WRITE #1!
        read_qp_state(10'd30, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_sq_psn !== 24'h000503 || q_sq_una !== 24'h000502 || !q_tmr_act) begin
            $display("FAIL [T12]: QP30 RMW hazard! exp sq_psn=000503 sq_una=000502 tmr=1, got sq_psn=%06x sq_una=%06x tmr=%0d",
                     q_sq_psn, q_sq_una, q_tmr_act);
            errors = errors + 1;
        end

        // Post WRITE #2 on QP 30 -> MUST get distinct PSN 0x000503 (NOT duplicate 0x000502!)
        push_wqe(10'd30, 8'h0A, 16'h0061, 48'h5000_0000_0088, 32'h4097_0000, 16'd8, 24'h0C0003);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 82 || tx_pkt[42] !== 8'h0A || tx_pkt[52] !== 8'h05 || tx_pkt[53] !== 8'h03) begin
            $display("FAIL [T12]: WRITE #2 expected distinct PSN 0x000503, got=%0d len=%0d psn=%02x%02x",
                     got, tx_len, tx_pkt[52], tx_pkt[53]);
            errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) exp_pkt[i] = tx_pkt[i]; // save WRITE #2

        // Deliver WRITE #1 (0x000502) and WRITE #2 (0x000503) to QP 31 and feed ACKs back to QP 30
        for (i = 0; i < save_len; i = i + 1) rx_pkt[i] = save_pkt[i];
        inject_rx_packet(save_len);
        capture_tx_packet(1'b0, 200, got); // ACK(0x000502)
        if (!got || tx_pkt[54] !== 8'h1F || tx_pkt[53] !== 8'h02) begin
            $display("FAIL [T12]: expected ACK(000502) for WRITE #1, got=%0d syn=%02x psn=%02x",
                     got, tx_pkt[54], tx_pkt[53]);
            errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (15) @(posedge clk);

        for (i = 0; i < save_len; i = i + 1) rx_pkt[i] = exp_pkt[i];
        inject_rx_packet(save_len);
        capture_tx_packet(1'b0, 200, got); // ACK(0x000503)
        if (!got || tx_pkt[54] !== 8'h1F || tx_pkt[53] !== 8'h03) begin
            $display("FAIL [T12]: expected ACK(000503) for WRITE #2, got=%0d syn=%02x psn=%02x",
                     got, tx_pkt[54], tx_pkt[53]);
            errors = errors + 1;
        end
        for (i = 0; i < tx_len; i = i + 1) rx_pkt[i] = tx_pkt[i];
        inject_rx_packet(tx_len);
        repeat (20) @(posedge clk);

        // Verify BOTH WRITE #1, WRITE #2, AND 512B READ_RESP all landed cleanly in Host DMA!
        dma_read64(16'h0610, dma_q);
        if (dma_q !== 64'h1111_2222_3333_4444) begin $display("FAIL [T12]: WRITE #1 DMA[0x0610]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h0611, dma_q);
        if (dma_q !== 64'h5555_6666_7777_8888) begin $display("FAIL [T12]: WRITE #2 DMA[0x0611]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h0710, dma_q);
        if (dma_q !== 64'h5120_0000_AAAA_BBBB) begin $display("FAIL [T12]: READ512 word0 DMA[0x0710]=%016x", dma_q); errors = errors + 1; end
        dma_read64(16'h074F, dma_q);
        if (dma_q !== 64'h5120_003F_CCCC_DDDD) begin $display("FAIL [T12]: READ512 word63 DMA[0x074F]=%016x", dma_q); errors = errors + 1; end

        read_qp_state(10'd30, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_sq_psn !== 24'h000504 || q_sq_una !== 24'h000504 || q_tmr_act !== 1'b0) begin
            $display("FAIL [T12]: final QP30 sq_psn=%06x sq_una=%06x tmr=%0d", q_sq_psn, q_sq_una, q_tmr_act);
            errors = errors + 1;
        end

        // ====================================================================
        // TEST 13: DMALen vs Actual Payload Length Validation (NAK_INV 0x61)
        // ====================================================================
        // QP 31 rq_epsn is now 0x000504. Seed sentinel at DMA[0x0620] (va 0x5000_0000_0100).
        dma_write64(16'h0620, 64'hF00D_FACE_1234_5678);

        // 13a: RDMA_WRITE_ONLY with DMALen=64 and only 8 payload bytes -> MUST return NAK_INV (0x61)!
        build_rx_write_pkt(24'd31, 24'h000504, 48'h5000_0000_0100, 32'h4097_0000, 16'd8, 8'hAA, plen);
        rx_pkt[66] = 8'h00; rx_pkt[67] = 8'h00; rx_pkt[68] = 8'h00; rx_pkt[69] = 8'd64; // DMALen = 64
        begin : patch_t13a
            reg [31:0] new_icrc;
            new_icrc = golden_roce_icrc_rx(plen);
            rx_pkt[plen-4] = new_icrc[7:0];   rx_pkt[plen-3] = new_icrc[15:8];
            rx_pkt[plen-2] = new_icrc[23:16]; rx_pkt[plen-1] = new_icrc[31:24];
        end
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[42] !== 8'h11 || tx_pkt[54] !== 8'h61) begin
            $display("FAIL [T13a]: DMALen=64/pay=8 expected NAK_INV(0x61), got=%0d len=%0d op=%02x syn=%02x",
                     got, tx_len, tx_pkt[42], tx_pkt[54]);
            errors = errors + 1;
        end else begin
            verify_tx_checksums("T13a_NAK_INV");
        end

        // 13b: RDMA_WRITE_ONLY with DMALen=8 and 16 payload bytes -> MUST return NAK_INV (0x61)!
        build_rx_write_pkt(24'd31, 24'h000504, 48'h5000_0000_0100, 32'h4097_0000, 16'd16, 8'hBB, plen);
        rx_pkt[66] = 8'h00; rx_pkt[67] = 8'h00; rx_pkt[68] = 8'h00; rx_pkt[69] = 8'd8; // DMALen = 8
        begin : patch_t13b
            reg [31:0] new_icrc;
            new_icrc = golden_roce_icrc_rx(plen);
            rx_pkt[plen-4] = new_icrc[7:0];   rx_pkt[plen-3] = new_icrc[15:8];
            rx_pkt[plen-2] = new_icrc[23:16]; rx_pkt[plen-1] = new_icrc[31:24];
        end
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[54] !== 8'h61) begin
            $display("FAIL [T13b]: DMALen=8/pay=16 expected NAK_INV(0x61), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        // 13c: RDMA_WRITE_ONLY with DMALen=8, 8 payload bytes, but invalid padcnt=2 -> NAK_INV (0x61)!
        build_rx_write_pkt(24'd31, 24'h000504, 48'h5000_0000_0100, 32'h4097_0000, 16'd8, 8'hCC, plen);
        rx_pkt[43] = 8'h20; // padcnt = 2 (implies 6B payload != DMALen 8)
        begin : patch_t13c
            reg [31:0] new_icrc;
            new_icrc = golden_roce_icrc_rx(plen);
            rx_pkt[plen-4] = new_icrc[7:0];   rx_pkt[plen-3] = new_icrc[15:8];
            rx_pkt[plen-2] = new_icrc[23:16]; rx_pkt[plen-1] = new_icrc[31:24];
        end
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[54] !== 8'h61) begin
            $display("FAIL [T13c]: bad padcnt expected NAK_INV(0x61), got=%0d syn=%02x", got, tx_pkt[54]);
            errors = errors + 1;
        end

        // 13d: RDMA_READ_REQ carrying 8 unexpected payload bytes -> NAK_INV (0x61)!
        build_rx_write_pkt(24'd31, 24'h000504, 48'h5000_0000_0100, 32'h4097_0000, 16'd8, 8'hDD, plen);
        rx_pkt[42] = 8'h0C; // change opcode to OP_RDMA_READ_REQ while keeping 8 payload bytes!
        begin : patch_t13d
            reg [31:0] new_icrc;
            new_icrc = golden_roce_icrc_rx(plen);
            rx_pkt[plen-4] = new_icrc[7:0];   rx_pkt[plen-3] = new_icrc[15:8];
            rx_pkt[plen-2] = new_icrc[23:16]; rx_pkt[plen-1] = new_icrc[31:24];
        end
        inject_rx_packet(plen);
        capture_tx_packet(1'b0, 200, got);
        if (!got || tx_len !== 62 || tx_pkt[54] !== 8'h61) begin
            $display("FAIL [T13d]: READ_REQ with unexpected payload expected NAK_INV(0x61), got=%0d syn=%02x",
                     got, tx_pkt[54]);
            errors = errors + 1;
        end

        // Confirm sentinel DMA[0x0620] was NOT modified and QP 31 rq_epsn stayed 0x000504!
        dma_read64(16'h0620, dma_q);
        if (dma_q !== 64'hF00D_FACE_1234_5678) begin
            $display("FAIL [T13]: invalid-length write corrupted DMA[0x0620]=%016x", dma_q);
            errors = errors + 1;
        end
        read_qp_state(10'd31, q_sq_psn, q_sq_una, q_rq_epsn, q_rq_msn, q_state, q_rcnt, q_tmr_act);
        if (q_rq_epsn !== 24'h000504) begin
            $display("FAIL [T13]: invalid-length requests mutated QP31 rq_epsn=%06x", q_rq_epsn);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: rdma_roce_engine all 13 test suites passed (QP cache hits=%0d)", cnt_r);
        end else begin
            $display("FAIL: rdma_roce_engine failed with %0d errors", errors);
        end
        $finish;
    end
endmodule
