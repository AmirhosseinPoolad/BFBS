// ============================================================================
// Self-Checking Testbench for p4_rmt_pipeline (FULL default parameters:
// N_STAGES=8, N_PHV=16, TCAM_ENTRIES=64, HASH_SETS=512, METER_FLOWS=256)
//
// Programs a realistic 8-Stage Datacenter P4 Switch across all 8 stages:
//   Stage 0: L2 MAC Exact-Match (2-way Cuckoo Hash: Way 0 & Way 1)
//   Stage 1: 802.1Q VLAN Routing & TCI Rewrite
//   Stage 2: IPv4 LPM TCAM Routing (/32, /24, /16, /0 across TCAM groups)
//   Stage 3: 5-Tuple Ternary ACL Drop Table
//   Stage 4: SNAT (SrcIP + L4 SrcPort) + Safe TTL Decrement & Expiry Drop
//   Stage 5: DSCP QoS Traffic Class Marking (VXLAN EF, HTTPS AF41, DNS CS3)
//   Stage 6: Stateful RFC 2698 trTCM Rate-Limiting Meter (Green->Yellow->Red->Refill)
//   Stage 7: Egress VXLAN VNI Translation & QoS Port Metadata Tagging
//
// Streams 24 diverse Ethernet/VLAN/IPv4/UDP/TCP/VXLAN/ARP/ICMP packets with
// back-to-back bursts and AXI-Stream backpressure, verifying every output beat,
// metadata field, independent RFC 1071 IPv4 checksum, and telemetry counter.
// ============================================================================

`timescale 1ns/1ps

module tb_p4_rmt_pipeline;
    localparam N_STAGES     = 8;
    localparam N_PHV        = 16;
    localparam TCAM_ENTRIES = 64;
    localparam HASH_SETS    = 512;
    localparam METER_FLOWS  = 256;

    // VLIW Action ALU Opcodes
    localparam [3:0] OP_NOP        = 4'd0;
    localparam [3:0] OP_SET_IMM    = 4'd1;
    localparam [3:0] OP_COPY_PHV   = 4'd2;
    localparam [3:0] OP_ADD_IMM    = 4'd3;
    localparam [3:0] OP_SUB_IMM    = 4'd4;
    localparam [3:0] OP_ADD_PHV    = 4'd5;
    localparam [3:0] OP_AND_MASK   = 4'd6;
    localparam [3:0] OP_OR_MASK    = 4'd7;
    localparam [3:0] OP_XOR_MASK   = 4'd8;
    localparam [3:0] OP_BYTE_MERGE = 4'd9;
    localparam [3:0] OP_SET_PORT   = 4'd10;
    localparam [3:0] OP_MARK_DROP  = 4'd11;
    localparam [3:0] OP_SET_DSCP   = 4'd12;
    localparam [3:0] OP_DEC_TTL    = 4'd13;

    reg         clk;
    reg         rst_n;

    reg  [63:0] rx_tdata;
    reg         rx_tvalid;
    wire        rx_tready;
    reg         rx_tlast;

    wire [63:0] tx_tdata;
    wire        tx_tvalid;
    reg         tx_tready;
    wire        tx_tlast;
    wire [7:0]  tx_egress_port;
    wire [1:0]  tx_meter_color;

    reg         tick_pulse;
    reg         cfg_we;
    reg         cfg_re;
    reg  [2:0]  cfg_stage;
    reg  [2:0]  cfg_target;
    reg  [8:0]  cfg_addr;
    reg  [15:0] cfg_wdata;
    wire [7:0]  cfg_rdata;
    wire        cfg_rvalid;

    p4_rmt_pipeline #(
        .N_STAGES     (N_STAGES),
        .N_PHV        (N_PHV),
        .TCAM_ENTRIES (TCAM_ENTRIES),
        .HASH_SETS    (HASH_SETS),
        .METER_FLOWS  (METER_FLOWS)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .rx_tdata       (rx_tdata),
        .rx_tvalid      (rx_tvalid),
        .rx_tready      (rx_tready),
        .rx_tlast       (rx_tlast),
        .tx_tdata       (tx_tdata),
        .tx_tvalid      (tx_tvalid),
        .tx_tready      (tx_tready),
        .tx_tlast       (tx_tlast),
        .tx_egress_port (tx_egress_port),
        .tx_meter_color (tx_meter_color),
        .tick_pulse     (tick_pulse),
        .cfg_we         (cfg_we),
        .cfg_re         (cfg_re),
        .cfg_stage      (cfg_stage),
        .cfg_target     (cfg_target),
        .cfg_addr       (cfg_addr),
        .cfg_wdata      (cfg_wdata),
        .cfg_rdata      (cfg_rdata),
        .cfg_rvalid     (cfg_rvalid)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ------------------------------------------------------------------------
    // Independent Cuckoo Hash Functions (matching control-plane hash spec)
    // ------------------------------------------------------------------------
    function [8:0] calc_h0;
        input [127:0] k;
        reg [8:0] c0,c1,c2,c3,c4,c5,c6,c7,c8,c9,c10,c11,c12,c13,c14;
        begin
            c0  = k[8:0];     c1  = k[17:9];    c2  = k[26:18];   c3  = k[35:27];
            c4  = k[44:36];   c5  = k[53:45];   c6  = k[62:54];   c7  = k[71:63];
            c8  = k[80:72];   c9  = k[89:81];   c10 = k[98:90];   c11 = k[107:99];
            c12 = k[116:108]; c13 = k[125:117]; c14 = {7'd0, k[127:126]};
            calc_h0 = c0 ^ c1 ^ c2 ^ c3 ^ c4 ^ c5 ^ c6 ^ c7 ^
                      c8 ^ c9 ^ c10 ^ c11 ^ c12 ^ c13 ^ c14;
        end
    endfunction

    function [8:0] calc_h1;
        input [127:0] k;
        reg [8:0] c0,c1,c2,c3,c4,c5,c6,c7,c8,c9,c10,c11,c12,c13,c14;
        begin
            c0  = k[8:0];     c1  = k[17:9];    c2  = k[26:18];   c3  = k[35:27];
            c4  = k[44:36];   c5  = k[53:45];   c6  = k[62:54];   c7  = k[71:63];
            c8  = k[80:72];   c9  = k[89:81];   c10 = k[98:90];   c11 = k[107:99];
            c12 = k[116:108]; c13 = k[125:117]; c14 = {7'd0, k[127:126]};
            calc_h1 = 9'h15A ^ c0 ^
                      {c1[7:0],  c1[8]}   ^ {c2[6:0],  c2[8:7]} ^
                      {c3[5:0],  c3[8:6]} ^ {c4[4:0],  c4[8:5]} ^
                      {c5[3:0],  c5[8:4]} ^ {c6[2:0],  c6[8:3]} ^
                      {c7[1:0],  c7[8:2]} ^ {c8[0],    c8[8:1]} ^
                      c9 ^
                      {c10[7:0], c10[8]}  ^ {c11[6:0], c11[8:7]} ^
                      {c12[5:0], c12[8:6]}^ {c13[4:0], c13[8:5]} ^
                      {c14[3:0], c14[8:4]};
        end
    endfunction

    // Independent RFC 1071 16-bit IPv4 Header Checksum Calculator
    function [15:0] rfc1071_ipv4_csum;
        input [159:0] hdr; // 20 bytes big-endian, checksum bytes zeroed by function
        integer acc;
        integer idx;
        reg [15:0] w;
        begin
            acc = 0;
            for (idx = 0; idx < 10; idx = idx + 1) begin
                if (idx == 5) w = 16'd0;
                else w = hdr[159 - idx*16 -: 16];
                acc = acc + w;
            end
            while (acc > 65535) begin
                acc = (acc & 32'hFFFF) + (acc >> 16);
            end
            rfc1071_ipv4_csum = ~acc[15:0];
        end
    endfunction

    // Independent RFC 1071 16-bit IPv4 Header Checksum Verifier for any IHL (5..15, 20..60B)
    function rfc1071_verify_var;
        input [479:0] hdr; // up to 60 bytes big-endian at [479:479-ihl*32+1]
        input [3:0]   ihl;
        integer acc;
        integer idx;
        integer nhw;
        begin
            acc = 0;
            nhw = ihl * 2;
            for (idx = 0; idx < nhw; idx = idx + 1) begin
                acc = acc + hdr[479 - idx*16 -: 16];
            end
            while (acc > 65535) begin
                acc = (acc & 32'hFFFF) + (acc >> 16);
            end
            rfc1071_verify_var = (acc[15:0] == 16'hFFFF);
        end
    endfunction

    // ------------------------------------------------------------------------
    // Control-Plane Write / Read Helper Tasks
    // ------------------------------------------------------------------------
    task cfg_write_raw;
        input [2:0]  st;
        input [2:0]  tgt;
        input [8:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            cfg_we     = 1'b1;
            cfg_re     = 1'b0;
            cfg_stage  = st;
            cfg_target = tgt;
            cfg_addr   = addr;
            cfg_wdata  = data;
            @(posedge clk);
            @(negedge clk);
            cfg_we     = 1'b0;
        end
    endtask

    task cfg_stage_setup;
        input [2:0]   st;
        input         en;
        input         hash_over_tcam;
        input         drop_bypass;
        input         meter_use_phv;
        input [6:0]   def_act;
        input [3:0]   s0, s1, s2, s3;
        input [127:0] kmask;
        integer wi;
        begin
            cfg_write_raw(st, 3'd0, 9'd0, {5'd0, def_act, meter_use_phv, drop_bypass, hash_over_tcam, en});
            cfg_write_raw(st, 3'd0, 9'd1, {s3, s2, s1, s0});
            for (wi = 0; wi < 8; wi = wi + 1) begin
                cfg_write_raw(st, 3'd0, 9'd2 + wi[8:0], kmask[wi*16 +: 16]);
            end
        end
    endtask

    task cfg_hash_entry;
        input [2:0]   st;
        input         way; // 0 or 1
        input [127:0] key;
        input [6:0]   act_ptr;
        reg [8:0] idx;
        integer wi;
        begin
            idx = way ? calc_h1(key) : calc_h0(key);
            for (wi = 0; wi < 8; wi = wi + 1) begin
                cfg_write_raw(st, 3'd0, 9'd16 + wi[8:0], key[wi*16 +: 16]);
            end
            cfg_write_raw(st, way ? 3'd3 : 3'd2, idx, {8'd0, 1'b1, act_ptr});
        end
    endtask

    task cfg_tcam_entry;
        input [2:0]   st;
        input [5:0]   entry;
        input [127:0] val;
        input [127:0] mask;
        input [6:0]   act_ptr;
        integer wi;
        begin
            for (wi = 0; wi < 8; wi = wi + 1) begin
                cfg_write_raw(st, 3'd0, 9'd16 + wi[8:0], val[wi*16 +: 16]);
                cfg_write_raw(st, 3'd0, 9'd24 + wi[8:0], mask[wi*16 +: 16]);
            end
            cfg_write_raw(st, 3'd1, {3'd0, entry}, {8'd0, 1'b1, act_ptr});
        end
    endtask

    task cfg_act_slot;
        input [2:0]  st;
        input [6:0]  act_ptr;
        input [3:0]  slot;
        input [3:0]  op;
        input [3:0]  src_a;
        input [3:0]  src_b;
        input [3:0]  aux;
        input [31:0] imm;
        reg [47:0] inst;
        begin
            inst = {op, src_a, src_b, aux, imm};
            cfg_write_raw(st, 3'd0, 9'd16, inst[15:0]);
            cfg_write_raw(st, 3'd0, 9'd17, inst[31:16]);
            cfg_write_raw(st, 3'd0, 9'd18, inst[47:32]);
            cfg_write_raw(st, 3'd4, {2'd0, act_ptr}, {12'd0, slot});
        end
    endtask

    task cfg_meter;
        input [2:0]  st;
        input [7:0]  flow;
        input        en;
        input        drop_red;
        input        clr_cnt;
        input [15:0] cir;
        input [15:0] pir;
        input [23:0] cbs;
        input [23:0] pbs;
        reg [79:0] mpack;
        integer wi;
        begin
            mpack = {pbs, cbs, pir, cir};
            for (wi = 0; wi < 5; wi = wi + 1) begin
                cfg_write_raw(st, 3'd0, 9'd16 + wi[8:0], mpack[wi*16 +: 16]);
            end
            cfg_write_raw(st, 3'd5, {1'b0, flow}, {13'd0, clr_cnt, drop_red, en});
        end
    endtask

    task read_telem_byte;
        input  [4:0] byte_idx;
        output [7:0] val;
        begin
            @(negedge clk);
            cfg_we     = 1'b0;
            cfg_re     = 1'b1;
            cfg_target = 3'd7;
            cfg_addr   = {4'd0, byte_idx};
            @(posedge clk);
            @(negedge clk);
            cfg_re     = 1'b0;
            #1;
            val = cfg_rdata;
        end
    endtask

    task latch_stage_flow;
        input [2:0] st;
        input [7:0] flow;
        begin
            @(negedge clk);
            cfg_we     = 1'b0;
            cfg_re     = 1'b1;
            cfg_stage  = st;
            cfg_target = 3'd6;
            cfg_addr   = {1'b0, flow};
            @(posedge clk);
            @(negedge clk);
            cfg_re     = 1'b0;
            @(posedge clk); // latch completes on 2nd cycle
            @(negedge clk);
        end
    endtask

    task read_u32_telem;
        input  [4:0]  base_idx;
        output [31:0] val;
        reg [7:0] b0, b1, b2, b3;
        begin
            read_telem_byte(base_idx + 5'd0, b0);
            read_telem_byte(base_idx + 5'd1, b1);
            read_telem_byte(base_idx + 5'd2, b2);
            read_telem_byte(base_idx + 5'd3, b3);
            val = {b3, b2, b1, b0};
        end
    endtask

    task read_u24_telem;
        input  [4:0]  base_idx;
        output [23:0] val;
        reg [7:0] b0, b1, b2;
        begin
            read_telem_byte(base_idx + 5'd0, b0);
            read_telem_byte(base_idx + 5'd1, b1);
            read_telem_byte(base_idx + 5'd2, b2);
            val = {b2, b1, b0};
        end
    endtask

    // ------------------------------------------------------------------------
    // Packet Storage & Expected Golden Queue (up to 40 packets, 32 beats each)
    // ------------------------------------------------------------------------
    localparam MAX_PKTS  = 40;
    localparam MAX_BEATS = 32;

    reg [63:0] tx_in_beats   [0:MAX_PKTS-1][0:MAX_BEATS-1];
    integer    tx_in_nbeats  [0:MAX_PKTS-1];

    reg [63:0] exp_beats     [0:MAX_PKTS-1][0:MAX_BEATS-1];
    integer    exp_nbeats    [0:MAX_PKTS-1];
    reg [7:0]  exp_port      [0:MAX_PKTS-1];
    reg [1:0]  exp_color     [0:MAX_PKTS-1];
    reg        exp_is_ipv4   [0:MAX_PKTS-1];
    reg        exp_is_vlan   [0:MAX_PKTS-1];
    integer    exp_pkt_cnt;

    // Helper: Build a full Ethernet/(VLAN)/IPv4/(UDP/TCP)/(VXLAN)/Payload frame
    task build_frame;
        input integer pkt_idx;
        input integer nbeats;
        input [47:0]  dst_mac;
        input [47:0]  src_mac;
        input         has_vlan;
        input [15:0]  vlan_tci;
        input [15:0]  ethertype;
        input [5:0]   dscp;
        input [1:0]   ecn;
        input [15:0]  ip_id;
        input [7:0]   ttl;
        input [7:0]   proto;
        input [31:0]  src_ip;
        input [31:0]  dst_ip;
        input [15:0]  src_port;
        input [15:0]  dst_port;
        input [15:0]  udp_csum;
        input         has_vxlan;
        input [23:0]  vni;
        input [7:0]   pay_seed;
        input         to_expected;
        input integer exp_slot;
        reg [7:0]   bytes [0:255];
        integer     bi, off, total_bytes;
        reg [15:0]  ipv4_len, udp_len, csum;
        reg [159:0] ip_hdr;
        reg [63:0]  beat_w;
        begin
            total_bytes = nbeats * 8;
            for (bi = 0; bi < total_bytes; bi = bi + 1) begin
                bytes[bi] = pay_seed + bi[7:0];
            end

            // Ethernet Header (14B)
            bytes[0]  = dst_mac[47:40]; bytes[1]  = dst_mac[39:32];
            bytes[2]  = dst_mac[31:24]; bytes[3]  = dst_mac[23:16];
            bytes[4]  = dst_mac[15:8];  bytes[5]  = dst_mac[7:0];
            bytes[6]  = src_mac[47:40]; bytes[7]  = src_mac[39:32];
            bytes[8]  = src_mac[31:24]; bytes[9]  = src_mac[23:16];
            bytes[10] = src_mac[15:8];  bytes[11] = src_mac[7:0];

            if (has_vlan) begin
                bytes[12] = 8'h81; bytes[13] = 8'h00;
                bytes[14] = vlan_tci[15:8]; bytes[15] = vlan_tci[7:0];
                bytes[16] = ethertype[15:8]; bytes[17] = ethertype[7:0];
                off = 18;
            end else begin
                bytes[12] = ethertype[15:8]; bytes[13] = ethertype[7:0];
                off = 14;
            end

            if (ethertype == 16'h0800) begin
                ipv4_len = total_bytes[15:0] - off[15:0];
                ip_hdr = {
                    8'h45, {dscp, ecn}, ipv4_len,
                    ip_id, 16'h4000,
                    ttl, proto, 16'h0000,
                    src_ip,
                    dst_ip
                };
                csum = rfc1071_ipv4_csum(ip_hdr);
                ip_hdr[79:64] = csum;

                for (bi = 0; bi < 20; bi = bi + 1) begin
                    bytes[off + bi] = ip_hdr[159 - bi*8 -: 8];
                end
                off = off + 20;

                if (proto == 8'd17) begin
                    udp_len = ipv4_len - 16'd20;
                    bytes[off + 0] = src_port[15:8]; bytes[off + 1] = src_port[7:0];
                    bytes[off + 2] = dst_port[15:8]; bytes[off + 3] = dst_port[7:0];
                    bytes[off + 4] = udp_len[15:8];  bytes[off + 5] = udp_len[7:0];
                    bytes[off + 6] = udp_csum[15:8]; bytes[off + 7] = udp_csum[7:0];
                    off = off + 8;
                    if (has_vxlan) begin
                        bytes[off + 0] = 8'h08; bytes[off + 1] = 8'h00;
                        bytes[off + 2] = 8'h00; bytes[off + 3] = 8'h00;
                        bytes[off + 4] = vni[23:16]; bytes[off + 5] = vni[15:8];
                        bytes[off + 6] = vni[7:0];   bytes[off + 7] = 8'h00;
                    end
                end else if (proto == 8'd6) begin
                    bytes[off + 0] = src_port[15:8]; bytes[off + 1] = src_port[7:0];
                    bytes[off + 2] = dst_port[15:8]; bytes[off + 3] = dst_port[7:0];
                    bytes[off + 4] = 8'h11; bytes[off + 5] = 8'h22;
                    bytes[off + 6] = 8'h33; bytes[off + 7] = 8'h44;
                end
            end

            for (bi = 0; bi < nbeats; bi = bi + 1) begin
                beat_w = {
                    bytes[bi*8+0], bytes[bi*8+1], bytes[bi*8+2], bytes[bi*8+3],
                    bytes[bi*8+4], bytes[bi*8+5], bytes[bi*8+6], bytes[bi*8+7]
                };
                if (!to_expected) begin
                    tx_in_beats[pkt_idx][bi] = beat_w;
                end else begin
                    exp_beats[exp_slot][bi]  = beat_w;
                end
            end
            if (!to_expected) begin
                tx_in_nbeats[pkt_idx] = nbeats;
            end else begin
                exp_nbeats[exp_slot]  = nbeats;
                exp_is_ipv4[exp_slot] = (ethertype == 16'h0800);
                exp_is_vlan[exp_slot] = has_vlan;
            end
        end
    endtask

    // Helper: Build an Ethernet/(VLAN)/IPv4 frame with arbitrary IHL (5..15) and non-zero option bytes
    task build_ipv4_opts_frame;
        input integer pkt_idx;
        input integer nbeats;
        input [47:0]  dst_mac;
        input [47:0]  src_mac;
        input         has_vlan;
        input [15:0]  vlan_tci;
        input [3:0]   ihl;
        input [5:0]   dscp;
        input [1:0]   ecn;
        input [15:0]  ip_id;
        input [7:0]   ttl;
        input [7:0]   proto;
        input [31:0]  src_ip;
        input [31:0]  dst_ip;
        input [7:0]   opt_seed;
        input [7:0]   pay_seed;
        input         to_expected;
        input integer exp_slot;
        reg [7:0]   bytes [0:255];
        integer     bi, off, ip_off, opt_len, hdr_len, total_bytes, acc, hi;
        reg [15:0]  ipv4_len, csum, hw;
        reg [63:0]  beat_w;
        begin
            total_bytes = nbeats * 8;
            for (bi = 0; bi < total_bytes; bi = bi + 1) begin
                bytes[bi] = pay_seed + bi[7:0];
            end

            bytes[0]  = dst_mac[47:40]; bytes[1]  = dst_mac[39:32];
            bytes[2]  = dst_mac[31:24]; bytes[3]  = dst_mac[23:16];
            bytes[4]  = dst_mac[15:8];  bytes[5]  = dst_mac[7:0];
            bytes[6]  = src_mac[47:40]; bytes[7]  = src_mac[39:32];
            bytes[8]  = src_mac[31:24]; bytes[9]  = src_mac[23:16];
            bytes[10] = src_mac[15:8];  bytes[11] = src_mac[7:0];

            if (has_vlan) begin
                bytes[12] = 8'h81; bytes[13] = 8'h00;
                bytes[14] = vlan_tci[15:8]; bytes[15] = vlan_tci[7:0];
                bytes[16] = 8'h08; bytes[17] = 8'h00;
                ip_off = 18;
            end else begin
                bytes[12] = 8'h08; bytes[13] = 8'h00;
                ip_off = 14;
            end

            hdr_len  = ihl * 4;
            opt_len  = hdr_len - 20;
            ipv4_len = total_bytes[15:0] - ip_off[15:0];

            bytes[ip_off + 0]  = {4'h4, ihl};
            bytes[ip_off + 1]  = {dscp, ecn};
            bytes[ip_off + 2]  = ipv4_len[15:8];
            bytes[ip_off + 3]  = ipv4_len[7:0];
            bytes[ip_off + 4]  = ip_id[15:8];
            bytes[ip_off + 5]  = ip_id[7:0];
            bytes[ip_off + 6]  = 8'h40;
            bytes[ip_off + 7]  = 8'h00;
            bytes[ip_off + 8]  = ttl;
            bytes[ip_off + 9]  = proto;
            bytes[ip_off + 10] = 8'h00;
            bytes[ip_off + 11] = 8'h00;
            bytes[ip_off + 12] = src_ip[31:24];
            bytes[ip_off + 13] = src_ip[23:16];
            bytes[ip_off + 14] = src_ip[15:8];
            bytes[ip_off + 15] = src_ip[7:0];
            bytes[ip_off + 16] = dst_ip[31:24];
            bytes[ip_off + 17] = dst_ip[23:16];
            bytes[ip_off + 18] = dst_ip[15:8];
            bytes[ip_off + 19] = dst_ip[7:0];

            // Fill non-zero IPv4 option bytes (must be preserved verbatim & included in checksum)
            for (bi = 0; bi < opt_len; bi = bi + 1) begin
                bytes[ip_off + 20 + bi] = opt_seed ^ (bi[7:0] * 8'h1D + 8'h37);
            end

            // Independent RFC 791/1071 checksum over all ihl*2 halfwords (20..60 bytes)
            acc = 0;
            for (hi = 0; hi < ihl * 2; hi = hi + 1) begin
                hw  = {bytes[ip_off + hi*2], bytes[ip_off + hi*2 + 1]};
                acc = acc + hw;
            end
            while (acc > 65535) begin
                acc = (acc & 32'hFFFF) + (acc >> 16);
            end
            csum = ~acc[15:0];
            bytes[ip_off + 10] = csum[15:8];
            bytes[ip_off + 11] = csum[7:0];
            off = ip_off + hdr_len;

            for (bi = 0; bi < nbeats; bi = bi + 1) begin
                beat_w = {
                    bytes[bi*8+0], bytes[bi*8+1], bytes[bi*8+2], bytes[bi*8+3],
                    bytes[bi*8+4], bytes[bi*8+5], bytes[bi*8+6], bytes[bi*8+7]
                };
                if (!to_expected) begin
                    tx_in_beats[pkt_idx][bi] = beat_w;
                end else begin
                    exp_beats[exp_slot][bi]  = beat_w;
                end
            end
            if (!to_expected) begin
                tx_in_nbeats[pkt_idx] = nbeats;
            end else begin
                exp_nbeats[exp_slot]  = nbeats;
                exp_is_ipv4[exp_slot] = 1'b1;
                exp_is_vlan[exp_slot] = has_vlan;
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // Send a Packet over 64-bit AXI-Stream RX
    // ------------------------------------------------------------------------
    task send_packet;
        input integer pkt_idx;
        integer bi;
        begin
            for (bi = 0; bi < tx_in_nbeats[pkt_idx]; bi = bi + 1) begin
                @(negedge clk);
                rx_tvalid = 1'b1;
                rx_tdata  = tx_in_beats[pkt_idx][bi];
                rx_tlast  = (bi == tx_in_nbeats[pkt_idx] - 1);
                @(posedge clk);
                while (!rx_tready) begin
                    @(posedge clk);
                end
            end
            @(negedge clk);
            rx_tvalid = 1'b0;
            rx_tlast  = 1'b0;
            rx_tdata  = 64'd0;
        end
    endtask

    // Send two packets with ZERO idle cycles between them (for consecutive-cycle PHV forwarding)
    task send_pair_b2b;
        input integer pkt_a;
        input integer pkt_b;
        integer bi;
        begin
            for (bi = 0; bi < tx_in_nbeats[pkt_a]; bi = bi + 1) begin
                @(negedge clk);
                rx_tvalid = 1'b1;
                rx_tdata  = tx_in_beats[pkt_a][bi];
                rx_tlast  = (bi == tx_in_nbeats[pkt_a] - 1);
                @(posedge clk);
                while (!rx_tready) begin
                    @(posedge clk);
                end
            end
            for (bi = 0; bi < tx_in_nbeats[pkt_b]; bi = bi + 1) begin
                @(negedge clk);
                rx_tvalid = 1'b1;
                rx_tdata  = tx_in_beats[pkt_b][bi];
                rx_tlast  = (bi == tx_in_nbeats[pkt_b] - 1);
                @(posedge clk);
                while (!rx_tready) begin
                    @(posedge clk);
                end
            end
            @(negedge clk);
            rx_tvalid = 1'b0;
            rx_tlast  = 1'b0;
            rx_tdata  = 64'd0;
        end
    endtask

    // Pulse global meter tick N times
    task pulse_ticks;
        input integer n_ticks;
        integer ti;
        begin
            for (ti = 0; ti < n_ticks; ti = ti + 1) begin
                @(negedge clk);
                tick_pulse = 1'b1;
                @(posedge clk);
            end
            @(negedge clk);
            tick_pulse = 1'b0;
            repeat (2) @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------------------
    // Independent TX Output Checker (runs concurrently with RX stimulus)
    // ------------------------------------------------------------------------
    integer rx_checked_pkts;
    integer rx_checked_beats;
    integer cur_tx_beat;
    integer errors;
    reg [63:0] cap_hdr_beats [0:10];

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_checked_pkts  <= 0;
            rx_checked_beats <= 0;
            cur_tx_beat      <= 0;
            errors           <= 0;
        end else if (tx_tvalid && tx_tready) begin
            if (rx_checked_pkts >= exp_pkt_cnt) begin
                $display("FAIL: Unexpected extra TX packet #%0d!", rx_checked_pkts);
                errors <= errors + 1;
            end else begin
                if (cur_tx_beat < 11) cap_hdr_beats[cur_tx_beat] = tx_tdata;

                if (tx_tdata !== exp_beats[rx_checked_pkts][cur_tx_beat]) begin
                    $display("FAIL: Pkt %0d beat %0d data mismatch: got %016h exp %016h",
                             rx_checked_pkts, cur_tx_beat, tx_tdata,
                             exp_beats[rx_checked_pkts][cur_tx_beat]);
                    errors <= errors + 1;
                end
                if (tx_egress_port !== exp_port[rx_checked_pkts]) begin
                    $display("FAIL: Pkt %0d beat %0d egress_port mismatch: got %0d exp %0d",
                             rx_checked_pkts, cur_tx_beat, tx_egress_port,
                             exp_port[rx_checked_pkts]);
                    errors <= errors + 1;
                end
                if (tx_meter_color !== exp_color[rx_checked_pkts]) begin
                    $display("FAIL: Pkt %0d beat %0d meter_color mismatch: got %0d exp %0d",
                             rx_checked_pkts, cur_tx_beat, tx_meter_color,
                             exp_color[rx_checked_pkts]);
                    errors <= errors + 1;
                end
                if (tx_tlast !== (cur_tx_beat == exp_nbeats[rx_checked_pkts] - 1)) begin
                    $display("FAIL: Pkt %0d beat %0d tlast mismatch: got %0b exp %0b",
                             rx_checked_pkts, cur_tx_beat, tx_tlast,
                             (cur_tx_beat == exp_nbeats[rx_checked_pkts] - 1));
                    errors <= errors + 1;
                end

                rx_checked_beats <= rx_checked_beats + 1;

                if (tx_tlast) begin
                    // Independently verify RFC 1071 IPv4 checksum == 16'hFFFF over all IHL*4 wire header bytes
                    if (exp_is_ipv4[rx_checked_pkts]) begin : chk_rfc1071
                        reg [479:0] wire_ip_hdr;
                        reg [3:0]   wire_ihl;
                        if (exp_is_vlan[rx_checked_pkts]) begin
                            wire_ip_hdr = {
                                cap_hdr_beats[2][47:0],
                                cap_hdr_beats[3][63:0],
                                cap_hdr_beats[4][63:0],
                                cap_hdr_beats[5][63:0],
                                cap_hdr_beats[6][63:0],
                                cap_hdr_beats[7][63:0],
                                cap_hdr_beats[8][63:0],
                                cap_hdr_beats[9][63:16]
                            };
                        end else begin
                            wire_ip_hdr = {
                                cap_hdr_beats[1][15:0],
                                cap_hdr_beats[2][63:0],
                                cap_hdr_beats[3][63:0],
                                cap_hdr_beats[4][63:0],
                                cap_hdr_beats[5][63:0],
                                cap_hdr_beats[6][63:0],
                                cap_hdr_beats[7][63:0],
                                cap_hdr_beats[8][63:0],
                                cap_hdr_beats[9][63:48]
                            };
                        end
                        wire_ihl = wire_ip_hdr[475:472];
                        if (!rfc1071_verify_var(wire_ip_hdr, wire_ihl)) begin
                            $display("FAIL: Pkt %0d (IHL=%0d) failed independent RFC 1071 IPv4 checksum verification!",
                                     rx_checked_pkts, wire_ihl);
                            errors <= errors + 1;
                        end
                    end
                    rx_checked_pkts <= rx_checked_pkts + 1;
                    cur_tx_beat     <= 0;
                end else begin
                    cur_tx_beat <= cur_tx_beat + 1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Program All 8 RMT Stages & Construct 24 Test Packets + Golden Outputs
    // ------------------------------------------------------------------------
    task program_8stage_switch;
        begin
            // === STAGE 0: L2 MAC Exact-Match (2-Way Cuckoo Hash: Way 0 & Way 1) ===
            // Key = {PHV[3], PHV[1], PHV[0], PHV[0]} masked to dst_mac[47:0] in bits [79:32]
            cfg_stage_setup(3'd0, 1'b1, 1'b1, 1'b1, 1'b0, 7'd4,
                            4'd0, 4'd0, 4'd1, 4'd3,
                            {32'h00000000, 32'hFFFF0000, 32'hFFFFFFFF, 32'h00000000});
            // Action 1 (Router MAC 00:11:22:33:44:55 -> VRF 1, port 1)
            cfg_act_slot(3'd0, 7'd1, 4'd12, OP_SET_IMM,  4'd0,  4'd0, 4'd0, 32'h00000001);
            cfg_act_slot(3'd0, 7'd1, 4'd15, OP_SET_PORT, 4'd15, 4'd0, 4'd0, 32'd1);
            // Action 2 (Router MAC 00:11:22:33:44:66 -> VRF 2, port 2)
            cfg_act_slot(3'd0, 7'd2, 4'd12, OP_SET_IMM,  4'd0,  4'd0, 4'd0, 32'h00000002);
            cfg_act_slot(3'd0, 7'd2, 4'd15, OP_SET_PORT, 4'd15, 4'd0, 4'd0, 32'd2);
            // Action 3 (L2 Bridge MAC AA:BB:CC:DD:EE:01 -> VRF 0, port 10)
            cfg_act_slot(3'd0, 7'd3, 4'd12, OP_SET_IMM,  4'd0,  4'd0, 4'd0, 32'h00000000);
            cfg_act_slot(3'd0, 7'd3, 4'd15, OP_SET_PORT, 4'd15, 4'd0, 4'd0, 32'd10);
            // Action 4 (Default miss -> VRF 1, port 99)
            cfg_act_slot(3'd0, 7'd4, 4'd12, OP_SET_IMM,  4'd0,  4'd0, 4'd0, 32'h00000001);
            cfg_act_slot(3'd0, 7'd4, 4'd15, OP_SET_PORT, 4'd15, 4'd0, 4'd0, 32'd99);
            // Action 5 (Meter-forwarding test MAC 00:11:22:33:44:77 -> VRF 0, flow_id=12, port 50)
            cfg_act_slot(3'd0, 7'd5, 4'd12, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000000);
            cfg_act_slot(3'd0, 7'd5, 4'd15, OP_BYTE_MERGE, 4'd15, 4'd0, 4'b0101, 32'h000C0032);

            cfg_hash_entry(3'd0, 1'b0, {32'h0, 32'h44550000, 32'h00112233, 32'h0}, 7'd1); // Way 0
            cfg_hash_entry(3'd0, 1'b1, {32'h0, 32'h44660000, 32'h00112233, 32'h0}, 7'd2); // Way 1
            cfg_hash_entry(3'd0, 1'b0, {32'h0, 32'hEE010000, 32'hAABBCCDD, 32'h0}, 7'd3); // Way 0
            cfg_hash_entry(3'd0, 1'b0, {32'h0, 32'h44770000, 32'h00112233, 32'h0}, 7'd5); // Way 0

            // === STAGE 1: 802.1Q VLAN Routing & TCI Rewrite ===
            // Key = {PHV[15] (vlan_v bit 11), PHV[12] (VRF), PHV[3] (vid[11:0]), 0}
            cfg_stage_setup(3'd1, 1'b1, 1'b1, 1'b1, 1'b0, 7'd0,
                            4'd0, 4'd3, 4'd12, 4'd15,
                            {32'h00000800, 32'hFFFFFFFF, 32'h00000FFF, 32'h00000000});
            // Action 1 (VID=100, VRF=1 -> VRF=16, rewrite VLAN TCI -> 16'h20C8 (PCP=1, VID=200))
            cfg_act_slot(3'd1, 7'd1, 4'd12, OP_SET_IMM,    4'd0, 4'd0, 4'd0,    32'h00000010);
            cfg_act_slot(3'd1, 7'd1, 4'd3,  OP_BYTE_MERGE, 4'd3, 4'd0, 4'b0011, 32'h000020C8);
            // Action 2 (VID=200, VRF=2 -> VRF=32, NH hint = 2)
            cfg_act_slot(3'd1, 7'd2, 4'd12, OP_SET_IMM,    4'd0, 4'd0, 4'd0,    32'h00000020);
            cfg_act_slot(3'd1, 7'd2, 4'd13, OP_SET_IMM,    4'd0, 4'd0, 4'd0,    32'h00000002);

            cfg_hash_entry(3'd1, 1'b0, {32'h00000800, 32'h00000001, 32'h00000064, 32'h0}, 7'd1);
            cfg_tcam_entry(3'd1, 6'd0,
                           {32'h00000800, 32'h00000002, 32'h000000C8, 32'h0},
                           {32'h00000800, 32'hFFFFFFFF, 32'h00000FFF, 32'h0}, 7'd2);

            // === STAGE 2: IPv4 LPM TCAM Routing (/32, /24, /16, /0 across TCAM groups) ===
            // Key = {PHV[15] (ipv4_v bit 12), PHV[12] (VRF), PHV[8] (dst_ip), 0}
            cfg_stage_setup(3'd2, 1'b1, 1'b0, 1'b1, 1'b0, 7'd0,
                            4'd0, 4'd8, 4'd12, 4'd15,
                            {32'h00001000, 32'hFFFFFFFF, 32'hFFFFFFFF, 32'h00000000});
            // Action 1 (/32 10.1.2.3 VRF 1 -> port 20, dmac 66:55:44:33:22:01, NH 1)
            cfg_act_slot(3'd2, 7'd1, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd1, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22010000);
            cfg_act_slot(3'd2, 7'd1, 4'd13, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000001);
            cfg_act_slot(3'd2, 7'd1, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd20);
            // Action 2 (/24 10.1.2.0/24 VRF 1 -> port 21, dmac 66:55:44:33:22:02, NH 2)
            cfg_act_slot(3'd2, 7'd2, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd2, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22020000);
            cfg_act_slot(3'd2, 7'd2, 4'd13, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000002);
            cfg_act_slot(3'd2, 7'd2, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd21);
            // Action 3 (/16 172.16.0.0/16 VRF 16 -> port 22, dmac 66:55:44:33:22:03, NH 3)
            cfg_act_slot(3'd2, 7'd3, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd3, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22030000);
            cfg_act_slot(3'd2, 7'd3, 4'd13, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000003);
            cfg_act_slot(3'd2, 7'd3, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd22);
            // Action 4 (/16 192.168.0.0/16 VRF 32 -> port 23, dmac 66:55:44:33:22:04, NH 4)
            cfg_act_slot(3'd2, 7'd4, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd4, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22040000);
            cfg_act_slot(3'd2, 7'd4, 4'd13, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000004);
            cfg_act_slot(3'd2, 7'd4, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd23);
            // Action 5 (/0 default route -> port 30, dmac 66:55:44:33:22:FF, NH 5)
            cfg_act_slot(3'd2, 7'd5, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd5, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22FF0000);
            cfg_act_slot(3'd2, 7'd5, 4'd13, OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h00000005);
            cfg_act_slot(3'd2, 7'd5, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd30);
            // Action 6 (Group 2 slot 1: /32 10.77.5.1 -> port 25, dmac ...:25)
            cfg_act_slot(3'd2, 7'd6, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd6, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22250000);
            cfg_act_slot(3'd2, 7'd6, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd25);
            // Action 7 (Group 2 slot 2: /24 10.77.5.0/24 -> port 26, dmac ...:26)
            cfg_act_slot(3'd2, 7'd7, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd7, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22260000);
            cfg_act_slot(3'd2, 7'd7, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd26);
            // Action 8 (Group 4 slot 3: /16 10.77.0.0/16 -> port 27, dmac ...:27)
            cfg_act_slot(3'd2, 7'd8, 4'd0,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'h66554433);
            cfg_act_slot(3'd2, 7'd8, 4'd1,  OP_BYTE_MERGE, 4'd1,  4'd0, 4'b1100, 32'h22270000);
            cfg_act_slot(3'd2, 7'd8, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,    32'd27);

            cfg_tcam_entry(3'd2, 6'd2,
                           {32'h00001000, 32'h00000001, 32'h0A010203, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFFFFFF, 32'h0}, 7'd1);
            cfg_tcam_entry(3'd2, 6'd5,
                           {32'h00001000, 32'h00000001, 32'h0A010200, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFFFF00, 32'h0}, 7'd2);
            cfg_tcam_entry(3'd2, 6'd12,
                           {32'h00001000, 32'h00000010, 32'hAC100000, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFF0000, 32'h0}, 7'd3);
            // Overlapping rules across Group 2 (entries 17,18), Group 4 (entry 35), Group 7 (entry 60)
            cfg_tcam_entry(3'd2, 6'd17,
                           {32'h00001000, 32'h00000001, 32'h0A4D0501, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFFFFFF, 32'h0}, 7'd6);
            cfg_tcam_entry(3'd2, 6'd18,
                           {32'h00001000, 32'h00000001, 32'h0A4D0500, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFFFF00, 32'h0}, 7'd7);
            cfg_tcam_entry(3'd2, 6'd28,
                           {32'h00001000, 32'h00000020, 32'hC0A80000, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFF0000, 32'h0}, 7'd4);
            cfg_tcam_entry(3'd2, 6'd35,
                           {32'h00001000, 32'h00000001, 32'h0A4D0000, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'hFFFF0000, 32'h0}, 7'd8);
            cfg_tcam_entry(3'd2, 6'd60,
                           {32'h00001000, 32'h00000001, 32'h00000000, 32'h0},
                           {32'h00001000, 32'hFFFFFFFF, 32'h00000000, 32'h0}, 7'd5);

            // === STAGE 3: 5-Tuple Ternary ACL Drop Table ===
            // Key = {PHV[9] (ports), PHV[6] (proto), PHV[8] (dst_ip), PHV[7] (src_ip)}
            cfg_stage_setup(3'd3, 1'b1, 1'b0, 1'b1, 1'b0, 7'd0,
                            4'd7, 4'd8, 4'd6, 4'd9,
                            {32'hFFFFFFFF, 32'h00FF0000, 32'hFFFFFFFF, 32'hFFFFFFFF});
            // Action 1: Unconditional ACL drop
            cfg_act_slot(3'd3, 7'd1, 4'd15, OP_MARK_DROP, 4'd15, 4'd0, 4'd0, 32'd0);

            // Entry 0: Drop TCP dst_port == 23 (Telnet)
            cfg_tcam_entry(3'd3, 6'd0,
                           {32'h00000017, 32'h00060000, 32'h0, 32'h0},
                           {32'h0000FFFF, 32'h00FF0000, 32'h0, 32'h0}, 7'd1);
            // Entry 10: Drop src_ip in 198.51.100.0/24
            cfg_tcam_entry(3'd3, 6'd10,
                           {32'h0, 32'h0, 32'h0, 32'hC6336400},
                           {32'h0, 32'h0, 32'h0, 32'hFFFFFF00}, 7'd1);
            // Entry 33: Drop UDP dst_port == 6666 (0x1A0A)
            cfg_tcam_entry(3'd3, 6'd33,
                           {32'h00001A0A, 32'h00110000, 32'h0, 32'h0},
                           {32'h0000FFFF, 32'h00FF0000, 32'h0, 32'h0}, 7'd1);

            // === STAGE 4: SNAT SrcIP/Port Rewrite + TTL Decrement & Expiry Drop ===
            // Key = {PHV[15] (ipv4_v), PHV[6] (proto), PHV[9] (src_port), PHV[7] (src_ip)}
            cfg_stage_setup(3'd4, 1'b1, 1'b1, 1'b1, 1'b0, 7'd0,
                            4'd7, 4'd9, 4'd6, 4'd15,
                            {32'h00001000, 32'h00FF0000, 32'hFFFF0000, 32'hFFFFFFFF});
            // Action 1: UDP SNAT (10.0.0.50:5000 -> 203.0.113.10:40000), zero UDP csum, dec TTL, drop if TTL<=1
            cfg_act_slot(3'd4, 7'd1, 4'd7,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'hCB00710A);
            cfg_act_slot(3'd4, 7'd1, 4'd9,  OP_BYTE_MERGE, 4'd9,  4'd0, 4'b1100, 32'h9C400000);
            cfg_act_slot(3'd4, 7'd1, 4'd10, OP_AND_MASK,   4'd10, 4'd0, 4'd0,    32'hFFFF0000);
            cfg_act_slot(3'd4, 7'd1, 4'd6,  OP_DEC_TTL,    4'd6,  4'd0, 4'd0,    32'd0);
            cfg_act_slot(3'd4, 7'd1, 4'd15, OP_MARK_DROP,  4'd15, 4'd6, 4'b0001, 32'd0);
            // Action 2: TCP SNAT (10.0.0.0/24 -> 203.0.113.20), dec TTL, drop if TTL<=1
            cfg_act_slot(3'd4, 7'd2, 4'd7,  OP_SET_IMM,    4'd0,  4'd0, 4'd0,    32'hCB007114);
            cfg_act_slot(3'd4, 7'd2, 4'd6,  OP_DEC_TTL,    4'd6,  4'd0, 4'd0,    32'd0);
            cfg_act_slot(3'd4, 7'd2, 4'd15, OP_MARK_DROP,  4'd15, 4'd6, 4'b0001, 32'd0);
            // Action 3: General IPv4 dec TTL, drop if TTL<=1
            cfg_act_slot(3'd4, 7'd3, 4'd6,  OP_DEC_TTL,    4'd6,  4'd0, 4'd0,    32'd0);
            cfg_act_slot(3'd4, 7'd3, 4'd15, OP_MARK_DROP,  4'd15, 4'd6, 4'b0001, 32'd0);

            // Exact Hash (Way 0): 10.0.0.50 (0A000032), UDP (11), src_port=5000 (1388), ipv4_v=1
            cfg_hash_entry(3'd4, 1'b0, {32'h00001000, 32'h00110000, 32'h13880000, 32'h0A000032}, 7'd1);
            // TCAM Entry 0: 10.0.0.0/24, TCP (06), any src_port, ipv4_v=1
            cfg_tcam_entry(3'd4, 6'd0,
                           {32'h00001000, 32'h00060000, 32'h00000000, 32'h0A000000},
                           {32'h00001000, 32'h00FF0000, 32'h00000000, 32'hFFFFFF00}, 7'd2);
            // TCAM Entry 63: Any IPv4 packet -> TTL decrement
            cfg_tcam_entry(3'd4, 6'd63,
                           {32'h00001000, 32'h0, 32'h0, 32'h0},
                           {32'h00001000, 32'h0, 32'h0, 32'h0}, 7'd3);

            // === STAGE 5: DSCP QoS Traffic Class Marking ===
            // Key = {PHV[15] (ipv4_v|vxlan_v), PHV[6] (proto), PHV[9] (dst_port), 0}
            cfg_stage_setup(3'd5, 1'b1, 1'b0, 1'b1, 1'b0, 7'd0,
                            4'd0, 4'd9, 4'd6, 4'd15,
                            {32'h00005000, 32'h00FF0000, 32'h0000FFFF, 32'h00000000});
            // Action 1: VXLAN -> EF DSCP = 46
            cfg_act_slot(3'd5, 7'd1, 4'd4, OP_SET_DSCP, 4'd4, 4'd0, 4'd0, 32'd46);
            // Action 2: HTTPS -> AF41 DSCP = 34
            cfg_act_slot(3'd5, 7'd2, 4'd4, OP_SET_DSCP, 4'd4, 4'd0, 4'd0, 32'd34);
            // Action 3: DNS -> CS3 DSCP = 24
            cfg_act_slot(3'd5, 7'd3, 4'd4, OP_SET_DSCP, 4'd4, 4'd0, 4'd0, 32'd24);

            cfg_tcam_entry(3'd5, 6'd0,
                           {32'h00005000, 32'h0, 32'h0, 32'h0},
                           {32'h00005000, 32'h0, 32'h0, 32'h0}, 7'd1);
            cfg_tcam_entry(3'd5, 6'd1,
                           {32'h00001000, 32'h00060000, 32'h000001BB, 32'h0},
                           {32'h00001000, 32'h00FF0000, 32'h0000FFFF, 32'h0}, 7'd2);
            cfg_tcam_entry(3'd5, 6'd2,
                           {32'h00001000, 32'h00110000, 32'h00000035, 32'h0},
                           {32'h00001000, 32'h00FF0000, 32'h0000FFFF, 32'h0}, 7'd3);

            // === STAGE 6: Stateful RFC 2698 trTCM Rate-Limiting Meter ===
            // meter_use_phv_flow = 1 (PHV[15][23:16] indexes meter/counter BRAM)
            cfg_stage_setup(3'd6, 1'b1, 1'b0, 1'b1, 1'b1, 7'd0,
                            4'd7, 4'd8, 4'd13, 4'd15,
                            {32'h00001000, 32'h00000000, 32'h00000000, 32'hFFFFFFFF});
            // Action 1: Assign meter_flow_id = 10 into PHV[15][23:16]
            cfg_act_slot(3'd6, 7'd1, 4'd15, OP_BYTE_MERGE, 4'd15, 4'd0, 4'b0100, 32'h000A0000);
            // Action 2: Assign meter_flow_id = 11 into PHV[15][23:16]
            cfg_act_slot(3'd6, 7'd2, 4'd15, OP_BYTE_MERGE, 4'd15, 4'd0, 4'b0100, 32'h000B0000);
            // Action 3: Assign meter_flow_id = 13 into PHV[15][23:16] (low-rate >64-tick test)
            cfg_act_slot(3'd6, 7'd3, 4'd15, OP_BYTE_MERGE, 4'd15, 4'd0, 4'b0100, 32'h000D0000);

            cfg_tcam_entry(3'd6, 6'd0,
                           {32'h00001000, 32'h0, 32'h0, 32'h0A630001}, // 10.99.0.1
                           {32'h00001000, 32'h0, 32'h0, 32'hFFFFFFFF}, 7'd1);
            cfg_tcam_entry(3'd6, 6'd1,
                           {32'h00001000, 32'h0, 32'h0, 32'h0A630002}, // 10.99.0.2
                           {32'h00001000, 32'h0, 32'h0, 32'hFFFFFFFF}, 7'd2);
            cfg_tcam_entry(3'd6, 6'd2,
                           {32'h00001000, 32'h0, 32'h0, 32'h0A630003}, // 10.99.0.3
                           {32'h00001000, 32'h0, 32'h0, 32'hFFFFFFFF}, 7'd3);

            // Flow 10: CBS=256, PBS=512, CIR=64/tick, PIR=128/tick, drop_on_red=1
            cfg_meter(3'd6, 8'd10, 1'b1, 1'b1, 1'b1, 16'd64, 16'd128, 24'd256, 24'd512);
            // Flow 11: CBS=128, PBS=256, CIR=0, PIR=0, drop_on_red=0 (remark-only Red!)
            cfg_meter(3'd6, 8'd11, 1'b1, 1'b0, 1'b1, 16'd0,  16'd0,   24'd128, 24'd256);
            // Flow 12: CBS=64, PBS=64, CIR=0, PIR=0, drop_on_red=0 (back-to-back forwarding test)
            cfg_meter(3'd6, 8'd12, 1'b1, 1'b0, 1'b1, 16'd0,  16'd0,   24'd64,  24'd64);
            // Flow 13: CBS=256, PBS=512, CIR=1/tick, PIR=2/tick, drop_on_red=0 (low-rate >64-tick test)
            cfg_meter(3'd6, 8'd13, 1'b1, 1'b0, 1'b1, 16'd1,  16'd2,   24'd256, 24'd512);

            // === STAGE 7: Egress VXLAN VNI Translation & QoS Port Tagging ===
            // Key = {PHV[15] (vxlan_v, color, port), PHV[11] (vni), 0, 0}
            cfg_stage_setup(3'd7, 1'b1, 1'b0, 1'b1, 1'b0, 7'd0,
                            4'd0, 4'd0, 4'd11, 4'd15,
                            {32'h000043FF, 32'h00FFFFFF, 32'h00000000, 32'h00000000});
            // Action 1: VNI 0x001234 -> 0x00ABCD, port 42
            cfg_act_slot(3'd7, 7'd1, 4'd11, OP_BYTE_MERGE, 4'd11, 4'd0, 4'b0111, 32'h0000ABCD);
            cfg_act_slot(3'd7, 7'd1, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,   32'd42);
            // Action 2: VNI 0x005678 -> 0x00BEEF, port 43
            cfg_act_slot(3'd7, 7'd2, 4'd11, OP_BYTE_MERGE, 4'd11, 4'd0, 4'b0111, 32'h0000BEEF);
            cfg_act_slot(3'd7, 7'd2, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,   32'd43);
            // Action 3: Yellow metered packet -> QoS queue port 88
            cfg_act_slot(3'd7, 7'd3, 4'd15, OP_SET_PORT,   4'd15, 4'd0, 4'd0,   32'd88);

            cfg_tcam_entry(3'd7, 6'd0,
                           {32'h00004000, 32'h00001234, 32'h0, 32'h0},
                           {32'h00004000, 32'h00FFFFFF, 32'h0, 32'h0}, 7'd1);
            cfg_tcam_entry(3'd7, 6'd1,
                           {32'h00004000, 32'h00005678, 32'h0, 32'h0},
                           {32'h00004000, 32'h00FFFFFF, 32'h0, 32'h0}, 7'd2);
            cfg_tcam_entry(3'd7, 6'd2,
                           {32'h00000100, 32'h0, 32'h0, 32'h0},
                           {32'h00000300, 32'h0, 32'h0, 32'h0}, 7'd3);
        end
    endtask

    task prepare_24_packets;
        integer eidx;
        begin
            eidx = 0;

            // Pkt 0: Non-VLAN Eth+IPv4+UDP (64B) -> /32 route + UDP SNAT + TTL dec + DNS DSCP=24
            build_frame(0, 8, 48'h001122334455, 48'h123456789ABC, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd1, 16'h1000, 8'd64, 8'd17, 32'h0A000032, 32'h0A010203,
                        16'd5000, 16'd53, 16'hABCD, 1'b0, 24'd0, 8'h10, 1'b0, 0);
            build_frame(0, 8, 48'h665544332201, 48'h123456789ABC, 1'b0, 16'h0, 16'h0800,
                        6'd24, 2'd1, 16'h1000, 8'd63, 8'd17, 32'hCB00710A, 32'h0A010203,
                        16'd40000, 16'd53, 16'h0000, 1'b0, 24'd0, 8'h10, 1'b1, eidx);
            exp_port[eidx] = 8'd20; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 1: Non-VLAN Eth+IPv4+TCP (72B) -> /24 route + TCP SNAT + TTL dec + HTTPS DSCP=34
            build_frame(1, 9, 48'h001122334455, 48'h223344556677, 1'b0, 16'h0, 16'h0800,
                        6'd8, 2'd2, 16'h1001, 8'd128, 8'd6, 32'h0A00004D, 32'h0A010263,
                        16'd54321, 16'd443, 16'h0, 1'b0, 24'd0, 8'h20, 1'b0, 0);
            build_frame(1, 9, 48'h665544332202, 48'h223344556677, 1'b0, 16'h0, 16'h0800,
                        6'd34, 2'd2, 16'h1001, 8'd127, 8'd6, 32'hCB007114, 32'h0A010263,
                        16'd54321, 16'd443, 16'h0, 1'b0, 24'd0, 8'h20, 1'b1, eidx);
            exp_port[eidx] = 8'd21; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 2: 802.1Q VLAN (VID=100) + IPv4 + TCP HTTPS (80B) -> VLAN rewrite 0x20C8 + VRF 16 /16 + DSCP=34
            build_frame(2, 10, 48'h001122334455, 48'h334455667788, 1'b1, 16'h0064, 16'h0800,
                        6'd0, 2'd0, 16'h1002, 8'd40, 8'd6, 32'h0A050505, 32'hAC100509,
                        16'd12345, 16'd443, 16'h0, 1'b0, 24'd0, 8'h30, 1'b0, 0);
            build_frame(2, 10, 48'h665544332203, 48'h334455667788, 1'b1, 16'h20C8, 16'h0800,
                        6'd34, 2'd0, 16'h1002, 8'd39, 8'd6, 32'h0A050505, 32'hAC100509,
                        16'd12345, 16'd443, 16'h0, 1'b0, 24'd0, 8'h30, 1'b1, eidx);
            exp_port[eidx] = 8'd22; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 3: 802.1Q VLAN (VID=200) + IPv4 + UDP (80B) -> Stage 0 Way 1 MAC + Stage 1 TCAM VRF 32 + /16
            build_frame(3, 10, 48'h001122334466, 48'h445566778899, 1'b1, 16'h40C8, 16'h0800,
                        6'd12, 2'd0, 16'h1003, 8'd55, 8'd17, 32'h0A060606, 32'hC0A82A07,
                        16'd8080, 16'd9090, 16'h1234, 1'b0, 24'd0, 8'h40, 1'b0, 0);
            build_frame(3, 10, 48'h665544332204, 48'h445566778899, 1'b1, 16'h40C8, 16'h0800,
                        6'd12, 2'd0, 16'h1003, 8'd54, 8'd17, 32'h0A060606, 32'hC0A82A07,
                        16'd8080, 16'd9090, 16'h1234, 1'b0, 24'd0, 8'h40, 1'b1, eidx);
            exp_port[eidx] = 8'd23; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 4: ACL Drop #1 (TCP Telnet dst_port=23)
            build_frame(4, 8, 48'h001122334455, 48'h5566778899AA, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h1004, 8'd64, 8'd6, 32'h0A010101, 32'h0A010203,
                        16'd41111, 16'd23, 16'h0, 1'b0, 24'd0, 8'h50, 1'b0, 0);

            // Pkt 5: ACL Drop #2 (blocked src subnet 198.51.100.42)
            build_frame(5, 9, 48'h001122334455, 48'h66778899AABB, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h1005, 8'd64, 8'd17, 32'hC633642A, 32'h0A010203,
                        16'd3333, 16'd53, 16'h55AA, 1'b0, 24'd0, 8'h55, 1'b0, 0);

            // Pkt 6: ACL Drop #3 (UDP dst_port=6666)
            build_frame(6, 8, 48'h001122334455, 48'h778899AABBCC, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h1006, 8'd64, 8'd17, 32'h0A020202, 32'h08080808,
                        16'd4444, 16'd6666, 16'h7788, 1'b0, 24'd0, 8'h60, 1'b0, 0);

            // Pkt 7: TTL Expiry Drop (TTL == 1 -> Stage 4 conditional MARK_DROP)
            build_frame(7, 8, 48'h001122334455, 48'h8899AABBCCDD, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h1007, 8'd1, 8'd17, 32'h0A030303, 32'h08080404,
                        16'd7000, 16'd53, 16'h99AA, 1'b0, 24'd0, 8'h65, 1'b0, 0);

            // Pkt 8: Non-VLAN VXLAN (96B, VNI=0x001234 -> 0x00ABCD, EF DSCP=46, port 42)
            build_frame(8, 12, 48'h001122334455, 48'h99AABBCCDDEE, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd3, 16'h1008, 8'd32, 8'd17, 32'h0A070707, 32'h0B0B0B0B,
                        16'd55123, 16'd4789, 16'h0000, 1'b1, 24'h001234, 8'h70, 1'b0, 0);
            build_frame(8, 12, 48'h6655443322FF, 48'h99AABBCCDDEE, 1'b0, 16'h0, 16'h0800,
                        6'd46, 2'd3, 16'h1008, 8'd31, 8'd17, 32'h0A070707, 32'h0B0B0B0B,
                        16'd55123, 16'd4789, 16'h0000, 1'b1, 24'h00ABCD, 8'h70, 1'b1, eidx);
            exp_port[eidx] = 8'd42; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 9: VLAN (VID=100) + VXLAN (104B, VNI=0x005678 -> 0x00BEEF, TCI->0x20C8, EF DSCP=46, port 43)
            build_frame(9, 13, 48'h001122334455, 48'hAABBCCDDEEFF, 1'b1, 16'h0064, 16'h0800,
                        6'd4, 2'd0, 16'h1009, 8'd48, 8'd17, 32'h0A080808, 32'hAC101122,
                        16'd60000, 16'd4789, 16'h0000, 1'b1, 24'h005678, 8'h80, 1'b0, 0);
            build_frame(9, 13, 48'h665544332203, 48'hAABBCCDDEEFF, 1'b1, 16'h20C8, 16'h0800,
                        6'd46, 2'd0, 16'h1009, 8'd47, 8'd17, 32'h0A080808, 32'hAC101122,
                        16'd60000, 16'd4789, 16'h0000, 1'b1, 24'h00BEEF, 8'h80, 1'b1, eidx);
            exp_port[eidx] = 8'd43; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 10: Non-IPv4 L2 ARP Bridge (64B, ethertype 0x0806, port 10)
            build_frame(10, 8, 48'hAABBCCDDEE01, 48'h112233445566, 1'b0, 16'h0, 16'h0806,
                        6'd0, 2'd0, 16'h0, 8'd0, 8'd0, 32'h0, 32'h0,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'h90, 1'b0, 0);
            build_frame(10, 8, 48'hAABBCCDDEE01, 48'h112233445566, 1'b0, 16'h0, 16'h0806,
                        6'd0, 2'd0, 16'h0, 8'd0, 8'd0, 32'h0, 32'h0,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'h90, 1'b1, eidx);
            exp_port[eidx] = 8'd10; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 11: Non-VLAN IPv4 ICMP (proto=1, no L4, 72B) -> /0 default route (port 30), TTL-1
            build_frame(11, 9, 48'h001122334455, 48'h223311445566, 1'b0, 16'h0, 16'h0800,
                        6'd10, 2'd0, 16'h100B, 8'd20, 8'd1, 32'h0A090909, 32'h01010101,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hA0, 1'b0, 0);
            build_frame(11, 9, 48'h6655443322FF, 48'h223311445566, 1'b0, 16'h0, 16'h0800,
                        6'd10, 2'd0, 16'h100B, 8'd19, 8'd1, 32'h0A090909, 32'h01010101,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hA0, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkts 12..17: 6 back-to-back 128B (16-beat) packets on trTCM Flow 10 (10.99.0.1)
            // CBS=256, PBS=512, drop_on_red=1:
            //   Pkt 12: Green  (Tc 256->128, Tp 512->384), port 30
            //   Pkt 13: Green  (Tc 128->0,   Tp 384->256), port 30
            //   Pkt 14: Yellow (Tc 0,        Tp 256->128), Stage 7 -> port 88
            //   Pkt 15: Yellow (Tc 0,        Tp 128->0),   Stage 7 -> port 88
            //   Pkt 16: Red    (Tp 0 < 128) -> DROPPED
            //   Pkt 17: Red    (Tp 0 < 128) -> DROPPED
            build_frame(12, 16, 48'h001122334455, 48'h010203040501, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2000, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9001, 16'd8000, 16'h1111, 1'b0, 24'd0, 8'hB0, 1'b0, 0);
            build_frame(12, 16, 48'h6655443322FF, 48'h010203040501, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2000, 8'd63, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9001, 16'd8000, 16'h1111, 1'b0, 24'd0, 8'hB0, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(13, 16, 48'h001122334455, 48'h010203040502, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2001, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9002, 16'd8000, 16'h2222, 1'b0, 24'd0, 8'hB1, 1'b0, 0);
            build_frame(13, 16, 48'h6655443322FF, 48'h010203040502, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2001, 8'd63, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9002, 16'd8000, 16'h2222, 1'b0, 24'd0, 8'hB1, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(14, 16, 48'h001122334455, 48'h010203040503, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2002, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9003, 16'd8000, 16'h3333, 1'b0, 24'd0, 8'hB2, 1'b0, 0);
            build_frame(14, 16, 48'h6655443322FF, 48'h010203040503, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2002, 8'd63, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9003, 16'd8000, 16'h3333, 1'b0, 24'd0, 8'hB2, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(15, 16, 48'h001122334455, 48'h010203040504, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2003, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9004, 16'd8000, 16'h4444, 1'b0, 24'd0, 8'hB3, 1'b0, 0);
            build_frame(15, 16, 48'h6655443322FF, 48'h010203040504, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2003, 8'd63, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9004, 16'd8000, 16'h4444, 1'b0, 24'd0, 8'hB3, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(16, 16, 48'h001122334455, 48'h010203040505, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2004, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9005, 16'd8000, 16'h5555, 1'b0, 24'd0, 8'hB4, 1'b0, 0);

            build_frame(17, 16, 48'h001122334455, 48'h010203040506, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2005, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9006, 16'd8000, 16'h6666, 1'b0, 24'd0, 8'hB5, 1'b0, 0);

            // Pkt 18: After 2 tick_pulses (Tc: 0->128, Tp: 0->256), Flow 10 recovers to Green!
            build_frame(18, 16, 48'h001122334455, 48'h010203040507, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2006, 8'd64, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9007, 16'd8000, 16'h7777, 1'b0, 24'd0, 8'hB6, 1'b0, 0);
            build_frame(18, 16, 48'h6655443322FF, 48'h010203040507, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h2006, 8'd63, 8'd17, 32'h0A630001, 32'h08080808,
                        16'd9007, 16'd8000, 16'h7777, 1'b0, 24'd0, 8'hB6, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkts 19..21: Flow 11 (10.99.0.2, CBS=128, PBS=256, drop_on_red=0 remark-only)
            //   Pkt 19: Green (0), port 30
            //   Pkt 20: Yellow (1), Stage 7 -> port 88
            //   Pkt 21: Red (2), forwarded (NOT dropped!), port 30
            build_frame(19, 16, 48'h001122334455, 48'h020304050601, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3000, 8'd64, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9101, 16'd8000, 16'h8888, 1'b0, 24'd0, 8'hC0, 1'b0, 0);
            build_frame(19, 16, 48'h6655443322FF, 48'h020304050601, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3000, 8'd63, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9101, 16'd8000, 16'h8888, 1'b0, 24'd0, 8'hC0, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(20, 16, 48'h001122334455, 48'h020304050602, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3001, 8'd64, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9102, 16'd8000, 16'h9999, 1'b0, 24'd0, 8'hC1, 1'b0, 0);
            build_frame(20, 16, 48'h6655443322FF, 48'h020304050602, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3001, 8'd63, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9102, 16'd8000, 16'h9999, 1'b0, 24'd0, 8'hC1, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(21, 16, 48'h001122334455, 48'h020304050603, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3002, 8'd64, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9103, 16'd8000, 16'hAAAA, 1'b0, 24'd0, 8'hC2, 1'b0, 0);
            build_frame(21, 16, 48'h6655443322FF, 48'h020304050603, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h3002, 8'd63, 8'd17, 32'h0A630002, 32'h08080808,
                        16'd9103, 16'd8000, 16'hAAAA, 1'b0, 24'd0, 8'hC2, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd2; eidx = eidx + 1;

            // Pkt 22: Large 256B (32-beat) VLAN + IPv4 + VXLAN under heavy tx_tready backpressure
            build_frame(22, 32, 48'h001122334455, 48'hDEADBEEF0001, 1'b1, 16'h0064, 16'h0800,
                        6'd0, 2'd0, 16'h4000, 8'd99, 8'd17, 32'h0A101010, 32'hAC102233,
                        16'd50505, 16'd4789, 16'h0000, 1'b1, 24'h001234, 8'hD0, 1'b0, 0);
            build_frame(22, 32, 48'h665544332203, 48'hDEADBEEF0001, 1'b1, 16'h20C8, 16'h0800,
                        6'd46, 2'd0, 16'h4000, 8'd98, 8'd17, 32'h0A101010, 32'hAC102233,
                        16'd50505, 16'd4789, 16'h0000, 1'b1, 24'h00ABCD, 8'hD0, 1'b1, eidx);
            exp_port[eidx] = 8'd42; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 23: Large 192B (24-beat) Non-VLAN IPv4 + UDP SNAT under heavy tx_tready backpressure
            build_frame(23, 24, 48'h001122334455, 48'hDEADBEEF0002, 1'b0, 16'h0, 16'h0800,
                        6'd2, 2'd1, 16'h4001, 8'd50, 8'd17, 32'h0A000032, 32'h0A010203,
                        16'd5000, 16'd53, 16'hCAFE, 1'b0, 24'd0, 8'hE0, 1'b0, 0);
            build_frame(23, 24, 48'h665544332201, 48'hDEADBEEF0002, 1'b0, 16'h0, 16'h0800,
                        6'd24, 2'd1, 16'h4001, 8'd49, 8'd17, 32'hCB00710A, 32'h0A010203,
                        16'd40000, 16'd53, 16'h0000, 1'b0, 24'd0, 8'hE0, 1'b1, eidx);
            exp_port[eidx] = 8'd20; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 24: Non-VLAN IPv4 with options (IHL=6, 24B header = 4B non-zero options, 80B total)
            build_ipv4_opts_frame(24, 10, 48'h001122334455, 48'h111122223301, 1'b0, 16'h0, 4'd6,
                                  6'd0, 2'd0, 16'h5001, 8'd64, 8'd17, 32'h0A200001, 32'h0A010203,
                                  8'hA5, 8'hF1, 1'b0, 0);
            build_ipv4_opts_frame(24, 10, 48'h665544332201, 48'h111122223301, 1'b0, 16'h0, 4'd6,
                                  6'd0, 2'd0, 16'h5001, 8'd63, 8'd17, 32'h0A200001, 32'h0A010203,
                                  8'hA5, 8'hF1, 1'b1, eidx);
            exp_port[eidx] = 8'd20; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 25: VLAN (VID=100->0x20C8) + IPv4 with options (IHL=7, 28B header = 8B options, 88B total)
            build_ipv4_opts_frame(25, 11, 48'h001122334455, 48'h111122223302, 1'b1, 16'h0064, 4'd7,
                                  6'd8, 2'd1, 16'h5002, 8'd40, 8'd6, 32'h0A200002, 32'hAC100509,
                                  8'h5C, 8'hF2, 1'b0, 0);
            build_ipv4_opts_frame(25, 11, 48'h665544332203, 48'h111122223302, 1'b1, 16'h20C8, 4'd7,
                                  6'd8, 2'd1, 16'h5002, 8'd39, 8'd6, 32'h0A200002, 32'hAC100509,
                                  8'h5C, 8'hF2, 1'b1, eidx);
            exp_port[eidx] = 8'd22; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 26: Non-VLAN IPv4 max options (IHL=15, 60B header = 40B options spanning beats 4..9, 104B)
            build_ipv4_opts_frame(26, 13, 48'h001122334455, 48'h111122223303, 1'b0, 16'h0, 4'd15,
                                  6'd4, 2'd0, 16'h5003, 8'd32, 8'd1, 32'h0A200003, 32'h01020304,
                                  8'hC3, 8'hF3, 1'b0, 0);
            build_ipv4_opts_frame(26, 13, 48'h6655443322FF, 48'h111122223303, 1'b0, 16'h0, 4'd15,
                                  6'd4, 2'd0, 16'h5003, 8'd31, 8'd1, 32'h0A200003, 32'h01020304,
                                  8'hC3, 8'hF3, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkt 27: Second checksum carry test (post-TTL-dec sum20 = 20'h5FFFD -> fold1 = 17'h10002 -> csum = 16'hFFFC)
            build_frame(27, 8, 48'h001122334455, 48'h111122223304, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h7CD1, 8'hFF, 8'd1, 32'hFFFFFFFE, 32'hFFFFFFFD,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF4, 1'b0, 0);
            build_frame(27, 8, 48'h6655443322FF, 48'h111122223304, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h7CD1, 8'hFE, 8'd1, 32'hFFFFFFFE, 32'hFFFFFFFD,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF4, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkts 28..30: TCAM intra-group (Group 2 slot 1 vs slot 2) and inter-group (Group 2 vs 4 vs 7) priority
            build_frame(28, 8, 48'h001122334455, 48'h111122223305, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5101, 8'd50, 8'd1, 32'h0A300001, 32'h0A4D0501,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF5, 1'b0, 0);
            build_frame(28, 8, 48'h665544332225, 48'h111122223305, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5101, 8'd49, 8'd1, 32'h0A300001, 32'h0A4D0501,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF5, 1'b1, eidx);
            exp_port[eidx] = 8'd25; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(29, 8, 48'h001122334455, 48'h111122223306, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5102, 8'd50, 8'd1, 32'h0A300002, 32'h0A4D0509,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF6, 1'b0, 0);
            build_frame(29, 8, 48'h665544332226, 48'h111122223306, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5102, 8'd49, 8'd1, 32'h0A300002, 32'h0A4D0509,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF6, 1'b1, eidx);
            exp_port[eidx] = 8'd26; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(30, 8, 48'h001122334455, 48'h111122223307, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5103, 8'd50, 8'd1, 32'h0A300003, 32'h0A4D0909,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF7, 1'b0, 0);
            build_frame(30, 8, 48'h665544332227, 48'h111122223307, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h5103, 8'd49, 8'd1, 32'h0A300003, 32'h0A4D0909,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hF7, 1'b1, eidx);
            exp_port[eidx] = 8'd27; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkts 31..36: Low-rate >64-tick meter refill test on Flow 13 (10.99.0.3: CBS=256,PBS=512,CIR=1,PIR=2)
            //   31..34 drain Tc->0, Tp->0 (Green, Green, Yellow, Yellow)
            //   Then 80 ticks elapse (>64!): Tc=80, Tp=160 -> Pkt 35 (128B) MUST be Yellow (Tc=80, Tp=32), NOT Green!
            //   Then 64 more ticks elapse: Tc=144, Tp=160 -> Pkt 36 (128B) MUST be Green (Tc=16, Tp=32)!
            build_frame(31, 16, 48'h001122334455, 48'h030405060701, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6001, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9201, 16'd8000, 16'h1111, 1'b0, 24'd0, 8'hD1, 1'b0, 0);
            build_frame(31, 16, 48'h6655443322FF, 48'h030405060701, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6001, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9201, 16'd8000, 16'h1111, 1'b0, 24'd0, 8'hD1, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(32, 16, 48'h001122334455, 48'h030405060702, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6002, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9202, 16'd8000, 16'h2222, 1'b0, 24'd0, 8'hD2, 1'b0, 0);
            build_frame(32, 16, 48'h6655443322FF, 48'h030405060702, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6002, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9202, 16'd8000, 16'h2222, 1'b0, 24'd0, 8'hD2, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            build_frame(33, 16, 48'h001122334455, 48'h030405060703, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6003, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9203, 16'd8000, 16'h3333, 1'b0, 24'd0, 8'hD3, 1'b0, 0);
            build_frame(33, 16, 48'h6655443322FF, 48'h030405060703, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6003, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9203, 16'd8000, 16'h3333, 1'b0, 24'd0, 8'hD3, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(34, 16, 48'h001122334455, 48'h030405060704, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6004, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9204, 16'd8000, 16'h4444, 1'b0, 24'd0, 8'hD4, 1'b0, 0);
            build_frame(34, 16, 48'h6655443322FF, 48'h030405060704, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6004, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9204, 16'd8000, 16'h4444, 1'b0, 24'd0, 8'hD4, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(35, 16, 48'h001122334455, 48'h030405060705, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6005, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9205, 16'd8000, 16'h5555, 1'b0, 24'd0, 8'hD5, 1'b0, 0);
            build_frame(35, 16, 48'h6655443322FF, 48'h030405060705, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6005, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9205, 16'd8000, 16'h5555, 1'b0, 24'd0, 8'hD5, 1'b1, eidx);
            exp_port[eidx] = 8'd88; exp_color[eidx] = 2'd1; eidx = eidx + 1;

            build_frame(36, 16, 48'h001122334455, 48'h030405060706, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6006, 8'd64, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9206, 16'd8000, 16'h6666, 1'b0, 24'd0, 8'hD6, 1'b0, 0);
            build_frame(36, 16, 48'h6655443322FF, 48'h030405060706, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h6006, 8'd63, 8'd17, 32'h0A630003, 32'h08080808,
                        16'd9206, 16'd8000, 16'h6666, 1'b0, 24'd0, 8'hD6, 1'b1, eidx);
            exp_port[eidx] = 8'd30; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            // Pkts 37 & 38: Back-to-back zero-bubble meter & counter RMW forwarding test on Flow 12
            //   Pkt 37: 7-beat (56B) IPv4 ICMP -> launches PHV on beat 6 (cycle C), Green (Tc: 64->8, Tp: 64->8)
            //   Pkt 38: 1-beat (8B) Eth frame  -> launches PHV on beat 0 (cycle C+1!), calc_pkt_bytes=64B,
            //           MUST forward Tc=8, Tp=8 -> RED (2)! Without forwarding, reads stale 64 -> Green (0)!
            build_frame(37, 7, 48'h001122334477, 48'h040506070801, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h7001, 8'd64, 8'd1, 32'h0A320001, 32'h0A320002,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hE1, 1'b0, 0);
            build_frame(37, 7, 48'h001122334477, 48'h040506070801, 1'b0, 16'h0, 16'h0800,
                        6'd0, 2'd0, 16'h7001, 8'd63, 8'd1, 32'h0A320001, 32'h0A320002,
                        16'd0, 16'd0, 16'h0, 1'b0, 24'd0, 8'hE1, 1'b1, eidx);
            exp_port[eidx] = 8'd50; exp_color[eidx] = 2'd0; eidx = eidx + 1;

            tx_in_beats[38][0]  = 64'h001122334477AA55;
            tx_in_nbeats[38]    = 1;
            exp_beats[eidx][0]  = 64'h001122334477AA55;
            exp_nbeats[eidx]    = 1;
            exp_is_ipv4[eidx]   = 1'b0;
            exp_is_vlan[eidx]   = 1'b0;
            exp_port[eidx]      = 8'd50;
            exp_color[eidx]     = 2'd2;
            eidx = eidx + 1;

            exp_pkt_cnt = eidx; // 33 forwarded packets, 6 dropped packets
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Test Sequence
    // ------------------------------------------------------------------------
    integer p, cyc, bp_cyc;
    reg [31:0] stat_rx, stat_tx, stat_drop, stat_vv;
    reg [31:0] flow_pkts, flow_bytes_lo;
    reg [23:0] flow_cir, flow_pir;
    reg        bp_active;

    // Backpressure generator on tx_tready during final burst
    always @(posedge clk) begin
        if (!rst_n) begin
            tx_tready <= 1'b1;
            bp_cyc    <= 0;
        end else if (bp_active) begin
            bp_cyc    <= bp_cyc + 1;
            // Deterministic stall pattern: 3 cycles stalled, 2 cycles ready, etc.
            tx_tready <= ((bp_cyc % 5) == 0) || ((bp_cyc % 5) == 3);
        end else begin
            tx_tready <= 1'b1;
        end
    end

    initial begin
        rst_n      = 1'b0;
        rx_tdata   = 64'd0;
        rx_tvalid  = 1'b0;
        rx_tlast   = 1'b0;
        tick_pulse = 1'b0;
        cfg_we     = 1'b0;
        cfg_re     = 1'b0;
        cfg_stage  = 3'd0;
        cfg_target = 3'd0;
        cfg_addr   = 9'd0;
        cfg_wdata  = 16'd0;
        bp_active  = 1'b0;
        exp_pkt_cnt = 0;

        repeat (6) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        // 1. Program all 8 RMT stages & prepare 24 diverse packets
        program_8stage_switch();
        prepare_24_packets();
        repeat (4) @(posedge clk);

        // 2. Stream Pkts 0..17 back-to-back (fills entire 8-stage pipeline!)
        for (p = 0; p < 18; p = p + 1) begin
            send_packet(p);
        end

        // Wait until Pkts 0..17 finish Stage 6 (wait for 12 forwarded pkts to exit TX)
        cyc = 0;
        while ((rx_checked_pkts < 12) && (cyc < 2000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        repeat (30) @(posedge clk);

        // 3. Pulse global tick twice to refill Flow 10 trTCM tokens (Tc: 0->128, Tp: 0->256)
        @(negedge clk); tick_pulse = 1'b1; @(posedge clk);
        @(negedge clk); tick_pulse = 1'b1; @(posedge clk);
        @(negedge clk); tick_pulse = 1'b0;
        repeat (2) @(posedge clk);

        // 4. Stream Pkts 18..21 (Flow 10 Green recovery + Flow 11 Green/Yellow/Red remark)
        for (p = 18; p < 22; p = p + 1) begin
            send_packet(p);
        end

        // 5. Enable heavy AXI-Stream tx_tready backpressure & stream Pkts 22..23
        bp_active = 1'b1;
        send_packet(22);
        send_packet(23);

        // Wait for the first 18 forwarded packets to complete under backpressure
        cyc = 0;
        while ((rx_checked_pkts < 18) && (cyc < 4000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        bp_active = 1'b0;
        repeat (10) @(posedge clk);

        // 5b. Stream Pkts 24..30: IPv4 options (IHL=6,7,15), 2nd-carry checksum, TCAM group priority
        for (p = 24; p <= 30; p = p + 1) begin
            send_packet(p);
        end

        // 5c. Stream Pkts 31..34: drain Flow 13 low-rate meter (Tc->0, Tp->0)
        for (p = 31; p <= 34; p = p + 1) begin
            send_packet(p);
        end
        cyc = 0;
        while ((rx_checked_pkts < 29) && (cyc < 4000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        repeat (10) @(posedge clk);

        // Pulse 80 ticks (> 64!) at CIR=1, PIR=2 -> must refill to Tc=80, Tp=160 (NOT full burst 256/512!)
        pulse_ticks(80);
        send_packet(35); // 128B -> Yellow (Tc=80, Tp=32)
        cyc = 0;
        while ((rx_checked_pkts < 30) && (cyc < 2000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        repeat (10) @(posedge clk);

        latch_stage_flow(3'd6, 8'd13);
        read_u24_telem(5'd9, flow_cir);
        read_u24_telem(5'd12, flow_pir);
        if ((flow_cir !== 24'd80) || (flow_pir !== 24'd32)) begin
            $display("FAIL: Flow 13 after 80-tick refill mismatch: cir=%0d (exp 80) pir=%0d (exp 32)",
                     flow_cir, flow_pir);
            errors = errors + 1;
        end

        // Pulse 64 more ticks -> Tc=144, Tp=160 -> Pkt 36 (128B) recovers to Green (Tc=16, Tp=32)
        pulse_ticks(64);
        send_packet(36);

        // 5d. Stream Pkts 37 & 38 strictly back-to-back (0-cycle gap) to exercise meter & counter forwarding
        send_pair_b2b(37, 38);

        // Wait for all 33 expected forwarded packets to complete
        cyc = 0;
        while ((rx_checked_pkts < exp_pkt_cnt) && (cyc < 4000)) begin
            @(posedge clk);
            cyc = cyc + 1;
        end
        repeat (20) @(posedge clk);

        if (rx_checked_pkts !== exp_pkt_cnt) begin
            $display("FAIL: Expected %0d TX packets, only received %0d!", exp_pkt_cnt, rx_checked_pkts);
            errors = errors + 1;
        end

        // Verify explicit 2nd-carry expected checksum constant for Pkt 27 (exp slot 21, beat 3 [63:48] == 16'hFFFC)
        if (exp_beats[21][3][63:48] !== 16'hFFFC) begin
            $display("FAIL: Sanity check on Pkt 27 2nd-carry expected checksum: got %04h exp FFFC",
                     exp_beats[21][3][63:48]);
            errors = errors + 1;
        end

        // 6. Verify Global Telemetry Counters via Control-Plane Readback
        read_u32_telem(5'd16, stat_rx);
        read_u32_telem(5'd20, stat_tx);
        read_u32_telem(5'd24, stat_drop);
        read_u32_telem(5'd28, stat_vv);

        if (stat_rx !== 32'd39) begin
            $display("FAIL: rx_pkt_cnt=%0d expected 39", stat_rx);
            errors = errors + 1;
        end
        if (stat_tx !== 32'd33) begin
            $display("FAIL: tx_pkt_cnt=%0d expected 33", stat_tx);
            errors = errors + 1;
        end
        if (stat_drop !== 32'd6) begin
            $display("FAIL: drop_cnt=%0d expected 6", stat_drop);
            errors = errors + 1;
        end
        if (stat_vv[15:0] !== 16'd3) begin
            $display("FAIL: vxlan_pkt_cnt=%0d expected 3", stat_vv[15:0]);
            errors = errors + 1;
        end
        if (stat_vv[31:16] !== 16'd5) begin
            $display("FAIL: vlan_pkt_cnt=%0d expected 5", stat_vv[31:16]);
            errors = errors + 1;
        end

        // 7. Verify Per-Stage Flow Counters & trTCM Remaining Tokens
        // Stage 6 Flow 10: 7 packets x 128B = 896B, remaining Tc=0, Tp=128
        latch_stage_flow(3'd6, 8'd10);
        read_u32_telem(5'd0, flow_pkts);
        read_u32_telem(5'd4, flow_bytes_lo);
        read_u24_telem(5'd9, flow_cir);
        read_u24_telem(5'd12, flow_pir);
        if ((flow_pkts !== 32'd7) || (flow_bytes_lo !== 32'd896) ||
            (flow_cir !== 24'd0)  || (flow_pir !== 24'd128)) begin
            $display("FAIL: Stage 6 Flow 10 telem mismatch: pkts=%0d bytes=%0d cir=%0d pir=%0d",
                     flow_pkts, flow_bytes_lo, flow_cir, flow_pir);
            errors = errors + 1;
        end

        // Stage 6 Flow 11: 3 packets x 128B = 384B, remaining Tc=0, Tp=0
        latch_stage_flow(3'd6, 8'd11);
        read_u32_telem(5'd0, flow_pkts);
        read_u32_telem(5'd4, flow_bytes_lo);
        read_u24_telem(5'd9, flow_cir);
        read_u24_telem(5'd12, flow_pir);
        if ((flow_pkts !== 32'd3) || (flow_bytes_lo !== 32'd384) ||
            (flow_cir !== 24'd0)  || (flow_pir !== 24'd0)) begin
            $display("FAIL: Stage 6 Flow 11 telem mismatch: pkts=%0d bytes=%0d cir=%0d pir=%0d",
                     flow_pkts, flow_bytes_lo, flow_cir, flow_pir);
            errors = errors + 1;
        end

        // Stage 6 Flow 12 (b2b forwarding): 2 packets (56B + 64B = 120B), remaining Tc=8, Tp=8
        latch_stage_flow(3'd6, 8'd12);
        read_u32_telem(5'd0, flow_pkts);
        read_u32_telem(5'd4, flow_bytes_lo);
        read_u24_telem(5'd9, flow_cir);
        read_u24_telem(5'd12, flow_pir);
        if ((flow_pkts !== 32'd2) || (flow_bytes_lo !== 32'd120) ||
            (flow_cir !== 24'd8)  || (flow_pir !== 24'd8)) begin
            $display("FAIL: Stage 6 Flow 12 (b2b fwd) telem mismatch: pkts=%0d bytes=%0d cir=%0d pir=%0d",
                     flow_pkts, flow_bytes_lo, flow_cir, flow_pir);
            errors = errors + 1;
        end

        // Stage 6 Flow 13 (low-rate >64-tick): 6 packets x 128B = 768B, remaining Tc=16, Tp=32
        latch_stage_flow(3'd6, 8'd13);
        read_u32_telem(5'd0, flow_pkts);
        read_u32_telem(5'd4, flow_bytes_lo);
        read_u24_telem(5'd9, flow_cir);
        read_u24_telem(5'd12, flow_pir);
        if ((flow_pkts !== 32'd6) || (flow_bytes_lo !== 32'd768) ||
            (flow_cir !== 24'd16) || (flow_pir !== 24'd32)) begin
            $display("FAIL: Stage 6 Flow 13 telem mismatch: pkts=%0d bytes=%0d cir=%0d pir=%0d",
                     flow_pkts, flow_bytes_lo, flow_cir, flow_pir);
            errors = errors + 1;
        end

        // Stage 3 Action 1 (ACL drop rule): 3 dropped packets (64 + 72 + 64 = 200B)
        latch_stage_flow(3'd3, 8'd1);
        read_u32_telem(5'd0, flow_pkts);
        read_u32_telem(5'd4, flow_bytes_lo);
        if ((flow_pkts !== 32'd3) || (flow_bytes_lo !== 32'd200)) begin
            $display("FAIL: Stage 3 ACL drop counter mismatch: pkts=%0d bytes=%0d",
                     flow_pkts, flow_bytes_lo);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("Verified 39 packets (%0d forwarded, %0d dropped, %0d TX beats) across 8 RMT stages.",
                     stat_tx, stat_drop, rx_checked_beats);
            $display("PASS");
        end else begin
            $display("FAIL: %0d errors detected.", errors);
        end
        $finish;
    end
endmodule
