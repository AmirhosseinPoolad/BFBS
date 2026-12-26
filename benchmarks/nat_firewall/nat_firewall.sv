// Network address and port translation with a stateful firewall, for IPv4 in Ethernet.
//
// The unit sits in the wire between an inside network and the outside. Frames of both directions share one stream;
// in_dir tells the direction (0 inside to outside, 1 outside to inside). MAC addresses and the TTL are not changed.
//  - An outbound TCP, UDP or ICMP echo packet gets an address of the public pool and a port (for ICMP the
//    identifier) in place of its source. The first packet opens a session, if the rules permit it.
//  - An inbound packet passes only if it belongs to a session and comes from the remote end of that session. Its
//    destination is replaced by the inside address and port. Nothing from outside opens a session.
//  - IP and TCP/UDP/ICMP checksums are updated for what was replaced (RFC 1624), not computed anew: a wrong TCP,
//    UDP or ICMP checksum stays wrong. A UDP checksum of 0 (none) stays 0.
//
// Session table: 4 ways x 2^LSET sets. The place of a session is also its public address and port, which makes one
// table serve both directions: with n = {set, way}, the port is 32768 + n mod 32768 and the address is number
// n / 32768 of the pool, which has 2^(LSET-13) addresses (one if LSET <= 13).
//  - Outbound, the set is a Toeplitz hash, the one of receive side scaling, of source and destination address, source
//    and destination port and two protocol bits (1 TCP, 2 UDP, 3 ICMP), with a programmable key; the four ways are compared with the
//    packet. A new session takes the lowest free way. If there is none the packet is dropped.
//  - Inbound, address and port give set and way, and the remote address, remote port and protocol are compared.
//
// Life of a session. Time is the number of pulses on tick, 16 bits. A session ends when it has been idle in both
// directions for more ticks than its timeout: "established" for TCP once a packet has come back, "transitory" for TCP
// before that and after closing (RST, or FIN from both sides), one timeout for UDP and one for ICMP. A SYN from inside opens a
// closed session anew. A session that has ended counts as free for every packet; besides, a sweep visits one set every 8
// clocks and clears what has ended. Timeout plus the ticks during one sweep (2^(LSET+3) clocks) must stay below 65536.
//
// Dropped, each kind with its own counter, in this order:
//   malformed    longer than 1536 bytes, shorter than its headers or than the IP total length, IP version or header
//                checksum wrong, header length or TCP data offset below 5
//   unsupported  other Ethernet types (ARP too unless it is let through), IP options, fragments, other protocols,
//                ICMP other than echo request outbound and echo reply inbound
//   address      outbound: source not in the inside network, or destination in the public pool. Inbound: source in the
//                inside network, or destination not in the pool
//   rule         no session yet, and denied
//   no session   inbound without session; outbound TCP without session other than a SYN alone
//   table full   no free way
// Not included: port forwarding, reassembly, ICMP errors, sequence number checks, application gateways. Sequence
// numbers are not looked at, so a forged RST with matching addresses and ports closes a session.
//
// Rules apply to new sessions only: 16, the first that matches decides, otherwise the default. A rule matches source and
// destination address under a mask, protocol, and destination port (lo <= port <= hi, not looked at for ICMP).
//
// Streams: valid/ready, byte 0 of the frame in bits 63:56, *_empty = unused bytes of the last beat. Frames come without
// preamble and FCS. A frame leaves after it has arrived completely; order is kept. The lookup takes 8 clocks per frame, so
// frames of 8 beats and more run at one beat per clock.
//
// Registers: written with cfg_we, and only while no frame is inside, since a frame is judged with what the registers
// hold during its lookup; cfg_rdata shows the one at cfg_addr a clock later (only c0 .. cc can be read).
//   00  {pass ARP, permit by default}   01 public pool, lowest address (aligned)   02, 03 inside network, mask
//   04 .. 07  timeouts: TCP established, TCP transitory, UDP, ICMP
//   08 .. 0b  hash key, first word first; 98 bits hashed to 16 take 113 bits of key, the last 15 are ignored
//   40 + 8 i  rule i: +0 source, +1 its mask, +2 destination, +3 its mask, +4 {hi, lo}, +5 {valid, permit, any protocol,
//             protocol[1:0]}
//   c0 forwarded outbound  c1 forwarded inbound  c2 ARP passed  c3 .. c8 dropped, as above  c9 sessions opened
//   ca sessions ended by timeout  cb sessions in the table  cc {table being cleared}
// Reset clears the rules' valid bits, the counters and the time and sets the registers to: nothing permitted, all
// addresses 0, timeouts 7440, 240, 300 and 60, and the well-known example key. Then the table is cleared, one set
// per clock, with in_ready low. rst is synchronous.
//
// Parameters: LSET = 4 .. 16; the frame buffer has 2^LBUF beats, LBUF >= 9.

module nat_ram #(parameter int DW = 64, AW = 10) (
  input  logic          clk, we, re,
  input  logic [AW-1:0] wa, ra,
  input  logic [DW-1:0] d,
  output logic [DW-1:0] q
);
  logic [DW-1:0] mem [1 << AW];
  always_ff @(posedge clk) begin
    if (we) mem[wa] <= d;
    if (re) q <= mem[ra];
  end
endmodule

// FIFO with a clocked read: q is the oldest entry when valid is high, two clocks after a push or a pop at the earliest.
// The writer watches used.
module nat_fifo #(parameter int DW = 64, AW = 4) (
  input  logic          clk, rst, push, pop,
  input  logic [DW-1:0] d,
  output logic [DW-1:0] q,
  output logic          valid,
  output logic [AW:0]   used
);
  logic [AW:0] wp, rp;
  nat_ram #(.DW(DW), .AW(AW)) u (.clk, .we(push), .re(1'b1), .wa(wp[AW-1:0]), .ra(rp[AW-1:0]), .d, .q);
  always_ff @(posedge clk) begin
    if (push) wp <= wp + (AW+1)'(1);
    if (pop)  rp <= rp + (AW+1)'(1);
    valid <= wp != rp && !pop;
    used  <= wp - rp;
    if (rst) begin
      wp <= '0; rp <= '0; valid <= 1'b0; used <= '0;
    end
  end
endmodule

module nat_firewall #(
  parameter int LSET = 16,
  parameter int LBUF = 11
) (
  input  logic        clk,
  input  logic        rst,
  input  logic        tick,

  input  logic        in_valid,
  output logic        in_ready,
  input  logic [63:0] in_data,
  input  logic        in_last,
  input  logic [2:0]  in_empty,
  input  logic        in_dir,

  output logic        out_valid,
  input  logic        out_ready,
  output logic [63:0] out_data,
  output logic        out_last,
  output logic [2:0]  out_empty,
  output logic        out_dir,

  input  logic        cfg_we,
  input  logic [7:0]  cfg_addr,
  input  logic [31:0] cfg_wdata,
  output logic [31:0] cfg_rdata
);
  localparam int NRULE = 16;
  localparam int LI    = LSET + 2;                     // place of a session
  localparam int LPOOL = LI > 15 ? LI - 15 : 0;        // addresses in the pool
  localparam logic [31:0] POOL = (32'd1 << LPOOL) - 32'd1;
  localparam int MAXB  = 192;                          // beats of the longest frame
  localparam logic [1:0] TCP = 2'd1, UDP = 2'd2, ICMP = 2'd3;

  typedef struct packed {logic syn, ack, fin, rst;} flags_t;
  typedef enum logic [3:0] {R_OUT, R_IN, R_ARP, R_MALF, R_UNSUP, R_ADDR, R_RULE, R_NOSESS, R_FULL} result_t;
  typedef struct packed {
    logic        malf, unsup, arp, dir;
    logic [7:0]  beats;
    logic [2:0]  empty;
    logic [1:0]  proto;
    logic [31:0] src, dst;
    logic [15:0] sport, dport;                         // ICMP: identifier at the inside end, 0 at the other
    logic [15:0] ipc, l4c;                             // checksums
    flags_t      fl;                                   // zero unless TCP
  } desc_t;
  typedef struct packed {
    logic        pass, nat, dir;
    logic [7:0]  beats;
    logic [2:0]  empty;
    logic [1:0]  proto;
    logic [31:0] ip;
    logic [15:0] port, ipc, l4c;
  } verdict_t;
  typedef struct packed {
    logic [1:0]  proto;
    logic [31:0] in_ip;
    logic [15:0] in_port;
    logic [31:0] rem_ip;
    logic [15:0] rem_port;
  } key_t;
  typedef struct packed {logic valid, replied, fin_o, fin_i, closed; logic [15:0] last;} state_t;

  // ---------------- registers ----------------
  typedef struct packed {
    logic [31:0] src, smask, dst, dmask;
    logic [15:0] hi, lo;
    logic        permit, any;
    logic [1:0]  proto;
  } rule_t;
  rule_t [NRULE-1:0]  rule;
  logic [NRULE-1:0]   rule_v;
  logic               pass_arp, def_permit;
  logic [31:0]        pub, net, nmask;
  logic [3:0][15:0]   tmo;
  logic [0:112]       hkey;
  always_ff @(posedge clk) begin
    if (cfg_we) begin
      case (cfg_addr)
        8'h00: {pass_arp, def_permit} <= cfg_wdata[1:0];
        8'h01: pub   <= cfg_wdata & ~POOL;
        8'h02: net   <= cfg_wdata;
        8'h03: nmask <= cfg_wdata;
        8'h04, 8'h05, 8'h06, 8'h07: tmo[cfg_addr[1:0]] <= cfg_wdata[15:0];
        8'h08: hkey[0:31]   <= cfg_wdata;
        8'h09: hkey[32:63]  <= cfg_wdata;
        8'h0a: hkey[64:95]  <= cfg_wdata;
        8'h0b: hkey[96:112] <= cfg_wdata[31:15];
        default: ;
      endcase
    end
    if (rst) begin
      {pass_arp, def_permit} <= '0;
      pub <= '0; net <= '0; nmask <= '0;
      tmo <= {16'd60, 16'd300, 16'd240, 16'd7440};
      hkey <= 113'(128'h6d5a56da_255b0ec2_4167253d_43a38fb0 >> 15);
    end
  end
  for (genvar i = 0; i < NRULE; i++) begin : rules
    always_ff @(posedge clk) begin
      if (cfg_we && cfg_addr[7:3] == 5'(8 + i))
        case (cfg_addr[2:0])
          3'd0: rule[i].src   <= cfg_wdata;
          3'd1: rule[i].smask <= cfg_wdata;
          3'd2: rule[i].dst   <= cfg_wdata;
          3'd3: rule[i].dmask <= cfg_wdata;
          3'd4: {rule[i].hi, rule[i].lo} <= cfg_wdata;
          3'd5: {rule_v[i], rule[i].permit, rule[i].any, rule[i].proto} <= cfg_wdata[4:0];
          default: ;
        endcase
      if (rst) rule_v[i] <= 1'b0;
    end
  end

  logic [15:0] now;
  always_ff @(posedge clk) now <= rst ? '0 : now + 16'(tick);

  // ---------------- arrival: frame into the buffer, fields into a descriptor ----------------
  logic               clearing;
  logic [LBUF:0]      wp, rp, start;                   // buffer: write position, oldest beat in use, next frame to leave
  logic [5:0]         d_used;
  logic [7:0]         bt;                              // beat of the frame, stays at MAXB
  wire                take  = in_valid && in_ready;
  wire                store = take && bt != 8'(MAXB);
  // in_ready lags by two clocks behind the buffer and by four behind the descriptors
  always_ff @(posedge clk) begin
    in_ready <= !rst && !clearing && (LBUF+1)'(wp - rp) < (LBUF+1)'((1 << LBUF) - 4) && d_used < 6'd24;
    if (take) bt <= in_last ? '0 : bt == 8'(MAXB) ? bt : bt + 8'd1;
    if (store) wp <= wp + (LBUF+1)'(1);
    if (rst) begin
      bt <= '0; wp <= '0;
    end
  end

  logic        x_last, x_long, x_dir;                  // x_*: fields as they arrive
  logic [7:0]  x_beats;
  logic [2:0]  x_empty;
  logic [15:0] x_type, x_len, x_frag, x_ipc, x_w34, x_w36, x_w38, x_w40, x_w50;
  logic [7:0]  x_vihl, x_proto;
  logic [3:0]  x_doff;
  logic [31:0] x_src, x_dst;
  flags_t      x_fl;
  logic [17:0] ps;                                     // sum of the header words of one beat
  logic        ps_v, ps_first;
  logic [19:0] sum;
  wire [3:0][15:0] w = in_data;                        // w[3] comes first
  always_ff @(posedge clk) begin
    x_last <= take && in_last && !rst;
    ps_v   <= take && bt >= 8'd1 && bt <= 8'd4;
    if (take) begin
      if (bt == 8'd0) x_dir <= in_dir;
      x_empty <= in_empty;
      x_beats <= bt + 8'(bt != 8'(MAXB));
      x_long  <= bt == 8'(MAXB);
      ps_first <= bt == 8'd1;
      ps <= (bt == 8'd4 ? 18'd0 : 18'(w[0])) + (bt == 8'd1 || bt == 8'd4 ? 18'd0 : 18'(w[1]) + 18'(w[2])) + (bt == 8'd1 ? 18'd0 : 18'(w[3]));
      case (bt)
        8'd1: {x_type, x_vihl} <= in_data[31:8];
        8'd2: begin x_len <= w[3]; x_frag <= w[1]; x_proto <= w[0][7:0]; end
        8'd3: {x_ipc, x_src, x_dst[31:16]} <= in_data;
        8'd4: {x_dst[15:0], x_w34, x_w36, x_w38} <= in_data;
        8'd5: begin x_w40 <= w[3]; x_doff <= w[0][15:12]; x_fl <= {w[0][1], w[0][4], w[0][0], w[0][2]}; end
        8'd6: x_w50 <= w[2];
        default: ;
      endcase
    end
    if (ps_v) sum <= (ps_first ? 20'd0 : sum) + 20'(ps);
  end

  // Two clocks after the last beat the fields and the sum are complete. The next frame may have started: what its first
  // beat changes is kept in l_*, the rest is not touched before its second beat.
  logic        l_v, l_long, l_dir;
  logic [7:0]  l_beats;
  logic [2:0]  l_empty;
  logic [10:0] len;
  always_ff @(posedge clk) begin
    l_v     <= x_last && !rst;
    l_long  <= x_long;
    l_dir   <= x_dir;
    l_beats <= x_beats;
    l_empty <= x_empty;
    len     <= {x_beats, 3'b000} - 11'(x_empty);
  end
  wire        is_ip  = x_type == 16'h0800;
  wire        is_arp = x_type == 16'h0806;
  wire        ihl5   = x_vihl[3:0] == 4'd5;
  wire        frag   = x_frag[13:0] != '0;
  wire        is_tcp = x_proto == 8'd6, is_udp = x_proto == 8'd17, is_icmp = x_proto == 8'd1;
  wire [16:0] fold   = 17'(sum[15:0]) + 17'(sum[19:16]);
  wire [16:0] need   = 17'(x_len) + 17'd14;            // bytes the IP packet takes in the frame
  desc_t      nd;
  logic       nd_v;
  always_ff @(posedge clk) begin
    nd_v     <= l_v && !rst;
    nd.dir   <= l_dir;
    nd.beats <= l_beats;
    nd.empty <= l_empty;
    nd.malf  <= l_long || len < 11'd14 ||
                (is_ip && (len < 11'd34 || x_vihl[7:4] != 4'd4 || x_vihl[3:0] < 4'd5 ||
                           (ihl5 && (fold != 17'hffff || need > 17'(len) || x_len < 16'd20 ||
                                     (!frag && ((is_tcp && (x_len < 16'd40 || x_doff < 4'd5)) ||
                                                ((is_udp || is_icmp) && x_len < 16'd28)))))));
    nd.unsup <= !(is_arp && pass_arp) &&
                !(is_ip && ihl5 && !frag && (is_tcp || is_udp || (is_icmp && x_w34[15:8] == (l_dir ? 8'd0 : 8'd8))));
    nd.arp   <= is_arp;
    nd.proto <= is_tcp ? TCP : is_udp ? UDP : ICMP;
    nd.src   <= x_src;
    nd.dst   <= x_dst;
    nd.sport <= !is_icmp ? x_w34 : l_dir ? 16'd0 : x_w38;
    nd.dport <= !is_icmp ? x_w36 : l_dir ? x_w38 : 16'd0;
    nd.ipc   <= x_ipc;
    nd.l4c   <= is_tcp ? x_w50 : is_udp ? x_w40 : x_w36;
    nd.fl    <= is_tcp ? x_fl : '0;
  end

  desc_t dq;
  logic  d_valid, d_pop;
  nat_fifo #(.DW($bits(desc_t)), .AW(5)) u_dq (.clk, .rst, .push(nd_v), .pop(d_pop), .d(nd), .q(dq), .valid(d_valid), .used(d_used));

  // ---------------- lookup: rounds of 8 clocks, each with one packet (if there is one) and one set of the sweep ----------------
  //  end of clock  packet                                    sweep
  //   0            hash, comparison with the rules
  //   1            set, verdict of the rules
  //   2            table read                                set
  //   3            second register                           table read
  //   4            comparison of the keys, age               second register
  //   5            live, hit                                 age
  //   6            decision, new state                       live
  //   7            table written, new address                new state
  //   0 (next)                                               table written
  logic [2:0]      slot;
  logic [LSET-1:0] sweep;
  desc_t           p;
  logic            p_v, p_ip;                          // a frame is there; it has to be looked up
  logic [3:0]      v_used;
  assign d_pop = slot == 3'd7 && d_valid && v_used < 4'd6 && !clearing;
  always_ff @(posedge clk) begin
    slot <= clearing ? '0 : slot + 3'd1;
    if (slot == 3'd7) begin
      p     <= dq;
      p_v   <= d_pop;
      p_ip  <= d_pop && !dq.malf && !dq.unsup && !dq.arp;
      sweep <= sweep + LSET'(1);
    end
    if (clearing) begin
      sweep <= sweep + LSET'(1);
      if (sweep == '1) clearing <= 1'b0;
    end
    if (rst) begin
      clearing <= 1'b1; sweep <= '0; slot <= '0; p_v <= 1'b0; p_ip <= 1'b0;
    end
  end

  // clocks 0 and 1
  wire [0:97]  hin = {p.src, p.dst, p.sport, p.dport, p.proto};
  logic [15:0] hash;
  logic [NRULE-1:0] m_src, m_dst, m_port, m_proto;
  logic        src_in, dst_pub, permit;
  logic [46:0] in_n;                                   // place that an inbound packet names
  logic        in_ok;
  logic [LSET-1:0] set;
  logic [1:0]      in_way;
  wire [NRULE-1:0] m = m_src & m_dst & m_port & m_proto;
  always_ff @(posedge clk) begin
    if (slot == 3'd0) begin
      for (int b = 0; b < 16; b++) hash[15-b] <= ^(hin & hkey[b +: 98]);
      for (int i = 0; i < NRULE; i++) begin
        m_src[i]   <= rule_v[i] && ((p.src ^ rule[i].src) & rule[i].smask) == '0;
        m_dst[i]   <= ((p.dst ^ rule[i].dst) & rule[i].dmask) == '0;
        m_port[i]  <= p.proto == ICMP || (p.dport >= rule[i].lo && p.dport <= rule[i].hi);
        m_proto[i] <= rule[i].any || p.proto == rule[i].proto;
      end
      src_in  <= ((p.src ^ net) & nmask) == '0;
      dst_pub <= ((p.dst ^ pub) & ~POOL) == '0;
      in_n    <= {p.dst & POOL, p.dport[14:0]};
    end
    if (slot == 3'd1) begin
      permit <= def_permit;
      for (int i = NRULE-1; i >= 0; i--) if (m[i]) permit <= rule[i].permit;
      in_ok  <= p.dport[15] && (in_n >> LI) == '0;
      set    <= p.dir ? in_n[LI-1:2] : hash[LSET-1:0];
      in_way <= in_n[1:0];
    end
  end

  // the table
  logic            we_s;
  logic [3:0]      we_k;
  logic [LSET-1:0] wset, rset;
  state_t [3:0]    ws, qs, s2, sa, sb;
  key_t   [3:0]    qk, k2;
  key_t            wk;
  assign rset = slot == 3'd2 ? set : sweep;
  for (genvar i = 0; i < 4; i++) begin : way
    nat_ram #(.DW($bits(state_t)), .AW(LSET)) u_state (.clk, .we(we_s), .re(1'b1), .wa(wset), .ra(rset), .d(ws[i]), .q(qs[i]));
    nat_ram #(.DW($bits(key_t)), .AW(LSET)) u_key (.clk, .we(we_k[i]), .re(1'b1), .wa(wset), .ra(rset), .d(wk), .q(qk[i]));
  end

  // clocks 3 .. 6, and a clock later for the sweep
  logic [3:0][1:0]  pr2;
  logic [3:0][15:0] age, lim;
  logic [3:0]       m_in, m_rem, live, hit;
  always_ff @(posedge clk) begin
    s2 <= qs;
    if (slot == 3'd3) k2 <= qk;
    sa <= s2;
    sb <= sa;
    for (int i = 0; i < 4; i++) begin
      pr2[i]   <= qk[i].proto;
      m_in[i]  <= k2[i].in_ip == p.src && k2[i].in_port == p.sport;
      m_rem[i] <= k2[i].proto == p.proto && {k2[i].rem_ip, k2[i].rem_port} == (p.dir ? {p.src, p.sport} : {p.dst, p.dport});
      age[i]   <= now - s2[i].last;
      lim[i]   <= pr2[i] != TCP ? tmo[pr2[i]] : tmo[s2[i].replied && !s2[i].closed ? 0 : 1];
      live[i]  <= sa[i].valid && age[i] <= lim[i];
      hit[i]   <= m_rem[i] && (p.dir ? in_ok && in_way == 2'(i) : m_in[i]);
    end
  end

  // clock 6
  wire [3:0] found = hit & live;
  wire       any   = found != '0;
  wire       full  = live == '1;
  logic [3:0] free;
  assign free = ~live & (live + 4'd1);                 // lowest way that is not live
  wire       alone = p.fl == 4'b1000;
  logic      open;                                     // the packet opens a session
  result_t   res;
  always_comb begin
    open = 1'b0;
    if (p.malf)                                     res = R_MALF;
    else if (p.unsup)                               res = R_UNSUP;
    else if (p.arp)                                 res = R_ARP;
    else if (src_in == p.dir || dst_pub != p.dir)   res = R_ADDR;
    else if (any && p.dir)                          res = R_IN;
    else if (any)                                   res = R_OUT;
    else if (!p.dir && !permit)                     res = R_RULE;
    else if (p.dir || (p.proto == TCP && !alone))   res = R_NOSESS;
    else if (full)                                  res = R_FULL;
    else begin
      res  = R_OUT;
      open = 1'b1;
    end
  end
  wire        go    = p_ip && (res == R_OUT || res == R_IN);
  wire [3:0]  sel   = open ? free : found;
  logic       pkt_set;                                 // the set of the sweep is that of the packet
  logic [2:0] gone, gone_n;                            // sessions found to have ended
  logic       gone_v, r_v, r_open;
  logic [3:0] r_sel;
  result_t    r_res;
  always_comb begin
    gone_n = '0;
    for (int i = 0; i < 4; i++) gone_n += 3'(sb[i].valid && !live[i]);
  end
  function automatic logic [$bits(state_t)-1:0] follow(input state_t s, input logic dir, input flags_t f, input logic reopen, input logic [15:0] t);
    logic replied, fin_o, fin_i, closed;
    replied = (s.replied && !reopen) || dir;
    fin_o   = (s.fin_o && !reopen) || (f.fin && !dir);
    fin_i   = (s.fin_i && !reopen) || (f.fin && dir);
    closed  = (s.closed && !reopen) || f.rst || (fin_o && fin_i);
    return {1'b1, replied, fin_o, fin_i, closed, t};
  endfunction
  always_ff @(posedge clk) begin
    we_s <= clearing;
    we_k <= '0;
    wset <= slot == 3'd6 ? set : sweep;
    for (int i = 0; i < 4; i++) begin
      ws[i] <= sb[i];
      if (!live[i]) ws[i] <= '0;
      if (slot == 3'd6 && go && sel[i]) ws[i] <= follow(sb[i], p.dir, p.fl, open || (sb[i].closed && !p.dir && alone), now);
      if (clearing) ws[i] <= '0;
    end
    wk <= {p.proto, p.src, p.sport, p.dst, p.dport};
    if (slot == 3'd2) pkt_set <= p_ip && set == sweep;
    if (slot == 3'd6 && p_ip) begin
      we_s <= 1'b1;
      if (open) we_k <= free;
    end
    if (slot == 3'd7 && !pkt_set) we_s <= 1'b1;
    gone   <= gone_n;
    gone_v <= (slot == 3'd6 && p_ip) || (slot == 3'd7 && !pkt_set);
    if (slot == 3'd6) begin
      r_sel  <= sel;
      r_res  <= res;
    end
    r_v    <= slot == 3'd6 && p_v;
    r_open <= slot == 3'd6 && p_ip && open;
    if (rst) begin
      we_s <= 1'b0; we_k <= '0; gone_v <= 1'b0; r_v <= 1'b0; r_open <= 1'b0;
    end
  end

  // ---------------- counters ----------------
  logic [10:0][31:0] cnt;                              // c0 .. ca
  logic [LI:0]       active;
  always_ff @(posedge clk) begin
    for (int i = 0; i < 9; i++) if (r_v && r_res == 4'(i)) cnt[i] <= cnt[i] + 32'd1;
    if (r_open) cnt[9]  <= cnt[9] + 32'd1;
    if (gone_v) cnt[10] <= cnt[10] + 32'(gone);
    active <= active + (LI+1)'(r_open) - (gone_v ? (LI+1)'(gone) : '0);
    if (rst) begin
      cnt <= '0; active <= '0;
    end
    cfg_rdata <= '0;
    if (cfg_addr[7:4] == 4'hc)
      case (cfg_addr[3:0])
        4'hb:    cfg_rdata <= 32'(active);
        4'hc:    cfg_rdata <= 32'(clearing);
        4'hd, 4'he, 4'hf: ;
        default: cfg_rdata <= cnt[cfg_addr[3:0]];
      endcase
  end

  // ---------------- new address and port, checksums ----------------
  // y is loaded with clock 7 and holds for a round; the sums follow in clocks 0 .. 4.
  verdict_t        y, yo;
  logic            y_v;
  logic [31:0]     old_ip, in_ip;
  logic [15:0]     old_port, in_port;
  logic [1:0]      r_way;
  logic [16:0]     d_old, d_new, d_port;
  logic [17:0]     d_ip;
  logic [18:0]     t_ip;
  logic [19:0]     t_l4;
  logic [16:0]     f_ip, f_l4;
  logic [15:0]     c_ip, c_l4;
  wire  [LI-1:0]   place = {set, r_way};
  assign r_way = {r_sel[3] | r_sel[2], r_sel[3] | r_sel[1]};
  assign {in_ip, in_port} = {k2[r_way].in_ip, k2[r_way].in_port};
  always_ff @(posedge clk) begin
    if (slot == 3'd7) begin
      y_v     <= r_v;
      y.pass  <= r_res == R_OUT || r_res == R_IN || r_res == R_ARP;
      y.nat   <= r_res != R_ARP;
      y.dir   <= p.dir;
      y.beats <= p.beats;
      y.empty <= p.empty;
      y.proto <= p.proto;
      y.ip    <= p.dir ? in_ip : pub | 32'(place >> 15);
      y.port  <= p.dir ? in_port : {1'b1, 15'(place)};
      y.ipc   <= p.ipc;
      y.l4c   <= p.l4c;
      old_ip   <= p.dir ? p.dst : p.src;
      old_port <= p.dir ? p.dport : p.sport;
    end
    if (rst) y_v <= 1'b0;
    d_old  <= {1'b0, ~old_ip[31:16]} + {1'b0, ~old_ip[15:0]};
    d_new  <= 17'(y.ip[31:16]) + 17'(y.ip[15:0]);
    d_port <= {1'b0, ~old_port} + 17'(y.port);
    d_ip   <= 18'(d_old) + 18'(d_new);
    t_ip   <= {3'd0, ~y.ipc} + 19'(d_ip);
    t_l4   <= {4'd0, ~y.l4c} + 20'(d_port) + (y.proto == ICMP ? 20'd0 : 20'(d_ip));   // ICMP does not cover addresses
    f_ip   <= 17'(t_ip[15:0]) + 17'(t_ip[18:16]);
    f_l4   <= 17'(t_l4[15:0]) + 17'(t_l4[19:16]);
    c_ip   <= ~(f_ip[15:0] + 16'(f_ip[16]));
    c_l4   <= ~(f_l4[15:0] + 16'(f_l4[16]));
  end
  always_comb begin
    yo     = y;
    yo.ipc = c_ip;
    yo.l4c = y.proto != UDP ? c_l4 : y.l4c == '0 ? '0 : c_l4 == '0 ? '1 : c_l4;
  end

  verdict_t vq, nx;
  logic     v_valid, nx_v, nx_take;
  nat_fifo #(.DW($bits(verdict_t)), .AW(3)) u_vq (.clk, .rst, .push(y_v && slot == 3'd5), .pop(v_valid && !nx_v), .d(yo), .q(vq),
    .valid(v_valid), .used(v_used));

  // ---------------- departure ----------------
  // nx is the next frame, at start; cur is the one being read.
  verdict_t      cur, m1;
  logic          cur_v, v1;
  logic [7:0]    k, k1;                                // beat
  logic          last1;
  logic [LBUF-1:0] ra;
  logic [63:0]   bq, rw;
  wire           ce    = out_ready || !out_valid;
  wire           final_ = k == cur.beats - 8'd1;
  assign nx_take = nx_v && (!cur_v || (ce && final_));
  nat_ram #(.DW(64), .AW(LBUF)) u_buf (.clk, .we(store), .re(ce), .wa(wp[LBUF-1:0]), .ra, .d(in_data), .q(bq));
  always_ff @(posedge clk) begin
    if (nx_take) nx_v <= 1'b0;
    if (v_valid && !nx_v) begin
      nx   <= vq;
      nx_v <= 1'b1;
    end
    if (cur_v && ce) begin
      ra <= ra + LBUF'(1);
      k  <= k + 8'd1;
      if (final_) cur_v <= 1'b0;
    end
    if (cur_v && ce && !nx_take && final_) rp <= start;
    if (nx_take) begin
      cur   <= nx;
      cur_v <= nx.pass;
      k     <= '0;
      ra    <= start[LBUF-1:0];
      rp    <= nx.pass ? start : start + (LBUF+1)'(nx.beats);
      start <= start + (LBUF+1)'(nx.beats);
    end
    if (ce) begin
      v1    <= cur_v;
      m1    <= cur;
      k1    <= k;
      last1 <= final_;
      out_valid <= v1;
      out_data  <= rw;
      out_last  <= last1;
      out_empty <= last1 ? m1.empty : '0;
      out_dir   <= m1.dir;
    end
    if (rst) begin
      nx_v <= 1'b0; cur_v <= 1'b0; v1 <= 1'b0; out_valid <= 1'b0; rp <= '0; start <= '0;
    end
  end
  always_comb begin
    rw = bq;
    if (m1.nat)
      case (k1)
        8'd3: begin
          rw[63:48] = m1.ipc;
          if (m1.dir) rw[15:0]  = m1.ip[31:16];
          else        rw[47:16] = m1.ip;
        end
        8'd4: begin
          if (m1.dir) rw[63:48] = m1.ip[15:0];
          if (m1.proto == ICMP) rw[31:0]  = {m1.l4c, m1.port};
          else if (m1.dir)      rw[31:16] = m1.port;
          else                  rw[47:32] = m1.port;
        end
        8'd5: if (m1.proto == UDP) rw[63:48] = m1.l4c;
        8'd6: if (m1.proto == TCP) rw[47:32] = m1.l4c;
        default: ;
      endcase
  end
endmodule
