// flash_ftl: flash translation layer of an SSD controller (page mapping, garbage collection, wear levelling, bad blocks)
//
// The engine turns host commands on logical pages into commands for CH flash channels of BLK blocks with PG pages each. It handles
// addresses only: page data stay in buffers outside, which the channel controllers fill and empty (one buffer per host tag and one
// relocation buffer per channel).
//
// Host commands   h_valid/h_ready with h_op (0 read, 1 write, 2 trim; 3 is taken as trim), h_lpn and h_tag. Up to T commands are at work
//   and may finish in any order, but a command waits until no other one on the same logical page is at work, so commands on one page
//   take effect in the order they were given. h_ready is low after a reset until the flash has been checked.
// Host answers    hc_valid/hc_ready with hc_tag and hc_status: 0 done, 1 read of a page that holds nothing, 2 data lost (read error now or
//   during an earlier relocation), 3 write refused, no space in any channel, 4 logical page number out of range.
//   A write is answered after the page has been programmed and the map changed; until then the old data stay valid.
// Flash commands  fc_valid with fc_ch, fc_op, fc_blk, fc_page, fc_info, fc_ctl, fc_slot, fc_tag. No ready: fl_ready[c] high is the promise of
//   channel c to take one more command. It may fall only in the clock after a command to c; commands to one channel are at least three
//   clocks apart.
//     0 READ     page into the buffer of fc_tag, or into the relocation buffer if fc_ctl
//     1 PROGRAM  page from the buffer of fc_tag, or from the relocation buffer if fc_ctl; fc_info = logical page, for the spare area
//     2 ERASE    block; fc_info = its new erase count, which the channel keeps with the block
//     3 CHECK    fr_fail = block is marked bad, fr_ec = erase count kept with the block
//     4 MARK     mark the block as bad
//   A channel works on its commands in order. fc_tag means nothing if fc_ctl is high, fc_info nothing for READ, CHECK and MARK.
// Flash answers   fr_valid with fr_ch, fr_ctl, fr_slot (copied from the command), fr_fail and fr_ec. One per command, in order in each channel,
//   taken in every clock.
// Registers       cfg_valid/cfg_ready; the answer to a read comes with cfg_rvalid, one read at a time.
//     0 {ready, dead channels}   1 wear threshold (read/write, 0 = no static levelling; reset value WL_TH)
//     2 host pages programmed    3 pages relocated    4 erase commands    5 blocks marked bad        (commands sent since the reset)
//     0x40 + 4c + (0 free blocks, 1 good blocks, 2 pages with valid data, 3 {dead, 16-bit count of static levelling runs}) of channel c
//     0x8000 + {c, block}: {state[1:0], retired, valid pages[12:0], erase count[15:0]}; state 0 free, 1 open, 2 closed, 3 bad
//
// Mapping         A table on chip gives the physical page {channel, block, page} of each logical page, a second one the logical page of
//   each physical page. Host writes go round the channels, each into the open host block of the channel. Every map access is one
//   indivisible operation of 7 clocks. A relocated page enters the map only if the logical page still points to the old place.
// Garbage collection   Each channel works for itself, when GC_LO or fewer of its blocks are free. A scan of the block table (one block per clock)
//   picks the closed block with the fewest valid pages; its valid pages move one by one into the open relocation block of the channel.
//   Free blocks are erased just before they are opened, behind the reads that were waiting for the channel at that time.
// Wear levelling  Host data go to the free block with the lowest erase count, relocated data to the one with the highest. If the highest erase count of
//   the channel exceeds the lowest one of a closed block by more than the threshold, this coldest block is collected instead, at most
//   in every other run.
// Bad blocks      Blocks marked bad are found after the reset and never used. If a program fails, the block takes no more pages, its valid pages move
//   away before any other collection and it is marked bad; the page is programmed elsewhere. A failed erase marks the block bad.
//   If relocation finds no free block, the channel is dead: no more writes, reads go on.
// Space           A channel takes host pages while its valid pages are below (good blocks - GC_LO - 3) * PG, so that a block with something to gain
//   always exists. If no channel has space at that moment, a write is refused, also one to a page that holds data. LPNS should stay below
//   the sum over the channels.
//
// Limits: the map is not saved. A reset starts with an empty map (all logical pages hold nothing); erase counts and bad marks survive because the
//   flash keeps them. The reset has to stop the channel controllers too. A block with a failed program that was not yet marked at a reset counts as
//   good again. No read-disturb or retention refresh.
// Parameters: CH, BLK, PG, T powers of two, CH >= 2, PG >= 4, CH * BLK <= 32768, BLK >= GC_LO + 5, GC_LO >= RSV >= 1, EW <= 16, TW >= 1.
//   RSV free blocks are kept for relocation. The queues of slot numbers (one per channel, T words) are small memories with asynchronous read.

module flash_ftl #(
    parameter int CH    = 8,
    parameter int BLK   = 1024,
    parameter int PG    = 128,
    parameter int LPNS  = 917504,
    parameter int T     = 32,
    parameter int TW    = 8,
    parameter int EW    = 16,
    parameter int GC_LO = 6,
    parameter int RSV   = 2,
    parameter int WL_TH = 32,
    localparam int CHW  = $clog2(CH),
    localparam int BW   = $clog2(BLK),
    localparam int PW   = $clog2(PG),
    localparam int LW   = $clog2(LPNS),
    localparam int SW   = $clog2(T),
    localparam int IW   = (LW > EW) ? LW : EW
) (
    input  logic           clk,
    input  logic           rst,

    input  logic           h_valid,
    output logic           h_ready,
    input  logic [1:0]     h_op,
    input  logic [LW-1:0]  h_lpn,
    input  logic [TW-1:0]  h_tag,

    output logic           hc_valid,
    input  logic           hc_ready,
    output logic [TW-1:0]  hc_tag,
    output logic [2:0]     hc_status,

    input  logic [CH-1:0]  fl_ready,
    output logic           fc_valid,
    output logic [CHW-1:0] fc_ch,
    output logic [2:0]     fc_op,
    output logic [BW-1:0]  fc_blk,
    output logic [PW-1:0]  fc_page,
    output logic [IW-1:0]  fc_info,
    output logic           fc_ctl,
    output logic [SW-1:0]  fc_slot,
    output logic [TW-1:0]  fc_tag,

    input  logic           fr_valid,
    input  logic [CHW-1:0] fr_ch,
    input  logic           fr_ctl,
    input  logic [SW-1:0]  fr_slot,
    input  logic           fr_fail,
    input  logic [EW-1:0]  fr_ec,

    input  logic           cfg_valid,
    output logic           cfg_ready,
    input  logic           cfg_we,
    input  logic [15:0]    cfg_addr,
    input  logic [31:0]    cfg_wdata,
    output logic           cfg_rvalid,
    output logic [31:0]    cfg_rdata
);
    localparam int PPW = CHW + BW + PW;
    localparam int VW  = BW + PW + 1;

    localparam logic [2:0] OK = 3'd0, UNMAPPED = 3'd1, LOST = 3'd2, REFUSED = 3'd3, RANGE = 3'd4;
    localparam logic [2:0] F_READ = 3'd0, F_PROG = 3'd1, F_ERASE = 3'd2, F_MARK = 3'd4;
    localparam logic [1:0] Q_LOOK = 2'd0, Q_MOVE = 2'd1;     // map operations of the channels (2: data lost)

    // ------------------------------------------------------------------ channels
    logic [CH-1:0]            c_ready, c_can, c_full, c_dead;
    logic [CH-1:0][BW+PW-1:0] c_wp;                          // next page of the open host block
    logic [CH-1:0]            c_req, c_rctl;                 // command for the flash
    logic [CH-1:0][SW-1:0]    c_rslot;
    logic [CH-1:0][2:0]       c_rop;
    logic [CH-1:0][BW-1:0]    c_rblk;
    logic [CH-1:0][PW-1:0]    c_rpage;
    logic [CH-1:0][IW-1:0]    c_rinfo;
    logic [CH-1:0]            c_mreq;                        // map operation
    logic [CH-1:0][1:0]       c_mop;
    logic [CH-1:0][LW-1:0]    c_mlpn;
    logic [CH-1:0][BW+PW-1:0] c_mold, c_mnew;
    logic [CH-1:0]            c_tack;
    logic [CH-1:0][31:0]      c_tdata;
    logic [CH-1:0][BW:0]      c_free, c_good;
    logic [CH-1:0][VW-1:0]    c_valid;
    logic [CH-1:0][15:0]      c_wl;

    logic            ready;
    logic [EW-1:0]   wl_th;
    logic            as_go;                                  // a host page is given to channel as_ch
    logic [CHW-1:0]  as_ch;
    logic [LW-1:0]   as_lpn;
    logic            q_push;
    logic [CHW-1:0]  q_ch;
    logic [SW-1:0]   q_slot;
    logic            g_any;                                  // flash command granted
    logic [CHW-1:0]  g_ch;
    logic            m_done, m_hit;
    logic            ev, ev_inc, ev_host;                    // change of a valid count
    logic [CHW-1:0]  ev_ch;
    logic [BW-1:0]   ev_blk;
    logic            t_req;
    logic [CHW-1:0]  t_ch;
    logic [BW-1:0]   t_blk;
    logic [CHW:0]    m_src;                                  // CH = host slots
    logic            fr_hfail;

    for (genvar c = 0; c < CH; c++) begin : g_unit
        ftl_channel #(.BLK(BLK), .PG(PG), .LW(LW), .SW(SW), .EW(EW), .IW(IW), .GC_LO(GC_LO), .RSV(RSV)) u (
            .clk(clk), .rst(rst), .ready(c_ready[c]), .wl_th(wl_th),
            .can(c_can[c]), .full(c_full[c]), .dead(c_dead[c]), .wp(c_wp[c]),
            .as_go(as_go && as_ch == CHW'(c)), .as_lpn(as_lpn),
            .q_push(q_push && q_ch == CHW'(c)), .q_slot(q_slot),
            .f_req(c_req[c]), .f_ctl(c_rctl[c]), .f_slot(c_rslot[c]), .f_op(c_rop[c]), .f_blk(c_rblk[c]),
            .f_page(c_rpage[c]), .f_info(c_rinfo[c]), .f_gnt(g_any && g_ch == CHW'(c)),
            .r_done(fr_valid && fr_ctl && fr_ch == CHW'(c)), .r_fail(fr_fail), .r_ec(fr_ec),
            .r_hfail(fr_hfail && fr_ch == CHW'(c)),
            .m_req(c_mreq[c]), .m_op(c_mop[c]), .m_lpn(c_mlpn[c]), .m_old(c_mold[c]), .m_new(c_mnew[c]),
            .m_done(m_done && m_src == (CHW+1)'(c)), .m_hit(m_hit),
            .ev(ev && ev_ch == CHW'(c)), .ev_inc(ev_inc), .ev_host(ev_host), .ev_blk(ev_blk),
            .t_req(t_req && t_ch == CHW'(c)), .t_blk(t_blk), .t_ack(c_tack[c]), .t_data(c_tdata[c]),
            .n_free(c_free[c]), .n_good(c_good[c]), .n_valid(c_valid[c]), .n_wl(c_wl[c])
        );
    end

    // ------------------------------------------------------------------ host commands: one slot per command at work
    typedef enum logic [2:0] {S_FREE, S_MAP, S_WRITE, S_FLASH, S_SET, S_DONE} slot_t;
    // S_MAP read or trim waits for the map, S_WRITE write waits for a page, S_FLASH command queued or in the flash,
    // S_SET programmed, waits for the map, S_DONE waits for the answer port
    logic [T-1:0][2:0]     s_st;
    logic [T-1:0][1:0]     s_op;
    logic [T-1:0][LW-1:0]  s_lpn;
    logic [T-1:0][TW-1:0]  s_tag;
    logic [T-1:0][PPW-1:0] s_ppn;
    logic [T-1:0][2:0]     s_res;

    logic           i_v;                                     // input register
    logic [1:0]     i_op;
    logic [LW-1:0]  i_lpn;
    logic [TW-1:0]  i_tag;
    logic           i_go;
    logic [T-1:0]   v_free, v_map, v_write, v_done, v_same;
    logic           any_free, any_map, any_write, any_done, any_can;
    logic [SW-1:0]  p_free, p_map, p_write, p_done, r_map, r_write, r_done;
    logic [CHW-1:0] p_can, r_can;
    logic           a_v, a_ref;                              // write at the choice of a page: channel found, no space
    logic [SW-1:0]  a_slot;
    logic           q_rd, hf_wr;

    always_comb
        for (int i = 0; i < T; i++) begin
            v_free[i]  = s_st[i] == S_FREE;
            v_map[i]   = s_st[i] == S_MAP || s_st[i] == S_SET;
            v_write[i] = s_st[i] == S_WRITE;
            v_done[i]  = s_st[i] == S_DONE;
            v_same[i]  = s_st[i] != S_FREE && s_lpn[i] == i_lpn;
        end

    ftl_rr #(.N(T))  u_free  (.req(v_free),  .last({SW{1'b1}}), .any(any_free),  .idx(p_free));
    ftl_rr #(.N(T))  u_map   (.req(v_map),   .last(r_map),      .any(any_map),   .idx(p_map));
    ftl_rr #(.N(T))  u_write (.req(v_write), .last(r_write),    .any(any_write), .idx(p_write));
    ftl_rr #(.N(T))  u_done  (.req(v_done),  .last(r_done),     .any(any_done),  .idx(p_done));
    ftl_rr #(.N(CH)) u_can   (.req(c_can),   .last(r_can),      .any(any_can),   .idx(p_can));

    assign i_go    = i_v && any_free && v_same == '0;
    assign h_ready = ready && (!i_v || i_go);
    assign as_go   = a_v && c_can[as_ch] && !q_rd;
    assign as_lpn  = s_lpn[a_slot];

    // ------------------------------------------------------------------ map
    typedef enum logic [2:0] {M_CLEAR, M_PICK, M_LOAD, M_READ, M_OUT, M_TEST, M_WRITE, M_COUNT} map_t;
    map_t           m_st;
    logic [PPW:0]   l2p [0:LPNS-1];                          // {mapped, physical page}; {0, 1}: data lost
    logic [PPW:0]   l2p_q, m_cur, m_new;
    logic [LW-1:0]  m_lpn;
    logic [PPW-1:0] m_old;
    logic [SW-1:0]  m_slot;
    logic           m_host, m_hset, m_wr, m_cond, m_any, m_upd;
    logic [1:0]     m_hop;
    logic [CHW:0]   m_pick;
    logic [CHW-1:0] m_c;

    ftl_rr #(.N(CH + 1)) u_src (.req({any_map, c_mreq}), .last(m_src), .any(m_any), .idx(m_pick));

    assign m_c    = m_src[CHW-1:0];
    assign m_done = m_st == M_COUNT;
    assign q_rd   = m_done && m_host && m_hop == 2'd0 && m_cur[PPW];                // a read goes to the flash
    assign q_push = q_rd || as_go;
    assign q_ch   = q_rd ? m_cur[PPW-1 -: CHW] : as_ch;
    assign q_slot = q_rd ? m_slot : a_slot;
    // valid counts: the old page in M_WRITE, the new one in M_COUNT
    assign ev      = (m_st == M_WRITE && m_upd && m_cur[PPW]) || (m_st == M_COUNT && m_upd && m_new[PPW]);
    assign ev_inc  = m_st == M_COUNT;
    assign ev_host = m_host;
    assign {ev_ch, ev_blk} = ev_inc ? m_new[PPW-1 -: CHW+BW] : m_cur[PPW-1 -: CHW+BW];

    always_ff @(posedge clk) begin
        if (!rst && (m_st == M_CLEAR || (m_st == M_WRITE && m_upd))) l2p[m_lpn] <= (m_st == M_CLEAR) ? '0 : m_new;
        l2p_q <= l2p[m_lpn];
        if (m_st == M_OUT) m_cur <= l2p_q;
    end

    always_ff @(posedge clk) begin
        case (m_st)
            M_CLEAR: begin
                m_lpn <= m_lpn + 1'b1;
                if (m_lpn == LW'(LPNS - 1)) m_st <= M_PICK;
            end
            M_PICK: if (m_any) begin
                m_src  <= m_pick;
                m_slot <= p_map;
                m_st   <= M_LOAD;
            end
            M_LOAD: begin
                m_host <= m_src[CHW];
                m_hset <= s_st[m_slot] == S_SET;
                m_hop  <= s_op[m_slot];
                m_old  <= {m_c, c_mold[m_c]};
                m_cond <= !m_src[CHW];
                if (m_src[CHW]) begin
                    m_lpn <= s_lpn[m_slot];
                    m_new <= (s_st[m_slot] == S_SET) ? {1'b1, s_ppn[m_slot]} : '0;
                    m_wr  <= s_op[m_slot] != 2'd0;
                    r_map <= m_slot;
                end else begin
                    m_lpn <= c_mlpn[m_c];
                    m_new <= (c_mop[m_c] == Q_MOVE) ? {1'b1, m_c, c_mnew[m_c]} : (PPW+1)'(1);
                    m_wr  <= c_mop[m_c] != Q_LOOK;
                end
                m_st <= M_READ;
            end
            M_READ:  m_st <= M_OUT;
            M_OUT:   m_st <= M_TEST;
            M_TEST: begin
                m_hit <= m_cur == {1'b1, m_old};
                m_upd <= m_wr && (!m_cond || m_cur == {1'b1, m_old});
                m_st  <= M_WRITE;
            end
            M_WRITE: m_st <= M_COUNT;
            default: m_st <= M_PICK;
        endcase
        if (rst) begin
            m_st  <= M_CLEAR;
            m_lpn <= '0;
            m_src <= '0;
            r_map <= '0;
        end
    end

    always_ff @(posedge clk)
        if (rst) ready <= 1'b0;
        else     ready <= m_st != M_CLEAR && (&c_ready);

    // ------------------------------------------------------------------ slots
    assign hf_wr    = s_op[fr_slot] != 2'd0;                 // answer of the flash to a host write
    assign fr_hfail = fr_valid && !fr_ctl && fr_fail && hf_wr;

    always_ff @(posedge clk) begin
        if (!i_v || i_go) begin
            i_v   <= h_valid && h_ready;
            i_op  <= h_op;
            i_lpn <= h_lpn;
            i_tag <= h_tag;
        end
        if (i_go) begin
            s_op[p_free]  <= i_op;
            s_lpn[p_free] <= i_lpn;
            s_tag[p_free] <= i_tag;
            s_res[p_free] <= RANGE;
            if ((LW+1)'(i_lpn) >= (LW+1)'(LPNS)) s_st[p_free] <= S_DONE;
            else                                 s_st[p_free] <= (i_op == 2'd1) ? S_WRITE : S_MAP;
        end

        // page for a write
        a_ref <= 1'b0;
        if (!a_v && !a_ref) begin
            a_v    <= any_write && any_can;
            a_ref  <= any_write && (&c_full);
            a_slot <= p_write;
            as_ch  <= p_can;
        end else if (!c_can[as_ch]) a_v <= 1'b0;
        if (as_go) begin
            a_v           <= 1'b0;
            r_write       <= a_slot;
            r_can         <= as_ch;
            s_st[a_slot]  <= S_FLASH;
            s_ppn[a_slot] <= {as_ch, c_wp[as_ch]};
        end
        if (a_ref) begin
            s_st[a_slot]  <= S_DONE;
            s_res[a_slot] <= REFUSED;
        end

        // map
        if (m_done && m_host) begin
            if (q_rd) begin
                s_st[m_slot]  <= S_FLASH;
                s_ppn[m_slot] <= m_cur[PPW-1:0];
            end else begin
                s_st[m_slot]  <= S_DONE;
                s_res[m_slot] <= (m_hset || m_hop != 2'd0) ? OK : m_cur[0] ? LOST : UNMAPPED;
            end
        end

        // flash
        if (fr_valid && !fr_ctl) begin
            s_res[fr_slot] <= fr_fail ? LOST : OK;
            s_st[fr_slot]  <= !hf_wr ? S_DONE : fr_fail ? S_WRITE : S_SET;
        end

        // answers
        if (!hc_valid || hc_ready) begin
            hc_valid  <= any_done;
            hc_tag    <= s_tag[p_done];
            hc_status <= s_res[p_done];
            if (any_done) begin
                s_st[p_done] <= S_FREE;
                r_done       <= p_done;
            end
        end

        if (rst) begin
            i_v      <= 1'b0;
            a_v      <= 1'b0;
            a_ref    <= 1'b0;
            hc_valid <= 1'b0;
            s_st     <= '0;
            r_write  <= '0;
            r_can    <= '0;
            r_done   <= '0;
        end
    end

    // ------------------------------------------------------------------ flash commands: grant, slot data, output
    logic [CH-1:0]  g_ok, hold1, hold2;                      // no second grant before fl_ready can have changed
    logic           x_v, x_ctl, x_hwr;
    logic [CHW-1:0] x_ch;
    logic [SW-1:0]  x_slot;
    logic [2:0]     x_op;
    logic [BW-1:0]  x_blk;
    logic [PW-1:0]  x_page;
    logic [IW-1:0]  x_info;
    logic [PPW-1:0] x_ppn;
    logic [31:0]    n_host, n_move, n_erase, n_mark;

    assign g_ok  = c_req & fl_ready & ~hold1 & ~hold2;
    assign x_hwr = s_op[x_slot] != 2'd0;
    assign x_ppn = s_ppn[x_slot];
    ftl_rr #(.N(CH)) u_gnt (.req(g_ok), .last(x_ch), .any(g_any), .idx(g_ch));

    always_ff @(posedge clk) begin
        hold1 <= '0;
        if (g_any) hold1[g_ch] <= 1'b1;
        hold2 <= hold1;
        x_v   <= g_any;
        if (g_any) x_ch <= g_ch;
        x_ctl  <= c_rctl[g_ch];
        x_slot <= c_rslot[g_ch];
        x_op   <= c_rop[g_ch];
        x_blk  <= c_rblk[g_ch];
        x_page <= c_rpage[g_ch];
        x_info <= c_rinfo[g_ch];

        fc_valid <= x_v;
        fc_ch    <= x_ch;
        fc_ctl   <= x_ctl;
        fc_slot  <= x_slot;
        fc_tag   <= s_tag[x_slot];
        fc_op    <= x_ctl ? x_op : x_hwr ? F_PROG : F_READ;
        fc_info  <= x_ctl ? x_info : IW'(s_lpn[x_slot]);
        {fc_blk, fc_page} <= x_ctl ? {x_blk, x_page} : x_ppn[BW+PW-1:0];

        if (x_v && !x_ctl && x_hwr)          n_host  <= n_host + 1'b1;
        if (x_v && x_ctl && x_op == F_PROG)  n_move  <= n_move + 1'b1;
        if (x_v && x_ctl && x_op == F_ERASE) n_erase <= n_erase + 1'b1;
        if (x_v && x_ctl && x_op == F_MARK)  n_mark  <= n_mark + 1'b1;
        if (rst) begin
            hold1    <= '0;
            hold2    <= '0;
            x_v      <= 1'b0;
            x_ch     <= '0;
            fc_valid <= 1'b0;
            n_host   <= '0;
            n_move   <= '0;
            n_erase  <= '0;
            n_mark   <= '0;
        end
    end

    // ------------------------------------------------------------------ registers
    logic           r_open;                                  // a read is at work
    logic [15:0]    r_addr;
    logic [CHW-1:0] r_c;
    logic [31:0]    r_word;
    assign cfg_ready = !r_open;
    assign r_c       = r_addr[2 +: CHW];
    assign t_req     = r_open && r_addr[15];
    assign {t_ch, t_blk} = r_addr[CHW+BW-1:0];

    always_comb begin
        r_word = '0;
        if (r_addr[6]) begin
            if (int'(r_addr[5:2]) < CH && r_addr[14:7] == '0)
                case (r_addr[1:0])
                    2'd0:    r_word = 32'(c_free[r_c]);
                    2'd1:    r_word = 32'(c_good[r_c]);
                    2'd2:    r_word = 32'(c_valid[r_c]);
                    default: r_word = {15'd0, c_dead[r_c], c_wl[r_c]};
                endcase
        end else if (r_addr[14:3] == '0)
            case (r_addr[2:0])
                3'd0:    r_word = 32'({ready, c_dead});
                3'd1:    r_word = 32'(wl_th);
                3'd2:    r_word = n_host;
                3'd3:    r_word = n_move;
                3'd4:    r_word = n_erase;
                3'd5:    r_word = n_mark;
                default: r_word = '0;
            endcase
    end

    always_ff @(posedge clk) begin
        cfg_rvalid <= 1'b0;
        if (cfg_valid && cfg_ready) begin
            if (cfg_we) begin
                if (cfg_addr == 16'd1) wl_th <= cfg_wdata[EW-1:0];
            end else begin
                r_open <= 1'b1;
                r_addr <= cfg_addr;
            end
        end
        if (r_open && (!r_addr[15] || c_tack[t_ch])) begin
            r_open     <= 1'b0;
            cfg_rvalid <= 1'b1;
            cfg_rdata  <= r_addr[15] ? c_tdata[t_ch] : r_word;
        end
        if (rst) begin
            r_open     <= 1'b0;
            cfg_rvalid <= 1'b0;
            wl_th      <= EW'(WL_TH);
        end
    end
endmodule

// Blocks of one channel: open blocks, garbage collection, wear levelling, bad blocks, and the queue in front of the flash.
module ftl_channel #(
    parameter int BLK = 1024, PG = 128, LW = 20, SW = 5, EW = 16, IW = 20, GC_LO = 6, RSV = 2,
    localparam int BW = $clog2(BLK),
    localparam int PW = $clog2(PG),
    localparam int VW = BW + PW + 1
) (
    input  logic             clk, rst,
    output logic             ready,                          // all blocks checked
    input  logic [EW-1:0]    wl_th,
    output logic             can, full, dead,                // takes a host page; no space; given up
    output logic [BW+PW-1:0] wp,
    input  logic             as_go,                          // host page wp is taken for as_lpn
    input  logic [LW-1:0]    as_lpn,
    input  logic             q_push,
    input  logic [SW-1:0]    q_slot,
    output logic             f_req, f_ctl,                   // flash command: own one (f_ctl) or that of a slot
    output logic [SW-1:0]    f_slot,
    output logic [2:0]       f_op,
    output logic [BW-1:0]    f_blk,
    output logic [PW-1:0]    f_page,
    output logic [IW-1:0]    f_info,
    input  logic             f_gnt,
    input  logic             r_done, r_fail,                 // answer to an own command
    input  logic [EW-1:0]    r_ec,
    input  logic             r_hfail,                        // a host page could not be programmed
    output logic             m_req,
    output logic [1:0]       m_op,
    output logic [LW-1:0]    m_lpn,
    output logic [BW+PW-1:0] m_old, m_new,
    input  logic             m_done, m_hit,
    input  logic             ev, ev_inc, ev_host,
    input  logic [BW-1:0]    ev_blk,
    input  logic             t_req,
    input  logic [BW-1:0]    t_blk,
    output logic             t_ack,
    output logic [31:0]      t_data,
    output logic [BW:0]      n_free, n_good,
    output logic [VW-1:0]    n_valid,
    output logic [15:0]      n_wl
);
    localparam logic [2:0] F_READ = 3'd0, F_PROG = 3'd1, F_ERASE = 3'd2, F_CHECK = 3'd3, F_MARK = 3'd4;
    localparam logic [1:0] Q_LOOK = 2'd0, Q_MOVE = 2'd1, Q_LOSE = 2'd2;
    localparam logic [1:0] B_FREE = 2'd0, B_OPEN = 2'd1, B_CLOSED = 2'd2, B_BAD = 2'd3;
    localparam logic [PW-1:0] PLAST = PW'(PG - 1);

    typedef enum logic [4:0] {
        C_CHECK, C_CHECKED, C_IDLE, C_CLOSE, C_SCAN, C_PICK, C_WAIT, C_ERASE, C_OPEN, C_BAD,
        C_PAGE, C_LPN, C_LOOK, C_READ, C_LOSE, C_ROOM, C_PUT, C_PROG, C_PBAD, C_MOVE, C_FULL, C_NEXT, C_MARK, C_END, C_DEAD
    } state_t;
    typedef enum logic [1:0] {J_HOST, J_MOVE, J_GC} job_t;   // what a scan is for: host block, relocation block, block to empty

    state_t        st;
    job_t          job;
    logic          sent;                                     // own command is in the flash
    logic [BW-1:0] v_blk, a_blk;                             // block being emptied, block being opened
    logic [PW-1:0] v_page, v_last;
    logic [EW-1:0] v_ec, a_ec;
    logic          v_ret, a_bad;
    logic          h_have, h_end, h_ret, g_have;             // open blocks: host, relocation
    logic [BW-1:0] h_blk, g_blk;
    logic [PW-1:0] h_page, h_last, g_page;                   // h_last: last page given out
    logic [EW-1:0] h_ec, g_ec;
    logic          wl_last, wl_now, retry;                   // retry: something changed since the start of the last scan for a collection
    logic [BW:0]   n_ret, chk;                               // closed blocks to be marked bad; check counter

    // ------------------------------------------------------------------ queue of slot numbers for the flash
    logic [SW-1:0] que [0:(1 << SW)-1];
    logic [SW-1:0] q_wp, q_rp;
    logic [SW:0]   q_n, q_nn, behind;                        // entries; entries an erase or mark has to wait for
    logic          q_pop, c_req, turn;
    assign f_slot = que[q_rp];
    assign f_ctl  = c_req && (q_n == '0 || !turn);
    assign f_req  = c_req || q_n != '0;
    assign q_pop  = f_gnt && !f_ctl;
    assign q_nn   = q_n + (SW+1)'(q_push) - (SW+1)'(q_pop);
    always_ff @(posedge clk) begin
        if (q_push && !rst) que[q_wp] <= q_slot;
        if (q_push) q_wp <= q_wp + 1'b1;
        if (q_pop)  q_rp <= q_rp + 1'b1;
        q_n <= q_nn;
        if (f_gnt) turn <= f_ctl;                            // own commands and queue take turns
        if (rst) begin
            q_wp <= '0;
            q_rp <= '0;
            q_n  <= '0;
            turn <= 1'b0;
        end
    end

    // ------------------------------------------------------------------ space
    logic [SW:0]   pend;                                     // host pages given out, not yet in the map
    logic [VW-1:0] cap;
    logic          room;
    assign wp   = {h_blk, h_page};
    assign can  = h_have && !h_end && !h_ret && !dead && room;
    always_ff @(posedge clk) begin
        cap  <= (n_good > (BW+1)'(GC_LO + 3)) ? {n_good - (BW+1)'(GC_LO + 3), {PW{1'b0}}} : '0;
        full <= dead || n_valid >= cap;
        room <= (VW+1)'(n_valid) + (VW+1)'(pend) < (VW+1)'(cap);
        pend <= pend + (SW+1)'(as_go) - (SW+1)'(r_hfail) - (SW+1)'(ev && ev_inc && ev_host);
        if (ev) n_valid <= ev_inc ? n_valid + 1'b1 : n_valid - 1'b1;
        if (rst) begin
            pend    <= '0;
            n_valid <= '0;
        end
    end

    // ------------------------------------------------------------------ block table and valid counts
    // One read port each, in this order: change of a count, register port, scan.
    logic [EW+PW+2:0] info [0:BLK-1];                        // {state, retired, last page given out, erase count}
    logic [PW:0]      cnt  [0:BLK-1];
    logic [EW+PW+2:0] i_q, i_wd;
    logic [1:0]       i_st;
    logic             i_ret;
    logic [PW-1:0]    i_last;
    logic [EW-1:0]    i_ec;
    logic [PW:0]      c_q, c_new, c_last;
    logic             i_we;
    logic [BW-1:0]    i_wa, t_a, e1_blk, e2_blk, s1_blk;
    logic             e1, e1_inc, e2, s_go, s1, t_go, t1;
    logic [BW:0]      s_ptr;
    logic             s_wait;

    assign {i_st, i_ret, i_last, i_ec} = i_q;
    assign t_go  = t_req && !ev && !t1 && !t_ack;
    assign s_go  = st == C_SCAN && !s_ptr[BW] && !ev && !t_go;
    assign t_a   = ev ? ev_blk : t_go ? t_blk : s_ptr[BW-1:0];
    assign c_new = ((e2 && e2_blk == e1_blk) ? c_last : c_q) + (e1_inc ? (PW+1)'(1) : {(PW+1){1'b1}});
    always_ff @(posedge clk) begin
        i_q <= info[t_a];
        if (!rst && i_we) info[i_wa] <= i_wd;
    end
    always_ff @(posedge clk) begin
        c_q <= cnt[t_a];
        if (!rst && (e1 || st == C_CHECKED)) cnt[e1 ? e1_blk : i_wa] <= e1 ? c_new : '0;
    end
    always_ff @(posedge clk) begin
        e1     <= ev;
        e1_inc <= ev_inc;
        e1_blk <= ev_blk;
        e2     <= e1;
        e2_blk <= e1_blk;
        c_last <= c_new;
        s1     <= s_go;
        s1_blk <= s_ptr[BW-1:0];
        t1     <= t_go;
        t_ack  <= t1;
        t_data <= {i_st, i_ret, 13'(c_q), 16'(i_ec)};
        if (rst) begin
            e1    <= 1'b0;
            e2    <= 1'b0;
            s1    <= 1'b0;
            t1    <= 1'b0;
            t_ack <= 1'b0;
        end
    end

    // results of a scan: free block with the lowest and the highest erase count, retired block, closed block with the fewest
    // valid pages and with the lowest erase count, highest erase count of the channel
    logic          fr_v, cl_v, rt_v;
    logic [BW-1:0] lo_blk, hi_blk, few_blk, cold_blk, rt_blk;
    logic [EW-1:0] lo_ec, hi_ec, few_ec, cold_ec, rt_ec, max_ec;
    logic [PW-1:0] rt_last;
    logic [PW:0]   few_n;
    always_ff @(posedge clk)
        if (st != C_SCAN && st != C_PICK) begin
            fr_v   <= 1'b0;
            cl_v   <= 1'b0;
            rt_v   <= 1'b0;
            max_ec <= '0;
        end else if (s1) begin
            if (i_st == B_FREE) begin
                fr_v <= 1'b1;
                if (!fr_v || i_ec < lo_ec) {lo_blk, lo_ec} <= {s1_blk, i_ec};
                if (!fr_v || i_ec > hi_ec) {hi_blk, hi_ec} <= {s1_blk, i_ec};
            end
            if (i_st == B_CLOSED && i_ret) begin
                rt_v <= 1'b1;
                {rt_blk, rt_last, rt_ec} <= {s1_blk, i_last, i_ec};
            end
            if (i_st == B_CLOSED && !i_ret) begin
                cl_v <= 1'b1;
                if (!cl_v || c_q < few_n)    {few_blk, few_n, few_ec} <= {s1_blk, c_q, i_ec};
                if (!cl_v || i_ec < cold_ec) {cold_blk, cold_ec}      <= {s1_blk, i_ec};
            end
            if (i_st != B_BAD && i_ec > max_ec) max_ec <= i_ec;
        end

    // ------------------------------------------------------------------ logical page of each physical page
    logic [LW-1:0]    p2l [0:BLK*PG-1];
    logic [LW-1:0]    p2l_q, lpn;
    logic             p_we;
    logic [BW+PW-1:0] p_wa;
    assign p_we = as_go || st == C_PUT;                      // C_PUT waits while as_go is high
    assign p_wa = as_go ? wp : {g_blk, g_page};
    always_ff @(posedge clk) begin
        if (p_we && !rst) p2l[p_wa] <= as_go ? as_lpn : lpn;
        p2l_q <= p2l[{v_blk, v_page}];
        if (st == C_LPN) lpn <= p2l_q;
    end

    // ------------------------------------------------------------------ control
    assign wl_now = wl_th != '0 && !wl_last && cl_v && max_ec - cold_ec > wl_th;

    // own flash commands: one state each
    always_comb begin
        c_req  = !sent;
        f_op   = F_READ;
        f_blk  = v_blk;
        f_page = v_page;
        f_info = '0;
        case (st)
            C_CHECK: begin f_op = F_CHECK; f_blk = chk[BW-1:0]; end
            C_ERASE: begin f_op = F_ERASE; f_blk = a_blk; f_info = IW'(a_ec); c_req = !sent && behind == '0; end
            C_READ:  f_op = F_READ;
            C_PROG:  begin f_op = F_PROG; f_blk = g_blk; f_page = g_page; f_info = IW'(lpn); end
            C_BAD:   begin f_op = F_MARK; f_blk = a_blk; end
            C_MARK:  begin f_op = F_MARK; c_req = !sent && behind == '0; end
            default: c_req = 1'b0;
        endcase
    end

    assign m_req = st == C_LOOK || st == C_MOVE || st == C_LOSE;
    assign m_op  = (st == C_LOOK) ? Q_LOOK : (st == C_MOVE) ? Q_MOVE : Q_LOSE;
    assign m_lpn = lpn;
    assign m_old = {v_blk, v_page};
    assign m_new = {g_blk, g_page};

    // block table writes
    always_comb begin
        i_we = 1'b1;
        i_wa = a_blk;
        i_wd = {a_bad ? B_BAD : B_OPEN, 1'b0, PLAST, a_ec};
        case (st)
            C_CHECKED: begin i_wa = chk[BW-1:0]; i_wd = {a_bad ? B_BAD : B_FREE, 1'b0, PLAST, a_ec}; end
            C_OPEN:    ;
            C_CLOSE:   begin i_wa = h_blk; i_wd = {B_CLOSED, h_ret, h_last, h_ec}; end
            C_PBAD:    begin i_wa = g_blk; i_wd = {B_CLOSED, 1'b1, g_page, g_ec}; end
            C_FULL:    begin i_wa = g_blk; i_wd = {B_CLOSED, 1'b0, PLAST, g_ec}; end
            C_END:     begin i_wa = v_blk; i_wd = {v_ret ? B_BAD : B_FREE, 1'b0, PLAST, v_ec}; end
            default:   i_we = 1'b0;
        endcase
    end

    always_ff @(posedge clk) begin
        if (f_gnt && f_ctl) sent <= 1'b1;
        if (r_done)         sent <= 1'b0;
        if (q_pop && behind != '0) behind <= behind - 1'b1;
        if (ev && !ev_inc)  retry <= 1'b1;
        if (as_go) begin
            h_last <= h_page;
            h_page <= h_page + 1'b1;
            if (h_page == PLAST) h_end <= 1'b1;
        end
        if (r_hfail) h_ret <= 1'b1;

        case (st)
            // after the reset: marks and erase counts of all blocks
            C_CHECK: if (r_done) begin
                a_bad <= r_fail;
                a_ec  <= r_ec;
                st    <= C_CHECKED;
            end
            C_CHECKED: begin
                if (!a_bad) begin
                    n_free <= n_free + 1'b1;
                    n_good <= n_good + 1'b1;
                end
                chk <= chk + 1'b1;
                st  <= (chk == (BW+1)'(BLK - 1)) ? C_IDLE : C_CHECK;
            end

            C_IDLE: begin
                ready  <= 1'b1;
                s_ptr  <= '0;
                s_wait <= 1'b0;
                if (h_have && (h_end || h_ret)) begin
                    if (pend == '0) st <= C_CLOSE;
                end else if (!h_have && n_free > (BW+1)'(RSV)) begin
                    job <= J_HOST;
                    st  <= C_SCAN;
                end else if (retry && (n_ret != '0 || n_free <= (BW+1)'(GC_LO))) begin
                    job   <= J_GC;
                    retry <= ev && !ev_inc;                  // a page that becomes invalid during the scan starts another one
                    st    <= C_SCAN;
                end
            end
            C_CLOSE: begin
                h_have <= 1'b0;
                retry  <= 1'b1;
                if (h_ret) begin
                    n_ret  <= n_ret + 1'b1;
                    n_good <= n_good - 1'b1;
                end
                st <= C_IDLE;
            end

            C_SCAN: begin
                if (s_go) s_ptr <= s_ptr + 1'b1;
                s_wait <= s_ptr[BW];
                if (s_wait) st <= C_PICK;
            end
            C_PICK: begin
                a_blk  <= (job == J_HOST) ? lo_blk : hi_blk;
                a_ec   <= (job == J_HOST) ? lo_ec : hi_ec;
                if (job != J_GC) st <= C_WAIT;
                else begin
                    v_page <= '0;
                    v_ret  <= rt_v;
                    v_last <= rt_v ? rt_last : PLAST;
                    {v_blk, v_ec} <= rt_v ? {rt_blk, rt_ec} : wl_now ? {cold_blk, cold_ec} : {few_blk, few_ec};
                    if (!rt_v) wl_last <= wl_now;
                    if (!rt_v && wl_now) n_wl <= n_wl + 1'b1;
                    if (rt_v || wl_now || (cl_v && !few_n[PW])) st <= C_PAGE;
                    else st <= C_IDLE;
                end
            end

            // erase and open a block
            C_WAIT: begin
                behind <= q_nn;
                if (a_ec != '1) a_ec <= a_ec + 1'b1;
                st <= C_ERASE;
            end
            C_ERASE: if (r_done) begin
                a_bad <= r_fail;
                st    <= C_OPEN;
            end
            C_OPEN: begin
                n_free <= n_free - 1'b1;
                if (a_bad) begin
                    n_good <= n_good - 1'b1;
                    st     <= C_BAD;
                end else if (job == J_HOST) begin
                    {h_have, h_blk, h_ec} <= {1'b1, a_blk, a_ec};
                    h_page <= '0;
                    h_end  <= 1'b0;
                    h_ret  <= 1'b0;
                    st     <= C_IDLE;
                end else begin
                    {g_have, g_blk, g_ec} <= {1'b1, a_blk, a_ec};
                    g_page <= '0;
                    st     <= C_PUT;
                end
            end
            C_BAD: if (r_done) st <= (job == J_HOST) ? C_IDLE : C_ROOM;

            // empty block v_blk page by page
            C_PAGE: st <= C_LPN;
            C_LPN:  st <= C_LOOK;
            C_LOOK: if (m_done) st <= m_hit ? C_READ : C_NEXT;
            C_READ: if (r_done) st <= r_fail ? C_LOSE : C_ROOM;
            C_LOSE: if (m_done) st <= C_NEXT;
            C_ROOM: begin
                s_ptr  <= '0;
                s_wait <= 1'b0;
                job    <= J_MOVE;
                st     <= g_have ? C_PUT : (n_free != '0) ? C_SCAN : C_DEAD;
            end
            C_PUT:  if (!as_go) st <= C_PROG;
            C_PROG: if (r_done) st <= r_fail ? C_PBAD : C_MOVE;
            C_PBAD: begin
                g_have <= 1'b0;
                n_ret  <= n_ret + 1'b1;
                n_good <= n_good - 1'b1;
                st     <= C_ROOM;
            end
            C_MOVE: if (m_done) begin
                g_page <= g_page + 1'b1;
                st     <= (g_page == PLAST) ? C_FULL : C_NEXT;
            end
            C_FULL: begin
                g_have <= 1'b0;
                st     <= C_NEXT;
            end
            C_NEXT: begin
                behind <= q_nn;                              // reads of this block may still be queued
                v_page <= v_page + 1'b1;
                st     <= (v_page != v_last) ? C_PAGE : v_ret ? C_MARK : C_END;
            end
            C_MARK: if (r_done) st <= C_END;
            C_END: begin
                if (v_ret) n_ret  <= n_ret - 1'b1;
                else       n_free <= n_free + 1'b1;
                retry <= 1'b1;
                st    <= C_IDLE;
            end
            default: dead <= 1'b1;                           // C_DEAD
        endcase

        if (rst) begin
            st      <= C_CHECK;
            sent    <= 1'b0;
            behind  <= '0;
            chk     <= '0;
            ready   <= 1'b0;
            dead    <= 1'b0;
            n_free  <= '0;
            n_good  <= '0;
            n_ret   <= '0;
            n_wl    <= '0;
            h_have  <= 1'b0;
            h_end   <= 1'b0;
            h_ret   <= 1'b0;
            g_have  <= 1'b0;
            wl_last <= 1'b0;
            retry   <= 1'b0;
        end
    end
endmodule

// Round robin: the first request after position last.
module ftl_rr #(parameter int N = 8, localparam int W = $clog2(N)) (
    input  logic [N-1:0] req,
    input  logic [W-1:0] last,
    output logic         any,
    output logic [W-1:0] idx
);
    logic [N-1:0] above, sel, one;
    assign above = req & (({N{1'b1}} << last) << 1);
    assign sel   = (above != '0) ? above : req;
    assign one   = sel & (~sel + 1'b1);                      // lowest bit of sel
    assign any   = req != '0;
    for (genvar b = 0; b < W; b++) begin : g_bit
        logic [N-1:0] m;                                     // positions with bit b set
        for (genvar i = 0; i < N; i++) begin : g_m
            assign m[i] = 1'((i >> b) & 1);
        end
        assign idx[b] = |(one & m);
    end
endmodule
