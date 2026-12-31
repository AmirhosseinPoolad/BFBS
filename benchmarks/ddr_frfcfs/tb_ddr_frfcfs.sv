// Self-checking bench for ddr_frfcfs. Each harness holds one configuration and three independent parts:
//   - a DRAM with its PHY at the pins: checks every command against the state of the banks and every minimum distance by time stamps, keeps the
//     data, returns reads after a chosen delay with chosen gaps;
//   - a reference memory in the order of acceptance: predicts the data of every read;
//   - a model of the scheduler, written from the rules in the header with a list of requests in order of arrival and the clock numbers of the last
//     commands. It sees only the request port, phy_ready, rst and rd_valid and predicts every command, req_ready and idle in every clock.
// The default run takes all eleven configurations through directed and random traffic; one-clock resets come under load in a, b and c. +EXTENDED
// adds the long random runs and the wide reset sweeps. The bench stops after 20 errors, or when a controller with work inside does nothing.
`timescale 1ns/1ns
module dd_harness #(
  parameter int DQ = 8, ROWB = 14, IDW = 8, RQ = 8, WQ = 8, HASH = 1,
  parameter int CL = 11, CWL = 9, T_RCD = 7, T_RP = 6, T_RAS = 16, T_RRD_S = 4, T_RRD_L = 6, T_FAW = 21, T_CCD_S = 4, T_CCD_L = 5,
  parameter int T_WTR_S = 2, T_WTR_L = 5, T_WR = 8, T_RTP = 5, T_RFC = 40, T_REFI = 700,
  parameter int POSTPONE = 3, WHI = 6, WLO = 2, WMAX = 5, RMIN = 3, SKIP = 6, WR_WAIT = 30
) ();
  localparam int LB = 8*DQ, BW = 2*DQ, SW = DQ/4, AW = ROWB + 11, NIL = -100000;
  logic clk = 0, rst = 0, phy_ready = 0, on = 0;
  always #5 if (on) clk = ~clk;

  logic idle, req_valid = 0, req_ready, req_we = 0, rsp_valid, rsp_last, cs_n, act_n, wr_en, rd_valid = 0;
  logic [AW-1:0]  req_addr = 0;
  logic [IDW-1:0] req_id = 0, rsp_id;
  logic [BW-1:0]  req_wdata = 0, rsp_data, wr_data, rd_data = 0;
  logic [SW-1:0]  req_wstrb = 0, dm_n;
  logic [1:0]     bg, ba;
  logic [16:0]    a;
  ddr_frfcfs #(.DQ(DQ), .ROWB(ROWB), .IDW(IDW), .RQ(RQ), .WQ(WQ), .HASH(HASH != 0), .CL(CL), .CWL(CWL), .T_RCD(T_RCD), .T_RP(T_RP), .T_RAS(T_RAS),
    .T_RRD_S(T_RRD_S), .T_RRD_L(T_RRD_L), .T_FAW(T_FAW), .T_CCD_S(T_CCD_S), .T_CCD_L(T_CCD_L), .T_WTR_S(T_WTR_S), .T_WTR_L(T_WTR_L),
    .T_WR(T_WR), .T_RTP(T_RTP), .T_RFC(T_RFC), .T_REFI(T_REFI), .POSTPONE(POSTPONE), .WHI(WHI), .WLO(WLO), .WMAX(WMAX), .RMIN(RMIN),
    .SKIP(SKIP), .WR_WAIT(WR_WAIT)) dut (.*);

  int errors = 0, seed = 1, now = 0;
  function automatic int rnd(input int n);
    rnd = $unsigned($random(seed)) % n;
  endfunction
  function automatic logic [LB-1:0] rnd_line(input int dummy);
    for (int i = 0; i < LB; i += 32) rnd_line = {rnd_line, $random(seed)};
  endfunction
  task fail(input string what);
    begin
      errors++;
      tb_ddr_frfcfs.total++;
      if (tb_ddr_frfcfs.total <= 20) $display("ERROR %m %0d (clock %0d): %s", $time, now, what);
      if (tb_ddr_frfcfs.total == 20) begin $display("FAIL stopped after 20 errors"); $finish; end
    end
  endtask

  // ---------------------------------------------------------------- addresses in use: eight rows, all banks and columns
  logic [ROWB-1:0] rowtab [8];
  logic [LB-1:0]   refm [16384];            // {row number, request address below the row}
  logic [LB-1:0]   dram [16384];            // {row number, bank group, bank, column}
  int              n_tables = 0, w_base = 0;   // tables made; writes accepted before the present one
  function automatic int row_no(input logic [ROWB-1:0] r);
    row_no = -1;
    for (int i = 0; i < 8; i++) if (rowtab[i] == r) row_no = i;
  endfunction
  function automatic int bank_of(input logic [AW-1:0] x);      // 4 * group + bank
    int g, b;
    g = x % 4; b = (x / 512) % 4;
    if (HASH != 0) begin g = g ^ ((x / 2048) % 4); b = b ^ ((x / 8192) % 4); end
    bank_of = 4*g + b;
  endfunction
  function automatic int dram_no(input logic [AW-1:0] x);
    dram_no = row_no(x[AW-1:11])*2048 + bank_of(x)*128 + (x / 4) % 128;
  endfunction
  task new_rows;                            // only while nothing is under way
    logic [AW-1:0] x;
    logic again;
    begin
      again = 1;
      while (again) begin                   // rows 3 and 2 differ in the top bit only, 5 and 4 in another one each time
        for (int i = 0; i < 8; i++) rowtab[i] = $random(seed);
        rowtab[0] = '0; rowtab[1] = '1;
        rowtab[3] = rowtab[2] ^ (ROWB'(1) << (ROWB-1));
        rowtab[5] = rowtab[4] ^ (ROWB'(1) << (n_tables % ROWB));
        again = 0;
        for (int i = 0; i < 8; i++) for (int j = 0; j < i; j++) if (rowtab[i] == rowtab[j]) again = 1;
      end
      w_base = n_writes;
      n_tables++;
      for (int i = 0; i < 16384; i++) begin
        x = {rowtab[i / 2048], 11'(i)};
        refm[i] = rnd_line(0);
        dram[dram_no(x)] = refm[i];
      end
    end
  endtask

  // ---------------------------------------------------------------- source of requests: a script first, then random ones
  int  s_n = 0, s_p = 0;                    // script: number of requests, next one
  logic [AW:0] script [1024];
  int  gen_n = 0;                           // random requests still to make
  int  p_we = 50, p_idle = 0, n_rows = 8, n_cols = 128, n_ba = 4, n_bg = 4, seq = 0;
  logic [AW-1:0] seq_a = 0;
  int  s_beat = 0, next_id = 0;
  logic [255:0]  id_used = '0;
  task draw;                                // the next request, or none
    begin
      req_valid <= 1'b0;
      if (s_p < s_n) begin
        {req_we, req_addr} <= script[s_p];
        s_p = s_p + 1;
        req_valid <= 1'b1;
      end else if (gen_n > 0 && rnd(100) >= p_idle) begin
        gen_n = gen_n - 1;
        req_we <= rnd(100) < p_we;
        if (seq != 0) begin req_addr <= seq_a; seq_a = {seq_a[AW-1:11], 11'(seq_a[10:0] + 1)}; end
        else req_addr <= {rowtab[rnd(n_rows)], 2'(rnd(n_ba)), 7'(rnd(n_cols)), 2'(rnd(n_bg))};
        req_valid <= 1'b1;
      end
      while (id_used[next_id % (1 << IDW)]) next_id = next_id + 1;
      req_id    <= IDW'(next_id);
      next_id   = next_id + 1;
      req_wdata <= rnd_line(0);
      req_wstrb <= rnd(3) == 0 ? SW'($random(seed)) : '1;
    end
  endtask
  task source_step;
    if (rst) begin s_beat = 0; draw; end
    else if (req_valid && req_ready) begin
      if (s_beat == 0 ? req_we : s_beat < 3) begin
        s_beat = s_beat + 1;
        req_wdata <= rnd_line(0);
        req_wstrb <= rnd(3) == 0 ? SW'($random(seed)) : '1;
        req_addr  <= $random(seed);         // only the first beat counts
        req_we    <= $random(seed);
        if (p_idle > 0 && rnd(100) < p_idle) req_valid <= 1'b0;
      end else begin s_beat = 0; draw; end
    end else if (!req_valid) begin
      if (s_beat == 0) draw; else req_valid <= rnd(100) >= p_idle;
    end
  endtask

  // ---------------------------------------------------------------- model of the scheduler
  // requests in order of arrival, numbered without end, kept in a ring of 1024
  logic [AW-1:0] q_a [1024];
  logic [IDW-1:0] q_id [1024];
  int            q_bank [1024], q_block [1024], q_since [1024];  // q_block: older ones to the same address that wait
  logic [LB-1:0] q_exp [1024];
  int  tl = 0;                              // number of the next one
  int  list [2][128], ln [2], n_block = 0;  // numbers of the waiting reads [0], writes [1]; reads that wait for a write
  int  l_act [16], l_pre [16], l_rd [16], l_wr [16], g_act [4], g_rd [4], g_wr [4], a_act, a_rd, a_wr, acts [4];
  logic open [16];
  logic [ROWB-1:0] orow [16];
  int  cand_c [2], cand_r [2], skipped [2]; // chosen in the clock before: request for a column, for a row command
  logic any_q [2], waits_q, waits_qq, mode;
  int  w_places, sent, quiet, on_way, rbeat;
  int  w_end [256], we_h, we_t;             // clocks at which the places of sent writes become free
  int  start, ref_t, due;                   // clock of phy_ready, of the last refresh; refreshes due
  int  phase;                               // 0 off, 1 first wait, 2 to be closed, 3 to be refreshed, 4 refreshing, 5 running
  logic st_v, st_we;                        // input stage
  int  st_beat, st_q, last_data;
  int  m_cmd [3], m_bank [3], m_q [3];      // 0 none 1 ACT 2 RD 3 WR 4 PRE 5 PREA 6 REF; two clocks to the pins
  int  exp_q [256], ex_h, ex_t, ex_beat;    // reads sent, in order

  int cov_strict [2], cov_block, cov_full16, cov_hi, cov_max, cov_wait, cov_quiet, cov_min, cov_forced, cov_idle_ref, cov_rst_busy, cov_offer, cov_lost;
  int n_reads, n_writes, n_cmd [7], n_rst;

  function automatic logic col_legal(input int t, input int b, input int w);
    int g;
    g = b / 4;
    if (w != 0) col_legal = open[b] && t - l_act[b] >= T_RCD && t - g_wr[g] >= T_CCD_L && t - a_wr >= T_CCD_S && t - a_rd >= CL + 4 + 2 - CWL;
    else col_legal = open[b] && t - l_act[b] >= T_RCD && t - g_rd[g] >= T_CCD_L && t - a_rd >= T_CCD_S
                     && t - g_wr[g] >= CWL + 4 + T_WTR_L && t - a_wr >= CWL + 4 + T_WTR_S;
  endfunction
  function automatic logic pre_legal(input int t, input int b);
    pre_legal = t - l_act[b] >= T_RAS && t - l_rd[b] >= T_RTP && t - l_wr[b] >= CWL + 4 + T_WR;
  endfunction
  function automatic logic act_legal(input int t, input int b);
    act_legal = t - l_pre[b] >= T_RP && t - l_act[b] >= T_RAS + T_RP && t - g_act[b/4] >= T_RRD_L && t - a_act >= T_RRD_S && t - acts[0] >= T_FAW;
  endfunction
  task forget;
    begin
      ln[0] = 0; ln[1] = 0; n_block = 0; mode = 0; waits_q = 0; waits_qq = 0; w_places = 0; sent = 0; quiet = 0; on_way = 0; rbeat = 0;
      we_h = 0; we_t = 0; due = 0; phase = 0; st_v = 0; st_beat = 0; last_data = NIL; ex_h = 0; ex_t = 0; ex_beat = 0; id_used = '0;
      for (int b = 0; b < 16; b++) begin l_act[b] = NIL; l_pre[b] = NIL; l_rd[b] = NIL; l_wr[b] = NIL; open[b] = 0; end
      for (int g = 0; g < 4; g++) begin g_act[g] = NIL; g_rd[g] = NIL; g_wr[g] = NIL; acts[g] = NIL; end
      a_act = NIL; a_rd = NIL; a_wr = NIL;
      for (int w = 0; w < 2; w++) begin cand_c[w] = -1; cand_r[w] = -1; skipped[w] = 0; any_q[w] = 0; end
      for (int i = 0; i < 3; i++) m_cmd[i] = 0;
    end
  endtask

  int  cc, cb, cq, i, k, w, b, n;
  int  new_c [2], new_r [2];
  logic new_any [2], go, blocked, m_ready, m_idle, need, to_other;
  logic [127:0] can, hit;
  logic [15:0] wanted;
  logic [LB-1:0] in_line, in_mask;
  task model_step;
   begin
    // ---- outputs of this clock against the state left by the last one
    m_ready = !st_v || (st_we ? st_beat != 0 || w_places < WQ : ln[0] < RQ);
    m_idle  = !st_v && s_mid == 0 && ln[0] == 0 && ln[1] == 0 && w_places == 0 && on_way == 0 && !exp_rsp && now > last_data;
    if (started) begin
      if (req_ready !== m_ready) fail($sformatf("req_ready %b, expected %b", req_ready, m_ready));
      if (idle !== m_idle) fail($sformatf("idle %b, expected %b", idle, m_idle));
      check_pins;
    end

    // ---- command of this clock
    cc = 0; cb = 0; cq = -1;
    go = due >= POSTPONE || (due > 0 && !st_v && ln[0] == 0 && ln[1] == 0);
    if (phase == 5 && !go) begin
      w = mode;
      if (cand_c[w] >= 0 && col_legal(now, q_bank[cand_c[w] % 1024], w) && (w == 1 || on_way < 16)) begin
        cq = cand_c[w]; cc = 2 + w;
      end else if (cand_r[w] >= 0) begin
        b = q_bank[cand_r[w] % 1024];
        if (open[b] ? pre_legal(now, b) : act_legal(now, b)) begin cq = cand_r[w]; cc = open[b] ? 4 : 1; end
      end
      if (cq >= 0) cb = q_bank[cq % 1024];
      if (w == 0 && cand_c[0] >= 0 && on_way == 16) cov_full16++;
    end

    // ---- choice for the next clock, without the command of this one
    for (w = 0; w < 2; w++) begin
      new_c[w] = -1; new_r[w] = -1; new_any[w] = 0;
      n = skipped[w] == SKIP && ln[w] > 0 ? 1 : ln[w];         // the oldest alone, or all
      wanted = '0;
      for (i = 0; i < n; i++) begin
        k      = list[w][i] % 1024;
        can[i] = q_block[k] == 0 && q_since[k] <= now - 2;
        hit[i] = open[q_bank[k]] && orow[q_bank[k]] == q_a[k][AW-1:11];
        if (can[i]) new_any[w] = 1;
        if (can[i] && hit[i]) wanted[q_bank[k]] = 1;
      end
      for (i = 0; i < n; i++) if (can[i]) begin
        b = q_bank[list[w][i] % 1024];
        if (hit[i] && new_c[w] < 0) begin if (col_legal(now + 1, b, w)) new_c[w] = list[w][i]; end
        if (!hit[i] && new_r[w] < 0 && !wanted[b]) begin
          if (open[b] ? pre_legal(now + 1, b) : act_legal(now + 1, b)) new_r[w] = list[w][i];
        end
      end
    end
    blocked = n_block > 0;

    // ---- reads or writes
    need = ln[1] >= WHI || waits_qq;
    if (!mode) to_other = any_q[1] && (any_q[0] ? need && sent >= RMIN && skipped[0] != SKIP : need || quiet == WR_WAIT);
    else       to_other = !any_q[1] || (any_q[0] && skipped[1] != SKIP && ((ln[1] <= WLO && !waits_qq) || sent >= WMAX));
    if (!mode && to_other) begin
      if (ln[1] >= WHI) cov_hi++; else if (waits_qq) cov_wait++; else cov_quiet++;
      if (any_q[0] && sent == RMIN) cov_min++;
    end
    if (mode && to_other && any_q[1] && sent >= WMAX && ln[1] > WLO) cov_max++;
    quiet = ln[0] != 0 ? 0 : quiet < WR_WAIT ? quiet + 1 : quiet;
    if (cc == 2 || cc == 3) sent = sent < 255 ? sent + 1 : sent;
    waits_qq = waits_q; waits_q = blocked;

    // ---- refresh
    if (phase == 1 && now - start >= T_RFC && now - start >= T_RAS && now - start >= T_RTP
        && now - start >= CWL + 4 + T_WR && now - start >= T_RP && now - start >= T_RRD_L && now - start >= T_FAW
        && now - start >= T_CCD_L && now - start >= CL + 6 - CWL
        && now - start >= CWL + 4 + T_WTR_S && now - start >= CWL + 4 + T_WTR_L) phase = 2;
    else if (phase == 2) begin
      go = 1;
      for (b = 0; b < 16; b++) go = go && pre_legal(now, b);
      if (go) begin cc = 5; phase = 3; end
    end else if (phase == 3) begin
      go = 1;
      for (b = 0; b < 16; b++) go = go && now - l_pre[b] >= T_RP && now - l_act[b] >= T_RAS + T_RP;
      if (go) begin
        cc = 6; phase = 4; ref_t = now;
        if (due > 0) due = due - 1;
      end
    end else if (phase == 4) begin if (now == ref_t + T_RFC - 1) phase = 5; end
    else if (phase == 5 && go) begin
      phase = 2;
      if (due >= POSTPONE) cov_forced++; else cov_idle_ref++;
    end
    if (phase != 0 && now > start && (now - start) % T_REFI == 0) due = due + 1;
    if (phase == 0 && phy_ready) begin phase = 1; start = now; end

    // ---- effect of the command
    n_cmd[cc]++;
    if (cc == 1) begin
      open[cb] = 1; orow[cb] = q_a[cq % 1024][AW-1:11];
      l_act[cb] = now; g_act[cb/4] = now; a_act = now;
      acts[0] = acts[1]; acts[1] = acts[2]; acts[2] = acts[3]; acts[3] = now;
    end
    if (cc == 4) begin open[cb] = 0; l_pre[cb] = now; end
    if (cc == 5) for (b = 0; b < 16; b++) begin open[b] = 0; l_pre[b] = now; end
    if (cc == 2 || cc == 3) begin
      w = cc - 2;
      if (list[w][0] != cq) begin
        if (skipped[w] < SKIP) skipped[w]++;
        if (skipped[w] == SKIP) cov_strict[w]++;
      end else skipped[w] = 0;
      n = 0;
      for (i = 0; i < ln[w]; i++) if (list[w][i] != cq) begin list[w][n] = list[w][i]; n++; end
      if (n != ln[w] - 1) fail("model: request not found");
      ln[w] = n;
      for (int o = 0; o < 2; o++) if (w == 1 || o == 1)
        for (i = 0; i < ln[o]; i++) if (list[o][i] > cq && q_a[list[o][i] % 1024] == q_a[cq % 1024]) begin
          k = list[o][i] % 1024;
          q_block[k]--; q_since[k] = now; cov_block++;
          if (o == 0 && q_block[k] == 0) n_block--;
        end
      if (w == 0) begin
        a_rd = now; g_rd[cb/4] = now; l_rd[cb] = now; on_way++;
        exp_q[ex_t % 256] = cq; ex_t++;
      end else begin
        a_wr = now; g_wr[cb/4] = now; l_wr[cb] = now;
        w_end[we_t % 256] = now + CWL + 3; we_t++;
        last_data = now + CWL + 5;
      end
    end
    if (rd_valid) begin
      rbeat = (rbeat + 1) % 4;
      if (rbeat == 0) on_way--;
    end
    for (w = 0; w < 2; w++) begin cand_c[w] = new_c[w]; cand_r[w] = new_r[w]; any_q[w] = new_any[w]; end
    if (to_other) begin mode = !mode; sent = 0; end

    // ---- requests: from the input stage into the list, from the port into the stage
    if (st_v && m_ready) begin
      if (!st_we || st_beat == 3) begin
        k = tl % 1024;
        q_a[k] = st_a; q_id[k] = st_id; q_bank[k] = bank_of(st_a); q_since[k] = now; q_block[k] = 0;
        q_exp[k] = st_exp;
        for (int o = 0; o < 2; o++) if (st_we || o == 1)
          for (i = 0; i < ln[o]; i++) if (q_a[list[o][i] % 1024] == st_a) q_block[k]++;
        if (!st_we && q_block[k] > 0) n_block++;
        list[st_we][ln[st_we]] = tl; ln[st_we]++;
        tl++;
      end
      if (st_we && st_beat == 0) w_places++;
      st_v = 0;
    end
    if (we_h < we_t && w_end[we_h % 256] == now) begin we_h++; w_places--; end
    if (req_valid && m_ready && !rst) begin
      if (s_mid == 0) begin st_we = req_we; st_a = req_addr; st_id = req_id; end
      st_v = 1; st_beat = s_mid;
      in_line = LB'(req_wdata) << (s_mid*BW);
      for (int j = 0; j < SW; j++) in_mask[8*j +: 8] = {8{req_wstrb[j]}};
      for (int j = 8*SW; j < LB; j++) in_mask[j] = 1'b0;
      in_mask = in_mask << (s_mid*BW);
      k = row_no(st_a[AW-1:11])*2048 + st_a[10:0];
      if (st_we) begin
        w_new = (w_new & ~in_mask) | (in_line & in_mask);
        w_msk = (s_mid == 0 ? '0 : w_msk) | in_mask;
        if (s_mid == 3) begin refm[k] = (refm[k] & ~w_msk) | (w_new & w_msk); done_a[n_writes % 256] = st_a; n_writes++; end
        s_mid = (s_mid + 1) % 4;
      end else begin
        acc = now;
        st_exp = refm[k]; id_used[req_id] = 1'b1; n_reads++;
      end
    end

    // ---- on the way to the pins
    m_cmd[2] = m_cmd[1]; m_bank[2] = m_bank[1]; m_q[2] = m_q[1]; m_row[2] = m_row[1]; m_col[2] = m_col[1];
    m_cmd[1] = cc; m_bank[1] = cb; m_q[1] = cq;
    if (cq >= 0) begin m_row[1] = q_a[cq % 1024][AW-1:11]; m_col[1] = q_a[cq % 1024][8:2]; end
    if (rst) begin
      if (started && (ln[0] != 0 || ln[1] != 0)) cov_rst_busy++;
      if (req_valid) cov_offer++;
      n_rst++;
      drop_writes; forget; s_mid = 0; started = 1;
    end
   end
  endtask
  logic started = 0;
  int   s_mid = 0;                          // beats of the current write taken so far
  logic [AW-1:0]  st_a;
  logic [IDW-1:0] st_id;
  logic [LB-1:0]  st_exp, w_new, w_msk;
  logic [ROWB-1:0] m_row [3];
  logic [6:0]     m_col [3];

  task check_pins;
    logic [16:0] ea;
    int c;
    begin
      c = m_cmd[2];
      case (c)
        1: ea = m_row[2];
        2: ea = {3'b101, 4'b0100, m_col[2], 3'b000};
        3: ea = {3'b100, 4'b0100, m_col[2], 3'b000};
        4: ea = {3'b010, 14'h0000};
        5: ea = {3'b010, 14'h0400};
        6: ea = {3'b001, 14'h0000};
        default: ea = '0;
      endcase
      if (cs_n !== (c == 0) || act_n !== (c != 1) || (c != 0 && a !== ea) || (c >= 1 && c <= 4 && {bg, ba} !== 4'(m_bank[2])))
        fail($sformatf("pins cs_n %b act_n %b bank %h a %h, expected command %0d bank %h a %h", cs_n, act_n, {bg, ba}, a, c, 4'(m_bank[2]), ea));
    end
  endtask

  // A reset loses the writes that wait or whose data are on the way: there the reference takes what the DRAM has. All other
  // accepted writes must have reached it.
  logic [AW-1:0] done_a [256];              // addresses of the last writes accepted
  logic          gone [16384];
  task drop_writes;
    int d;
    begin
      for (int j = 0; j < 16384; j++) gone[j] = 0;
      for (int j = 0; j < ln[1]; j++) gone[dram_no(q_a[list[1][j] % 1024])] = 1;
      for (int j = 1; j < 3; j++) if (m_cmd[j] == 3) gone[dram_no(q_a[m_q[j] % 1024])] = 1;
      for (int j = wc_h; j < wc_t_p; j++) gone[wc_no[j % 512]] = 1;
      for (int j = n_writes - w_base > 256 ? n_writes - 256 : w_base; j < n_writes; j++) begin
        d = dram_no(done_a[j % 256]);
        b = row_no(done_a[j % 256][AW-1:11])*2048 + done_a[j % 256][10:0];
        if (gone[d]) begin refm[b] = dram[d]; cov_lost++; end
        else if (refm[b] !== dram[d]) fail("a finished write is not in the DRAM");
      end
    end
  endtask

  // ---------------------------------------------------------------- DRAM and PHY, only from the pins
  int  d_act [16], d_pre [16], d_rd [16], d_wr [16], d_ref = NIL, d_hist [4];
  logic d_open [16];
  logic [ROWB-1:0] d_row [16];
  int  wc_no [512], wc_t [512], wc_h = 0, wc_t_p = 0;     // write commands: address, clock
  int  rc_no [512], rc_t [512], rc_h = 0, rc_p = 0, rc_beat = 0;
  logic [LB-1:0] rc_line [512];
  int  lat = 0, p_gap = 0;                  // extra delay of the PHY, chance of a gap between beats
  int  refs = 0, d_t0 = 0, d_i, d_b, d_rn, wbeat;
  int  low [14];                            // smallest distance seen for each rule
  logic exp_rsp = 0, exp_last = 0;
  logic [BW-1:0] exp_data;
  logic [LB-1:0] d_line;
  initial begin
    for (int j = 0; j < 16; j++) begin d_act[j] = NIL; d_pre[j] = NIL; d_rd[j] = NIL; d_wr[j] = NIL; d_open[j] = 0; end
    for (int j = 0; j < 4; j++) d_hist[j] = NIL;
    for (int j = 0; j < 14; j++) low[j] = 1000000;
    for (int j = 0; j < 7; j++) n_cmd[j] = 0;
    forget;
  end
  task apart(input int kind, input int t, input int least);
    begin
      if (now - t < low[kind]) low[kind] = now - t;
      if (now - t < least) fail($sformatf("rule %0d broken: %0d clocks instead of %0d", kind, now - t, least));
    end
  endtask
  always @(negedge clk) if (started) begin
    d_b = {bg, ba};
    if (!cs_n) begin
      if (!act_n) begin
        if (d_open[d_b]) fail("activate of an open bank");
        d_rn = row_no(a[ROWB-1:0]);
        if (d_rn < 0 || (a >> ROWB) != 0) fail("activate of a row nobody asked for");
        apart(0, d_pre[d_b], T_RP);
        apart(1, d_act[d_b], T_RAS + T_RP);
        for (d_i = 0; d_i < 16; d_i++) if (d_i != d_b) apart(d_i / 4 == d_b / 4 ? 2 : 3, d_act[d_i], d_i / 4 == d_b / 4 ? T_RRD_L : T_RRD_S);
        apart(4, d_hist[0], T_FAW);
        apart(5, d_ref, T_RFC);
        d_hist[0] = d_hist[1]; d_hist[1] = d_hist[2]; d_hist[2] = d_hist[3]; d_hist[3] = now;
        d_open[d_b] = 1; d_row[d_b] = a[ROWB-1:0]; d_act[d_b] = now;
      end else case (a[16:14])
        3'b101, 3'b100: begin
          if (!d_open[d_b]) fail("column command to a closed bank");
          if (a[13:10] != 4'b0100 || a[2:0] != 0) fail("column address");
          apart(6, d_act[d_b], T_RCD);
          for (d_i = 0; d_i < 16; d_i++)
            if (a[14]) begin
              apart(d_i / 4 == d_b / 4 ? 7 : 8, d_rd[d_i], d_i / 4 == d_b / 4 ? T_CCD_L : T_CCD_S);
              apart(d_i / 4 == d_b / 4 ? 9 : 10, d_wr[d_i], CWL + 4 + (d_i / 4 == d_b / 4 ? T_WTR_L : T_WTR_S));
            end else begin
              apart(d_i / 4 == d_b / 4 ? 7 : 8, d_wr[d_i], d_i / 4 == d_b / 4 ? T_CCD_L : T_CCD_S);
              apart(11, d_rd[d_i], CL - CWL + 6);
            end
          d_rn = row_no(d_row[d_b])*2048 + d_b*128 + a[9:3];
          if (a[14]) begin
            d_rd[d_b] = now;
            rc_no[rc_p % 512] = d_rn; rc_t[rc_p % 512] = now; rc_line[rc_p % 512] = dram[d_rn]; rc_p++;
            if (rc_p - rc_h > 16) fail("more than 16 reads on the way");
          end else begin
            d_wr[d_b] = now;
            wc_no[wc_t_p % 512] = d_rn; wc_t[wc_t_p % 512] = now; wc_t_p++;
          end
        end
        3'b010: begin
          if (!a[10] && !d_open[d_b]) fail("precharge of a closed bank");
          for (d_i = 0; d_i < 16; d_i++) if (a[10] || d_i == d_b) begin
            if (d_open[d_i]) begin
              apart(12, d_act[d_i], T_RAS);
              apart(13, d_rd[d_i], T_RTP);
              if (now - d_wr[d_i] < CWL + 4 + T_WR) fail("write recovery");
              if (now - d_wr[d_i] < low_wr) low_wr = now - d_wr[d_i];
            end
            if (d_open[d_i] || a[10]) d_pre[d_i] = now;
            d_open[d_i] = 0;
          end
        end
        3'b001: begin
          for (d_i = 0; d_i < 16; d_i++) begin
            if (d_open[d_i]) fail("refresh with an open bank");
            if (now - d_pre[d_i] < T_RP) fail("refresh too soon after a precharge");
          end
          if (now - d_ref < T_RFC) fail("refresh too soon after a refresh");
          d_ref = now; refs++;
        end
        default: fail("unknown command");
      endcase
    end
    // never more than POSTPONE + 1 refreshes behind (one may just be waiting for the banks to close)
    if (!phy_ready || rst) begin d_t0 = now; refs = 0; end
    if (now - d_t0 > (refs + POSTPONE + 1)*T_REFI + 2*(T_RAS + T_RP)) begin fail("refresh missing"); refs++; end
    // write data
    if (wc_h < wc_t_p && now >= wc_t[wc_h % 512] + CWL) begin
      wbeat = now - wc_t[wc_h % 512] - CWL;
      if (!wr_en) fail("write data missing");
      d_line = dram[wc_no[wc_h % 512]];
      for (d_i = 0; d_i < SW; d_i++) if (dm_n[d_i]) d_line[(wbeat*SW + d_i)*8 +: 8] = wr_data[8*d_i +: 8];
      if ($isunknown(dm_n)) fail("dm_n unknown");
      dram[wc_no[wc_h % 512]] = d_line;
      if (wbeat == 3) wc_h++;
    end else if (wr_en !== 1'b0) fail("write data without a command");
    // answers: one clock after the beat of the PHY
    if (rsp_valid !== exp_rsp) fail($sformatf("rsp_valid %b, expected %b", rsp_valid, exp_rsp));
    else if (exp_rsp) begin
      n_beats++;
      if (rsp_last !== exp_last) fail("rsp_last");
      k2 = exp_q[ex_h % 256] % 1024;
      if (rsp_id !== q_id[k2]) fail($sformatf("rsp_id %h, expected %h", rsp_id, q_id[k2]));
      if (rsp_data !== q_exp[k2][ex_beat*BW +: BW]) fail($sformatf("read data %h, expected %h", rsp_data, q_exp[k2][ex_beat*BW +: BW]));
      ex_beat = (ex_beat + 1) % 4;
      if (ex_beat == 0) begin ex_h++; id_used[q_id[k2]] = 1'b0; end
    end
  end
  int still = 0;                            // clocks without any progress
  int k2, low_wr = 1000000, n_beats = 0, acc = 0;       // acc: clock of the last read accepted

  task phy_step;
    begin
      exp_rsp  = rd_valid && !rst;
      exp_last = rbeat == 0;                // counted on by the model for this beat
      rd_valid <= 1'b0;
      rd_data  <= {$random(seed), $random(seed), $random(seed), $random(seed)};
      if (rc_h < rc_p && now >= rc_t[rc_h % 512] + CL + lat && rnd(100) >= p_gap) begin
        rd_valid <= 1'b1;
        rd_data  <= rc_line[rc_h % 512][rc_beat*BW +: BW];
        rc_beat = (rc_beat + 1) % 4;
        if (rc_beat == 0) rc_h++;
      end
      if (rst) begin rd_valid <= 1'b0; rc_h = rc_p; rc_beat = 0; wc_h = wc_t_p; end
    end
  endtask

  always @(posedge clk) begin
    now = now + 1;
    // hang: work inside or offered, and for a long time no transfer, no command, no answer
    if (rst || (req_valid && req_ready) || !cs_n || rsp_valid || (idle && !req_valid)) still = 0; else still++;
    if (still == 4*T_RFC + 3000) begin $display("FAIL %m hangs since clock %0d", now - still); $finish; end
    model_step;
    phy_step;
    source_step;
  end

  // ---------------------------------------------------------------- tests
  int reads0, beats0;
  task ticks(input int n);
    repeat (n) @(posedge clk);
  endtask
  task reset;
    begin @(posedge clk); rst <= 1'b1; @(posedge clk); rst <= 1'b0; end
  endtask
  task drain;                               // all requests made and finished; the DRAM then equals the reference
    int n;
    begin
      n = 0;
      @(posedge clk);
      while ((s_p < s_n || gen_n > 0 || req_valid || s_mid != 0 || idle !== 1'b1 || ln[0] + ln[1] != 0) && n < 200000) begin @(posedge clk); n++; end
      if (n == 200000) fail("requests are not finished");
      s_n = 0; s_p = 0;
      ticks(4);
      if (n_beats - beats0 != 4*(n_reads - reads0) || ex_h != ex_t) fail("number of answers");
      for (int j = 0; j < 16384; j++) if (refm[j] !== dram[dram_no({rowtab[j / 2048], 11'(j)})]) fail($sformatf("DRAM contents, address %h", j));
      reads0 = n_reads; beats0 = n_beats;
    end
  endtask
  task begin_run;                           // memories, a first reset, phy_ready some clocks later
    begin
      on = 1; new_rows; phy_ready <= 1'b0; reset; ticks(30); phy_ready <= 1'b1;
      reads0 = n_reads; beats0 = n_beats;
    end
  endtask
  task random_run(input int n, input int we, input int idle_p, input int rows, input int cols, input int bas, input int bgs, input int l, input int g);
    begin
      p_we = we; p_idle = idle_p; n_rows = rows; n_cols = cols; n_ba = bas; n_bg = bgs; lat = l; p_gap = g; seq = 0;
      gen_n = n; drain;
    end
  endtask
  task mixture(input int n);                // random settings
    begin
    if (rnd(3) == 0) new_rows;
    random_run(n, rnd(3) == 0 ? rnd(2)*100 : 20 + rnd(61), rnd(3)*rnd(3)*15 + (rnd(8) == 0 ? 30 : 0), 1 + rnd(8), 1 << rnd(8), 1 + rnd(4), 1 + rnd(4),
               rnd(3) == 0 ? rnd(80) : rnd(5), rnd(3)*rnd(30));
    end
  endtask
  task ask(input logic we, input logic [AW-1:0] x);
    begin script[s_n] = {we, x}; s_n = s_n + 1; end
  endtask
  task latency;                             // one read alone: bank closed, row open, other row open
    logic [AW-1:0] x;
    int t;
    begin
      lat = 0; p_gap = 0; p_idle = 0;
      reset; ticks(2*T_RFC + T_RP + 10);    // all banks closed, no refresh due for a while
      x = {rowtab[3], 11'h2a5};
      t = n_reads; ask(0, x); while (!(n_reads == t + 1)) begin @(posedge clk); #1; end ticks(1 + T_RCD + 12);
      if (d_act[bank_of(x)] - acc != 5 || d_rd[bank_of(x)] - acc != 5 + T_RCD) fail("latency, closed bank");
      drain;
      while (now < d_rd[bank_of(x)] + T_CCD_L) @(posedge clk);
      t = n_reads; ask(0, x + 4); while (!(n_reads == t + 1)) begin @(posedge clk); #1; end ticks(12);
      if (d_rd[bank_of(x)] - acc != 5) fail("latency, open row");
      drain; ticks(T_RAS + T_RP);
      x = x ^ (1 << 15);                    // the same bank with and without HASH
      rowtab[4] = x[AW-1:11];
      for (int j = 0; j < 2048; j++) dram[dram_no({rowtab[4], 11'(j)})] = refm[4*2048 + j];
      t = n_reads; ask(0, x); while (!(n_reads == t + 1)) begin @(posedge clk); #1; end ticks(T_RP + T_RCD + 12);
      if (d_pre[bank_of(x)] - acc != 5 || d_act[bank_of(x)] - acc != 5 + T_RP || d_rd[bank_of(x)] - acc != 5 + T_RP + T_RCD) fail("latency, other row open");
      drain;
    end
  endtask
  task stream(input int w, input int n);    // addresses in sequence: the data bus is never idle
    int t0, n0;
    begin
      lat = 0; p_gap = 0; p_idle = 0; p_we = 100*w; seq = 1; seq_a = {rowtab[5], 11'd0};
      reset; ticks(2*T_RFC + T_RP + 10);
      n0 = w ? wc_t_p : rc_p; gen_n = n;
      while (!((w ? wc_t_p : rc_p) == n0 + 1)) begin @(posedge clk); #1; end t0 = now;
      while (!((w ? wc_t_p : rc_p) == n0 + n)) begin @(posedge clk); #1; end
      if (now - t0 != 4*(n - 1)) fail($sformatf("stream of %0d: %0d clocks", n, now - t0));
      drain; seq = 0;
    end
  endtask
  // The oldest request needs another row of a bank whose open row is hit all the time: SKIP others overtake it, then it is served alone.
  task overtake(input int w);
    int n0;
    begin
      lat = 0; p_gap = 0; p_idle = 0; n0 = cov_strict[w];
      reset; ticks(2*T_RFC + T_RP + 300);
      ask(w, {rowtab[2], 11'd0}); ask(w, {rowtab[3], 11'd0});
      for (int j = 0; j < SKIP + 2*RQ; j++) ask(w, {rowtab[2], 2'd0, 7'(1 + j % 127), 2'd0});
      drain;
      if (cov_strict[w] == n0) fail("the oldest request was never served alone");
    end
  endtask
  // WMAX writes with reads waiting; RMIN reads while one of them waits for a write; more reads than the counter holds, then the same at once.
  task long_batches;
    int max0, min0, wait0;
    begin
      lat = 0; p_gap = 0; p_idle = 0; max0 = cov_max; min0 = cov_min; wait0 = cov_wait;
      reset; ticks(2*T_RFC + T_RP + 300);
      for (int j = 0; j < WMAX + 3*WQ/4; j++) ask(1, {rowtab[2], 2'd0, 7'(j), 2'd0});
      for (int j = 0; j < RMIN + 20; j++) ask(0, j == 5 ? {rowtab[2], 2'd0, 7'(WMAX + 3*WQ/4 - 1), 2'd0} : {rowtab[3], 2'd1, 7'(j), 2'd1});
      drain;
      for (int j = 0; j < 300; j++) ask(0, {rowtab[3], 2'd1, 7'(j), 2'd1});
      ask(1, {rowtab[2], 11'd0}); ask(0, {rowtab[2], 11'd0});
      for (int j = 0; j < 20; j++) ask(0, {rowtab[3], 2'd1, 7'(j), 2'd1});
      drain;
      if (cov_max == max0) fail("no change to reads after WMAX writes");
      if (cov_min == min0) fail("no change to writes after exactly RMIN reads");
      if (cov_wait < wait0 + 2) fail("no change to writes for a waiting read");
    end
  endtask
  // Both queues are filled to the last entry before the DRAM is ready, the port is held, then everything is served.
  task fill;
    begin
      lat = 0; p_gap = 0; p_idle = 0; phy_ready <= 1'b0; reset;
      for (int j = 0; j < RQ; j++) ask(0, {rowtab[j % 3], 11'(j)});
      for (int j = 0; j < WQ + 1; j++) ask(1, {rowtab[j % 3], 11'(RQ/2 + j)});
      ask(0, {rowtab[0], 11'd5});
      ticks(RQ + 4*WQ + 40);
      if (req_ready !== 1'b0 || ln[0] != RQ || ln[1] != WQ) fail("queues not full");
      phy_ready <= 1'b1; drain;
    end
  endtask
  task late_phy;                            // requests before the DRAM is ready: taken until the queues are full
    int t;
    begin
      phy_ready <= 1'b0; p_we = 50; p_idle = 0; n_rows = 3; reset; gen_n = 2*(RQ + WQ); ticks(5*(RQ + WQ));
      if (req_ready !== 1'b0 || gen_n == 0) fail("queues not full");
      t = n_cmd[1] + n_cmd[5] + n_cmd[6];
      ticks(50);
      if (n_cmd[1] + n_cmd[5] + n_cmd[6] != t) fail("command before phy_ready");
      phy_ready <= 1'b1; drain;
    end
  endtask
  task resets(input int first, input int last, input int inc);   // one-clock resets, d clocks after the last one, under load
    for (int d = first; d <= last; d += inc) begin
      p_we = rnd(4) == 0 ? 100 : 30 + rnd(61); p_idle = rnd(3)*20; n_rows = 1 + rnd(4); n_cols = 1 << rnd(5); n_ba = 1 + rnd(4); n_bg = 1 + rnd(4); lat = rnd(40); p_gap = rnd(3)*20;
      gen_n = 100000;
      ticks(d - 1);
      rst <= 1'b1; @(posedge clk); rst <= 1'b0;
      if (d == last) gen_n = 100;
    end
  endtask
  // Single reads 13 clocks apart. The queue is empty between them, and 700 = T_REFI and 13 have no common divisor: within 13 refreshes
  // the clock in which one becomes due has met every clock between two requests.
  task refresh_meets_request;
    begin
      lat = 0; p_gap = 0; reset; ticks(2*T_RFC + T_RP + 10);
      for (int j = 0; j < 14*T_REFI/13; j++) begin ask(0, {rowtab[2], 11'(4*(j % 64))}); ticks(13); end
      drain;
    end
  endtask
  // Two refreshes are postponed under load when the reset comes. The one of the recovery must be the only one after it.
  task reset_with_refresh_due;
    begin
      p_we = 50; p_idle = 0; n_rows = 8; n_cols = 128; n_ba = 4; n_bg = 4; lat = 0; p_gap = 0; gen_n = 100000;
      ticks(2*T_REFI + T_REFI/2);
      rst <= 1'b1; @(posedge clk); rst <= 1'b0; gen_n = 20;
      after_resets; ticks(T_REFI/2);
    end
  endtask
  // Drive reset on the edge immediately following a real RD, then request the same bank again.
  // Command timestamps in the physical DRAM model span the reset. The first read is cancelled.
  task wait_for_pin_read(input int count);
    int deadline;
    begin
      deadline = now + T_REFI + 2*T_RFC + T_RP + T_RCD;
      while (rc_p < count && now < deadline) begin @(negedge clk); #1; end
      if (rc_p != count) begin $display("FAIL %m missing read command"); $finish; end
    end
  endtask
  task reset_after_read;
    int first_rd, precharge, next_rd, first_count;
    begin
      begin_run;
      first_count = rc_p;
      @(negedge clk); #1;
      ask(0, '0);
      wait_for_pin_read(first_count + 1);
      first_rd = d_rd[0];
      rst = 1;
      @(negedge clk); #1;
      if (now != first_rd + 1) fail("reset missed the clock after RD");
      rst = 0;
      reads0 = n_reads; beats0 = n_beats;
      ask(0, '0);
      wait_for_pin_read(first_count + 2);
      precharge = d_pre[0]; next_rd = d_rd[0];
      if (precharge <= first_rd || d_ref <= precharge || d_act[0] <= d_ref || next_rd <= d_act[0])
        fail("expected PREA, REF, ACT and RD after reset");
      if (precharge - first_rd < T_RTP || next_rd - first_rd < T_CCD_L)
        fail("pre-reset RD timing obligation");
      drain;
      if (n_reads != 2 || n_beats != 4) fail("expected one completed post-reset burst");
      $display("%m: RD to PREA %0d (min %0d), RD to RD %0d (min %0d), %0d response beats, %0d errors",
               precharge-first_rd, T_RTP, next_rd-first_rd, T_CCD_L, n_beats, errors);
      on = 0;
    end
  endtask
  task after_resets;                        // the counts of answers start again
    begin
      while (!(ln[0] == 0 && ex_h == ex_t && gen_n == 0 && idle)) begin @(posedge clk); #1; end
      reads0 = n_reads; beats0 = n_beats; drain;
    end
  endtask
  task tight;                               // every distance was seen at its limit
    if (low[0] != T_RP || low[1] != T_RAS + T_RP || low[2] != T_RRD_L || low[3] != T_RRD_S || low[4] != T_FAW || low[5] != T_RFC || low[6] != T_RCD
        || low[7] != T_CCD_L || low[8] != T_CCD_S || low[9] != CWL + 4 + T_WTR_L || low[10] != CWL + 4 + T_WTR_S || low[11] != CL - CWL + 6
        || low[12] != T_RAS || low[13] != T_RTP || low_wr != CWL + 4 + T_WR) fail("a distance never seen at its limit");
  endtask
  task reached;                             // every reason of the scheduler has occurred
    if (cov_hi == 0 || cov_wait == 0 || cov_quiet == 0 || cov_max == 0 || cov_strict[0] == 0 || cov_strict[1] == 0 || cov_block == 0
        || cov_full16 == 0 || cov_forced == 0 || cov_idle_ref == 0) fail("a case of the scheduler never occurred");
  endtask
  task summary;
    begin
      $display("%m: %0d reads, %0d writes; %0d ACT %0d RD %0d WR %0d PRE %0d PREA %0d REF; %0d resets, %0d with requests inside, %0d with one offered, %0d writes lost by them",
        n_reads, n_writes, n_cmd[1], n_cmd[2], n_cmd[3], n_cmd[4], n_cmd[5], n_cmd[6], n_rst, cov_rst_busy, cov_offer, cov_lost);
      $display("%m: to writes for WHI %0d, a waiting read %0d, no reads %0d; back at WMAX %0d; oldest alone %0d reads %0d writes; same address %0d; 16 on the way %0d clocks; refresh forced %0d, early %0d",
        cov_hi, cov_wait, cov_quiet, cov_max, cov_strict[0], cov_strict[1], cov_block, cov_full16, cov_forced, cov_idle_ref);
      $display("%m: smallest distances RP %0d RC %0d RRD_L %0d RRD_S %0d FAW %0d RFC %0d RCD %0d CCD_L %0d CCD_S %0d WTR_L %0d WTR_S %0d RD-WR %0d RAS %0d RTP %0d WR-PRE %0d; %0d clocks, %0d errors",
        low[0], low[1], low[2], low[3], low[4], low[5], low[6], low[7], low[8], low[9], low[10], low[11], low[12], low[13], low_wr, now, errors);
    end
  endtask
endmodule

module tb_ddr_frfcfs;
  int total = 0;                            // errors of all harnesses
  // a: short times, all different; b: the defaults; c: smallest values, HASH = 0; d: largest times; e: DDR4-3200 (22-22-22), RQ > WQ, 24 pins;
  // f: tCCD longer than read - write - read and write - read - write, tRAS longer than a write with its recovery, RQ < WQ;
  // g: tRRD_S = 1 with a long tFAW, eight refreshes postponed; j: 64-entry queues; k: 64 pins, largest counts, CL far above CWL;
  // h, i_ccd: a read just before a reset with a long tRTP, tCCD_L
  dd_harness a ();
  dd_harness #(.DQ(16), .ROWB(16), .RQ(32), .WQ(32), .CL(17), .CWL(12), .T_RCD(17), .T_RP(17), .T_RAS(39), .T_RRD_S(4), .T_RRD_L(6), .T_FAW(26),
    .T_CCD_S(4), .T_CCD_L(6), .T_WTR_S(3), .T_WTR_L(9), .T_WR(18), .T_RTP(9), .T_RFC(420), .T_REFI(9360), .POSTPONE(8), .WHI(24), .WLO(8), .WMAX(32),
    .RMIN(16), .SKIP(32), .WR_WAIT(32)) b ();
  dd_harness #(.IDW(5), .RQ(4), .WQ(4), .HASH(0), .CL(9), .CWL(9), .T_RCD(4), .T_RP(4), .T_RAS(4), .T_RRD_S(1), .T_RRD_L(1), .T_FAW(4), .T_CCD_S(4),
    .T_CCD_L(4), .T_WTR_S(1), .T_WTR_L(1), .T_WR(1), .T_RTP(4), .T_RFC(14), .T_REFI(150), .POSTPONE(1), .WHI(1), .WLO(0), .WMAX(1), .RMIN(1),
    .SKIP(1), .WR_WAIT(1)) c ();
  dd_harness #(.DQ(32), .ROWB(17), .IDW(7), .RQ(16), .WQ(16), .CL(100), .CWL(100), .T_RCD(100), .T_RP(100), .T_RAS(100), .T_RRD_S(20), .T_RRD_L(100),
    .T_FAW(100), .T_CCD_S(50), .T_CCD_L(100), .T_WTR_S(60), .T_WTR_L(100), .T_WR(100), .T_RTP(100), .T_RFC(1000), .T_REFI(20000), .POSTPONE(2),
    .WHI(12), .WLO(4)) d ();
  dd_harness #(.DQ(24), .ROWB(15), .RQ(16), .WQ(8), .CL(22), .CWL(16), .T_RCD(22), .T_RP(22), .T_RAS(52), .T_RRD_S(4), .T_RRD_L(8), .T_FAW(34),
    .T_CCD_S(4), .T_CCD_L(8), .T_WTR_S(4), .T_WTR_L(12), .T_WR(24), .T_RTP(12), .T_RFC(560), .T_REFI(12480), .POSTPONE(1), .WHI(8), .WLO(7), .WMAX(12),
    .RMIN(10), .SKIP(20), .WR_WAIT(100)) e ();
  dd_harness #(.RQ(8), .WQ(16), .T_RAS(60), .T_CCD_S(30), .T_CCD_L(40), .T_RFC(70), .RMIN(1), .WMAX(1)) f ();
  dd_harness #(.T_RRD_S(1), .T_REFI(200), .POSTPONE(8)) g ();
  dd_harness #(.T_RFC(40), .T_RTP(60)) h ();
  dd_harness #(.T_RFC(21), .T_CCD_L(100)) i_ccd ();
  dd_harness #(.RQ(64), .WQ(64), .T_REFI(3000), .WHI(64), .WLO(63), .WMAX(32), .RMIN(16), .SKIP(64)) j ();
  dd_harness #(.DQ(64), .ROWB(17), .CL(100), .CWL(9), .T_REFI(3000), .POSTPONE(4), .WHI(8), .WLO(0), .WMAX(255), .RMIN(255), .SKIP(255), .WR_WAIT(255)) k ();
  logic extended;
  initial begin
    extended = $test$plusargs("EXTENDED");
    h.reset_after_read;
    i_ccd.reset_after_read;
    //T0
    a.begin_run; a.latency; a.stream(0, 100); a.stream(1, 100); a.late_phy; a.overtake(0); a.overtake(1);
    for (int i = 0; i < (extended ? 30 : 6); i++) a.mixture(extended ? 300 : 200);
    a.reached; a.tight;
    a.refresh_meets_request; a.reset_with_refresh_due;
    if (extended) begin a.resets(1, 500, 1); a.resets(501, 1000, 23); a.resets(1450, 2050, 60); end
    else begin a.resets(1, 130, 1); a.resets(135, 195, 5); end
    a.after_resets; a.mixture(100); a.summary;
    //Ta
    c.begin_run; c.latency; c.late_phy;
    for (int i = 0; i < (extended ? 20 : 4); i++) c.mixture(200);
    c.resets(1, extended ? 120 : 40, 1); c.after_resets; c.mixture(100); c.summary;
    //Tc
    f.begin_run; f.latency; f.late_phy;
    for (int i = 0; i < (extended ? 12 : 1); i++) begin f.random_run(200, 50, 0, 8, 128, 4, 4, 0, 0); if (extended) f.mixture(200); end
    if (f.low[7] != 40 || f.low[8] != 30) f.fail("tCCD never seen at its limit");
    if (extended) f.tight;
    f.summary;
    //Tf
    g.begin_run; g.latency; g.late_phy;
    for (int i = 0; i < (extended ? 30 : 2); i++) g.mixture(200);
    g.random_run(300, 50, 0, 8, 1, 4, 1, 0, 0); g.random_run(300, 50, 60, 8, 1, 4, 2, 0, 0);     // activates within a bank group
    g.tight;
    if (g.cov_forced == 0) g.fail("eight refreshes were never due");
    g.summary;
    //Tg
    e.begin_run; e.latency; e.stream(0, 60); e.stream(1, 60);
    for (int i = 0; i < (extended ? 12 : 1); i++) e.mixture(200);
    e.random_run(150, 60, 0, 8, 128, 4, 4, 0, 0);
    e.summary;
    //Te
    d.begin_run; d.latency;
    if (extended) d.late_phy;
    d.random_run(60, 50, 0, 8, 128, 4, 4, 0, 0);
    for (int i = 0; i < (extended ? 4 : 0); i++) d.mixture(200);
    d.summary;
    //Td
    j.begin_run; j.fill;
    if (extended) begin j.latency; j.late_phy; for (int i = 0; i < 4; i++) j.mixture(300); end
    j.summary;
    //Tj
    k.begin_run; k.overtake(0); k.overtake(1); k.long_batches;
    if (extended) for (int i = 0; i < 6; i++) k.mixture(300);
    k.summary;
    //Tk
    b.begin_run; b.latency; b.stream(0, 100); b.stream(1, 100); b.late_phy; b.mixture(300); b.mixture(300); b.tight;
    b.resets(60, 260, 100); b.after_resets; b.mixture(50);
    if (extended) begin
      for (int i = 0; i < 6; i++) b.mixture(600);
      b.random_run(20000, 50, 0, 6, 32, 4, 4, 3, 0);     // no pause: refreshes are postponed until eight are due
      b.reached;
    end
    b.summary;
    //Tb
    if (total == 0) $display("PASS"); else $display("FAIL %0d errors", total);
    $finish;
  end
  initial begin #50000000; $display("FAIL timeout"); $finish; end
endmodule
