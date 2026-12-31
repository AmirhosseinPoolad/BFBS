// Self-checking testbench for air_quality.
//  - Integer model: the whole grid in plain arrays, one operator after the other over all cells, with the number formats and roundings of the design.
//    Every cell of the memory is compared after a run, the ones that must not change included; also the overflow flag, the step count and the length of a run.
//  - Model in real numbers, written from the equations in the header: the column is solved from the top downwards, the chemistry takes Newton steps from the residuals of
//    the implicit equations. Each step of the integer model is held against it, so an error common to design and integer model shows here.
//  - Checks without a model: mass of a closed box, nitrogen, drift of a cloud, photostationary state, uniform air.
`timescale 1ns/1ns

module aq_harness #(parameter int LX = 3, LY = 3, NZ = 3, NITER = 3, ID = 0, FULL = 1, LONG = 1) (input logic go, output logic fin);
  localparam int AW = LX + LY, NC = 1 << AW, MX = 1 << LX, MY = 1 << LY;
  localparam int FL = 2 * MX + 15 * NZ + 45 * NITER + 64;         // clocks of busy after a reset
  localparam longint CMAX = 67108863;
  logic clk = 0, rst = 0, cfg_valid = 0, cfg_we = 0, cfg_ready, rd_valid, busy;
  logic [AW+10:0] cfg_addr = 0;
  logic [25:0]    cfg_wdata = 0, rd_data;
  always #5 if (go && !fin) clk = ~clk;
  air_quality #(.LX(LX), .LY(LY), .NZ(NZ), .NITER(NITER)) dut (.*);

  integer errors = 0, checks = 0, seed = 1000 + ID;
  task automatic bad(input string what, input longint got, input longint exp);
    errors++;
    if (errors <= 10) $display("ERROR %0dx%0dx%0d/%0d %s: got %0d expected %0d t=%0t", MX, MY, NZ, NITER, what, got, exp, $time);
  endtask
  task automatic chk(input string what, input longint got, input longint exp);
    checks++;
    if (got !== exp) bad(what, got, exp);
  endtask
  function automatic int rnd(input int n); rnd = int'($unsigned($random(seed)) % n); endfunction
  function automatic longint bits(input int n); bits = longint'({$random(seed)} & 32'((64'd1 << n) - 1)); endfunction
  function automatic longint logr(input int n); logr = bits(rnd(n) + 1); endfunction   // up to n bits, every size as likely

  // ------------------------------------------------------------------------------------------- contents of the memories
  longint g [0:NC*NZ*8-1];
  longint wu [0:NC*NZ-1], wv [0:NC*NZ-1], ku [0:NC*NZ-1], kd [0:NC*NZ-1];
  longint em [0:NC*8-1];
  longint ch [0:64*NZ*7-1];
  longint kr [0:63];
  int     rx = MX, ry = MY;                                           // part of the memory that is loaded and compared
  int     nx = MX, ny = MY, steps = 0, slot = 0, hold = 0, held = 0, cnt = 0;
  bit     ovf = 0;
  // what the tables of the design hold: only changes are written
  longint dm [0:NC*NZ*4-1], de [0:NC*8-1], dc [0:64*NZ*7-1], dk [0:63];
  initial begin
    for (int k = 0; k < NC*NZ*4; k++) dm[k] = -99999;
    for (int k = 0; k < NC*8; k++) de[k] = -1;
    for (int k = 0; k < 64*NZ*7; k++) dc[k] = -1;
    for (int k = 0; k < 64; k++) dk[k] = -1;
  end
  function automatic int at(input int i, j, l, s); at = (((j << LX) + i) * NZ + l) * 8 + s; endfunction
  function automatic int ct(input int i, j, l); ct = ((j << LX) + i) * NZ + l; endfunction

  // ------------------------------------------------------------------------------------------- integer model
  longint rom [0:1024];
  initial for (int i = 0; i <= 1024; i++) rom[i] = $rtoi(4194304.0 * 1024.0 / (1024.0 + i) + 0.5);
  bit lim;                                                            // something was cut in this cell
  function automatic longint rs(input longint v, input int s); rs = (v + ((64'sd1 <<< s) >>> 1)) >>> s; endfunction
  function automatic longint cut(input longint v);
    if (v > CMAX) begin cut = CMAX; lim = 1; end else cut = v < 0 ? 0 : v;
  endfunction
  longint im; int ie;                                                 // 1/d = im * 2^-(22 + ie)
  task automatic inv(input longint d, input int f);
    longint mant; int k;
    ie = 0;
    while ((d >>> (f + ie + 1)) != 0) ie++;
    k = f + ie;
    mant = k >= 24 ? d >>> (k - 24) : d <<< (24 - k);
    k = int'((mant >>> 14) & 1023);
    im = rom[k] - rs((rom[k] - rom[k+1]) * (mant & 16383), 14);
  endtask
  function automatic longint slope(input longint a, b, c);            // of b
    longint p, q, m;
    p = b - a; q = c - b;
    if ((p > 0) != (q > 0) || p == 0 || q == 0) return 0;
    if (p < 0) begin p = -p; q = -q; end
    m = (p + q) >>> 1;
    if (2 * p < m) m = 2 * p;
    if (2 * q < m) m = 2 * q;
    return b > a ? m : -m;
  endfunction
  function automatic longint flux(input longint a, b, c, d, u);       // on the face between b and c
    if (u >= 0) return rs((b + rs(slope(a, b, c) * (32768 - u), 16)) * u, 15);
    return rs((c + rs(-slope(b, c, d) * (32768 + u), 16)) * u, 15);
  endfunction
  longint n_short = 0;                                                // rounds with a limited step
  longint t1 [0:NC*NZ*8-1];
  bit     b1 [0:NC*NZ-1];
  longint col [0:NZ-1][0:7];
  bit     bc [0:NZ-1];

  task automatic chemistry(input int l);
    longint a [0:6], src, x, n, r, no0, tot, dl, ad, q, d, gq, p, be, b, ab, z, ax, h, hb, w, ls, r6;
    for (int i = 0; i < 7; i++) a[i] = ch[(slot * NZ + l) * 7 + i];
    r = col[l][1]; x = col[l][2]; n = col[l][3]; no0 = x;
    src = r + rs(a[0] * col[l][0], 16);
    if (src > 134217727) begin src = 134217727; lim = 1; end
    tot = x + n; dl = col[l][4] - x; ad = rs(a[3] * dl, 18); p = 0; ls = 0;
    repeat (NITER) begin
      q  = rs(a[4] * r, 18);
      inv(65536 + rs(a[1] * x, 12) + rs(a[5] * n, 17) + rs(2 * q, 2), 16);
      gq = rs(q * im, 16 + ie);
      r  = cut(rs(src * im, 22 + ie) + rs(r * gq, 24));
      p  = rs(a[1] * r, 18);
      be = rs(a[5] * r, 19);
      inv(4194304 + be, 22);
      b  = rs(2 * im, ie + 1);
      ab = rs(a[2] * b, 20);
      z  = x + rs(x * p, 18);
      if (z > 134217727) z = 134217727;
      ax = rs(a[3] * z, 18);
      d  = 65536 + rs(p, 2) + rs(ab, 2) + ad + 2 * ax;
      inv(d < 65536 ? 65536 : d, 16);
      h  = rs(ax * im, 14 + ie);
      if (h > 33554431) begin h = 33554431; n_short++; end            // step limited, see the header
      hb = rs(ab * im, 16 + ie);
      z  = rs(no0 * im, 22 + ie) + rs(x * h, 24) + rs((tot >>> 1) * hb, 23);
      x  = cut(z > tot ? tot : z);
      w  = tot - x;
      ls = rs((w >>> 1) * (4194304 - b), 21);
      n  = cut(w - ls);
    end
    r6 = rs(ls * a[6], 18);
    col[l][1] = r; col[l][2] = x; col[l][3] = n;
    col[l][4] = cut(x + rs(x * p, 18) + dl);
    col[l][5] = cut(col[l][5] + r6);
    col[l][6] = cut(col[l][6] + ls - r6);
  endtask

  task automatic column(input int i, j);
    longint m [0:NZ-1], up [0:NZ-1], dn [0:NZ-1], gg [0:NZ-1], y, piv;
    int e [0:NZ-1], c;
    c = (j << LX) + i;
    lim = 0;
    for (int s = 0; s < 8; s++) col[0][s] = cut(rs(col[0][s] * kr[(em[c*8+1] >> 5) * 8 + s], 17));
    bc[0] |= lim;
    for (int l = 0; l < NZ; l++) if (l == (em[c*8+1] & 31)) begin
      lim = 0;
      for (int s = 0; s < 8; s++) if (s != 1) col[l][s] = cut(col[l][s] + em[c*8+s] * 16);
      bc[l] |= lim;
    end
    // vertical exchange
    piv = 0;
    for (int l = 0; l < NZ; l++) begin
      up[l] = l == NZ - 1 ? 0 : ku[ct(i, j, l)];
      dn[l] = l == NZ - 1 ? 0 : kd[ct(i, j, l)];
      inv(262144 + up[l] * 16 + piv, 18);
      m[l] = im; e[l] = ie;
      gg[l] = rs(dn[l] * im, 13 + ie);
      piv = rs(dn[l] * (1048576 - rs(up[l] * im, 16 + ie)), 16);
      lim = 0;
      for (int s = 0; s < 8; s++) begin
        y = rs(col[l][s] * im, 22 + ie);
        if (l > 0) y += rs(col[l-1][s] * rs(up[l-1] * im, 13 + ie), 23);
        col[l][s] = cut(y);
      end
      bc[l] |= lim;
    end
    for (int l = NZ - 2; l >= 0; l--) begin
      lim = 0;
      for (int s = 0; s < 8; s++) col[l][s] = cut(col[l][s] + rs(col[l+1][s] * gg[l], 23));
      bc[l] |= lim;
    end
    for (int l = 0; l < NZ; l++) begin
      lim = 0;
      chemistry(l);
      bc[l] |= lim;
    end
  endtask

  // ------------------------------------------------------------------------------------------- model in real numbers, one step
  real    f0 [0:NC*NZ*8-1], fx [0:NC*NZ*8-1];
  real    fc [0:NZ-1][0:7];
  real    worst [0:7];
  bit     real_on = 1;
  real    tol_abs = 8.0, tol_rel = 1.0e-5;
  function automatic real rslope(input real a, b, c);
    real m, h;
    if ((b - a) * (c - b) <= 0.0) return 0.0;
    m = (c - a) / 2.0; h = m < 0.0 ? -m : m;
    if (2.0 * (b > a ? b - a : a - b) < h) h = 2.0 * (b > a ? b - a : a - b);
    if (2.0 * (c > b ? c - b : b - c) < h) h = 2.0 * (c > b ? c - b : b - c);
    return m < 0.0 ? -h : h;
  endfunction
  function automatic real rflux(input real a, b, c, d, u);
    return u >= 0.0 ? u * (b + 0.5 * (1.0 - u) * rslope(a, b, c)) : u * (c - 0.5 * (1.0 + u) * rslope(b, c, d));
  endfunction
  task automatic rchem(input int l, input int rounds);                // unknowns r, x; n and o follow from the balances
    real k [0:6], r, x, n, o, s, t, no0, o0, gr, dg, f, df, sh;
    for (int i = 0; i < 7; i++) k[i] = real'(ch[(slot * NZ + l) * 7 + i]);
    k[0] /= 16777216.0; k[1] /= 4096.0; k[2] /= 65536.0; k[3] /= 262144.0; k[4] /= 4096.0; k[5] /= 131072.0; k[6] /= 262144.0;
    r = fc[l][1] / 16777216.0; no0 = fc[l][2] / 65536.0; n = fc[l][3] / 65536.0; o0 = fc[l][4] / 65536.0;
    s = r + k[0] * fc[l][0] / 65536.0; x = no0; t = no0 + n; o = o0;
    repeat (rounds) begin
      gr = r * (1.0 + k[1] * x + k[5] * n + k[4] * r) - s;            // RP: r + losses = s
      dg = 1.0 + k[1] * x + k[5] * n + 2.0 * k[4] * r;
      r  = r - gr / dg;
      sh = 1.0 / (1.0 + k[5] * r);                                    // part of NO2 + nitrates that is NO2
      f  = x * (1.0 + k[1] * r) + k[3] * x * (x * (1.0 + k[1] * r) + o0 - no0) - no0 - k[2] * sh * (t - x);
      df = (1.0 + k[1] * r) + k[3] * (2.0 * x * (1.0 + k[1] * r) + o0 - no0) + k[2] * sh;
      x  = x - f / df;
      if (x > t) x = t;
      n  = (t - x) * sh;
    end
    o = o0 - no0 + x * (1.0 + k[1] * r);
    fc[l][1] = r * 16777216.0; fc[l][2] = x * 65536.0; fc[l][3] = n * 65536.0; fc[l][4] = (o < 0.0 ? 0.0 : o) * 65536.0;
    fc[l][5] += (t - x - n) * k[6] * 65536.0;
    fc[l][6] += (t - x - n) * (1.0 - k[6]) * 65536.0;
  endtask
  task automatic rcolumn(input int i, j, input int rounds);
    real di [0:NZ-1], up [0:NZ-1], dn [0:NZ-1], w;
    int  c, l, s;
    c = (j << LX) + i;
    for (s = 0; s < 8; s++) fc[0][s] = fc[0][s] * real'(kr[(em[c*8+1] >> 5) * 8 + s]) / 131072.0;
    l = int'(em[c*8+1] & 31);
    if (l < NZ) for (s = 0; s < 8; s++) if (s != 1) fc[l][s] += 16.0 * real'(em[c*8+s]);
    for (l = 0; l < NZ - 1; l++) begin
      up[l] = real'(ku[ct(i, j, l)]) / 16384.0;
      dn[l] = real'(kd[ct(i, j, l)]) / 16384.0;
    end
    for (l = 0; l < NZ; l++) di[l] = 1.0 + (l < NZ - 1 ? up[l] : 0.0) + (l > 0 ? dn[l-1] : 0.0);
    for (l = NZ - 1; l > 0; l--) begin                                // remove what comes from above, from the top down
      w = dn[l-1] / di[l];
      di[l-1] -= w * up[l-1];
      for (s = 0; s < 8; s++) fc[l-1][s] += w * fc[l][s];
    end
    for (l = 0; l < NZ; l++) for (s = 0; s < 8; s++) fc[l][s] = (fc[l][s] + (l > 0 ? up[l-1] * fc[l-1][s] : 0.0)) / di[l];
    for (l = 0; l < NZ; l++) rchem(l, rounds);
  endtask

  // ------------------------------------------------------------------------------------------- one step of both models
  longint n_real = 0, n_lim = 0;
  task automatic model_step;
    longint v, f, tol; real d, big;
    bit any;
    for (int j = 0; j < ny; j++) for (int k = at(0, j, 0, 0); k < at(0, j, 0, 0) + nx * NZ * 8; k++) f0[k] = real'(g[k]);
    for (int j = 0; j < ny; j++) for (int l = 0; l < NZ; l++) for (int i = 2; i < nx - 2; i++) begin
      lim = 0;
      for (int s = 0; s < 8; s++) begin
        t1[at(i,j,l,s)] = cut(g[at(i,j,l,s)] - flux(g[at(i-1,j,l,s)], g[at(i,j,l,s)], g[at(i+1,j,l,s)], g[at(i+2,j,l,s)], wu[ct(i,j,l)])
                              + flux(g[at(i-2,j,l,s)], g[at(i-1,j,l,s)], g[at(i,j,l,s)], g[at(i+1,j,l,s)], wu[ct(i-1,j,l)]));
        fx[at(i,j,l,s)] = f0[at(i,j,l,s)] - rflux(f0[at(i-1,j,l,s)], f0[at(i,j,l,s)], f0[at(i+1,j,l,s)], f0[at(i+2,j,l,s)], real'(wu[ct(i,j,l)]) / 32768.0)
                              + rflux(f0[at(i-2,j,l,s)], f0[at(i-1,j,l,s)], f0[at(i,j,l,s)], f0[at(i+1,j,l,s)], real'(wu[ct(i-1,j,l)]) / 32768.0);
        if (fx[at(i,j,l,s)] < 0.0) fx[at(i,j,l,s)] = 0.0;
      end
      b1[ct(i,j,l)] = lim;
    end
    for (int j = 2; j < ny - 2; j++) for (int i = 2; i < nx - 2; i++) begin
      any = 0;
      for (int l = 0; l < NZ; l++) begin
        lim = b1[ct(i,j,l)];
        for (int o = -2; o <= 2; o++) any |= b1[ct(i,j+o,l)];          // real model has no limits
        for (int s = 0; s < 8; s++) begin
          col[l][s] = cut(t1[at(i,j,l,s)] - flux(t1[at(i,j-1,l,s)], t1[at(i,j,l,s)], t1[at(i,j+1,l,s)], t1[at(i,j+2,l,s)], wv[ct(i,j,l)])
                          + flux(t1[at(i,j-2,l,s)], t1[at(i,j-1,l,s)], t1[at(i,j,l,s)], t1[at(i,j+1,l,s)], wv[ct(i,j-1,l)]));
          fc[l][s] = fx[at(i,j,l,s)] - rflux(fx[at(i,j-1,l,s)], fx[at(i,j,l,s)], fx[at(i,j+1,l,s)], fx[at(i,j+2,l,s)], real'(wv[ct(i,j,l)]) / 32768.0)
                          + rflux(fx[at(i,j-2,l,s)], fx[at(i,j-1,l,s)], fx[at(i,j,l,s)], fx[at(i,j+1,l,s)], real'(wv[ct(i,j-1,l)]) / 32768.0);
          if (fc[l][s] < 0.0) fc[l][s] = 0.0;
        end
        bc[l] = lim;
      end
      column(i, j);
      for (int l = 0; l < NZ; l++) begin
        any |= bc[l];
        ovf |= bc[l];
        for (int s = 0; s < 8; s++) g[at(i,j,l,s)] = col[l][s];
      end
      if (any) n_lim++;
      else if (real_on) begin
        rcolumn(i, j, NITER);
        for (int l = 0; l < NZ; l++) for (int s = 0; s < 8; s++) begin
          d = fc[l][s] - real'(col[l][s]);
          if (d < 0.0) d = -d;
          big = fc[l][s];
          if (s >= 2 && s <= 6) begin                                 // these exchange matter: relative to the largest of them
            for (int k = 2; k <= 6; k++) if (fc[l][k] > big) big = fc[l][k];
          end
          if (d > worst[s]) worst[s] = d;
          n_real++;
          checks++;
          if (d > tol_abs + tol_rel * big) bad($sformatf("real model, species %0d level %0d", s, l), col[l][s], longint'(fc[l][s]));
        end
      end
    end
    cnt = (cnt + 1) & 65535;
    if (held == hold) begin held = 0; slot = (slot + 1) & 63; end else held++;
  endtask

  // ------------------------------------------------------------------------------------------- port
  logic [6:0]  rexp = 0;                                              // read taken 1..7 clocks ago
  longint      eq [$];
  longint      busy_n = 0;
  bit alive = 0;                                                      // first reset seen
  always @(posedge clk) begin
    if (rst) alive <= 1;
    if (!alive) ;
    else if (rd_valid !== rexp[6]) bad("rd_valid", rd_valid, rexp[6]);
    else if (rd_valid === 1'b1) begin
      chk("read data", longint'({38'b0, rd_data}), eq.pop_front());
    end
    rexp <= rst ? 7'd0 : {rexp[5:0], cfg_valid && cfg_ready && !cfg_we};
    if (rst) eq.delete();
    if (busy === 1'b1) busy_n <= busy_n + 1;
    if (alive && cfg_ready !== !busy) bad("ready and busy", cfg_ready, busy);
  end
  task automatic xfer(input bit we, input int kind, column_, lev, word, input longint data);   // data: written, or expected
    cfg_valid <= 1; cfg_we <= we;
    cfg_addr  <= {3'(kind), AW'(column_), 5'(lev), 3'(word)};
    cfg_wdata <= we ? 26'(data) : 26'($random(seed));
    @(posedge clk);
    while (cfg_ready !== 1'b1) @(posedge clk);
    if (!we) eq.push_back(data);
    cfg_valid <= 0;
  endtask
  task automatic wr(input int kind, c, l, w, input longint d); xfer(1, kind, c, l, w, d); endtask
  task automatic setr(input int w, input longint d); xfer(1, 5, rnd(NC), rnd(32), w, d); endtask
  task automatic drain; repeat (9) @(posedge clk); chk("reads outstanding", eq.size(), 0); endtask
  task automatic put_cell(input int i, j, l);
    for (int s = 0; s < 8; s++) wr(0, (j << LX) + i, l, s, g[at(i,j,l,s)]);
  endtask
  task automatic load_grid; for (int j = 0; j < ry; j++) for (int i = 0; i < rx; i++) for (int l = 0; l < NZ; l++) put_cell(i, j, l); endtask
  task automatic met(input int c, l, w, input longint d);
    if (dm[(c*NZ+l)*4+w] != d) wr(1, c, l, w, d);
    dm[(c*NZ+l)*4+w] = d;
  endtask
  task automatic load_met;
    for (int c = 0; c < NC; c++) if ((c >> LX) < ry && (c & (MX - 1)) < rx) for (int l = 0; l < NZ; l++) begin
      met(c, l, 0, wu[c*NZ+l]); met(c, l, 1, wv[c*NZ+l]); met(c, l, 2, ku[c*NZ+l]); met(c, l, 3, kd[c*NZ+l]);
    end
  endtask
  task automatic load_ground;
    for (int c = 0; c < NC; c++) if ((c >> LX) < ry && (c & (MX - 1)) < rx) for (int s = 0; s < 8; s++) if (de[c*8+s] != em[c*8+s]) begin
      wr(2, c, rnd(32), s, em[c*8+s]); de[c*8+s] = em[c*8+s];
    end
    for (int k = 0; k < 64; k++) if (dk[k] != kr[k]) begin wr(4, k >> 3, rnd(32), k & 7, kr[k]); dk[k] = kr[k]; end
  endtask
  task automatic load_chem(input int from, n);
    for (int k = from; k < from + n; k++) for (int l = 0; l < NZ; l++) for (int i = 0; i < 7; i++) if (dc[((k & 63)*NZ+l)*7+i] != ch[((k & 63)*NZ+l)*7+i]) begin
      wr(3, k & 63, l, i, ch[((k & 63)*NZ+l)*7+i]); dc[((k & 63)*NZ+l)*7+i] = ch[((k & 63)*NZ+l)*7+i];
    end
  endtask
  task automatic check_grid;
    for (int j = 0; j < ry; j++) for (int i = 0; i < rx; i++) for (int l = 0; l < NZ; l++) for (int s = 0; s < 8; s++)
      xfer(0, 0, (j << LX) + i, l, s, g[at(i,j,l,s)]);
    drain;
  endtask
  task automatic check_status; xfer(0, 1 + rnd(7), rnd(NC), rnd(32), rnd(8), longint'({ovf, 16'(cnt)})); drain; endtask
  task automatic size(input int a, b); nx = a; ny = b; setr(0, a); setr(1, b); endtask
  task automatic timing(input int s, h); slot = s; hold = h; held = 0; setr(3, s); setr(4, h); endtask
  function automatic longint len; len = longint'(nx) * ny + 2 * nx + 15 * NZ + 45 * NITER + 34; endfunction
  task automatic run_steps(input int n, input bit offer);             // offer: transfers knock while busy and must not be taken
    longint b;
    setr(2, n); steps = n;
    cnt = 0; ovf = 0;
    setr(5, bits(26));
    b = busy_n;
    if (offer) begin
      cfg_valid <= 1; cfg_we <= 1; cfg_wdata <= 26'(bits(26));
      cfg_addr <= {3'd0, AW'((2 << LX) + 2), 5'(rnd(NZ)), 3'(rnd(8))};
    end
    @(negedge clk);
    chk("busy after start", busy, 1);
    while (busy !== 1'b0) begin
      @(negedge clk);
      if (busy === 1'b0) cfg_valid = 0;                              // before the clock in which it would be taken
      if (busy_n - b > n * (len() + 100)) begin bad("run does not end", busy_n - b, n * len()); $display("FAIL"); $finish; end
    end
    @(posedge clk);
    chk("clocks of a run", busy_n - b, n * len());
    repeat (n) model_step;
  endtask

  // ------------------------------------------------------------------------------------------- contents
  // kind 0: calm day (realistic), 1: every size of number, 2: ends of the ranges
  function automatic longint pick(input int kind, n);
    case (kind)
      1: return logr(n);
      default: case (rnd(3)) 0: return 0; 1: return (64'sd1 <<< n) - 1; default: return logr(n); endcase
    endcase
  endfunction
  task automatic make_grid(input int kind);
    for (int k = 0; k < NC * NZ; k++) for (int s = 0; s < 8; s++)
      if (kind == 0) case (s)
        0: g[k*8+s] = 65536 * 10 + bits(23);                          // ROC 10 to 138 ppb
        1: g[k*8+s] = bits(17);                                       // RP to 0.008
        2: g[k*8+s] = logr(22);                                       // NO to 64
        3: g[k*8+s] = 65536 + bits(22);
        4: g[k*8+s] = 65536 * 5 + bits(22);
        default: g[k*8+s] = bits(20);
      endcase else g[k*8+s] = pick(kind, 26);
  endtask
  task automatic make_met(input int kind);
    for (int k = 0; k < NC * NZ; k++) begin
      if (kind == 0) begin
        wu[k] = bits(14) - 4096; wv[k] = bits(14) - 8192; ku[k] = bits(15); kd[k] = bits(15);
      end else begin
        wu[k] = pick(kind, 15); wv[k] = pick(kind, 15); ku[k] = pick(kind, 18); kd[k] = pick(kind, 18);
        if (rnd(2)) wu[k] = -wu[k] - 1;
        if (rnd(2)) wv[k] = -wv[k] - 1;
      end
    end
  endtask
  task automatic make_ground(input int kind);
    for (int c = 0; c < NC; c++) begin
      for (int s = 0; s < 8; s++) em[c*8+s] = kind == 0 ? bits(12) : pick(kind, 16);
      em[c*8+1] = rnd(8) * 32 + (rnd(8) == 0 ? rnd(32) : rnd(NZ));
    end
    for (int k = 0; k < 64; k++) kr[k] = kind == 0 ? 131072 - bits(12) : kind == 1 ? bits(17) : pick(2, 18);
  endtask
  task automatic make_chem(input int kind, input int from, n);        // kind 0: steps of about a minute at any time of the day
    real j; int o;
    for (int k = from; k < from + n; k++) for (int l = 0; l < NZ; l++) begin
      o = ((k & 63) * NZ + l) * 7;
      if (kind == 0) begin
        j = rnd(4) == 0 ? 0.0 : real'(rnd(600)) / 1000.0;
        ch[o]   = $rtoi(j * 1.36e-3 * 16777216.0 + 0.5);
        ch[o+1] = $rtoi(12.3 * 4096.0);
        ch[o+2] = $rtoi(j * 65536.0 + 0.5);
        ch[o+3] = $rtoi((0.020 + 0.0001 * rnd(100)) * 262144.0);
        ch[o+4] = $rtoi(10.2 * 4096.0);
        ch[o+5] = $rtoi(0.24 * 131072.0);
        ch[o+6] = 131072;
      end else for (int i = 0; i < 7; i++) ch[o+i] = pick(kind, 18);
    end
  endtask
  task automatic quiet;                                               // no operator does anything
    for (int k = 0; k < NC * NZ; k++) begin wu[k] = 0; wv[k] = 0; ku[k] = 0; kd[k] = 0; end
    for (int k = 0; k < NC * 8; k++) em[k] = 0;
    for (int k = 0; k < 64; k++) kr[k] = 131072;
    for (int k = 0; k < 64 * NZ * 7; k++) ch[k] = 0;
  endtask
  task automatic load_all; load_grid; load_met; load_ground; load_chem(0, 64); endtask
  task automatic reset(input int clocks);
    cfg_valid <= 0;
    rst <= 1;
    repeat (clocks) @(posedge clk);
    rst <= 0;
    after_reset;
  endtask
  task automatic after_reset;
    nx = MX; ny = MY; steps = 0; slot = 0; hold = 0; held = 0; cnt = 0; ovf = 0;
  endtask

  // ------------------------------------------------------------------------------------------- tests
  task automatic random_runs(input int kind, runs);
    int s;
    repeat (runs) begin
      s = rnd(64);
      make_grid(kind); make_met(kind); make_ground(kind); make_chem(kind, s, 7);
      load_all;
      size(5 + rnd(MX - 4), 5 + rnd(MY - 4));
      timing(s, rnd(3));
      run_steps(1 + rnd(4), rnd(2));
      check_status;
      check_grid;
      run_steps(1 + rnd(2), 0);                                       // goes on from there
      check_grid;
      check_status;
    end
  endtask

  longint sum0 [0:7], sum1 [0:7], nit [0:NC*NZ-1];
  task automatic total;
    for (int s = 0; s < 8; s++) sum1[s] = 0;
    for (int k = 0; k < NC * NZ; k++) for (int s = 0; s < 8; s++) sum1[s] += g[k*8+s];
  endtask
  // These read the model grid, which check_grid has just found equal to the memory.
  task automatic conservation;
    quiet;
    make_grid(0);
    for (int j = 0; j < MY; j++) for (int i = 0; i < MX; i++) for (int l = 0; l < NZ; l++) begin
      if (i >= 2 && i < MX - 3) wu[ct(i,j,l)] = bits(14) - 8192;       // no wind through the walls of the inner box
      if (j >= 2 && j < MY - 3) wv[ct(i,j,l)] = bits(14) - 8192;
      if (j < 2 || j >= MY - 2) wu[ct(i,j,l)] = 0;
    end
    load_all;
    size(MX, MY); timing(0, 0);
    total;
    for (int s = 0; s < 8; s++) sum0[s] = sum1[s];
    run_steps(12, 0);
    check_grid;
    total;
    for (int s = 0; s < 8; s++) chk("mass of a closed box", sum1[s], sum0[s]);
    // chemistry alone: nitrogen cell by cell
    quiet; make_chem(0, 0, 64); load_all; timing(0, 0);
    for (int c = 0; c < NC * NZ; c++) nit[c] = g[c*8+2] + g[c*8+3] + g[c*8+5] + g[c*8+6];
    run_steps(20, 0);
    check_grid;
    for (int c = 0; c < NC * NZ; c++) chk("nitrogen", g[c*8+2] + g[c*8+3] + g[c*8+5] + g[c*8+6], nit[c]);
  endtask
  task automatic photostationary;                                      // no radicals: NO O3 / NO2 goes to a3 / a4
    real q;
    quiet; make_grid(0);
    for (int c = 0; c < NC * NZ; c++) begin g[c*8] = 0; g[c*8+1] = 0; g[c*8+2] = 65536 + bits(20); end
    for (int k = 0; k < 64 * NZ; k++) begin ch[k*7+2] = 20000; ch[k*7+3] = 7000; ch[k*7+1] = 50000; ch[k*7+4] = 40000; ch[k*7+5] = 30000; end
    load_all; size(MX, MY); timing(5, 0);
    run_steps(60, 0);
    check_grid;
    for (int j = 2; j < MY - 2; j++) for (int i = 2; i < MX - 2; i++) for (int l = 0; l < NZ; l++) begin
      q = real'(g[at(i,j,l,2)]) / 65536.0 * real'(g[at(i,j,l,4)]) / real'(g[at(i,j,l,3)]) * (7000.0 / 262144.0) / (20000.0 / 65536.0);
      checks++;
      if (q < 0.998 || q > 1.002) bad("photostationary state, parts per million", longint'(q * 1.0e6), 1000000);
    end
  endtask
  task automatic uniform;                                             // uniform air stays as it is in a uniform wind
    quiet;
    for (int k = 0; k < NC * NZ; k++) begin
      for (int s = 0; s < 8; s++) g[k*8+s] = 1000000 * (s + 1);
      wu[k] = 20000; wv[k] = -30000;
    end
    load_all; size(MX, MY);
    run_steps(5, 0);
    check_grid;
    for (int k = 0; k < NC * NZ * 8; k++) chk("uniform air", g[k], 1000000 * ((k & 7) + 1));
  endtask
  task automatic cloud;                                               // tracer cloud drifts with the wind (16 x 16 and up)
    real mx, my, m, mx0, my0;
    quiet;
    for (int k = 0; k < NC * NZ * 8; k++) g[k] = 0;
    for (int j = 4; j < 8; j++) for (int i = 4; i < 8; i++) for (int l = 0; l < NZ; l++) g[at(i,j,l,7)] = 65536 * 100 + bits(20);
    for (int k = 0; k < NC * NZ; k++) begin wu[k] = 9830; wv[k] = 6554; end      // 0.3 and 0.2 cells per step
    load_all; size(MX, MY);
    m = 0.0; mx0 = 0.0; my0 = 0.0;
    for (int j = 0; j < MY; j++) for (int i = 0; i < MX; i++) for (int l = 0; l < NZ; l++) begin
      m += real'(g[at(i,j,l,7)]); mx0 += i * real'(g[at(i,j,l,7)]); my0 += j * real'(g[at(i,j,l,7)]);
    end
    mx0 /= m; my0 /= m;
    run_steps(15, 0);
    check_grid;
    m = 0.0; mx = 0.0; my = 0.0;
    for (int j = 0; j < MY; j++) for (int i = 0; i < MX; i++) for (int l = 0; l < NZ; l++) begin
      m += real'(g[at(i,j,l,7)]); mx += i * real'(g[at(i,j,l,7)]); my += j * real'(g[at(i,j,l,7)]);
    end
    mx = mx / m - mx0; my = my / m - my0;
    $display("%0dx%0dx%0d cloud moved by %5.3f %5.3f cells in 15 steps", MX, MY, NZ, mx, my);
    checks += 2;
    if (mx < 4.45 || mx > 4.55) bad("drift in x, thousandths", longint'(mx * 1000), 4500);
    if (my < 2.95 || my > 3.05) bad("drift in y, thousandths", longint'(my * 1000), 3000);
  endtask

  task automatic area_run(input int kind, a, b, n);                    // one run on a x b columns, nothing else is loaded
    int s;
    s = rnd(64);
    rx = a; ry = b;
    real_on = kind == 0;
    make_grid(kind); make_met(kind); make_ground(kind); make_chem(kind, s, n + 1);
    load_grid; load_met; load_ground; load_chem(s, n + 1);
    size(a, b); timing(s, 0);
    run_steps(n, 0);
    check_status;
    check_grid;
  endtask
  task automatic far_cells(input int n);                               // host access over all of the memory
    int c [0:63], l, w;
    for (int k = 0; k < n; k++) begin
      c[k] = k < 2 * AW ? (k < AW ? 1 << k : NC - 1 - (1 << (k - AW))) : NC - 1 - rnd(NC / 2);
      if (k == 63) c[k] = NC - 1;
    end
    for (int k = 0; k < n; k++) begin
      l = k % NZ; w = k & 7;
      g[c[k]*NZ*8 + l*8 + w] = bits(26);
      wr(0, c[k], l, w, g[c[k]*NZ*8 + l*8 + w]);
    end
    for (int k = 0; k < n; k++) xfer(0, 0, c[k], k % NZ, k & 7, g[c[k]*NZ*8 + (k % NZ)*8 + (k & 7)]);
    drain;
  endtask
  task automatic registers;
    size(5, 6); timing(62, 0);
    setr(2, 0); setr(5, 0);                                           // no steps: nothing happens
    repeat (3) begin @(negedge clk); chk("start with no steps", busy, 0); end
    @(posedge clk);
    run_steps(4, 1);                                                  // slots 62 63 0 1
    check_status;
    hold = 2; setr(4, 2);
    run_steps(5, 0);                                                  // count of the slot goes on over runs
    run_steps(2, 0);
    check_status;
    check_grid;
    for (int k = 0; k < 40; k++) begin                                // write, read at once
      automatic int c = rnd(NC), l = rnd(NZ), s = rnd(8);
      g[c*NZ*8 + l*8 + s] = bits(26);
      wr(0, c, l, s, g[c*NZ*8 + l*8 + s]);
      xfer(0, 0, c, l, s, g[c*NZ*8 + l*8 + s]);
    end
    for (int k = 6; k < 8; k++) for (int w = 0; w < 6; w++) wr(k, rnd(NC), rnd(NZ), w, bits(26));      // kinds without a meaning
    wr(5, 0, 0, 6, bits(26)); wr(5, 0, 0, 7, bits(26));
    if (NZ < 32) begin                                                // no such level
      wr(0, 0, NZ, 3, 77); wr(1, 0, NZ, 0, 77);
      xfer(0, 0, 0, NZ, 3, 0);
    end
    drain;
    check_grid;
  endtask

  // A transfer of every kind in the clock of a reset that meets an idle design, straight after a write that has to land. Nothing of it may be seen later.
  task automatic reset_idle;
    make_grid(0); make_met(0); make_ground(0); make_chem(0, 0, 64); load_all;
    if (!LONG) begin rx = 4; ry = 3; end                             // the columns that are written here
    for (int k = 0; k < 14; k++) begin
      size(6, 5); timing(9, 3); setr(2, 1);
      g[at(3,2,1,5)] = bits(26); wr(0, (2 << LX) + 3, 1, 5, g[at(3,2,1,5)]);
      repeat (3) @(posedge clk);
      if (k[0]) xfer(0, 0, 5, 0, 0, g[5*NZ*8]);                       // a read under way is dropped
      rst <= 1; cfg_valid <= 1; cfg_we <= k != 13; cfg_wdata <= 26'h0AA0005;
      case (k)
        0:       cfg_addr <= {3'd0, AW'((2 << LX) + 2), 5'd1, 3'd4};
        1, 2, 3, 4: cfg_addr <= {3'd1, AW'((2 << LX) + 2), 5'd0, 3'(k - 1)};
        5, 6:    cfg_addr <= {3'd2, AW'((2 << LX) + 2), 5'd0, 3'(k - 5)};
        7:       cfg_addr <= {3'd3, AW'(0), 5'd1, 3'd2};
        8:       cfg_addr <= {3'd4, AW'(em[((2 << LX) + 2)*8+1] >> 5), 5'd0, 3'd2};
        9, 10, 11, 12: cfg_addr <= {3'd5, AW'(0), 5'd0, 3'(k == 12 ? 5 : k - 9)};
        default: cfg_addr <= {3'd0, AW'(5), 5'd0, 3'd0};
      endcase
      @(posedge clk);
      rst <= 0; cfg_valid <= 0;
      after_reset;
      while (busy !== 1'b0) @(negedge clk);
      @(posedge clk);
      check_status;
      steps = 0;
      setr(5, 0);                                                     // steps is 0 after a reset, nothing starts
      repeat (3) begin @(negedge clk); chk("start after a reset", busy, 0); end
      @(posedge clk);
      run_steps(1, 0);                                                // whole memory, slot 0, a new slot after each step
      run_steps(1, 0);
      check_grid;
    end
  endtask
  // Upper bits of the counters: the run is started with the full number, then the rest of it is skipped.
  task automatic long_counts;
    size(5, 5); timing(20, 0);
    setr(2, 65535); setr(5, 0);
    ovf = 0; cnt = 0;
    repeat (20) @(negedge clk);
    chk("steps left", longint'(dut.left), 65535);
    dut.left = 2; dut.count = 65533; cnt = 65533;
    while (busy !== 1'b0) @(negedge clk);
    @(posedge clk);
    repeat (2) model_step;
    check_status;
    setr(4, 65535); hold = 65535;
    run_steps(1, 0);
    dut.held = 65534; held = 65534;
    run_steps(3, 0);
    check_status;
    check_grid;
  endtask

  task automatic reset_sweep(input int stride);
    int d, period;
    longint b;
    rx = MX; ry = MY;
    make_grid(0); make_met(0); make_ground(0); make_chem(0, 0, 64); load_all;
    size(6, 5); period = int'(len());
    for (d = 0; d < 2 * period; d += stride) begin
      size(6, 5); timing(d & 63, 1);
      setr(2, 2); setr(5, 0);
      repeat (d) @(posedge clk);
      // one clock, with a write or a read at the port
      rst <= 1; cfg_valid <= 1; cfg_we <= d[0]; cfg_addr <= {3'd0, AW'(1), 5'd0, 3'd4}; cfg_wdata <= 26'h155AA55;
      @(posedge clk);
      rst <= 0; cfg_valid <= 0;
      after_reset;
      @(negedge clk);
      b = busy_n;
      chk("busy after a reset", busy, 1);
      while (busy !== 1'b0) begin
        @(negedge clk);
        if (busy_n - b > FL + 10) begin bad("busy stays after a reset", busy_n - b, FL); $display("FAIL"); $finish; end
      end
      @(posedge clk);
      chk("clocks of busy after a reset", busy_n - b, FL);
      check_status;
      // the columns that were being worked on are given again, everything else has to be as it was
      for (int i = 2; i < 4; i++) for (int l = 0; l < NZ; l++) put_cell(i, 2, l);
      size(6, 5); timing(d & 63, 0);
      run_steps(1, 0);
      check_status;
      if (d % (stride * 16) == 0) check_grid;
      else begin for (int i = 1; i < 5; i++) for (int l = 0; l < NZ; l++) for (int s = 0; s < 8; s++) xfer(0, 0, (2 << LX) + i, l, s, g[at(i,2,l,s)]); drain; end
    end
  endtask

  initial begin
    fin = 0;
    for (int s = 0; s < 8; s++) worst[s] = 0.0;
    wait (go);
    @(posedge clk);
    reset(1);
    registers_init;
    if (FULL) random_runs(0, LONG ? 4 : 1);
    else if (NZ < 10) begin
      area_run(0, MX, 5, 2); area_run(1, MX, 6, 1); area_run(0, 5, MY, 2); area_run(1, 6, MY, 1); area_run(0, MX - 1, 7, 1);
    end else begin
      area_run(0, 7, 7, 2); area_run(1, 9, 5, 1);
    end
    $display("%0dx%0dx%0d/%0d day: against the real model at most %4.1f %4.1f %4.1f %4.1f %4.1f %4.1f %4.1f %4.1f", MX, MY, NZ, NITER,
             worst[0], worst[1], worst[2], worst[3], worst[4], worst[5], worst[6], worst[7]);
    if (!FULL) far_cells(64);
    else begin
      real_on = 0;
      if (LONG) random_runs(1, 8);
      random_runs(2, LONG ? 6 : 1);
      real_on = 1;
      make_grid(0); make_met(0); make_ground(0); make_chem(0, 0, 64); load_all;
      registers;
      if (LONG) begin conservation; photostationary; uniform; end
      if (LX >= 4 && LY >= 4) cloud;
      long_counts;
      reset_idle;
      if (NZ == 4 || !LONG) exchange_regression;
      if (NITER >= 3) short_step;
      if (LX == 3 && LY == 3) reset_sweep(LONG ? 1 : 67);
    end
    $display("%0dx%0dx%0d/%0d: %0d checks, %0d errors, %0d values held against the real model, %0d columns cut", MX, MY, NZ, NITER, checks, errors, n_real, n_lim);
    fin = 1;
  end
  // The two coupled levels have a closed-form solution. Check the host read
  // for both levels, including the small concentration fed by a large neighbor.
  task automatic check_exchange_level(input int level, input real exact);
    real sample, bound;
    xfer(0, 0, (2 << LX) + 2, level, 0, g[at(2,2,level,0)]);
    do @(negedge clk); while (rd_valid !== 1'b1);
    sample = real'($unsigned(rd_data));
    bound = tol_abs + tol_rel * exact;
    checks++;
    if ($isunknown(rd_data) || sample < exact - bound || sample > exact + bound)
      bad("host ROC against two-level solution", rd_data, longint'(exact));
    $display("exchange level=%0d host=%0d exact=%.6f bound=%.6f", level, rd_data, exact, bound);
    drain;
  endtask

  task automatic exchange_pair(input int up_raw, dn_raw, lo_ppb, hi_ppb);
    real lo, hi, exact_lo;
    quiet;
    for (int k = 0; k < NC * NZ * 8; k++) g[k] = 0;
    g[at(2,2,NZ-2,0)] = lo_ppb * 65536;
    g[at(2,2,NZ-1,0)] = hi_ppb * 65536;
    ku[ct(2,2,NZ-2)] = up_raw;
    kd[ct(2,2,NZ-2)] = dn_raw;
    load_all;
    size(5,5); timing(0,0);
    run_steps(1,0);
    check_grid;
    check_status;
    lo = 65536.0 * lo_ppb;
    hi = 65536.0 * hi_ppb;
    // Conservation and (1 + up) * out_lo - dn * out_hi = lo.
    exact_lo = ((16384.0 + dn_raw) * lo + dn_raw * hi) / (16384.0 + up_raw + dn_raw);
    check_exchange_level(NZ-2, exact_lo);
    check_exchange_level(NZ-1, lo + hi - exact_lo);
  endtask

  task automatic exchange_regression;
    rx = 5; ry = 5;
    exchange_pair(0, 0, 10, 768);
    exchange_pair(24576, 1, 10, 768);
    exchange_pair(1, 24576, 768, 10);
  endtask

  // A radical pool at the top of its range takes NO below its root in the first round, and the next step has to be limited.
  // The host reads are held against the solution of the implicit equations, taken with many rounds.
  task automatic short_step;
    real exact [0:NZ-1], d; longint n0;
    quiet;
    for (int k = 0; k < NC * NZ * 8; k++) g[k] = 0;
    for (int k = 0; k < 64 * NZ; k++) begin
      ch[k*7+1] = 262143; ch[k*7+3] = 262143; ch[k*7+4] = 262143; ch[k*7+5] = 262143; ch[k*7+6] = 131072;
    end
    for (int l = 0; l < NZ; l++) begin
      g[at(2,2,l,1)] = CMAX; g[at(2,2,l,2)] = 32122181 - 1000 * l;
      for (int s = 0; s < 8; s++) fc[l][s] = real'(g[at(2,2,l,s)]);
    end
    load_all; size(5, 5); timing(0, 0);
    for (int l = 0; l < NZ; l++) begin rchem(l, 100); exact[l] = fc[l][2]; end
    n0 = n_short;
    run_steps(1, 0);
    check_grid;
    chk("limited step reached", longint'(n_short > n0), 1);
    for (int l = 0; l < NZ; l++) begin
      xfer(0, 0, (2 << LX) + 2, l, 2, g[at(2,2,l,2)]);
      do @(negedge clk); while (rd_valid !== 1'b1);
      d = real'($unsigned(rd_data)) - exact[l];
      checks++;
      if ($isunknown(rd_data) || d > 13107.0 || d < -13107.0) bad("host NO against the converged solution", rd_data, longint'(exact[l]));   // 0.2 ppb
      if (l == 0) $display("%0dx%0dx%0d/%0d limited step: host %0d, converged %.1f", MX, MY, NZ, NITER, rd_data, exact[l]);
      drain;
    end
  endtask
  task automatic registers_init;
    while (busy !== 1'b0) @(posedge clk);
  endtask
endmodule

// EXTENDED = 0: configuration 6 alone, 8 x 8 x 3 with three rounds; it has a lowest, inner and highest level like the default size.
// EXTENDED = 1: configurations 0 to 5, the default size among them; ONLY = 0..5 runs one of these.
module tb_air_quality #(parameter bit EXTENDED = 0, parameter int ONLY = -1);
  localparam int N = 7;
  // parameters of the configurations, one byte each, configuration 0 in the lowest one
  localparam logic [55:0] PLX = 56'h03_07_07_04_03_04_03, PLY = 56'h03_07_07_03_04_04_03, PNZ = 56'h03_14_02_07_02_04_03, PIT = 56'h03_03_01_03_02_03_01;
  logic [N-1:0] fin;
  int           e [N], c [N], errors, checks;
  for (genvar k = 0; k < N; k++) begin : g_h
    if (EXTENDED ? k < 6 && (ONLY < 0 || ONLY == k) : k == 6) begin : g_on
      aq_harness #(.LX(int'((PLX >> (8 * k)) & 56'd255)), .LY(int'((PLY >> (8 * k)) & 56'd255)), .NZ(int'((PNZ >> (8 * k)) & 56'd255)), .NITER(int'((PIT >> (8 * k)) & 56'd255)), .ID(k), .FULL(k < 4 || k == 6), .LONG(EXTENDED)) h (.go(1'b1), .fin(fin[k]));
      assign e[k] = h.errors;
      assign c[k] = h.checks;
    end else begin : g_off
      assign fin[k] = 1'b1;
      assign e[k] = 0;
      assign c[k] = 0;
    end
  end
  initial begin
    wait (fin === '1);
    #1;
    errors = 0; checks = 0;
    for (int k = 0; k < N; k++) begin
      errors += e[k];
      checks += c[k];
      if ((EXTENDED ? k < 6 && (ONLY < 0 || ONLY == k) : k == 6) && c[k] < (k == 5 || k == 6 ? 10000 : 50000)) begin errors++; $display("ERROR configuration %0d made %0d checks only", k, c[k]); end
    end
    if (errors == 0) $display("PASS: %0d checks", checks); else $display("FAIL: %0d errors in %0d checks", errors, checks);
    $finish;
  end
  initial begin
    #2000000000;
    $display("FAIL timeout");
    $finish;
  end
endmodule
