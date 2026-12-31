// random_forest: inference with a programmable ensemble of CLUSTERS*32 decision trees (default 1024) of
// depth 8, for 64 features of 8 bits and 8 classes; one sample every 8 clocks.
//
// Function
//   A sample is 64 unsigned features, quantised to 0..254 by the user; 255 means "missing". A tree is a
//   complete binary tree with nodes 1..255 (children of n: 2n and 2n+1) and 256 leaves. Each node tests
//   one feature x:
//     goes right if   x == 255:  node bit MR          (default direction)
//                     EQ = 1:    x == threshold       (category test)
//                     EQ = 0:    x > threshold
//   A shorter branch is padded with nodes {MR 0, EQ 0, threshold 255}, which always go left. A leaf holds
//   one signed 8-bit weight per class (votes, class probabilities, or the outputs of boosted trees). The
//   weights of all enabled trees are added per class; the answer is the class with the largest sum, on a
//   tie the lowest class number.
//
// Interface
//   in:   8 beats per sample, beat b carries features 8b..8b+7, feature 8b in bits 7:0. in_ready can be low
//         only before the first beat of a sample.
//   cfg:  one write per beat of cfg_valid & cfg_ready:
//           sel 0  node:    addr = node 1..255 (0 is not used), data = {EQ, MR, feature[5:0], threshold[7:0]}
//           sel 1  leaf:    addr = {leaf[7:0], class[2:0]}, data[7:0] = weight
//           sel 2  enable:  data[0] = tree counts (0 after reset)
//           sel 3  classes: data[2:0] = last class that takes part (7 after reset); cfg_tree is ignored
//         A write waits until all samples that have begun are finished, and while cfg_valid is high no new
//         sample begins. So a write applies to exactly the samples that begin after it.
//   out:  one beat per sample in input order: class, its sum, and the margin to the second largest sum (0
//         if only one class takes part). Held until out_ready.
//   rst:  synchronous, one clock is enough. Nothing is taken in a clock with rst. Drops all
//         samples and disables all trees; nodes and leaves stay.
//
// Structure
//   Every tree has its own node RAM, leaf RAM and copy of the last 8 samples, and visits one node per clock.
//   A visit takes 5 clocks, and the 8 visits of a sample follow each other directly. As 5 is odd, they fall
//   on different clocks modulo 8, so samples started every 8 clocks never collide and the node index only
//   circulates in the pipeline; the trees need no stall and no control of their own. The clusters form a
//   chain: samples, control and writes pass on from cluster to cluster, one clock each, and the class sums
//   are added up along the same chain, one class per clock.
//   From the first beat of a sample to its result: 65 + CLUSTERS clocks if the beats follow each other and the
//   output is free, and up to 7 more in which the sample waits for its start.
// The output buffer (16 or 32 results) is a small distributed RAM, read asynchronously; all other memories are
//   block RAMs.
// Parameters: CLUSTERS 2, 4, 8, .. 64.
module random_forest #(
  parameter int CLUSTERS = 32
) (
  input  logic                          clk,
  input  logic                          rst,

  input  logic                          in_valid,
  output logic                          in_ready,
  input  logic [63:0]                   in_data,

  input  logic                          cfg_valid,
  output logic                          cfg_ready,
  input  logic [1:0]                    cfg_sel,
  input  logic [$clog2(CLUSTERS)+4:0]   cfg_tree,
  input  logic [10:0]                   cfg_addr,
  input  logic [15:0]                   cfg_data,

  output logic                          out_valid,
  input  logic                          out_ready,
  output logic [2:0]                    out_class,
  output logic signed [$clog2(CLUSTERS)+12:0] out_sum,
  output logic [$clog2(CLUSTERS)+12:0]  out_margin
);
  localparam int KW = $clog2(CLUSTERS);
  localparam int SW = 8 + 5 + KW;                // class sum
  localparam int LAT = 48 + CLUSTERS;            // start of a sample to its first class sum
  localparam int FA  = $clog2(LAT/8 + 5);        // the output buffer holds all samples under way
  localparam int FD  = 1 << FA;

  // ---------------------------------------------------------------- samples and starts
  logic [2:0]  ph;                               // a sample can start in clock 0 of 8
  logic [2:0]  beat, wslot, lslot;               // input position, slot to start next
  logic [3:0]  occ, rdy;                         // slots in use, complete samples not started
  logic [4:0]  walk;                             // starts of the last 5 periods
  logic [FA:0] cred;                             // samples started and not yet taken
  logic [FA+1:0] busy;                           // samples begun, result not yet in the output buffer
  logic        take, start, done, release_slot, wr, push, pop;
  assign in_ready     = beat != 3'd0 || (!occ[3] && !cfg_valid);
  assign cfg_ready    = busy == '0;
  assign take         = in_valid && in_ready;
  assign wr           = cfg_valid && cfg_ready;
  assign start        = ph == 3'd0 && rdy != '0 && !cred[FA];
  assign done         = take && beat == 3'd7;
  assign release_slot = ph == 3'd0 && walk[4];
  assign pop          = out_valid && out_ready;

  logic [4:0][2:0] vslot;                        // slot of the visits of the last 5 clocks
  logic [LAT-1:0]  vpipe;                        // samples between start and sums
  logic [2:0]      last_class;
  always_ff @(posedge clk) begin
    ph    <= ph + 3'd1;
    if (take) beat <= beat + 3'd1;
    if (done) wslot <= wslot + 3'd1;
    if (start) lslot <= lslot + 3'd1;
    occ   <= occ + 4'(take && beat == 3'd0) - 4'(release_slot);
    rdy   <= rdy + 4'(done) - 4'(start);
    cred  <= cred + (FA+1)'(start) - (FA+1)'(pop);
    busy  <= busy + (FA+2)'(take && beat == 3'd0) - (FA+2)'(push);
    if (ph == 3'd0) walk <= {walk[3:0], start};
    vpipe <= {vpipe[LAT-2:0], start};
    if (wr && cfg_sel == 2'd3) last_class <= cfg_data[2:0];
    if (rst) begin
      ph <= '0; beat <= '0; wslot <= '0; lslot <= '0; occ <= '0; rdy <= '0; cred <= '0; busy <= '0;
      walk <= '0; vpipe <= '0; last_class <= '1;
    end
  end

  // ---------------------------------------------------------------- chain of clusters
  typedef struct packed {
    logic [2:0]    ph;
    logic [2:0]    slot;                         // sample of the visit that begins in this clock
    logic          we;                           // sample write
    logic [5:0]    waddr;
    logic [63:0]   wdata;
    logic          clr, wnode, wleaf, wen;       // forest writes
    logic [KW+4:0] tree;
    logic [10:0]   addr;
    logic [15:0]   data;
  } link_t;
  link_t                      head;
  link_t [CLUSTERS:0]         link;
  logic  [CLUSTERS:0][SW-1:0] sum;
  logic  [2:0]                head_slot;
  assign head_slot = (ph == 3'd0) ? lslot : vslot[4];
  always_ff @(posedge clk) vslot <= {vslot[3:0], head_slot};
  always_comb begin
    head       = '0;
    head.ph    = ph;
    head.slot  = head_slot;
    head.we    = take;
    head.waddr = {wslot, beat};
    head.wdata = in_data;
    head.clr   = rst;                            // passes the clusters in order with the writes
    head.wnode = wr && cfg_sel == 2'd0 && !rst;
    head.wleaf = wr && cfg_sel == 2'd1 && !rst;
    head.wen   = wr && cfg_sel == 2'd2;       // clr has priority in the trees
    head.tree  = cfg_tree;
    head.addr  = cfg_addr;
    head.data  = cfg_data;
  end
  assign link[0] = head;
  assign sum[0]  = '0;
  for (genvar g = 0; g < CLUSTERS; g++) begin : g_cl
    rf_cluster #(.KW(KW), .ID(g), .SW(SW), .LW($bits(link_t))) u (
      .clk, .up(link[g]), .down(link[g+1]), .sum_in(sum[g]), .sum_out(sum[g+1]));
  end

  // ---------------------------------------------------------------- largest and second largest class sum
  logic                 act;                     // class sums 1..7 follow
  logic [2:0]           cls;
  logic                 two;
  logic                 fin;
  logic signed [SW-1:0] s, best, second;
  logic [2:0]           bcls;
  logic                 first;
  assign s     = sum[CLUSTERS];
  assign first = vpipe[LAT-1];
  always_ff @(posedge clk) begin
    fin <= act && cls == 3'd7;
    if (first) begin
      act <= 1'b1; cls <= 3'd1;
      best <= s; bcls <= 3'd0; two <= 1'b0; second <= s;
    end else begin
      cls <= cls + 3'd1;
      if (cls == 3'd7) act <= 1'b0;
      if (cls <= last_class && act) begin
        two <= 1'b1;
        if (s > best) begin best <= s; bcls <= cls; second <= best; end
        else if (!two || s > second) second <= s;
      end
    end
    if (rst) begin act <= 1'b0; fin <= 1'b0; end
  end

  // ---------------------------------------------------------------- output buffer, a small distributed RAM
  logic [2*SW+2:0] fifo [0:FD-1];
  logic [FA-1:0]   wp, rp;
  logic [FA:0]     cnt;
  assign push      = fin;
  assign out_valid = cnt != '0;
  assign {out_class, out_sum, out_margin} = fifo[rp];
  always_ff @(posedge clk) begin
    if (push) fifo[wp] <= {bcls, best, SW'(best - second)};
    wp  <= wp + FA'(push);
    rp  <= rp + FA'(pop);
    cnt <= cnt + (FA+1)'(push) - (FA+1)'(pop);
    if (rst) begin wp <= '0; rp <= '0; cnt <= '0; end
  end
endmodule

// 32 trees, one step of the chain, and the sum over the trees.
module rf_cluster #(
  parameter int KW = 5, ID = 0, SW = 18, LW = 110
) (
  input  logic          clk,
  input  logic [LW-1:0] up,
  output logic [LW-1:0] down,
  input  logic [SW-1:0] sum_in,
  output logic [SW-1:0] sum_out
);
  logic [2:0]    ph, slot, slot1, slot2;
  logic          we, clr, wnode, wleaf, wen, mine;
  logic [5:0]    waddr;
  logic [63:0]   wdata;
  logic [KW+4:0] tree;
  logic [10:0]   addr;
  logic [15:0]   data;
  always_ff @(posedge clk) begin
    down    <= up;
    slot1   <= slot;
    slot2   <= slot1;
  end
  assign {ph, slot, we, waddr, wdata, clr, wnode, wleaf, wen, tree, addr, data} = down;
  assign mine = tree[KW+4:5] == KW'(ID);

  logic signed [31:0][7:0]  w;
  for (genvar t = 0; t < 32; t++) begin : g_t
    logic sel;
    assign sel = mine && tree[4:0] == 5'(t);
    rf_tree u (.clk, .ph, .slot(slot2), .we, .waddr, .wdata, .clr,
               .wnode(wnode && sel), .wleaf(wleaf && sel), .wen(wen && sel), .addr, .data, .w(w[t]));
  end

  logic signed [15:0][8:0]  a1;
  logic signed [7:0][9:0]   a2;
  logic signed [3:0][10:0]  a3;
  logic signed [1:0][11:0]  a4;
  logic signed [12:0]       a5;
  always_ff @(posedge clk) begin
    for (int i = 0; i < 16; i++) a1[i] <= 9'($signed(w[2*i]))   + 9'($signed(w[2*i+1]));
    for (int i = 0; i < 8; i++)  a2[i] <= 10'($signed(a1[2*i])) + 10'($signed(a1[2*i+1]));
    for (int i = 0; i < 4; i++)  a3[i] <= 11'($signed(a2[2*i])) + 11'($signed(a2[2*i+1]));
    for (int i = 0; i < 2; i++)  a4[i] <= 12'($signed(a3[2*i])) + 12'($signed(a3[2*i+1]));
    a5      <= 13'($signed(a4[0])) + 13'($signed(a4[1]));
    sum_out <= sum_in + SW'(a5);
  end
endmodule

// One tree. A sample enters with ph = 0; its visits follow every 5 clocks, its leaf is read from ph = 1 on.
module rf_tree (
  input  logic              clk,
  input  logic [2:0]        ph,
  input  logic [2:0]        slot,                // for the feature read, two clocks after the visit began
  input  logic              we,
  input  logic [5:0]        waddr,
  input  logic [63:0]       wdata,
  input  logic              clr, wnode, wleaf, wen,
  input  logic [10:0]       addr,
  input  logic [15:0]       data,
  output logic signed [7:0] w
);
  logic [63:0] smp  [0:63];                      // 8 samples of 8 words
  logic [15:0] node [0:255];
  logic [7:0]  leaf [0:2047];

  logic [7:0]  h0;                               // node of the visit; the pipeline stages are numbered
  logic [6:0]  h1, h2, h3, h4;
  logic [15:0] n1;
  logic [63:0] row2;
  logic [2:0]  f2;
  logic [9:0]  t2, t3;                           // {EQ, MR, threshold}
  logic [7:0]  x3;
  logic        right, d4, en;
  logic [7:0]  lf, lw;
  always_comb begin
    if (x3 == 8'hFF) right = t3[8];
    else if (t3[9])  right = x3 == t3[7:0];
    else             right = x3 > t3[7:0];
  end
  always_ff @(posedge clk) begin
    if (we)    smp[waddr]       <= wdata;
    if (wnode) node[addr[7:0]]  <= data;
    if (wleaf) leaf[addr]       <= data[7:0];
    if (clr)      en <= 1'b0;
    else if (wen) en <= data[0];

    h0   <= (ph == 3'd0) ? 8'd1 : {h4, d4};
    n1   <= node[h0];
    h1   <= h0[6:0];                             // the leading one of the last level is not needed
    row2 <= smp[{slot, n1[13:11]}];
    f2   <= n1[10:8];
    t2   <= {n1[15:14], n1[7:0]};
    h2   <= h1;
    x3   <= row2[8*f2 +: 8];
    t3   <= t2;
    h3   <= h2;
    d4   <= right;
    h4   <= h3;

    if (ph == 3'd0) lf <= {h4, d4};
    lw   <= leaf[{lf, 3'(ph - 3'd1)}];
  end
  assign w = en ? lw : 8'sd0;
endmodule
