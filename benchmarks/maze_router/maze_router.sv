// maze_router: maze router for two-pin nets on a multilayer grid, with rip-up and reroute.
//
// Function
//   The grid has NX x NY cells on NL layers (default 24 x 24 x 4). Each net connects two pin cells. A route is a chain of
//   neighbouring cells; steps within a layer are allowed along x, along y or both, as configured per layer, and steps
//   between adjacent layers (vias) everywhere. A route costs
//       1 per step within a layer, V per via, and P more for each cell entered that carries the wire of another net.
//   Every net gets a route of the smallest cost that the grid allows at that moment. Blocked cells and the pins of other
//   nets cannot be entered. When the route enters wires of other nets, those nets are taken off the grid as a whole and
//   go to the end of the queue. A net that is routed after having been ripped up R times or more is locked: its wires act
//   as blocked cells. So every net is ripped up at most 15 times and the routing always ends.
//
// Commands, one per clock of cmd_valid & cmd_ready. A = cmd_data[AW-1:0], B = cmd_data[2*AW-1:AW] are cells {layer, y, x}:
//   op 0  configure  [2:0] P, [5:3] V (1..7, 0 counts as 1), [9:6] R, [10 +: NL] x steps allowed on layer i,
//                    [10+NL +: NL] y steps allowed. After reset P = 4, V = 2, R = 3, even layers x only, odd layers y only.
//   op 1  block      cell A (must be free)
//   op 2  unblock    cell A (must be blocked)
//   op 3  add        net cmd_net with source A and target B (number not in use, two different free cells)
//   op 4  delete     net cmd_net with its pins and wires
//   op 5  route      all nets without a route, in the order of their numbers
//   op 6  clear      removes all nets and blocked cells, keeps the configuration
//   op 7  nothing
//   cmd_ready is low from a command until its last event is in the output register.
// Events, held until ev_ready; a waiting event stops the router before the next one:
//   kind 0  answer to every command but route: ev_cost = 0 done, 1 net number in use (add) or not in use (delete),
//           2 cell A or 3 cell B not free (block, add), not blocked (unblock) or outside the grid, 4 A = B.
//           The smallest number that applies; the command then has no effect.
//   kind 1  cell ev_cell of the new route of ev_net, sent from the target to the source, both included
//   kind 2  net ev_net ripped up, ev_cost = how many times since it was added; sent before the cell that needs its place
//   kind 3  net ev_net routed at cost ev_cost
//   kind 4  no route for net ev_net; it stays without one until the next route command
//   kind 5  end of a route command, ev_cost = number of nets left without a route
//   Fields not named are 0.
// rst: synchronous, one clock is enough. Everything is forgotten; the memories are swept in 2^max(AW,NW) clocks, during
//   which cmd_ready is low. clear does the same sweep.
//
// Structure
//   Every grid point is a small cell. The search is a wave that travels in time: a cell sends a pulse exactly as many clocks
//   after the source as its cheapest path costs. A cell that sees a pulse next to it starts a countdown with the cost
//   of that step, or shortens a running one, and notes the direction; at the end it sends its own pulse and is finished.
//   The first pulse of the target therefore belongs to a cheapest path, and the clock count is its cost: the time of a
//   search depends on the cost and not on the size of the grid. No countdown and no pulse anywhere: there is no route.
//   The trace-back follows the directions. The owner memory holds net and direction of each used cell, by which a net
//   is ripped up without a list of its cells.
//   A route of n cells and cost c, both pins counted, takes c + 3*n + 12 clocks from the result before it to its own while
//   the events are taken at once, and 2*w + 9 more for each net ripped up, with w cells of wire.
// Parameters: NX, NY 4..32, NL 2..4, NW 2..8 bits of net number.
module maze_router #(
  parameter int NX = 24, NY = 24, NL = 4, NW = 8,
  localparam int XW = $clog2(NX), YW = $clog2(NY), LW = $clog2(NL), AW = XW + YW + LW,
  localparam int DW = (2*AW > 10 + 2*NL) ? 2*AW : 10 + 2*NL
) (
  input  logic          clk,
  input  logic          rst,
  input  logic          cmd_valid,
  output logic          cmd_ready,
  input  logic [2:0]    cmd_op,
  input  logic [NW-1:0] cmd_net,
  input  logic [DW-1:0] cmd_data,
  output logic          ev_valid,
  input  logic          ev_ready,
  output logic [2:0]    ev_kind,
  output logic [NW-1:0] ev_net,
  output logic [AW-1:0] ev_cell,
  output logic [15:0]   ev_cost
);
  localparam int NR = NL*NY;                         // rows of cells over all layers
  localparam int SW = (AW > NW) ? AW : NW;
  typedef struct packed { logic [LW-1:0] l; logic [YW-1:0] y; logic [XW-1:0] x; } cell_t;
  typedef enum logic [1:0] {FREE, WIRE, PIN, BLOCKED} kind_t;
  typedef struct packed { kind_t kind; logic [NW-1:0] net; logic [2:0] dir; } own_t;
  typedef struct packed { logic valid, routed; logic [3:0] rips; cell_t src, tgt; } net_t;
  // direction = where the path comes from
  localparam logic [2:0] XM = 3'd0, XP = 3'd1, YM = 3'd2, YP = 3'd3, LM = 3'd4, LP = 3'd5;

  function automatic cell_t step(input cell_t c, input logic [2:0] d);
    step = c;
    case (d)
      XM: step.x = c.x - 1'b1;
      XP: step.x = c.x + 1'b1;
      YM: step.y = c.y - 1'b1;
      YP: step.y = c.y + 1'b1;
      LM: step.l = c.l - 1'b1;
      default: step.l = c.l + 1'b1;
    endcase
  endfunction
  function automatic logic inside_grid(input cell_t c);
    inside_grid = 32'(c.x) < NX && 32'(c.y) < NY && 32'(c.l) < NL;
  endfunction
  function automatic logic [NR-1:0] row_of(input cell_t c);
    for (int l = 0; l < NL; l++) for (int y = 0; y < NY; y++)
      row_of[l*NY + y] = c.l == LW'(l) && c.y == YW'(y);
  endfunction
  function automatic logic [NX-1:0] col_of(input cell_t c);
    for (int x = 0; x < NX; x++) col_of[x] = c.x == XW'(x);
  endfunction

  // ------------------------------------------------------------------ configuration
  logic [2:0]      pen, via;
  logic [3:0]      max_rip;
  logic [NL-1:0]   ax, ay;
  logic [1:0][3:0] w_lat, w_via;                     // clocks to wait after a step into a free [0], used [1] cell: cost - 1
  always_ff @(posedge clk) begin
    w_lat <= {{1'b0, pen}, 4'd0};
    w_via <= {{1'b0, via} + {1'b0, pen} - 4'd1, {1'b0, via} - 4'd1};
  end

  // ------------------------------------------------------------------ grid of cells
  cell_t cur, src, tgt;
  logic  start, stop, wipe;                          // a search begins, ends; all cells become free
  logic  put, put_blk, put_occ;                      // new state of cell cur
  logic  put1, blk1, occ1;
  logic [NX-1:0] src_x, tgt_x, put_x;
  logic [NR-1:0] src_r, tgt_r, put_r;
  always_ff @(posedge clk) begin
    src_x <= col_of(src); src_r <= row_of(src);
    tgt_x <= col_of(tgt); tgt_r <= row_of(tgt);
    put_x <= col_of(cur); put_r <= row_of(cur);
    put1  <= put; blk1 <= put_blk; occ1 <= put_occ;
  end

  wire  [NX-1:0]         fire [NR];                  // pulses of all cells, one net per row
  logic [NR-1:0]         row_hit, row_live;
  logic [NR-1:0][2:0]    row_dir;
  for (genvar l = 0; l < NL; l++) begin : g_l
    for (genvar y = 0; y < NY; y++) begin : g_y
      localparam int R = l*NY + y;
      logic [NX-1:0]      f_row, f_ym, f_yp, f_lm, f_lp;   // pulses of this row and of the four rows beside it
      logic [NX-1:0]      blk, occ;                        // cells that cannot be entered, cells with a wire
      logic [NX-1:0]      pulses;
      logic [NX-1:0]      count;                           // countdown running
      logic [NX-1:0][2:0] dirs;
      logic               sx, sy, src_row, tgt_row, put_row;
      assign fire[R] = pulses;
      assign f_row = pulses;
      if (y > 0)    begin : g_ym assign f_ym = fire[R-1];  end else begin : g_ym assign f_ym = '0; end
      if (y < NY-1) begin : g_yp assign f_yp = fire[R+1];  end else begin : g_yp assign f_yp = '0; end
      if (l > 0)    begin : g_lm assign f_lm = fire[R-NY]; end else begin : g_lm assign f_lm = '0; end
      if (l < NL-1) begin : g_lp assign f_lp = fire[R+NY]; end else begin : g_lp assign f_lp = '0; end
      assign sx = ax[l];
      assign sy = ay[l];
      assign src_row = start && src_r[R];
      assign tgt_row = tgt_r[R];
      assign put_row = put1 && put_r[R];
      always_ff @(posedge clk) begin
        if (put_row) begin
          blk <= blk1 ? (blk | put_x) : (blk & ~put_x);
          occ <= occ1 ? (occ | put_x) : (occ & ~put_x);
        end
        if (wipe) begin blk <= '0; occ <= '0; end
      end
      for (genvar x = 0; x < NX; x++) begin : g_x
        logic       done, pulse, open;
        logic       near_lat, near_via;
        logic [3:0] left;                                  // clocks until the pulse; 0: no countdown
        logic [2:0] dir;
        logic       xm, xp, ym, yp, lm, lp;
        if (x > 0)    begin : g_xm assign xm = f_row[x-1] && sx; end else begin : g_xm assign xm = 1'b0; end
        if (x < NX-1) begin : g_xp assign xp = f_row[x+1] && sx; end else begin : g_xp assign xp = 1'b0; end
        assign ym = f_ym[x] && sy;
        assign yp = f_yp[x] && sy;
        assign lm = f_lm[x];
        assign lp = f_lp[x];
        assign open = !done && (!blk[x] || (tgt_x[x] && tgt_row));
        // A step within the layer starts a countdown or shortens a running one. A via costs at least as much as such a
        // step, so it can only start one.
        assign near_lat = open && (xm || xp || ym || yp) && (left == '0 || w_lat[occ[x]] + 4'd1 < left);
        assign near_via = open && (lm || lp) && left == '0;
        always_ff @(posedge clk) begin
          pulse <= 1'b0;
          if (near_lat) begin
            left <= w_lat[occ[x]]; dir <= xm ? XM : xp ? XP : ym ? YM : YP;
            if (w_lat[occ[x]] == '0) begin pulse <= 1'b1; done <= 1'b1; end
          end else if (near_via) begin
            left <= w_via[occ[x]]; dir <= lm ? LM : LP;
            if (w_via[occ[x]] == '0) begin pulse <= 1'b1; done <= 1'b1; end
          end else if (left != '0) begin
            left <= left - 1'b1;
            if (left == 4'd1) begin pulse <= 1'b1; done <= 1'b1; end
          end
          if (src_row && src_x[x]) begin pulse <= 1'b1; done <= 1'b1; end
          if (stop) begin pulse <= 1'b0; done <= 1'b0; left <= '0; end
        end
        assign pulses[x]  = pulse;
        assign count[x]   = left != '0;
        assign dirs[x]    = dir;
      end
      always_ff @(posedge clk) begin
        row_hit[R]  <= |(f_row & tgt_x);
        row_live[R] <= |f_row || |count;
        row_dir[R]  <= dirs[cur.x];
      end
    end
  end

  logic          hit, live;
  logic [2:0]    cur_dir;                            // direction of cell cur, two clocks after cur
  logic [2:0]    dir_sel;
  logic [NR-1:0] cur_r;
  assign cur_r = row_of(cur);
  always_comb begin                                  // cur_r has one bit set: AND-OR, no priority
    dir_sel = '0;
    for (int i = 0; i < NR; i++) dir_sel |= row_dir[i] & {3{cur_r[i]}};
  end
  always_ff @(posedge clk) begin
    hit  <= |(row_hit & tgt_r);
    live <= |row_live;
  end
  always_ff @(posedge clk) begin
    cur_dir <= dir_sel;
  end

  // ------------------------------------------------------------------ memories, clocked reads
  own_t          own [2**AW];
  net_t          net [2**NW];
  logic [NW-1:0] que [2**NW];
  own_t          own_q, own_d;
  net_t          net_q, net_d;
  logic [NW-1:0] que_q, nid;
  logic          own_we, net_we, push, pop;
  logic [NW:0]   wp, rp;
  logic [SW-1:0] own_a, net_a;
  always_ff @(posedge clk) begin
    if (own_we) own[own_a[AW-1:0]] <= own_d;
    own_q <= own[cur];
  end
  always_ff @(posedge clk) begin
    if (net_we) net[net_a[NW-1:0]] <= net_d;
    net_q <= net[nid];
  end
  always_ff @(posedge clk) begin
    if (push) que[wp[NW-1:0]] <= nid;
    que_q <= que[rp[NW-1:0]];
  end

  // ------------------------------------------------------------------ sequencer
  typedef enum logic [4:0] {
    SWEEP, IDLE, ANSWER,
    LOOK0, LOOK1, LOOK2, LOOK3, PUTB, PUTA,          // block, unblock, add
    DEL0, DEL1, DEL2, DEL3,
    SCAN0, SCAN1, NEXT0, NEXT1, NET0, NET1, NET2, GO0, GO1, GO2, WAVE,
    BACK0, BACK1, BACK2, FINISH,
    RIP0, RIP1, RIP2, RIP3
  } state_t;
  state_t        state;
  logic [2:0]    op;
  logic [NW-1:0] rnet;                               // net being routed
  cell_t         a, b, keep;
  logic          first, by_cmd, victim;              // cur is the target; sweep by command; ripped by another net
  logic          lock;
  logic [SW-1:0] cnt;
  logic [15:0]   t;
  logic [NW:0]   n_fail;
  logic [2:0]    code;
  logic          room, clash, lost, a_ok;
  logic          e;                                  // event of this clock
  logic [2:0]    ek;
  logic [NW-1:0] en;
  logic [AW-1:0] ec;
  logic [15:0]   ev;

  assign room      = !ev_valid || ev_ready;
  assign cmd_ready = state == IDLE;
  assign lost      = !hit && !live && t > 16'd1;     // hit and live are two clocks behind the wave
  assign clash     = !first && cur != src && own_q.kind == WIRE;
  assign a_ok      = inside_grid(cur) && own_q.kind == ((op == 3'd2) ? BLOCKED : FREE);

  always_comb begin
    own_we = 1'b0; own_a = SW'(cur); own_d = '0;
    net_we = 1'b0; net_a = SW'(nid); net_d = net_q;
    put = 1'b0; put_blk = 1'b0; put_occ = 1'b0;
    push = 1'b0; pop = 1'b0;
    e = 1'b0; ek = '0; en = '0; ec = '0; ev = '0;
    case (state)
      SWEEP: begin
        own_we = 1'b1; own_a = cnt;
        net_we = 1'b1; net_a = cnt; net_d = '0;
      end
      ANSWER: begin e = 1'b1; ev = 16'(code); end
      LOOK1: if (op != 3'd3 && a_ok) begin
        own_we = 1'b1; own_d.kind = (op == 3'd1) ? BLOCKED : FREE;
        put = 1'b1; put_blk = op == 3'd1;
      end
      PUTB, PUTA: begin
        own_we = 1'b1; own_d.kind = PIN; own_d.net = nid; put = 1'b1; put_blk = 1'b1;
        net_we = state == PUTA; net_d = {1'b1, 1'b0, 4'd0, a, b};
      end
      DEL2: begin own_we = 1'b1; put = 1'b1; end
      DEL3: begin own_we = 1'b1; put = 1'b1; net_we = 1'b1; net_d = '0; end
      SCAN1: push = net_q.valid && !net_q.routed;
      NEXT1: begin
        pop = wp != rp;
        e = wp == rp; ek = 3'd5; ev = 16'(n_fail);
      end
      WAVE: begin e = lost; ek = 3'd4; en = rnet; end
      BACK2: if (!clash) begin
        e = 1'b1; ek = 3'd1; en = rnet; ec = cur;
        own_we = room && cur != src;
        own_d.kind = first ? PIN : WIRE; own_d.net = rnet; own_d.dir = cur_dir;
        put = own_we && !first; put_blk = lock; put_occ = !lock;
      end
      FINISH: begin
        e = 1'b1; ek = 3'd3; en = rnet; ev = t;
        net_we = room; net_d.routed = 1'b1;
      end
      RIP3: if (cur == net_q.src) begin
        e = victim; ek = 3'd2; en = nid; ev = 16'(net_q.rips) + 16'd1;
        net_we = victim && room; net_d.routed = 1'b0; net_d.rips = net_q.rips + 1'b1;
        push = victim && room;
      end else begin own_we = !first; put = !first; end    // the target stays a pin
      default: ;
    endcase
  end

  always_ff @(posedge clk) begin
    if (ev_ready) ev_valid <= 1'b0;
    if (e && room) begin ev_valid <= 1'b1; ev_kind <= ek; ev_net <= en; ev_cell <= ec; ev_cost <= ev; end
    if (push) wp <= wp + 1'b1;
    if (pop)  rp <= rp + 1'b1;
    start <= state == GO2;
    stop  <= state == SWEEP || (state == WAVE && (hit || lost));
    wipe  <= state == SWEEP;
    cnt   <= cnt + 1'b1;
    if (start) t <= '0;
    else if (state == WAVE && !hit && !lost) t <= t + 1'b1;
    case (state)
      SWEEP: if (cnt == '1) state <= by_cmd ? ANSWER : IDLE;
      IDLE: begin
        op <= cmd_op; nid <= cmd_net; code <= '0; by_cmd <= 1'b1; cnt <= '0; n_fail <= '0;
        a <= cmd_data[AW-1:0]; b <= cmd_data[2*AW-1:AW]; cur <= cmd_data[AW-1:0];
        if (cmd_valid)
          case (cmd_op)
            3'd0: begin
              pen <= cmd_data[2:0]; via <= (cmd_data[5:3] == '0) ? 3'd1 : cmd_data[5:3]; max_rip <= cmd_data[9:6];
              ax <= cmd_data[10 +: NL]; ay <= cmd_data[10+NL +: NL];
              state <= ANSWER;
            end
            3'd1, 3'd2, 3'd3: state <= LOOK0;
            3'd4:    state <= DEL0;
            3'd5:    begin nid <= '0; state <= SCAN0; end
            3'd6:    state <= SWEEP;
            default: state <= ANSWER;
          endcase
      end
      ANSWER: if (room) state <= IDLE;
      // cell A and net number, then cell B
      LOOK0: state <= LOOK1;
      LOOK1: begin
        cur <= b;
        if (op == 3'd3 && net_q.valid) code <= 3'd1;
        else if (!a_ok) code <= 3'd2;
        state <= (op == 3'd3 && !net_q.valid && a_ok) ? LOOK2 : ANSWER;
      end
      LOOK2: state <= LOOK3;
      LOOK3: begin
        if (!a_ok) code <= 3'd3;
        else if (a == b) code <= 3'd4;
        state <= (a_ok && a != b) ? PUTB : ANSWER;
      end
      PUTB: begin cur <= a; state <= PUTA; end
      PUTA: state <= ANSWER;
      DEL0: begin victim <= 1'b0; state <= DEL1; end
      DEL1: begin
        cur <= net_q.src;
        if (!net_q.valid) code <= 3'd1;
        state <= !net_q.valid ? ANSWER : net_q.routed ? RIP1 : DEL2;
      end
      DEL2: begin cur <= net_q.tgt; state <= DEL3; end
      DEL3: state <= ANSWER;
      // queue of all nets without a route
      SCAN0: state <= SCAN1;
      SCAN1: begin nid <= nid + 1'b1; state <= (nid == '1) ? NEXT0 : SCAN0; end
      NEXT0: state <= NEXT1;
      NEXT1: if (wp != rp) begin nid <= que_q; rnet <= que_q; state <= NET0; end
             else if (room) state <= IDLE;
      NET0: state <= NET1;
      NET1: begin src <= net_q.src; tgt <= net_q.tgt; lock <= net_q.rips >= max_rip; state <= GO0; end
      GO0: state <= GO1;
      GO1: state <= GO2;
      GO2: state <= NET2;
      NET2: state <= WAVE;                           // start is high: the pulse of the source follows
      WAVE: begin
        cur <= tgt; first <= 1'b1;
        if (hit) begin t <= t - 16'd2; state <= BACK0; end
        else if (lost) begin
          if (room) begin n_fail <= n_fail + 1'b1; state <= NEXT0; end
        end
      end
      // one cell of the route: its direction, and who has it now
      BACK0: state <= BACK1;
      BACK1: state <= BACK2;
      BACK2:
        if (clash) begin keep <= cur; nid <= own_q.net; victim <= 1'b1; state <= RIP0; end
        else if (room) begin
          first <= 1'b0; cur <= step(cur, cur_dir);
          state <= (cur == src) ? FINISH : BACK0;
        end
      FINISH: if (room) state <= NEXT0;
      // remove the wires of net nid, from the target to the source
      RIP0: state <= RIP1;
      RIP1: begin cur <= net_q.tgt; first <= 1'b1; state <= RIP2; end
      RIP2: state <= RIP3;
      RIP3:
        if (cur != net_q.src) begin first <= 1'b0; cur <= step(cur, own_q.dir); state <= RIP2; end
        else if (!victim) state <= DEL2;
        else if (room) begin first <= 1'b0; nid <= rnet; cur <= keep; state <= BACK0; end
      default: state <= IDLE;
    endcase
    if (rst) begin
      state <= SWEEP; by_cmd <= 1'b0; cnt <= '0; ev_valid <= 1'b0; wp <= '0; rp <= '0; start <= 1'b0;
      pen <= 3'd4; via <= 3'd2; max_rip <= 4'd3;
      for (int i = 0; i < NL; i++) begin ax[i] <= i % 2 == 0; ay[i] <= i % 2 == 1; end
    end
  end
endmodule
