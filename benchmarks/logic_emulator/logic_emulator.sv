// logic_emulator: processor array that emulates a gate-level netlist (hardware emulation).
//
// The netlist is mapped to look-up tables with 4 inputs and scheduled onto CLUSTERS x PROCS processors of one bit. One clock of the
// emulated circuit takes LEN + 1 steps, one step per clock; in each step every processor computes one table. The default size has
// 2048 processors and 256 steps, room for 524288 tables.
//
// Processor. Two memories with one bit per step: "own" holds the results of the processor, "received" the bits that came over the
// interconnect, both at the address of the step in which they were made. The operands of a table are 4 bits from these memories. A bit that
// has not been computed again in the present emulated clock still has its value of the previous one; this is how flip-flops are made. An own
// result of step t can be used from step t + 4, a received bit from step t + 6; before that the value of the previous emulated clock is
// read. Emulated clocks follow each other without a gap if input and output allow it. So a step must not read a result that was made fewer
// than 4 steps (received: 6) before it across the border of two emulated clocks: which value it gets would depend on the gap.
//
// Interconnect. In each step a processor can receive the result that a processor computes in the same step: any one of its own cluster or
// the one with the same number in any other cluster. Two steps with a table that passes the bit on connect any pair.
//
// Instruction, 60 bits:  [15:0]  table, addressed by {operand 3, 2, 1, 0}
//                        [24:16], [33:25], [42:34], [51:43]  operands 0 to 3: bit 8 = 0 own, 1 received; bits 7:0 step
//                        [59:58] receive from 0: own cluster, 1: other cluster, 2: input word, 3: nothing, the old bit stays
//                        [57:52] number of the processor, of the cluster or of the bit in the input word
// Schedule, 8 bits per step:  bit 7: take an input word, it can be received in this step by all processors; bit 6: the results of processors
//                        0 to 31 of a cluster are an output word; bit 5: trigger, result 1 of processor 0 of the cluster stops the
//                        machine; bits 4:0: the cluster
//
// Host port, one access per clock, always accepted. h_addr[21:20] selects
//   0  registers, by h_addr[2:0]:  0  write: bit 0 start, bit 1 stop after the emulated clock in progress
//                                     read: bit 0 running, bit 1 stopped by the trigger
//                                  1  LEN, last step of an emulated clock, 15 .. STEPS - 1
//                                  2  number of emulated clocks to run, 0: no limit
//                                  3  {output words [24:16], input words [8:0]} per emulated clock, as in the schedule
//                                  4  read: emulated clocks begun since the start
//   1  instructions, write only:   {cluster [19:15], processor [14:9], step [8:1], half [0]}; half 1 writes both halves, the lower one
//                                  is that of the last write to a half 0
//   2  schedule, write only:       step [7:0]
//   3  data bits, read and write:  {received [14], cluster [13:9], upper 32 processors [8], step [7:0]}, bit n belongs to processor n
// Registers 1 to 3 and the memories can be written only while the machine is stopped; other writes have no effect. Data bits read as 0
// while it runs. h_rvalid comes 8 clocks after a read.
//
// Input and output words pass through FIFOs of 512 words, valid / ready. An emulated clock begins when all of its input words have come and
// there is room for its output words; it is never held up later. A trigger in step t stops the machine after the same emulated clock
// if t <= LEN - 8, else after the next one if that has begun.
//
// Reset (one clock) stops the machine at once and empties the FIFOs; LEN = STEPS - 1, the other registers are 0. Memories keep their
// contents, except for the bits on their way.
//
// Parameters, powers of two: CLUSTERS 2 .. 32, PROCS 32 or 64, STEPS 32 .. 256. Address bits that are not needed are ignored.

module logic_emulator #(
  parameter int CLUSTERS = 32,
  parameter int PROCS    = 64,
  parameter int STEPS    = 256
) (
  input  logic        clk,
  input  logic        rst,
  input  logic        h_valid,
  input  logic        h_write,
  input  logic [21:0] h_addr,
  input  logic [31:0] h_wdata,
  output logic        h_rvalid,
  output logic [31:0] h_rdata,
  input  logic        in_valid,
  output logic        in_ready,
  input  logic [31:0] in_data,
  output logic        out_valid,
  input  logic        out_ready,
  output logic [31:0] out_data
);
  localparam int SB = $clog2(STEPS);
  localparam int CB = $clog2(CLUSTERS);
  localparam int PB = $clog2(PROCS);

  // ------------------------------------------------------------------------------------------------------------------------ host port
  logic        hv, hw;
  logic [21:0] ha;
  logic [31:0] hd;
  logic [31:0] low;                                // half 0 of an instruction
  logic        run;
  logic        w_reg, w_ins, w_sch, w_dat, r_dat;
  assign w_reg = hv && hw && ha[21:20] == 2'd0;
  assign w_ins = hv && hw && ha[21:20] == 2'd1 && !run;
  assign w_sch = hv && hw && ha[21:20] == 2'd2 && !run;
  assign w_dat = hv && hw && ha[21:20] == 2'd3 && !run;
  assign r_dat = hv && !hw && ha[21:20] == 2'd3 && !run;
  always_ff @(posedge clk) begin
    hv <= h_valid;
    hw <= h_write;
    ha <= h_addr;
    hd <= h_wdata;
    if (w_ins && !ha[0]) low <= hd;
    if (rst) hv <= 1'b0;
  end

  // ------------------------------------------------------------------------------------------------------------------------ sequence
  logic [SB-1:0] len;
  logic [31:0]   limit, begun;
  logic [8:0]    n_in, n_out;
  logic          stop, hit;                        // no further emulated clock; trigger seen
  logic          act;                              // a step is started
  logic [SB-1:0] s;
  logic          last, go;
  logic [9:0]    words, room;                      // input words not yet assigned, output places not yet assigned
  logic          push, pop;                        // input word comes, output word leaves
  logic [7:1]        v;                            // pipeline: 1 and 2 instruction, 3 data memories, 4 operands, 5 result, 6 bus, 7 received
  logic [7:1][SB-1:0] sp;
  logic          trig8;

  assign last = act && s == len;
  assign go   = run && !stop && !trig8 && (limit == '0 || begun != limit) && words >= {1'b0, n_in} && room >= {1'b0, n_out} && (!act || last);

  always_ff @(posedge clk) begin
    if (w_reg)
      case (ha[2:0])
        3'd0: begin
          if (hd[0] && !run) begin
            run   <= 1'b1;
            stop  <= hd[1];
            hit   <= 1'b0;
            begun <= '0;
          end else if (hd[1]) stop <= 1'b1;
        end
        3'd1: if (!run) len <= hd[SB-1:0];
        3'd2: if (!run) limit <= hd;
        3'd3: if (!run) {n_out, n_in} <= {hd[24:16], hd[8:0]};
        default: ;
      endcase
    if (trig8) begin
      stop <= 1'b1;
      hit  <= 1'b1;
    end
    if (act) s <= s + 1'b1;                        // the memories rest while no step is started
    if (go) begin
      act   <= 1'b1;
      s     <= '0;
      begun <= begun + 1'b1;
    end else if (last) act <= 1'b0;
    if (run && !act && v == '0 && !trig8 && (stop || limit != '0 && begun == limit)) run <= 1'b0;
    words <= words + 10'(push) - (go ? {1'b0, n_in} : 10'd0);
    room  <= room + 10'(pop) - (go ? {1'b0, n_out} : 10'd0);
    v  <= {v[6:1], act};
    sp <= {sp[6:1], s};
    if (rst) begin
      run   <= 1'b0;
      stop  <= 1'b0;
      hit   <= 1'b0;
      act   <= 1'b0;
      v     <= '0;
      begun <= '0;
      len   <= '1;
      limit <= '0;
      n_in  <= '0;
      n_out <= '0;
      words <= '0;
      room  <= 10'd512;
    end
  end

  // ------------------------------------------------------------------------------------------------------------------- input and output
  logic [7:0]      sch;                            // stage 2
  logic [31:0]     word4, word5;
  logic [8:0]      iw, ir, ow, ord;                // FIFO addresses
  logic [9:0]      held;                           // words in the output FIFO
  logic [7:3]      give, trg;
  logic [6:3][CB-1:0] sel;                         // cluster of the output word
  logic [7:2]      rd;                             // read of data bits
  logic [6:2]      upper;
  logic [CB-1:0]   sel2;
  logic [31:0]     row7;
  logic            give8;
  logic [31:0]     row8;
  logic            get;

  emu_ram #(.AW(SB), .DW(8)) u_sched (.clk, .we(w_sch), .waddr(ha[SB-1:0]), .wdata(hd[7:0]), .raddr(s), .q(sch));
  emu_ram #(.AW(9), .DW(32)) u_in (.clk, .we(push), .waddr(iw), .wdata(in_data), .raddr(ir), .q(word4));
  assign push     = in_valid && in_ready;
  assign pop      = out_valid && out_ready;
  assign get      = held != '0 && (!out_valid || out_ready);

  logic [9:0] stored;                              // words in the input FIFO, those of the present emulated clock included
  logic       take;
  assign take     = v[2] && sch[7];
  assign in_ready = !stored[9];

  logic [31:0] omem [512];
  always_ff @(posedge clk) begin
    if (give8) omem[ow] <= row8;
    if (get) out_data <= omem[ord];
  end

  always_ff @(posedge clk) begin
    iw     <= iw + 9'(push);
    ir     <= ir + 9'(take);
    stored <= stored + 10'(push) - 10'(take);
    word5  <= word4;
    give   <= {give[6:3], v[2] && sch[6]};
    trg    <= {trg[6:3], v[2] && sch[5]};
    rd     <= {rd[6:2], r_dat};
    sel2   <= ha[9+:CB];
    sel    <= {sel[5:3], rd[2] ? sel2 : sch[CB-1:0]};
    upper  <= {upper[5:2], r_dat && ha[8]};
    give8  <= give[7];
    trig8  <= trg[7] && row7[0];
    row8   <= row7;
    ow     <= ow + 9'(give8);
    ord    <= ord + 9'(get);
    held   <= held + 10'(give8) - 10'(get);
    if (get) out_valid <= 1'b1;
    else if (out_ready) out_valid <= 1'b0;
    if (rst) begin
      iw        <= '0;
      ir        <= '0;
      stored    <= '0;
      give      <= '0;
      trg       <= '0;
      rd        <= '0;
      give8     <= 1'b0;
      trig8     <= 1'b0;
      ow        <= '0;
      ord       <= '0;
      held      <= '0;
      out_valid <= 1'b0;
    end
  end

  // answers of the host port: registers wait for as long as the data bits take
  logic [7:2]       rr;
  logic [7:2][31:0] reg_value;
  always_ff @(posedge clk) begin
    rr <= {rr[6:2], hv && !hw};
    reg_value[7:3] <= reg_value[6:2];
    case (ha[2:0])
      3'd0:    reg_value[2] <= 32'({hit, run});
      3'd1:    reg_value[2] <= 32'(len);
      3'd2:    reg_value[2] <= limit;
      3'd3:    reg_value[2] <= {7'd0, n_out, 7'd0, n_in};
      3'd4:    reg_value[2] <= begun;
      default: reg_value[2] <= '0;
    endcase
    if (ha[21:20] != 2'd0) reg_value[2] <= '0;
    h_rvalid <= rr[7];
    h_rdata  <= rd[7] ? row7 : reg_value[7];
    if (rst) begin
      rr       <= '0;
      h_rvalid <= 1'b0;
    end
  end

  // ------------------------------------------------------------------------------------------------------------------------ clusters
  logic [CLUSTERS-1:0][PROCS-1:0] bus6;            // results of all processors
  logic [CLUSTERS-1:0][31:0]      row6;
  for (genvar c = 0; c < CLUSTERS; c++) begin : g_cluster
    logic [PROCS-1:0] r5;
    logic             here;                        // host access to this cluster
    logic             we_own, we_rec;              // write enables of the memories: machine, or host for half of the processors
    logic [SB-1:0]    wa_own, wa_rec;
    logic             hw_own, hw_rec;
    logic [31:0]      word6;                       // copy of the input word
    assign here   = ha[9+:CB] == CB'(c);
    assign hw_own = w_dat && here && !ha[14];
    assign hw_rec = w_dat && here && ha[14];
    assign we_own = v[5];
    assign we_rec = v[7];
    assign wa_own = v[5] ? sp[5] : ha[SB-1:0];
    assign wa_rec = v[7] ? sp[7] : ha[SB-1:0];
    always_ff @(posedge clk) begin
      word6   <= word5;
      bus6[c] <= r5;
    end
    if (PROCS == 64) begin : g_64
      always_ff @(posedge clk) row6[c] <= upper[5] ? r5[PROCS-1:PROCS-32] : r5[31:0];
    end else begin : g_32
      always_ff @(posedge clk) row6[c] <= r5[31:0];
    end
    for (genvar p = 0; p < PROCS; p++) begin : g_proc
      logic [CLUSTERS-1:0] lane;                   // processor p of every cluster
      logic                half;                   // host word covers this processor
      for (genvar k = 0; k < CLUSTERS; k++) begin : g_lane
        assign lane[k] = bus6[k][p];
      end
      assign half = PROCS == 32 || ha[8] == 1'(p / 32);
      emu_processor #(.SB(SB), .PROCS(PROCS), .CLUSTERS(CLUSTERS)) u_proc (.clk,
        .w_ins(w_ins && ha[0] && ha[15+:CB] == CB'(c) && ha[9+:PB] == PB'(p)), .ins_addr(ha[SB:1]), .ins({hd[27:0], low}), .s,
        .peek(r_dat), .peek_addr({ha[14], ha[7:0]}),
        .we_own(we_own || hw_own && half), .we_rec(we_rec), .hw_rec(hw_rec && half), .wa_own, .wa_rec, .host(!run), .host_bit(hd[p%32]),
        .local_bus(bus6[c]), .lane, .word(word6), .result(r5[p]));
    end
  end
  always_ff @(posedge clk) row7 <= row6[sel[6]];
endmodule

// One processor: instruction memory, data memories with 4 read ports (4 copies), table, choice of the received bit
module emu_processor #(parameter int SB = 8, PROCS = 64, CLUSTERS = 32) (
  input  logic                clk,
  input  logic                w_ins,
  input  logic [SB-1:0]       ins_addr,
  input  logic [59:0]         ins,
  input  logic [SB-1:0]       s,
  input  logic                peek,                // host reads: operand 0 comes from peek_addr and passes the table unchanged
  input  logic [8:0]          peek_addr,
  input  logic                we_own, we_rec, hw_rec,
  input  logic [SB-1:0]       wa_own, wa_rec,
  input  logic                host, host_bit,
  input  logic [PROCS-1:0]    local_bus,
  input  logic [CLUSTERS-1:0] lane,
  input  logic [31:0]         word,
  output logic                result               // stage 5
);
  logic [59:0]     i1, i2;
  logic [15:0]     t3, t4;
  logic [6:3][7:0] from;
  logic [3:0]      x4;                             // operands
  logic            got, keep;                      // received bit, stage 7

  emu_ram1 #(.AW(SB), .DW(60)) u_ins (.clk, .we(w_ins), .waddr(ins_addr), .wdata(ins), .raddr(s), .q(i1));
  always_ff @(posedge clk) begin
    i2 <= i1;
    if (peek) begin
      i2[15:0]  <= 16'hAAAA;
      i2[24:16] <= peek_addr;
    end
    t3     <= i2[15:0];
    t4     <= t3;
    from   <= {from[5:3], i2[59:52]};
    result <= 1'(t4 >> x4);                        // selections as shifts: some tools add a range check to an index
  end

  for (genvar k = 0; k < 4; k++) begin : g_op
    logic own3, rec3, src3;
    emu_ram1 #(.AW(SB), .DW(1)) u_own (.clk, .we(we_own), .waddr(wa_own), .wdata(host ? host_bit : result), .raddr(i2[16+9*k+:SB]), .q(own3));
    emu_ram1 #(.AW(SB), .DW(1)) u_rec (.clk, .we(we_rec && !keep || hw_rec), .waddr(wa_rec), .wdata(host ? host_bit : got), .raddr(i2[16+9*k+:SB]), .q(rec3));
    always_ff @(posedge clk) begin
      src3  <= i2[24+9*k];
      x4[k] <= src3 ? rec3 : own3;
    end
  end

  always_ff @(posedge clk) begin
    case (from[6][7:6])
      2'd0:    got <= 1'(local_bus >> from[6][$clog2(PROCS)-1:0]);
      2'd1:    got <= 1'(lane >> from[6][$clog2(CLUSTERS)-1:0]);
      default: got <= 1'(word >> from[6][4:0]);
    endcase
    keep <= from[6][7:6] == 2'd3;
  end
endmodule

// memory with one write and one read port, 1 clock from the address to the word; the old word if the same address is written
module emu_ram1 #(parameter int AW = 8, DW = 1) (
  input  logic          clk,
  input  logic          we,
  input  logic [AW-1:0] waddr,
  input  logic [DW-1:0] wdata,
  input  logic [AW-1:0] raddr,
  output logic [DW-1:0] q
);
  logic [DW-1:0] mem [2**AW];
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
    q <= mem[raddr];
  end
endmodule

// the same with 2 clocks
module emu_ram #(parameter int AW = 8, DW = 8) (
  input  logic          clk,
  input  logic          we,
  input  logic [AW-1:0] waddr,
  input  logic [DW-1:0] wdata,
  input  logic [AW-1:0] raddr,
  output logic [DW-1:0] q
);
  logic [DW-1:0] q1;
  emu_ram1 #(.AW(AW), .DW(DW)) u_ram (.clk, .we, .waddr, .wdata, .raddr, .q(q1));
  always_ff @(posedge clk) q <= q1;
endmodule
