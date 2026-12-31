// An accepted program or argument write must survive a reset anywhere in the three-core broadcast.
// Each core writes to its own four addresses, so a missing core or a stale copy is visible on the host port.
module tb_config_reset(input logic clk, output logic done, output int errors, output int words);
  localparam int CORES = 3, LANES = 4;
  logic rst = 1, h_valid = 0, h_write = 0;
  logic h_ready, r_valid, busy;
  logic [1:0] h_sel = 0;
  logic [31:0] h_addr = 0;
  logic [63:0] h_wdata = 0, r_data;
  logic [2:0] err;

  simt_gpu #(.CORES(CORES), .LANES(LANES), .WARPS(2), .IDEPTH(64), .SLINES(2),
             .SDEPTH(2), .GBANKS(2), .GLINES(2)) dut (.*);

  function automatic logic [63:0] insn(input logic [5:0] op, input logic [4:0] rd, ra, rb,
                                       input logic use_imm, input logic [31:0] literal);
    insn = {op, 4'd0, rd, ra, rb, 5'd0, use_imm, 1'b0, literal};
  endfunction

  // Enter and return on a falling edge. Configuration transfers here must succeed on their first edge.
  task automatic transfer(input logic wr, input logic [1:0] sel, input int addr, input logic [63:0] data);
    h_valid = 1; h_write = wr; h_sel = sel; h_addr = addr; h_wdata = data;
    @(posedge clk);
    if (sel != 1 && h_ready !== 1'b1) $fatal(1, "configuration stalled at address %0d", addr);
    while (h_ready !== 1'b1) @(posedge clk);
    @(negedge clk);
    h_valid = 0;
  endtask

  task automatic launch_groups;
    transfer(1, 2, 0, CORES);
    if (busy !== 1'b1) $fatal(1, "launch did not start");
  endtask

  task automatic execute_and_read(input int expected_base, offset, input bit change_arg);
    logic [31:0] got, expected;
    launch_groups;
    while (busy !== 1'b0) @(negedge clk);
    if (err !== 0) $fatal(1, "configuration kernel error %b", err);
    for (int word_addr = 0; word_addr < CORES * LANES; word_addr += 2) begin
      transfer(0, 1, word_addr / 2, 0);
      while (r_valid !== 1'b1) @(negedge clk);
      for (int part = 0; part < 2; part++) begin
        expected = expected_base + (word_addr + part) % LANES;
        got = r_data[part*32 +: 32];
        words++;
        if (got !== expected) begin
          errors++;
          $display("ERROR config arg=%b offset=%0d word=%0d got=%h expected=%h",
                   change_arg, offset, word_addr + part, got, expected);
        end
      end
    end
  endtask

  initial begin
    done = 0; errors = 0; words = 0;
    @(negedge clk); rst = 0;
    // r0 = 4*core + lane, r2 = arg0 + lane. Instruction 6 adds a replaceable literal.
    transfer(1, 0, 0, insn(9,  0, 0, 0, 0, 6));
    transfer(1, 0, 1, insn(21, 0, 0, 0, 1, 2));
    transfer(1, 0, 2, insn(9,  1, 0, 0, 0, 0));
    transfer(1, 0, 3, insn(16, 0, 0, 1, 0, 0));
    transfer(1, 0, 4, insn(9,  2, 0, 0, 0, 8));
    transfer(1, 0, 5, insn(16, 2, 2, 1, 0, 0));
    transfer(1, 0, 7, insn(49, 0, 0, 2, 0, 0));
    transfer(1, 0, 8, insn(1,  0, 0, 0, 0, 0));
    for (int change_arg = 0; change_arg <= 1; change_arg++) begin
      for (int offset = 1; offset <= CORES + 2; offset++) begin
        transfer(1, 0, 6, insn(16, 2, 2, 0, 1, 7));
        transfer(1, 2, 4, 100);
        execute_and_read(107, offset, change_arg);
        if (change_arg) transfer(1, 2, 4, 200);
        else            transfer(1, 0, 6, insn(16, 2, 2, 0, 1, 17));
        if (offset >= 2) begin
          launch_groups;
          repeat (offset - 2) @(negedge clk);
        end
        // Offer a third, distinguishable value only on the reset edge.
        rst = 1; h_valid = 1; h_write = 1;
        h_sel = change_arg ? 2 : 0; h_addr = change_arg ? 4 : 6;
        h_wdata = change_arg ? 64'd900 : insn(16, 2, 2, 0, 1, 97);
        @(posedge clk);
        if (h_ready !== 1'b0) $fatal(1, "host ready during reset");
        @(negedge clk);
        rst = 0; h_valid = 0;
        if (busy !== 1'b0 || err !== 0) $fatal(1, "launch did not abort cleanly");
        execute_and_read(change_arg ? 207 : 117, offset, change_arg);
      end
    end
    $display("configuration reset: %0d words, %0d errors", words, errors);
    done = 1;
  end

  initial begin
    repeat (20000) @(posedge clk);
    if (!done) $fatal(1, "configuration reset test timed out");
  end
endmodule
