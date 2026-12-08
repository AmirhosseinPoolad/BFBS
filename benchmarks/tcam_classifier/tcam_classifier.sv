// TCAM-based 5-tuple packet classifier (ACL / OpenFlow-style lookup).
//
//   key = {src_ip[31:0], dst_ip[31:0], src_port[15:0], dst_port[15:0], proto[7:0]} (104 bits)
//   ENTRIES ternary rules (value, mask; mask bit 1 = care), each with a valid bit and an action
//   word in an action RAM. A lookup returns the lowest-index (highest-priority) matching rule.
//
// Pipeline (one lookup per cycle):
//   S0 key register (broadcast to all entries)
//   S1 per-entry match bits
//   S2 16:1 priority groups  -> (any, idx[3:0]) per group
//   S3 second level          -> (any, idx[7:0])
//   S4 final level           -> hit, rule index; action RAM read issued
//   S5 action RAM data       -> output
// Rule programming: write 32-bit words into a staging register (sel 0..3 = value words,
// 4..7 = mask words, low word first; bits above 104 ignored), then commit to rule wr_idx with
// a valid bit and an action. A committed rule is used by lookups issued from the next cycle.
module tcam_classifier #(
    parameter int ENTRIES = 4096,      // multiple of 16*16
    parameter int KW      = 104,
    parameter int AW      = 16         // action width
) (
    input  logic                       clk,
    input  logic                       rst,
    // programming
    input  logic                       wr_word_en,
    input  logic [2:0]                 wr_sel,
    input  logic [31:0]                wr_word,
    input  logic                       wr_commit,
    input  logic [$clog2(ENTRIES)-1:0] wr_idx,
    input  logic                       wr_valid,
    input  logic [AW-1:0]              wr_action,
    // lookup
    input  logic                       key_valid,
    input  logic [KW-1:0]              key,
    output logic                       res_valid,
    output logic                       res_hit,
    output logic [$clog2(ENTRIES)-1:0] res_idx,
    output logic [AW-1:0]              res_action
);
    localparam int IW = $clog2(ENTRIES);
    localparam int G1 = ENTRIES / 16;          // first-level groups
    localparam int G2 = G1 / 16;               // second-level groups

    // ------------------------------------------------------------ programming
    logic [127:0] st_val, st_mask;
    always_ff @(posedge clk) begin
        if (wr_word_en) begin
            if (!wr_sel[2]) st_val[32*wr_sel[1:0] +: 32]  <= wr_word;
            else            st_mask[32*wr_sel[1:0] +: 32] <= wr_word;
        end
    end

    logic [AW-1:0] act_mem [ENTRIES];
    always_ff @(posedge clk) if (wr_commit) act_mem[wr_idx] <= wr_action;

    // ------------------------------------------------------------ S0: key
    logic          v0;
    logic [KW-1:0] k0;
    always_ff @(posedge clk) begin
        v0 <= !rst && key_valid;
        k0 <= key;
    end

    // ------------------------------------------------------------ S1: entries
    logic [ENTRIES-1:0] m1;
    logic               v1;
    for (genvar e = 0; e < ENTRIES; e++) begin : g_ent
        logic [KW-1:0] val, mask;
        logic          vld;
        always_ff @(posedge clk) begin
            if (rst) vld <= 1'b0;
            else if (wr_commit && wr_idx == IW'(e)) begin
                val  <= st_val[KW-1:0] & st_mask[KW-1:0];
                mask <= st_mask[KW-1:0];
                vld  <= wr_valid;
            end
        end
        always_ff @(posedge clk) m1[e] <= vld && (((k0 ^ val) & mask) == '0);
    end
    always_ff @(posedge clk) v1 <= !rst && v0;

    // ------------------------------------------------------------ S2..S4: priority encoder
    function automatic logic [4:0] pri16(input logic [15:0] m);   // {any, idx}
        pri16 = 5'd0;
        for (int i = 15; i >= 0; i--) if (m[i]) pri16 = {1'b1, 4'(i)};
    endfunction

    logic [G1-1:0]       a2;
    logic [G1-1:0][3:0]  i2;
    logic                v2;
    always_ff @(posedge clk) begin
        for (int g = 0; g < G1; g++) {a2[g], i2[g]} <= pri16(m1[16*g +: 16]);
        v2 <= !rst && v1;
    end

    logic [G2-1:0]       a3;
    logic [G2-1:0][7:0]  i3;
    logic                v3;
    always_ff @(posedge clk) begin
        for (int g = 0; g < G2; g++) begin
            logic [4:0] p;
            p = pri16(a2[16*g +: 16]);
            a3[g] <= p[4];
            i3[g] <= {p[3:0], i2[16*g + p[3:0]]};
        end
        v3 <= !rst && v2;
    end

    logic          v4, hit4;
    logic [IW-1:0] idx4;
    always_ff @(posedge clk) begin
        logic [IW-1:0] best;
        logic          found;
        found = 1'b0; best = '0;
        for (int g = G2 - 1; g >= 0; g--)
            if (a3[g]) begin found = 1'b1; best = IW'((g << 8) | int'(i3[g])); end
        hit4 <= found; idx4 <= best;
        v4   <= !rst && v3;
    end

    // ------------------------------------------------------------ S5: action RAM
    logic [AW-1:0] act_q;
    always_ff @(posedge clk) act_q <= act_mem[idx4];
    logic          v5, hit5;
    logic [IW-1:0] idx5;
    always_ff @(posedge clk) begin
        v5 <= !rst && v4; hit5 <= hit4; idx5 <= idx4;
    end
    assign res_valid  = v5;
    assign res_hit    = hit5;
    assign res_idx    = idx5;
    assign res_action = hit5 ? act_q : '0;
endmodule
