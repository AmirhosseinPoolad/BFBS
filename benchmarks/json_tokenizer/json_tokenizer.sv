// JSON structural scanner after simdjson stage 1 (Langdale & Lemire): B bytes of UTF-8 text per
// clock. Finds escaped characters, string extents (prefix XOR over unescaped quotes), structural
// characters outside strings and the first character of every scalar, tracks nesting depth, and
// flattens the resulting bitmap into up to four absolute token positions per clock with the byte
// at each position. Errors: unclosed string, unbalanced brackets, raw control byte in a string.
module json_tokenizer #(parameter B = 32, parameter FAW = 9, parameter DEPW = 10) (
    input  logic            clk,
    input  logic            rst,
    input  logic            in_valid,
    output logic            in_ready,
    input  logic            in_last,          // last block of the document (pad with spaces)
    input  logic [8*B-1:0]  in_data,
    output logic [3:0]      tok_valid,        // tok_valid[i]: position i of this clock is used
    output logic [4*8-1:0]  tok_char,
    output logic [4*$clog2(B)-1:0] tok_off,   // position inside the block
    output logic [15:0]     tok_block,        // block number
    output logic            doc_done,         // with the last output of a document
    output logic [2:0]      doc_err,          // {control char, brackets, open string}
    output logic [DEPW-1:0] doc_maxdepth
);
    localparam int LB = $clog2(B);

    // ---- stage 1: byte classification
    logic [B-1:0] bs1, qt1, op1, cl1, sep1, ws1, ct1;
    logic v1, l1; logic [8*B-1:0] d1;
    wire take = in_valid & in_ready;
    for (genvar i = 0; i < B; i++) begin : cls
        wire [7:0] c = in_data[8*i +: 8];
        always_ff @(posedge clk) begin
            bs1[i]  <= (c == "\\");
            qt1[i]  <= (c == "\"");
            op1[i]  <= (c == "{") | (c == "[");
            cl1[i]  <= (c == "}") | (c == "]");
            sep1[i] <= (c == ":") | (c == ",");
            ws1[i]  <= (c == 8'h20) | (c == 8'h09) | (c == 8'h0a) | (c == 8'h0d);
            ct1[i]  <= (c < 8'h20);
        end
    end
    always_ff @(posedge clk) begin v1 <= take & ~rst; l1 <= in_last; d1 <= in_data; end

    // ---- stage 2: a character is escaped if the previous one is an unescaped backslash
    logic [B:0]   esc;
    logic         esc_c;
    assign esc[0] = esc_c;
    for (genvar i = 0; i < B; i++) begin : es
        assign esc[i+1] = bs1[i] & ~esc[i];
    end
    logic [B-1:0] qt2, op2, cl2, sep2, ws2, ct2;
    logic v2, l2; logic [8*B-1:0] d2;
    always_ff @(posedge clk) begin
        v2 <= v1 & ~rst; l2 <= l1; d2 <= d1;
        qt2 <= qt1 & ~esc[B-1:0];
        op2 <= op1; cl2 <= cl1; sep2 <= sep1; ws2 <= ws1; ct2 <= ct1;
        if (rst) esc_c <= 1'b0; else if (v1) esc_c <= l1 ? 1'b0 : esc[B];
    end

    // ---- stage 3: string mask (opening quote inside, closing quote outside)
    logic [B:0] ins;
    logic       ins_c;
    assign ins[0] = ins_c;
    for (genvar i = 0; i < B; i++) begin : st
        assign ins[i+1] = ins[i] ^ qt2[i];
    end
    wire [B-1:0] in_str = ins[B:1];           // includes the opening quote
    wire [B-1:0] opq    = qt2 & in_str;
    wire [B-1:0] clq    = qt2 & ~in_str;
    wire [B-1:0] body   = in_str & ~opq;
    wire [B-1:0] outs   = ~in_str & ~clq;
    wire [B-1:0] punct  = (op2 | cl2 | sep2) & outs;
    wire [B-1:0] scal   = outs & ~ws2 & ~(op2 | cl2 | sep2);
    logic        scal_c;
    wire [B-1:0] scal_first = scal & ~{scal[B-2:0], scal_c};
    logic [B-1:0] tok3, op3, cl3;
    logic v3, l3, ctl3, open3; logic [8*B-1:0] d3;
    always_ff @(posedge clk) begin
        v3 <= v2 & ~rst; l3 <= l2; d3 <= d2;
        tok3 <= punct | opq | scal_first;
        op3 <= op2 & outs; cl3 <= cl2 & outs;
        ctl3 <= |(ct2 & body); open3 <= ins[B];
        if (rst) begin ins_c <= 1'b0; scal_c <= 1'b0; end
        else if (v2) begin ins_c <= l2 ? 1'b0 : ins[B]; scal_c <= l2 ? 1'b0 : scal[B-1]; end
    end

    // ---- stage 4: nesting depth after every byte, running maximum and underflow
    logic signed [DEPW:0] dep, dend, dmax_b;
    logic neg_b, neg_s, ctl_s;
    logic [DEPW-1:0] mx;
    always_comb begin
        dend = dep; dmax_b = {1'b0, mx}; neg_b = neg_s;
        for (int i = 0; i < B; i++) begin
            if (op3[i]) dend = dend + 1'b1;
            else if (cl3[i]) dend = dend - 1'b1;
            if (dend > dmax_b) dmax_b = dend;
            if (dend[DEPW]) neg_b = 1'b1;
        end
    end
    logic v4, l4; logic [B-1:0] tok4; logic [8*B-1:0] d4; logic [2:0] err4; logic [DEPW-1:0] mx4;
    always_ff @(posedge clk) begin
        v4 <= v3 & ~rst; l4 <= l3; tok4 <= tok3; d4 <= d3;
        err4 <= {ctl_s | ctl3, neg_b | (dend != 0), open3}; mx4 <= dmax_b[DEPW-1:0];
        if (rst) begin dep <= '0; mx <= '0; neg_s <= 1'b0; ctl_s <= 1'b0; end
        else if (v3) begin
            dep <= l3 ? '0 : dend; mx <= l3 ? '0 : dmax_b[DEPW-1:0];
            neg_s <= l3 ? 1'b0 : neg_b; ctl_s <= l3 ? 1'b0 : ctl_s | ctl3;
        end
    end

    // ---- block FIFO in block RAM
    localparam int FW = 9 * B + 1 + 3 + DEPW;
    logic [FW-1:0] fifo [0:(1<<FAW)-1];
    logic [FW-1:0] fq;
    logic [FAW:0] wp, rp;
    logic         fv;                          // fq holds an unread block
    logic         pop, adv;
    wire          nonempty = (wp != rp);
    wire [FAW:0]  fill = wp - rp;
    assign in_ready = fill < (1 << FAW) - 8;
    always_ff @(posedge clk) begin
        if (v4) fifo[wp[FAW-1:0]] <= {l4, err4, mx4, tok4, d4};
        if (pop) fq <= fifo[rp[FAW-1:0]];
        if (rst) begin wp <= '0; rp <= '0; fv <= 1'b0; end
        else begin
            if (v4) wp <= wp + 1'b1;
            if (pop) begin rp <= rp + 1'b1; fv <= 1'b1; end
            else if (adv) fv <= 1'b0;
        end
    end

    // ---- flatten: four lowest set bits per clock
    logic [B-1:0] rem; logic have; logic [8*B-1:0] cd; logic cl; logic [2:0] ce; logic [DEPW-1:0] cm;
    logic [15:0] blk; logic first_blk;
    logic [B-1:0] r [0:4];
    logic [3:0] tv; logic [4*LB-1:0] to; logic [31:0] tc;
    assign r[0] = rem;
    for (genvar k = 0; k < 4; k++) begin : ff
        wire [B-1:0] low = r[k] & (~r[k] + 1'b1);
        logic [LB-1:0] ix; logic [7:0] ch;
        always_comb begin
            ix = '0; ch = '0;
            for (int i = 0; i < B; i++) if (low[i]) begin ix = ix | LB'(i); ch = ch | cd[8*i +: 8]; end
        end
        assign r[k+1] = r[k] & ~low;
        assign tv[k] = |r[k];
        assign to[k*LB +: LB] = ix;
        assign tc[k*8 +: 8] = ch;
    end
    wire fin = have & ~(|r[4]);                // this clock empties the block
    assign adv = fv & (~have | fin);
    assign pop = nonempty & (~fv | adv);
    always_ff @(posedge clk) begin
        if (rst) begin have <= 1'b0; blk <= '0; first_blk <= 1'b1; end
        else if (adv) begin
            have <= 1'b1;
            blk <= first_blk ? '0 : blk + 1'b1; first_blk <= fq[FW-1];
        end else if (fin) have <= 1'b0;
        if (adv) {cl, ce, cm, rem, cd} <= fq;
        else rem <= r[4];
        tok_valid <= (have & ~rst) ? tv : 4'd0;
        tok_off <= to; tok_char <= tc; tok_block <= blk;
        doc_done <= fin & cl & ~rst; doc_err <= ce; doc_maxdepth <= cm;
    end
endmodule
