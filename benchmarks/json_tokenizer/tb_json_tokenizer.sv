// Self-checking TB: random JSON-like documents (nested containers, strings with escape runs,
// numbers, occasional corruption) against a byte-serial scanner; checks every token position and
// character, error flags and maximum depth.
`timescale 1ns/1ps
module tb_json_tokenizer;
    logic clk = 0, rst = 1, iv = 0, ir, il = 0, dd; logic [255:0] id = 0; logic [3:0] tv; logic [31:0] tc; logic [19:0] to; logic [15:0] tb; logic [2:0] de; logic [9:0] dm;
    always #5 clk = ~clk;
    json_tokenizer dut(.clk(clk), .rst(rst), .in_valid(iv), .in_ready(ir), .in_last(il), .in_data(id), .tok_valid(tv), .tok_char(tc), .tok_off(to), .tok_block(tb), .doc_done(dd), .doc_err(de), .doc_maxdepth(dm));
    logic [7:0] s [0:65535]; int n;
    logic [31:0] eq [0:400000]; int ew = 0, er = 0; logic [12:0] dq [0:999]; int dw = 0, dr = 0; int errors = 0;
    logic [31:0] g;
    always @(posedge clk) if (!rst) begin
        for (int k = 0; k < 4; k++) if (tv[k]) begin
            g = {3'd0, tb, to[5*k +: 5], tc[8*k +: 8]};
            if (er >= ew || g !== eq[er]) begin errors++; if (errors < 6) $display("tok %0d: %h exp %h", er, g, eq[er]); end
            er++;
        end
        if (dd) begin if ({de, dm} !== dq[dr]) begin errors++; $display("doc %0d: %b %0d exp %b %0d", dr, de, dm, dq[dr][12:10], dq[dr][9:0]); end dr++; end
    end
    task put(input logic [7:0] c); s[n] = c; n++; endtask
    logic [7:0] stk [0:255]; int sp, k, L; logic [7:0] c; logic esc, str, ps, bad, ctl; int d, mx; logic isop;
    task gen(input int t);
        n = 0; sp = 0; L = 40 + ($random & 2047);
        while (n < L || sp > 0) begin
            k = $random & 15;
            if (n >= L || (k < 3 && sp > 0)) begin if (sp > 0) begin sp--; put(stk[sp]); end end
            else if (k < 6 && sp < 60) begin if ($random & 1) begin put("{"); stk[sp] = "}"; end else begin put("["); stk[sp] = "]"; end sp++; end
            else if (k < 9) begin
                put("\"");
                for (int i = $random & 63; i > 0; i--) begin
                    k = $random & 7;
                    if (k == 0) begin for (int j = $random & 3; j >= 0; j--) begin put("\\"); put("\\"); end end
                    else if (k == 1) begin put("\\"); put("\""); end
                    else if (k == 2) put("{"); else if (k == 3) put(",");
                    else put("a" + ($random & 15));
                end
                put("\"");
            end
            else if (k < 11) for (int i = $random & 7; i >= 0; i--) put("0" + ($random & 7));
            else if (k < 13) put(($random & 1) ? "," : ":");
            else for (int i = $random & 7; i >= 0; i--) put(($random & 1) ? " " : 8'h0a);
        end
        if (t % 5 == 4) begin k = $random & 3; s[($random & 65535) % n] = k == 0 ? "\"" : k == 1 ? "}" : k == 2 ? "\\" : 8'h01; end
        while (n % 32) put(" ");
    endtask
    task ref_scan;
        esc = 0; str = 0; ps = 0; bad = 0; ctl = 0; d = 0; mx = 0;
        for (int i = 0; i < n; i++) begin
            c = s[i]; isop = (c == "{" || c == "}" || c == "[" || c == "]" || c == ":" || c == ",");
            if (str) begin
                if (c == "\"" && !esc) str = 0; else if (c < 8'h20) ctl = 1;
                ps = 0;
            end else if (c == "\"" && !esc) begin str = 1; ps = 0; eq[ew] = {i[23:0], c}; ew++; end
            else if (isop) begin
                eq[ew] = {i[23:0], c}; ew++; ps = 0;
                if (c == "{" || c == "[") d++; if (c == "}" || c == "]") d--;
                if (d > mx) mx = d; if (d < 0) bad = 1;
            end else if (c == " " || c == 8'h0a || c == 8'h09 || c == 8'h0d) ps = 0;
            else begin if (!ps) begin eq[ew] = {i[23:0], c}; ew++; end ps = 1; end
            esc = (c == "\\") && !esc;
        end
        dq[dw] = {ctl, bad || d != 0, str, mx[9:0]}; dw++;
    endtask
    initial begin
        repeat (4) @(negedge clk); rst = 0;
        for (int t = 0; t < 120; t++) begin
            gen(t); ref_scan();
            for (int i = 0; i < n; i += 32) begin
                iv = 1; il = (i + 32 >= n); for (int j = 0; j < 32; j++) id[8*j +: 8] = s[i+j];
                while (!ir) @(negedge clk); @(negedge clk);
                iv = 0; if (($random & 7) == 0) @(negedge clk);
            end
        end
        for (int i = 0; i < 20000 && dr < dw; i++) @(negedge clk);
        if (errors == 0 && dr == 120 && er == ew) $display("PASS (%0d tokens)", er); else $display("FAIL %0d errors docs %0d tokens %0d/%0d", errors, dr, er, ew);
        $finish;
    end
endmodule
