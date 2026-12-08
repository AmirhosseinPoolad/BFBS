// Self-checking TB for oem_sorter: streams NF random frames (including heavy-duplicate and
// presorted / reverse-sorted frames, with random input gaps) and checks every output frame
// against a reference sort in the TB.
`timescale 1ns/1ps
module tb_oem_sorter;
    localparam int N = 128, KW = 32, L = 4, NF = 40;
    logic clk = 0, rst = 1, in_valid = 0;
    logic [L*KW-1:0] in_data = '0;
    logic out_valid, out_first; logic [L*KW-1:0] out_data;
    always #5 clk = ~clk;
    oem_sorter dut(.clk, .rst, .in_valid, .in_data, .out_valid, .out_first, .out_data);

    logic [KW-1:0] ref_q [NF][N];
    int f, i, j, b, errors = 0, nout_f = 0, nout_k = 0;
    logic [KW-1:0] t;

    initial begin
        for (f = 0; f < NF; f++) begin
            for (i = 0; i < N; i++) begin
                case (f % 5)
                  0: ref_q[f][i] = $urandom;
                  1: ref_q[f][i] = $urandom % 4;                 // many duplicates
                  2: ref_q[f][i] = i * 3;                        // presorted
                  3: ref_q[f][i] = 32'hFFFF_FFFF - i;            // reverse
                  default: ref_q[f][i] = {$urandom % 2 ? 16'hFFFF : 16'h0, 16'($urandom)};
                endcase
            end
        end
        repeat (3) @(posedge clk); rst <= 0;
        for (f = 0; f < NF; f++) begin
            for (b = 0; b < N / L; b++) begin
                while ($urandom % 4 == 0) begin @(posedge clk); in_valid <= 0; end
                @(posedge clk);
                in_valid <= 1;
                for (j = 0; j < L; j++) in_data[j*KW +: KW] <= ref_q[f][b*L + j];
            end
            @(posedge clk); in_valid <= 0;
            // reference: sort in place (after send, so the stimulus used the unsorted frame)
            for (i = 0; i < N; i++)
                for (j = 0; j < N - 1 - i; j++)
                    if (ref_q[f][j] > ref_q[f][j+1]) begin t = ref_q[f][j]; ref_q[f][j] = ref_q[f][j+1]; ref_q[f][j+1] = t; end
        end
        repeat (200) @(posedge clk);
        if (nout_f != NF) begin errors++; $display("got %0d frames, expected %0d", nout_f, NF); end
        if (errors == 0) $display("PASS (%0d frames of %0d keys sorted)", NF, N);
        else $display("FAIL %0d errors", errors);
        $finish;
    end

    // output checker
    always @(posedge clk) if (!rst && out_valid) begin
        if (out_first) begin
            if (nout_k != 0 && nout_k != N) begin errors++; $display("short frame"); end
            nout_k = 0;
        end
        for (int q = 0; q < L; q++) begin
            if (out_data[q*KW +: KW] !== ref_q[nout_f][nout_k]) begin
                errors++;
                if (errors < 10) $display("frame %0d key %0d: got %h exp %h", nout_f, nout_k, out_data[q*KW +: KW], ref_q[nout_f][nout_k]);
            end
            nout_k++;
        end
        if (nout_k == N) nout_f++;
    end
endmodule
