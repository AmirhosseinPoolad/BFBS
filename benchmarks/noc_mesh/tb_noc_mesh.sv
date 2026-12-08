// Self-checking TB for noc_mesh: NPKT random packets (1-6 flits, random source/destination,
// including self-sends and hot-spot phases) injected through the host port with random node
// choice, ejected by polling random nodes with random backpressure. Checks per ejected packet:
// flits contiguous at the destination (wormhole), payload integrity, and per (source,
// destination) order (XY routing is in-order); at the end all packets must be delivered.
`timescale 1ns/1ps
module tb_noc_mesh;
    localparam int MX = 4, MY = 4, NN = MX * MY, NPKT = 3000, MAXF = 6;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg         inj_valid, ej_ready;
    reg  [3:0]  inj_node, ej_node;
    reg  [33:0] inj_flit;
    wire        inj_ready, ej_valid;
    wire [33:0] ej_flit;
    wire [NN-1:0] ej_pending;

    noc_mesh #(.MX(MX), .MY(MY)) dut(.clk(clk), .rst(rst), .inj_valid(inj_valid), .inj_node(inj_node),
        .inj_flit(inj_flit), .inj_ready(inj_ready), .ej_node(ej_node), .ej_valid(ej_valid),
        .ej_flit(ej_flit), .ej_ready(ej_ready), .ej_pending(ej_pending));

    // packets: src, dst, len, seq id
    integer p_src [0:NPKT-1], p_dst [0:NPKT-1], p_len [0:NPKT-1];
    // per source injection progress: list of packet ids in order
    integer src_list [0:NN-1][0:NPKT-1], src_n [0:NN-1], src_pos [0:NN-1], src_fl [0:NN-1];
    // per (src,dst) expected next packet sequence
    integer pair_list [0:NN*NN-1][0:NPKT-1], pair_n [0:NN*NN-1], pair_pos [0:NN*NN-1];
    // per destination reassembly state
    integer d_pkt [0:NN-1], d_fl [0:NN-1];
    integer seed, i, s, d, errors, delivered, injected, t, k;

    function [31:0] payload(input integer pid, input integer f, input integer dst);
        payload = (f == 0) ? {pid[15:0], 8'h5a, dst[7:0]} : (pid * 7919 + f * 104729) ^ 32'hA5A5_0000;
    endfunction

    initial begin
        seed = 99; errors = 0; delivered = 0; injected = 0;
        for (s = 0; s < NN; s = s + 1) begin src_n[s] = 0; src_pos[s] = 0; src_fl[s] = 0; d_pkt[s] = -1; d_fl[s] = 0; end
        for (i = 0; i < NN * NN; i = i + 1) begin pair_n[i] = 0; pair_pos[i] = 0; end
        for (i = 0; i < NPKT; i = i + 1) begin
            p_src[i] = {$random(seed)} % NN;
            p_dst[i] = (i >= 1000 && i < 1500) ? 5 : {$random(seed)} % NN;   // hot spot phase
            p_len[i] = 1 + {$random(seed)} % MAXF;
            src_list[p_src[i]][src_n[p_src[i]]] = i; src_n[p_src[i]] = src_n[p_src[i]] + 1;
            pair_list[p_src[i] * NN + p_dst[i]][pair_n[p_src[i] * NN + p_dst[i]]] = i;
            pair_n[p_src[i] * NN + p_dst[i]] = pair_n[p_src[i] * NN + p_dst[i]] + 1;
        end
        inj_valid = 0; ej_ready = 0; inj_node = 0; ej_node = 0; inj_flit = 0;
        repeat (3) @(negedge clk); rst = 0;
        t = 0;
        while (delivered < NPKT && t < 200000) begin
            // injection: random source with pending flits
            s = {$random(seed)} % NN;
            inj_valid = 0;
            if (src_pos[s] < src_n[s] && ($random(seed) & 3) != 0) begin
                i = src_list[s][src_pos[s]];
                inj_valid = 1; inj_node = s;
                inj_flit = {src_fl[s] == 0, src_fl[s] == p_len[i] - 1, payload(i, src_fl[s], p_dst[i])};
            end
            // ejection: random node, sometimes a pending one
            ej_node = (($random(seed) & 1) && ej_pending != 0) ? 0 : {$random(seed)} % NN;
            if (ej_node == 0 && ej_pending != 0) begin
                k = {$random(seed)} % NN;
                for (d = 0; d < NN; d = d + 1) if (ej_pending[(k + d) % NN] && ej_node == 0) ej_node = (k + d) % NN;
            end
            ej_ready = ($random(seed) % 5) != 0;
            #1;
            if (inj_valid && inj_ready) begin
                src_fl[s] = src_fl[s] + 1;
                if (src_fl[s] == p_len[i]) begin src_fl[s] = 0; src_pos[s] = src_pos[s] + 1; injected = injected + 1; end
            end
            if (ej_valid && ej_ready) begin
                d = ej_node;
                if (ej_flit[33]) begin                             // head
                    if (d_pkt[d] != -1) begin errors = errors + 1; if (errors < 10) $display("FAIL node %0d: head inside packet", d); end
                    i = ej_flit[31:16];
                    if (ej_flit[7:0] != d || ej_flit[15:8] != 8'h5a || i >= NPKT || p_dst[i] != d) begin
                        errors = errors + 1; if (errors < 10) $display("FAIL node %0d: bad head %h", d, ej_flit);
                    end else begin
                        k = p_src[i] * NN + d;
                        if (pair_list[k][pair_pos[k]] != i) begin
                            errors = errors + 1;
                            if (errors < 10) $display("FAIL node %0d: packet %0d out of order (exp %0d)", d, i, pair_list[k][pair_pos[k]]);
                        end
                        pair_pos[k] = pair_pos[k] + 1;
                    end
                    d_pkt[d] = i; d_fl[d] = 0;
                end else if (d_pkt[d] == -1) begin
                    errors = errors + 1; if (errors < 10) $display("FAIL node %0d: body flit without head", d);
                end
                if (d_pkt[d] != -1) begin
                    i = d_pkt[d];
                    if (ej_flit[31:0] !== payload(i, d_fl[d], d) || ej_flit[32] !== (d_fl[d] == p_len[i] - 1)) begin
                        errors = errors + 1;
                        if (errors < 10) $display("FAIL node %0d: packet %0d flit %0d got %h", d, i, d_fl[d], ej_flit);
                    end
                    d_fl[d] = d_fl[d] + 1;
                    if (ej_flit[32]) begin d_pkt[d] = -1; delivered = delivered + 1; end
                end
            end
            @(negedge clk);
            t = t + 1;
        end
        if (delivered != NPKT) begin errors = errors + 1; $display("FAIL: %0d of %0d packets delivered (%0d injected)", delivered, NPKT, injected); end
        $display("%0d packets delivered in %0d cycles", delivered, t);
        if (errors == 0) $display("PASS"); else $display("FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
