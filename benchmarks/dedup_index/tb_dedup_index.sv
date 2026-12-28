// Self-checking testbench for dedup_index. Three instances run the programs of gen_objs.py
// (format there): a small one whose table fills up, a medium one, and the default size.
//  - every packet: lane, length, last flag, fingerprint (hashlib) and data bytes against the
//    expected chunk list; every chunk of every object must arrive, in order, exactly once
//  - unique/indexed flags, ids, release responses and all statistics against a model of the
//    index that sees the operations in the order in which the engine answers them
//  - the complete index state (counts, fingerprints, Bloom counters) after every scenario
//  - input gaps, output stalls, releases (also of unused ids), counts and Bloom counters
//    preset next to their limits, a table that starts 3/4 full
//  - resets of 1 to 3 clocks in the middle of a scenario, at random and in the very clock in which
//    the index answers a hit, a new chunk or a release; after each one no answer, no packet and
//    zero statistics until the engine has taken a byte or a release
`timescale 1ns/1ps

module dd_run #(
    parameter int LANES = 4, BKT_AW = 3, BUF_AW = 8, DEFAULT = 0, SMALL = 0,
    parameter string FILE = "small.hex"
) (input logic clk, input logic go, output logic done, output int errors, output int checks);
    localparam int IDW = BKT_AW + 2, NB = 1 << BKT_AW, DLOG = 1 << 20;

    logic                  rst = 1;
    logic [16:0]           cfg_min = 64, cfg_avg = 128, cfg_max = 256;
    logic [4:0]            cfg_bits_s = 7, cfg_bits_l = 5;
    logic [LANES-1:0]      in_valid = 0, in_ready, in_last = 0;
    logic [LANES-1:0][7:0] in_data = 0;
    logic                  out_valid, out_ready = 0, out_sop, out_eop;
    logic [31:0]           out_data;
    logic                  rel_valid = 0, rel_ready, rel_done, rel_ok, rel_freed;
    logic [IDW-1:0]        rel_id = 0;
    logic [2:0]            stat_sel = 0;
    logic [47:0]           stat;

    generate if (DEFAULT) begin : g_d
        dedup_index dut (.*);
    end else begin : g_d
        dedup_index #(.LANES(LANES), .BKT_AW(BKT_AW), .BUF_AW(BUF_AW)) dut (.*);
    end endgenerate

    integer seed = 32'h77;
    task fail(input [8*40-1:0] what, input [255:0] got, input [255:0] want);
        begin
            errors = errors + 1;
            if (errors < 20) begin
                $display("FAIL %0s scenario %0d: %0s: got %0h, expected %0h, t=%0t", FILE, n_scen, what, got, want, $time);
                $fflush;
            end
        end
    endtask
    task check(input [8*40-1:0] what, input [255:0] got, input [255:0] want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    // ------------------------------------------------------------------ program and tables
    logic [31:0]  prog [0:65535];
    integer       n_scen = 0, gap, stall, rel_rate, preset, again, fill;
    integer       oaddr [0:LANES*256-1];                // object records per lane
    integer       n_obj [0:LANES-1];
    integer       caddr [0:LANES*4096-1];               // expected chunks per lane: {len, fp} records
    logic         ceoo  [0:LANES*4096-1];
    integer       n_chk [0:LANES-1];
    function [255:0] fp_at(input integer a);
        fp_at = {prog[a+1], prog[a+2], prog[a+3], prog[a+4], prog[a+5], prog[a+6], prog[a+7], prog[a+8]};
    endfunction

    // ------------------------------------------------------------------ input drivers
    logic [7:0]   dlog [0:LANES*DLOG-1];                // bytes sent, per lane
    integer       n_gen [0:LANES-1], d_obj [0:LANES-1], d_seg [0:LANES-1], d_left [0:LANES-1];
    logic [31:0]  d_x [0:LANES-1];
    logic         d_have [0:LANES-1];
    logic [LANES-1:0] acc;
    logic [255:0] n_acc;
    integer       l, a, first_in, last_in, t_now = 0;
    task next_byte(input integer ln);                   // the byte after the current one, if any
        begin
            d_have[ln] = 0;
            if (d_left[ln] == 0 && d_obj[ln] < n_obj[ln]) begin
                a = oaddr[ln*256 + d_obj[ln]];
                d_x[ln] = prog[a + 3 + 2*d_seg[ln]]; d_left[ln] = prog[a + 4 + 2*d_seg[ln]];
            end
            if (d_left[ln] != 0) begin
                if (d_x[ln] != 0) begin
                    d_x[ln] = d_x[ln] ^ (d_x[ln] << 13);
                    d_x[ln] = d_x[ln] ^ (d_x[ln] >> 17);
                    d_x[ln] = d_x[ln] ^ (d_x[ln] << 5);
                end
                in_data[ln] = d_x[ln][7:0];
                dlog[ln*DLOG + n_gen[ln]] = in_data[ln];
                n_gen[ln] = n_gen[ln] + 1;
                d_have[ln] = 1;
                d_left[ln] = d_left[ln] - 1;
                in_last[ln] = 0;
                if (d_left[ln] == 0) begin
                    d_seg[ln] = d_seg[ln] + 1;
                    if (d_seg[ln] == prog[a_obj(ln) + 2]) begin
                        in_last[ln] = 1; d_seg[ln] = 0; d_obj[ln] = d_obj[ln] + 1;
                    end
                end
            end
        end
    endtask
    function integer a_obj(input integer ln); a_obj = oaddr[ln*256 + d_obj[ln]]; endfunction

    always @(posedge clk) begin
        t_now = t_now + 1;
        acc = rst ? '0 : in_valid & in_ready;
        if (!rst && acc != 0) begin if (first_in < 0) first_in = t_now; last_in = t_now; end
    end
    logic rel_acc;
    always @(posedge clk) rel_acc = !rst && rel_valid && rel_ready;
    always @(negedge clk) begin
        if (rst) begin
            in_valid = 0; rel_valid = 0; out_ready = 0;
        end else begin
            for (l = 0; l < LANES; l = l + 1) begin
                if (acc[l]) begin next_byte(l); in_valid[l] = 0; end
                if (!in_valid[l]) in_valid[l] = d_have[l] && ($urandom(seed) % 100 >= gap);
            end
            out_ready = $urandom(seed) % 100 >= stall;
            if (rel_acc) rel_valid = 0;
            if (!rel_valid && $urandom(seed) % 4096 < rel_rate) begin
                rel_valid = 1;
                rel_id = $urandom(seed) % 4 == 0 ? $urandom(seed) : recent[$urandom(seed) % 16];
            end
        end
    end

    // ------------------------------------------------------------------ index model
    logic [255:0] m_fp  [0:4*NB-1];
    integer       m_ref [0:4*NB-1];
    logic [3:0]   m_bl  [0:16*NB-1];                    // bank * 4*NB + counter
    logic [IDW-1:0] recent [0:15];
    integer       n_look [0:LANES-1];                   // lookups answered per lane
    logic         x_uni [0:LANES*4096-1], x_idx [0:LANES*4096-1];
    logic [IDW-1:0] x_id [0:LANES*4096-1];
    integer       s_chunk, s_dup, s_noidx, s_neg, s_false, s_saved;
    integer       cov_noidx = 0, cov_false = 0, cov_freed = 0, cov_relbad = 0, cov_stick = 0, cov_bstick = 0,
                  cov_second = 0, cov_reuse = 0, cov_relstick = 0;
    integer       mi, mj, mk, f1, f2, bb1, bb2, hit, slot;
    logic         known;
    logic [255:0] mf;
    function integer bix(input [255:0] f, input integer bank);
        bix = bank*4*NB + ((f >> (64 + 32*bank)) & (4*NB - 1));
    endfunction
    task model_lookup(input integer ln);
        begin
            mi = ln*4096 + n_look[ln];
            if (n_look[ln] >= n_chk[ln]) fail("lookup without a chunk", n_look[ln], n_chk[ln]);
            mf = fp_at(caddr[mi]);
            n_look[ln] = n_look[ln] + 1;
            bb1 = mf & (NB - 1); bb2 = (mf >> 32) & (NB - 1);
            known = 1;
            for (mk = 0; mk < 4; mk = mk + 1) if (m_bl[bix(mf, mk)] == 0) known = 0;
            hit = -1; f1 = 0; f2 = 0;
            for (mj = 3; mj >= 0; mj = mj - 1) begin
                if (m_ref[4*bb2+mj] != 0 && m_fp[4*bb2+mj] === mf) hit = 4*bb2+mj;
                if (m_ref[4*bb2+mj] == 0) f2 = f2 + 1;
            end
            for (mj = 3; mj >= 0; mj = mj - 1) begin
                if (m_ref[4*bb1+mj] != 0 && m_fp[4*bb1+mj] === mf) hit = 4*bb1+mj;
                if (m_ref[4*bb1+mj] == 0) f1 = f1 + 1;
            end
            if (hit >= 0 && !known) fail("model: false negative", hit, 0);
            s_chunk = s_chunk + 1;
            if (!known) s_neg = s_neg + 1;
            if (hit >= 0) begin
                s_dup = s_dup + 1; s_saved = s_saved + prog[caddr[mi]];
                if (m_ref[hit] == 65535) cov_stick = cov_stick + 1; else m_ref[hit] = m_ref[hit] + 1;
                x_uni[mi] = 0; x_idx[mi] = 1; x_id[mi] = hit;
                if (preset && m_ref[hit] == 2) begin        // jump next to the limit, both sides
                    m_ref[hit] = 65534;
                    case (hit % 4)
                        0: g_d.dut.u_index.g_slot[0].rmem[hit/4] = 65534;
                        1: g_d.dut.u_index.g_slot[1].rmem[hit/4] = 65534;
                        2: g_d.dut.u_index.g_slot[2].rmem[hit/4] = 65534;
                        default: g_d.dut.u_index.g_slot[3].rmem[hit/4] = 65534;
                    endcase
                end
            end else begin
                if (known) begin s_false = s_false + 1; cov_false = cov_false + 1; end
                x_uni[mi] = 1;
                if (f1 + f2 == 0) begin
                    x_idx[mi] = 0; x_id[mi] = 0; s_noidx = s_noidx + 1; cov_noidx = cov_noidx + 1;
                end else begin
                    slot = -1;
                    for (mj = 3; mj >= 0; mj = mj - 1) if (m_ref[4*(f2 > f1 ? bb2 : bb1)+mj] == 0) slot = 4*(f2 > f1 ? bb2 : bb1)+mj;
                    if (f2 > f1) cov_second = cov_second + 1;
                    if (m_fp[slot] !== 256'bx) cov_reuse = cov_reuse + 1;
                    x_idx[mi] = 1; x_id[mi] = slot;
                    m_fp[slot] = mf; m_ref[slot] = 1;
                    for (mk = 0; mk < 4; mk = mk + 1) if (m_bl[bix(mf, mk)] != 15) m_bl[bix(mf, mk)] = m_bl[bix(mf, mk)] + 1;
                end
            end
            if (x_idx[mi]) recent[$urandom(seed) % 16] = x_id[mi];
        end
    endtask
    integer rid;
    task model_release;
        begin
            check("release: id in use", rel_ok, m_ref[rid] != 0);
            check("release: freed", rel_freed, m_ref[rid] == 1);
            if (m_ref[rid] == 0) cov_relbad = cov_relbad + 1;
            else if (m_ref[rid] == 65535) cov_relstick = cov_relstick + 1;
            else begin
                m_ref[rid] = m_ref[rid] - 1;
                if (m_ref[rid] == 0) begin
                    cov_freed = cov_freed + 1;
                    for (mk = 0; mk < 4; mk = mk + 1)
                        if (m_bl[bix(m_fp[rid], mk)] != 15) m_bl[bix(m_fp[rid], mk)] = m_bl[bix(m_fp[rid], mk)] - 1;
                        else cov_bstick = cov_bstick + 1;
                end
            end
        end
    endtask
    logic rel_open;
    always @(posedge clk) if (!rst) begin
        for (mj = 0; mj < LANES; mj = mj + 1) if (g_d.dut.rs_valid[mj]) begin mi = mj; model_lookup(mi); mj = LANES; end
        if (rel_done) begin
            if (!rel_open) fail("release answer without a request", 1, 0);
            model_release; rel_open = 0;
        end
        if (rel_valid && rel_ready) begin
            if (rel_open) fail("two releases at once", 1, 0);
            rid = rel_id; rel_open = 1;
        end
    end

    // ------------------------------------------------------------------ silence after a reset
    logic   quiet = 0;
    integer cov_quiet = 0, cov_rst [0:2];
    always @(posedge clk) begin
        if (rst) quiet = 1;
        else if (quiet) begin
            if (g_d.dut.rs_valid !== 0) fail("lookup answer after reset", g_d.dut.rs_valid, 0);
            if (rel_done !== 0) fail("release answer after reset", rel_done, 0);
            if (out_valid !== 0) fail("packet after reset", out_valid, 0);
            if ((g_d.dut.n_chunk | g_d.dut.n_dup | g_d.dut.n_noidx | g_d.dut.n_neg | g_d.dut.n_false
                 | g_d.dut.n_bytes | g_d.dut.n_saved) !== 0) fail("statistics after reset", 1, 0);
            if ((in_valid & in_ready) != 0 || (rel_valid && rel_ready)) begin
                quiet = 0; cov_quiet = cov_quiet + 1; checks = checks + 1;
            end
        end
    end

    // ------------------------------------------------------------------ packet checker
    integer       p_word, p_lane, p_idx, p_len, p_i, n_pkt [0:LANES-1], p_off [0:LANES-1];
    logic [31:0]  want;
    logic         stalled = 0; logic [34:0] held;
    always @(posedge clk) begin
        if (rst) begin stalled = 0; p_word = 0; end
        else begin
            if (stalled && {out_valid, out_sop, out_eop, out_data} !== held) fail("output held while stalled", 0, 1);
            stalled = out_valid && !out_ready; held = {out_valid, out_sop, out_eop, out_data};
            if (out_valid === 1'bx) fail("out_valid unknown", 0, 0);
            if (out_valid && out_ready) begin
                checks = checks + 1;
                if (out_sop !== (p_word == 0)) fail("out_sop", out_sop, p_word == 0);
                if (p_word == 0) begin
                    p_lane = out_data[23:20];
                    if (p_lane >= LANES) begin fail("lane", p_lane, 0); p_lane = 0; end
                    p_idx = p_lane*4096 + n_pkt[p_lane];
                    if (n_pkt[p_lane] >= n_look[p_lane]) fail("packet before its lookup", n_pkt[p_lane], n_look[p_lane]);
                    p_len = prog[caddr[p_idx]];
                    want = {x_uni[p_idx], x_idx[p_idx], ceoo[p_idx], 5'd0, 4'(p_lane), 3'd0, 17'(p_len)};
                end else if (p_word == 1) want = x_id[p_idx];
                else if (p_word < 10) want = prog[caddr[p_idx] + p_word - 1];
                else begin
                    for (p_i = 0; p_i < 4; p_i = p_i + 1)
                        want[31-8*p_i -: 8] = 4*(p_word-10) + p_i < p_len ? dlog[p_lane*DLOG + p_off[p_lane] + 4*(p_word-10) + p_i] : 8'd0;
                end
                if (out_data !== want) fail(p_word == 0 ? "header" : p_word == 1 ? "id" : p_word < 10 ? "fingerprint" : "data", out_data, want);
                p_i = x_uni[p_idx] ? 9 + (p_len + 3) / 4 : 9;
                if (out_eop !== (p_word == p_i)) fail("out_eop", out_eop, p_word == p_i);
                if (p_word == p_i) begin
                    p_off[p_lane] = p_off[p_lane] + p_len; n_pkt[p_lane] = n_pkt[p_lane] + 1; p_word = 0;
                end else p_word = p_word + 1;
            end
        end
    end

    // ------------------------------------------------------------------ scenarios
    integer pc, i, j, k, w, tot, bytes, first_pc, tmax;
    logic   more;
    function [15:0] bl_word(input integer bank, input integer word);
        bl_word = {m_bl[(bank*NB + word)*4+3], m_bl[(bank*NB + word)*4+2], m_bl[(bank*NB + word)*4+1], m_bl[(bank*NB + word)*4]};
    endfunction
    task check_state;                                   // the index memories against the model
        begin
            for (i = 0; i < NB; i = i + 1) begin
                `define DD_STATE(s) \
                    check("reference count", g_d.dut.u_index.g_slot[s].rmem[i], m_ref[4*i+s]); \
                    if (m_ref[4*i+s] != 0) check("stored fingerprint", g_d.dut.u_index.g_slot[s].fmem[i], m_fp[4*i+s]); \
                    check("Bloom counters", g_d.dut.u_index.g_bloom[s].bmem[i], bl_word(s, i));
                `DD_STATE(0) `DD_STATE(1) `DD_STATE(2) `DD_STATE(3)
            end
        end
    endtask
    function answering(input integer what);             // 0 hit, 1 new chunk, 2 release: answers at the next edge
        case (what)
            0: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_HIT && (g_d.dut.u_index.m1 | g_d.dut.u_index.m2) != 0;
            1: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_NEW;
            default: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_R5;
        endcase
    endfunction
    task start_scenario(input integer clocks);          // called just after a falling edge
        begin
            rst = 1;
            repeat (clocks) @(negedge clk);
            in_valid = 0; rel_valid = 0;
            for (i = 0; i < LANES; i = i + 1) begin
                n_gen[i] = 0; d_obj[i] = 0; d_seg[i] = 0; d_left[i] = 0; n_look[i] = 0; n_pkt[i] = 0; p_off[i] = 0;
                next_byte(i);
            end
            for (i = 0; i < 4*NB; i = i + 1) begin m_ref[i] = 0; m_fp[i] = 256'bx; end
            for (i = 0; i < 16*NB; i = i + 1) m_bl[i] = preset ? 14 : 0;
            for (i = 0; i < 16; i = i + 1) recent[i] = $urandom(seed);
            s_chunk = 0; s_dup = 0; s_noidx = 0; s_neg = 0; s_false = 0; s_saved = 0; rel_open = 0;
            first_in = -1; last_in = -1;
            rst = 0;
            if (fill) begin                                 // 2..4 slots of every bucket in use
                wait (g_d.dut.run);
                for (i = 0; i < NB; i = i + 1) begin
                    w = 2 + $urandom(seed) % 3;
                    for (j = 0; j < w; j = j + 1) begin
                        mf = {$urandom(seed), $urandom(seed), $urandom(seed), $urandom(seed),
                              $urandom(seed), $urandom(seed), $urandom(seed), $urandom(seed)};
                        mf[BKT_AW-1:0] = i;
                        m_fp[4*i+j] = mf; m_ref[4*i+j] = 1 + $urandom(seed) % 3;
                        for (mk = 0; mk < 4; mk = mk + 1) if (m_bl[bix(mf, mk)] != 15) m_bl[bix(mf, mk)] = m_bl[bix(mf, mk)] + 1;
                    end
                end
                for (i = 0; i < NB; i = i + 1) begin
                    `define DD_FILL(s) \
                        g_d.dut.u_index.g_slot[s].rmem[i] = m_ref[4*i+s]; \
                        g_d.dut.u_index.g_slot[s].fmem[i] = m_fp[4*i+s]; \
                        g_d.dut.u_index.g_bloom[s].bmem[i] = bl_word(s, i);
                    `DD_FILL(0) `DD_FILL(1) `DD_FILL(2) `DD_FILL(3)
                end
            end
            if (preset) begin                               // after the clearing pass
                wait (g_d.dut.run); 
                for (i = 0; i < NB; i = i + 1) begin
                    g_d.dut.u_index.g_bloom[0].bmem[i] = 16'heeee; g_d.dut.u_index.g_bloom[1].bmem[i] = 16'heeee;
                    g_d.dut.u_index.g_bloom[2].bmem[i] = 16'heeee; g_d.dut.u_index.g_bloom[3].bmem[i] = 16'heeee;
                end
            end
        end
    endtask
    task finish_scenario;
        begin
            tot = 0; bytes = 0; tmax = 0;
            for (i = 0; i < LANES; i = i + 1) begin
                tot = tot + n_chk[i];
                for (j = 0; j < n_chk[i]; j = j + 1) bytes = bytes + prog[caddr[i*4096+j]];
            end
            more = 1; w = 0;
            while (more && w < 40*bytes + 4000*tot + 2*NB + 10000) begin
                @(negedge clk); w = w + 1; more = 0;
                for (i = 0; i < LANES; i = i + 1) if (n_pkt[i] < n_chk[i]) more = 1;
            end
            for (i = 0; i < LANES; i = i + 1) check("chunks received", n_pkt[i], n_chk[i]);
            rel_rate = 0;
            repeat (60) @(negedge clk);
            check("nothing left", {out_valid, rel_valid, rel_open}, 0);
            for (i = 0; i < LANES; i = i + 1) check("all bytes taken", d_have[i], 0);
            stat_sel = 0; #1 check("stat chunks", stat, s_chunk);
            stat_sel = 1; #1 check("stat duplicates", stat, s_dup);
            stat_sel = 2; @(negedge clk) check("stat not indexed", stat, s_noidx);
            stat_sel = 3; #1 check("stat Bloom negatives", stat, s_neg);
            stat_sel = 4; #1 check("stat Bloom false positives", stat, s_false);
            stat_sel = 5; @(negedge clk) check("stat bytes", stat, bytes);
            stat_sel = 6; #1 check("stat bytes saved", stat, s_saved);
            stat_sel = 7; #1 check("stat 7", stat, 0);
            check_state;
            if (!SMALL) $display("  %0s scenario %0d: %0d chunks, %0d duplicates, %0d bytes in, %0d saved, input busy %0d clocks",
                                 FILE, n_scen, s_chunk, s_dup, bytes, s_saved, last_in - first_in + 1);
            $fflush;
            @(negedge clk);
        end
    endtask

    integer fd;
    initial begin
        done = 0; errors = 0; checks = 0;
        for (i = 0; i < 3; i = i + 1) cov_rst[i] = 0;
        for (i = 0; i < 65536; i = i + 1) prog[i] = 0;
        fd = $fopen(FILE, "r"); i = 0;
        if (fd != 0) while (i < 65535 && $fscanf(fd, "%h", prog[i]) == 1) i = i + 1;
        wait (go);
        pc = 0;
        while (prog[pc] != 0) begin
            case (prog[pc])
                1: begin
                    n_scen = n_scen + 1;
                    cfg_min = prog[pc+1]; cfg_avg = prog[pc+2]; cfg_max = prog[pc+3];
                    cfg_bits_s = prog[pc+4]; cfg_bits_l = prog[pc+5];
                    gap = prog[pc+6][7:0]; stall = prog[pc+6][15:8]; k = prog[pc+6][23:16];
                    preset = prog[pc+6][24]; again = prog[pc+6][25]; fill = prog[pc+6][26];
                    for (i = 0; i < LANES; i = i + 1) begin n_obj[i] = 0; n_chk[i] = 0; end
                    pc = pc + 7;
                end
                2: begin
                    i = prog[pc+1];
                    oaddr[i*256 + n_obj[i]] = pc; n_obj[i] = n_obj[i] + 1;
                    pc = pc + 3 + 2*prog[pc+2];
                    for (j = 0; j < prog[pc]; j = j + 1) begin
                        caddr[i*4096 + n_chk[i]] = pc + 1 + 9*j; ceoo[i*4096 + n_chk[i]] = (j == prog[pc] - 1);
                        n_chk[i] = n_chk[i] + 1;
                    end
                    pc = pc + 1 + 9*prog[pc];
                end
                default: begin
                    rel_rate = k; start_scenario(2);
                    if (again) begin
                        for (tot = 0; tot < 6; tot = tot + 1) begin
                            repeat (20 + $urandom(seed) % 4000) @(negedge clk);
                            start_scenario(1 + $urandom(seed) % 3);
                        end
                        for (tot = 0; tot < 12; tot = tot + 1) begin        // in an answering clock
                            repeat ($urandom(seed) % 2000) @(negedge clk);
                            for (bytes = 0; bytes < 60000 && !answering(tot % 3); bytes = bytes + 1) @(negedge clk);
                            if (answering(tot % 3)) cov_rst[tot % 3] = cov_rst[tot % 3] + 1;
                            start_scenario(1);
                        end
                    end
                    finish_scenario; pc = pc + 1;
                end
            endcase
        end
        check("scenarios", n_scen, SMALL ? 13 : DEFAULT ? 1 : 2);
        $display("%0s: %0d checks, %0d errors; not indexed %0d, Bloom false %0d, freed %0d, slot reused %0d, bad release %0d, second bucket %0d, sticky count %0d (released %0d), sticky Bloom %0d",
                 FILE, checks, errors, cov_noidx, cov_false, cov_freed, cov_reuse, cov_relbad, cov_second, cov_stick, cov_relstick, cov_bstick);
        if (SMALL) $display("  resets while answering: hit %0d, new %0d, release %0d; quiet after %0d resets",
                            cov_rst[0], cov_rst[1], cov_rst[2], cov_quiet);
        if (SMALL && (cov_rst[0] != 8 || cov_rst[1] != 8 || cov_rst[2] != 8 || cov_quiet < 40)) fail("reset coverage", 0, 1);
        if (SMALL && (cov_noidx < 50 || cov_false < 50 || cov_freed < 50 || cov_reuse < 50 || cov_relbad < 50 || cov_second < 50
                      || cov_stick < 5 || cov_relstick < 5 || cov_bstick < 5)) fail("coverage", 0, 1);
        if (!SMALL && (cov_false < 1 || cov_second < 5 || cov_freed < 50)) fail("coverage", 0, 1);
        $fflush;
        done = 1;
    end
endmodule

module tb_dedup_index;
    logic clk = 0;
    always #5 clk = !clk;
    wire [2:0] d;
    int e [0:2];
    int n [0:2];
    dd_run #(.LANES(4), .BKT_AW(3),  .BUF_AW(8),  .SMALL(1),   .FILE("small.hex")) u0 (clk && d[0] !== 1'b1, 1'b1, d[0], e[0], n[0]);
    dd_run #(.LANES(2), .BKT_AW(8),  .BUF_AW(12), .FILE("wide.hex"))               u1 (clk && d[1] !== 1'b1, 1'b1, d[1], e[1], n[1]);
    dd_run #(.LANES(4), .BKT_AW(16), .BUF_AW(15), .DEFAULT(1), .FILE("full.hex"))  u2 (clk && d[2] !== 1'b1, 1'b1, d[2], e[2], n[2]);
    initial begin
        wait (&d === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && n[0] > 50000 && n[1] > 50000 && n[2] > 50000) $display("PASS (%0d checks)", n[0] + n[1] + n[2]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2]);
        $finish;
    end
    initial begin #2000000000; $display("FAIL: timeout"); $finish; end
endmodule
