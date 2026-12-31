// Self-checking testbench for dedup_index. Three instances run the programs of gen_objs.py
// (format there): a small one whose table fills up, a medium one, and the default size.
//  - every packet: lane, length, last flag, fingerprint (hashlib) and data bytes against the
//    expected chunk list; every chunk of every object must arrive, in order, exactly once
//  - unique/indexed flags, ids, release responses and all statistics against a model of the
//    index that sees the operations in the order in which the engine answers them
//  - the complete index state (counts, fingerprints, Bloom counters) after every scenario
//  - the clearing after a reset: 2^BKT_AW clocks with all ready signals low, then empty memories
//  - lookups and packets in round-robin order of the lanes, lookups and releases in turn
//  - input rate; the output held until a chunk buffer is full to the last word (default size)
//  - in_data, in_last and rel_id are random while their valid is low, all inputs while rst is high
//  - every memory starts with known values, so that no check depends on unknown ones
//  - input gaps, output stalls, releases (also of unused ids), counts and Bloom counters
//    preset next to their limits, a table that starts 3/4 full
//  - each bit of cfg_min, cfg_avg and cfg_max, of the length compared with them, and of both masks
//    (cfg_bits_s and cfg_bits_l from 1 to 31) decides a boundary
//  - default size: hits in the buckets 0 and 2^BKT_AW - 1, as first and as second bucket, while every bucket
//    one address bit away is full; queues and chunk buffers empty after every scenario; every bit of stat
//  - stored fingerprints that differ from that of an arriving chunk in one bit, for each of the 256
//    bits in its first and in its second bucket; reference counts going up and down through each power
//    of 2, and a slot with such a count is in use; a hit and a release at each count with a single zero
//    bit, a release at each 2^k - 1 and 2^k + 1, the result read back; Bloom counters going through
//    all values up and down
//  - resets of 1 to 3 clocks in the middle of a scenario, at random and in the very clock in which
//    the index answers a hit, a new chunk or a release; after each one no answer, no packet and
//    zero statistics until the engine has taken a byte or a release; many more resets at random,
//    and in the last clocks of a SHA-256 block of a lane, whose next packet must then be right
// The standard run (EXT = 0) uses small.hex, wide.hex and full.hex and takes a few minutes. The
// extended run has the same checks on longer programs, ext_*.hex, and twice the resets:
//   iverilog -g2012 -s tb_dedup_index -Ptb_dedup_index.EXT=1 -o /tmp/dd.vvp tb_dedup_index.sv dedup_index.sv
//   vvp -n /tmp/dd.vvp
`timescale 1ns/1ps

module dd_run #(
    parameter int LANES = 4, BKT_AW = 3, BUF_AW = 8, DEFAULT = 0, SMALL = 0, EXT = 0,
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
            if (errors == 20) begin $display("FAIL: stopped at 20 errors"); $finish; end
        end
    endtask
    task check(input [8*40-1:0] what, input [255:0] got, input [255:0] want);
        begin checks = checks + 1; if (got !== want) fail(what, got, want); end
    endtask

    // ------------------------------------------------------------------ program and tables
    logic [31:0]  prog [0:65535];
    integer       n_scen = 0, gap, stall, rel_rate, preset, again, fill, hold_on, hl, near;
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
    logic         d_have [0:LANES-1], d_const [0:LANES-1];
    logic [LANES-1:0] acc;
    logic [LANES-1:0][7:0] nx_data;                     // the byte to send, and its last flag
    logic [LANES-1:0] nx_last;
    integer       n_acc [0:LANES-1], t_first [0:LANES-1], t_last [0:LANES-1];
    logic         hold = 0;
    integer       blocked = 0, cov_hold = 0, q;
    integer       l, a, first_in, last_in, t_now = 0;
    task next_byte(input integer ln);                   // the byte after the current one, if any
        begin
            d_have[ln] = 0;
            if (d_left[ln] == 0 && d_obj[ln] < n_obj[ln]) begin
                a = oaddr[ln*256 + d_obj[ln]];
                d_x[ln] = prog[a + 3 + 2*d_seg[ln]]; {d_const[ln], d_left[ln][30:0]} = prog[a + 4 + 2*d_seg[ln]];
            end
            if (d_left[ln] != 0) begin
                if (d_x[ln] != 0 && !d_const[ln]) begin
                    d_x[ln] = d_x[ln] ^ (d_x[ln] << 13);
                    d_x[ln] = d_x[ln] ^ (d_x[ln] >> 17);
                    d_x[ln] = d_x[ln] ^ (d_x[ln] << 5);
                end
                nx_data[ln] = d_x[ln][7:0];
                dlog[ln*DLOG + n_gen[ln]] = nx_data[ln];
                n_gen[ln] = n_gen[ln] + 1;
                d_have[ln] = 1;
                d_left[ln] = d_left[ln] - 1;
                nx_last[ln] = 0;
                if (d_left[ln] == 0) begin
                    d_seg[ln] = d_seg[ln] + 1;
                    if (d_seg[ln] == prog[a_obj(ln) + 2]) begin
                        nx_last[ln] = 1; d_seg[ln] = 0; d_obj[ln] = d_obj[ln] + 1;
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
        for (q = 0; q < LANES; q = q + 1) if (acc[q]) begin
            if (n_acc[q] == 0) t_first[q] = t_now;
            t_last[q] = t_now; n_acc[q] = n_acc[q] + 1;
        end
        // held output: lane hl must take what its buffer holds, 3 bytes of the next word and 2 in the pipeline
        if (rst || !hold || in_ready[hl] || !in_valid[hl] || n_acc[hl] == 0) blocked = 0;
        else begin
            blocked = blocked + 1;
            if (blocked == 300) begin
                check("bytes taken by a full buffer", n_acc[hl], (4 << BUF_AW) + 5);
                hold = 0; cov_hold = cov_hold + 1;
            end
        end
    end
    logic rel_acc;
    always @(posedge clk) rel_acc = !rst && rel_valid && rel_ready;
    always @(negedge clk) begin
        if (rst) begin
            in_valid = $urandom(seed); in_last = $urandom(seed); in_data = {$urandom(seed), $urandom(seed)};
            rel_valid = $urandom(seed); rel_id = $urandom(seed); out_ready = $urandom(seed);
        end else begin
            for (l = 0; l < LANES; l = l + 1) begin
                if (acc[l]) begin next_byte(l); in_valid[l] = 0; end
                if (!in_valid[l]) begin
                    in_valid[l] = d_have[l] && ($urandom(seed) % 100 >= gap);
                    in_data[l] = in_valid[l] ? nx_data[l] : $urandom(seed);
                    in_last[l] = in_valid[l] ? nx_last[l] : $urandom(seed);
                end
            end
            out_ready = $urandom(seed) % 100 >= stall && !hold;
            if (rel_acc) rel_valid = 0;
            if (!rel_valid) rel_id = $urandom(seed);
            if (!rel_valid && $urandom(seed) % 4096 < rel_rate) begin
                rel_valid = 1;
                // recent ids; with a held output any id, until the second lookup of that lane has found the first chunk
                rel_id = $urandom(seed) % 4 == 0 || (hold_on && n_look[hl] < 2) ? $urandom(seed) : recent[$urandom(seed) % 16];
            end
            if (near && !rel_valid && looked == total) begin    // the used ids in turn, those of rep_id three times
                while (rel_n < 12*NB && (m_ref[rel_n % (4*NB)] == 0 || (rel_n >= 4*NB && !rep_id[rel_n % (4*NB)]))) rel_n = rel_n + 1;
                if (rel_n < 12*NB) begin rel_valid = 1; rel_id = rel_n; rel_n = rel_n + 1; end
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
                  cov_second = 0, cov_reuse = 0, cov_relstick = 0, cov_hit2 = 0;
    integer       mi, mj, mk, f1, f2, bb1, bb2, hit, slot;
    integer       looked = 0, total = 0, rel_n = 0;     // lookups answered and expected; next directed release
    logic         rep_id [0:4*NB-1];                    // stored beforehand for a chunk that arrives
    // bits seen: one-bit differences per bucket; counts 2^k in full buckets, at a hit, reached upwards, left downwards
    logic [255:0] cov_bit [0:1], diff;
    logic [16:0]  cov_full [0:1], cov_hit [0:1], cov_up = 0, cov_down = 0;
    // counts with one zero bit at a hit and at a release; counts 2^k - 1 and 2^k + 1 at a release
    logic [16:0]  cov_zhit = 0, cov_zrel = 0, cov_below = 0, cov_above = 0;
    logic [3:0]   cov_end = 0;                          // hit in the first or last bucket {as second bucket, last}
    logic [15:0]  cov_bup = 0, cov_bdown = 0, cov_bhit [0:3];   // Bloom counters: new value, old value, value at a hit per bank
    function integer single(input integer x); single = (x & (x - 1)) == 0 ? x : 0; endfunction
    logic         known;
    logic [255:0] mf;
    function integer bix(input [255:0] f, input integer bank);
        bix = bank*4*NB + f[64 + 32*bank +: BKT_AW+2];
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
            looked = looked + 1;
            for (mj = 0; mj < 4; mj = mj + 1) begin
                diff = m_fp[4*bb1+mj] ^ mf; if (known && m_ref[4*bb1+mj] != 0 && (diff & (diff - 1)) == 0) cov_bit[0] = cov_bit[0] | diff;
                diff = m_fp[4*bb2+mj] ^ mf; if (known && m_ref[4*bb2+mj] != 0 && (diff & (diff - 1)) == 0) cov_bit[1] = cov_bit[1] | diff;
                if (hit < 0 && f1 + f2 == 0) begin
                    cov_full[0] = cov_full[0] | single(m_ref[4*bb1+mj]); cov_full[1] = cov_full[1] | single(m_ref[4*bb2+mj]);
                end
            end
            if (hit >= 0) begin
                if (hit / 4 == 0 || hit / 4 == NB - 1) cov_end[{hit / 4 != bb1, hit / 4 != 0}] = 1;
                cov_hit[hit / 4 != bb1] = cov_hit[hit / 4 != bb1] | single(m_ref[hit]);
                cov_zhit = cov_zhit | single(65535 - m_ref[hit]);
                if (m_ref[hit] != 65535) cov_up = cov_up | single(m_ref[hit] + 1);
                for (mk = 0; mk < 4; mk = mk + 1) cov_bhit[mk][m_bl[bix(mf, mk)]] = 1;
            end
            if (hit >= 0 && !known) fail("model: false negative", hit, 0);
            s_chunk = s_chunk + 1;
            if (!known) s_neg = s_neg + 1;
            if (hit >= 0) begin
                s_dup = s_dup + 1; if (hit / 4 == bb2 && bb1 != bb2) cov_hit2 = cov_hit2 + 1; s_saved = s_saved + prog[caddr[mi]];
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
                    for (mk = 0; mk < 4; mk = mk + 1) if (m_bl[bix(mf, mk)] != 15) begin
                        m_bl[bix(mf, mk)] = m_bl[bix(mf, mk)] + 1; cov_bup[m_bl[bix(mf, mk)]] = 1;
                    end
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
            if (m_ref[rid] != 0) begin
                cov_zrel = cov_zrel | single(65535 - m_ref[rid]);
                cov_below = cov_below | single(m_ref[rid] + 1); cov_above = cov_above | single(m_ref[rid] - 1);
            end
            if (m_ref[rid] == 0) cov_relbad = cov_relbad + 1;
            else if (m_ref[rid] == 65535) cov_relstick = cov_relstick + 1;
            else begin
                cov_down = cov_down | single(m_ref[rid]); m_ref[rid] = m_ref[rid] - 1;
                if (m_ref[rid] == 0) begin
                    cov_freed = cov_freed + 1;
                    for (mk = 0; mk < 4; mk = mk + 1)
                        if (m_bl[bix(m_fp[rid], mk)] != 15) begin
                            cov_bdown[m_bl[bix(m_fp[rid], mk)]] = 1; m_bl[bix(m_fp[rid], mk)] = m_bl[bix(m_fp[rid], mk)] - 1;
                        end else cov_bstick = cov_bstick + 1;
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

    // ------------------------------------------------------------------ order of service, clearing
    // The bench keeps its own round-robin pointers; it takes from the design only who is waiting and when it is idle.
    function integer after(input integer last, input [LANES-1:0] req);
        begin
            after = -1;
            for (int n = LANES; n > 0; n = n - 1) if (req[(last + n) % LANES]) after = (last + n) % LANES;
        end
    endfunction
    integer x_last = 0, x_lane = -1, o_last = 0, o_put = 0, o_get = 0, n_clr = 0, cov_two = 0, cov_turn = 0, cov_otwo = 0;
    integer o_ord [0:15];
    logic   x_rel = 0, o_busy = 0;                      // the last one served was a release; a packet is being sent
    always @(posedge clk) begin
        if (rst) begin
            x_last = 0; x_lane = -1; x_rel = 0; o_last = 0; o_busy = 0; o_put = 0; o_get = 0; n_clr = 0;
        end else begin
            if (n_clr <= NB) begin
                if ({in_ready, rel_ready} !== (n_clr < NB ? '0 : {(LANES+1){1'b1}})) fail("ready while clearing", {in_ready, rel_ready}, n_clr);
                checks = checks + 1; n_clr = n_clr + 1;
            end
            if (g_d.dut.rs_valid !== 0) begin
                checks = checks + 1;
                if (x_lane < 0 || g_d.dut.rs_valid !== LANES'(1) << x_lane) fail("lane of a lookup answer", g_d.dut.rs_valid, x_lane);
                x_lane = -1;
            end
            if (g_d.dut.u_index.xs == g_d.dut.u_index.X_IDLE) begin
                if (rel_ready !== !(x_rel && g_d.dut.rq_valid != 0)) fail("turn of a release", rel_ready, !rel_ready);
                if (rel_valid && g_d.dut.rq_valid != 0) cov_turn = cov_turn + 1;
                if (rel_valid && !(x_rel && g_d.dut.rq_valid != 0)) x_rel = 1;
                else if (g_d.dut.rq_valid != 0 && g_d.dut.rs_valid == 0) begin
                    if ((g_d.dut.rq_valid & (g_d.dut.rq_valid - 1'b1)) != 0) cov_two = cov_two + 1;
                    x_lane = after(x_last, g_d.dut.rq_valid); x_last = x_lane; x_rel = 0;
                end
            end
            if (!o_busy) begin
                if (g_d.dut.o_req != 0) begin
                    if ((g_d.dut.o_req & (g_d.dut.o_req - 1'b1)) != 0) cov_otwo = cov_otwo + 1;
                    o_last = after(o_last, g_d.dut.o_req); o_ord[o_put % 16] = o_last; o_put = o_put + 1; o_busy = 1;
                end
            end else if ((g_d.dut.o_valid & g_d.dut.o_eop) != 0 && g_d.dut.o_ready) o_busy = 0;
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
                    if (o_get == o_put || p_lane != o_ord[o_get % 16]) fail("order of the packets", p_lane, o_ord[o_get % 16]);
                    o_get = o_get + 1;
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

    // ------------------------------------------------------------------ memories start with known values
    genvar gl;
    generate for (gl = 0; gl < LANES; gl = gl + 1) begin : g_init
        integer n;
        initial begin
            for (n = 0; n < (1 << BUF_AW); n = n + 1) g_d.dut.g_lane[gl].u.bmem[n] = 32'h9e3779b9 * (n + 1);
            for (n = 0; n < 32; n = n + 1) g_d.dut.g_lane[gl].u.wfm[n] = 33'h123456789 * (n + 1);
            for (n = 0; n < 8; n = n + 1) begin
                g_d.dut.g_lane[gl].u.dl_mem[n] = 18'h2a5c3 * (n + 1);
                g_d.dut.g_lane[gl].u.df_mem[n] = {8{32'(32'h9e3779b9 * (n + 1))}};
            end
        end
    end endgenerate
    task dirty(input logic all);                        // all: fingerprints as well, once at the start
        integer n;
        for (n = 0; n < NB; n = n + 1) begin
            `define DD_DIRTY(s) \
                g_d.dut.u_index.g_slot[s].rmem[n] = 16'h5a01 + n; \
                g_d.dut.u_index.g_bloom[s].bmem[n] = 16'h7b31 ^ n; \
                if (all) g_d.dut.u_index.g_slot[s].fmem[n] = {8{32'(32'h9e3779b9 * (4*n + s + 1))}};
            `DD_DIRTY(0) `DD_DIRTY(1) `DD_DIRTY(2) `DD_DIRTY(3)
        end
    endtask
    task check_clear;                                   // after the clearing pass
        integer n;
        logic [63:0] now4;
        for (n = 0; n < NB; n = n + 1) begin
            checks = checks + 2;
            now4 = {g_d.dut.u_index.g_slot[3].rmem[n], g_d.dut.u_index.g_slot[2].rmem[n],
                    g_d.dut.u_index.g_slot[1].rmem[n], g_d.dut.u_index.g_slot[0].rmem[n]};
            if (now4 !== 0) fail("counts after the clearing", now4, 0);
            now4 = {g_d.dut.u_index.g_bloom[3].bmem[n], g_d.dut.u_index.g_bloom[2].bmem[n],
                    g_d.dut.u_index.g_bloom[1].bmem[n], g_d.dut.u_index.g_bloom[0].bmem[n]};
            if (now4 !== 0) fail("Bloom counters after the clearing", now4, 0);
        end
    endtask

    // ------------------------------------------------------------------ scenarios
    integer pc, i, j, k, w, tot, bytes, first_pc, tmax;
    logic   more, lift;
    logic [47:0] st_add;                                // added to all counters in the middle of a scenario
    function [15:0] bl_word(input integer bank, input integer word);
        bl_word = {m_bl[(bank*NB + word)*4+3], m_bl[(bank*NB + word)*4+2], m_bl[(bank*NB + word)*4+1], m_bl[(bank*NB + word)*4]};
    endfunction
    task check_state;                                   // the index memories against the model
        begin
            for (i = 0; i < NB; i = i + 1) begin
                `define DD_STATE(s) \
                    if (g_d.dut.u_index.g_slot[s].rmem[i] !== m_ref[4*i+s]) fail("reference count", g_d.dut.u_index.g_slot[s].rmem[i], m_ref[4*i+s]); \
                    if (m_ref[4*i+s] != 0 && g_d.dut.u_index.g_slot[s].fmem[i] !== m_fp[4*i+s]) fail("stored fingerprint", g_d.dut.u_index.g_slot[s].fmem[i], m_fp[4*i+s]); \
                    if (g_d.dut.u_index.g_bloom[s].bmem[i] !== bl_word(s, i)) fail("Bloom counters", g_d.dut.u_index.g_bloom[s].bmem[i], bl_word(s, i)); \
                    checks = checks + (m_ref[4*i+s] != 0 ? 3 : 2);
                `DD_STATE(0) `DD_STATE(1) `DD_STATE(2) `DD_STATE(3)
            end
        end
    endtask
    logic [LANES-1:0] sha_ev [0:2];                     // SHA-256 of a lane: last round, final addition of a block
    generate if (SMALL) for (gl = 0; gl < LANES; gl = gl + 1) begin : g_ev      // that is not the last one; end of the last block
        assign sha_ev[0][gl] = g_d.dut.g_lane[gl].u.u_sha.a_go && g_d.dut.g_lane[gl].u.u_sha.t == 63 && !g_d.dut.g_lane[gl].u.u_sha.msg_last;
        assign sha_ev[1][gl] = g_d.dut.g_lane[gl].u.u_sha.b_end && !g_d.dut.g_lane[gl].u.u_sha.msg_last;
        assign sha_ev[2][gl] = g_d.dut.g_lane[gl].u.u_sha.fold && g_d.dut.g_lane[gl].u.u_sha.msg_last;
    end endgenerate
    integer cov_sha [0:2], sl;
    function answering(input integer what);             // 0 hit, 1 new chunk, 2 release: answers at the next edge
        case (what)
            0: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_HIT && (g_d.dut.u_index.m1 | g_d.dut.u_index.m2) != 0;
            1: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_NEW;
            default: answering = g_d.dut.u_index.xs == g_d.dut.u_index.X_R5;
        endcase
    endfunction
    // Fingerprints of the chunks to come, with one bit inverted, replace those of the used slots of their two
    // buckets. An entry must stand in one of its own two buckets: the address bits of the bucket can be
    // inverted only for a chunk that has the same bucket in both places.
    integer nb1 = 0, nb2 = 0, nbe = 0, n_twin = 0, n_rep, tb1, tb2, tl, tn, ts, tbit;
    logic   taken [0:4*NB-1];
    logic [255:0] tf, fa, fb, fc, fe [0:2];
    task twin(input integer second);
        for (ts = 0; ts < 4; ts = ts + 1) begin
            slot = 4*(second ? tb2 : tb1) + ts;
            if (m_ref[slot] != 0 && !taken[slot]) begin
                if (tb1 == tb2) begin tbit = nbe % (2*BKT_AW); if (tbit >= BKT_AW) tbit = 32 + tbit - BKT_AW; nbe = nbe + 1; end
                else if (second) begin
                    while (nb2 % 256 >= 32 && nb2 % 256 < 32 + BKT_AW) nb2 = nb2 + 37;
                    tbit = nb2 % 256; nb2 = nb2 + 37;
                end else begin
                    while (nb1 % 256 < BKT_AW) nb1 = nb1 + 37;
                    tbit = nb1 % 256; nb1 = nb1 + 37;
                end
                m_fp[slot] = tf ^ (256'd1 << tbit); taken[slot] = 1; n_twin = n_twin + 1;
                if (near) m_ref[slot] = n_twin % 64 < 48 ? 1 << (n_twin % 16) : 65535 - (1 << (n_twin % 16));
            end
        end
    endtask
    task store_near;
        begin
            for (i = 0; i < 4*NB; i = i + 1) begin taken[i] = 0; rep_id[i] = 0; end
            n_rep = 0;
            if (near) for (tn = 0; tn < n_chk[0]; tn = tn + 1) for (tl = 0; tl < n_chk[1]; tl = tl + 1) begin
                tf = fp_at(caddr[tn]);
                if (tf == fp_at(caddr[4096 + tl])) begin    // sent by both lanes: the chunk itself, in turn in both buckets
                    slot = 4*(n_rep / 16 % 2 ? tf[32 +: BKT_AW] : tf[BKT_AW-1:0]);
                    while (taken[slot] && slot % 4 != 3) slot = slot + 1;
                    if (!taken[slot]) begin
                        m_fp[slot] = tf; m_ref[slot] = n_rep % 64 < 32 ? (2 << (n_rep % 16)) - 1 : 65535 - (1 << (n_rep % 16)); taken[slot] = 1; rep_id[slot] = 1;
                        n_rep = n_rep + 1;
                    end
                end
            end
            for (tl = 0; tl < LANES; tl = tl + 1) for (tn = 0; tn < n_chk[tl]; tn = tn + 1) begin
                tf = fp_at(caddr[tl*4096 + tn]); tb1 = tf[BKT_AW-1:0]; tb2 = tf[32 +: BKT_AW];
                twin(0); twin(1);
            end
        end
    endtask
    event look;
    logic [LANES-1:0] level, uneven;                    // set by the event, of a lane: something left; buffer pointers apart
    generate for (gl = 0; gl < LANES; gl = gl + 1) begin : g_lv
        always @(look) level[gl]  = {g_d.dut.g_lane[gl].u.used, g_d.dut.g_lane[gl].u.dl_n, g_d.dut.g_lane[gl].u.df_n, g_d.dut.g_lane[gl].u.wf_n} !== 0;
        always @(look) uneven[gl] = g_d.dut.g_lane[gl].u.bw !== g_d.dut.g_lane[gl].u.start || g_d.dut.g_lane[gl].u.br !== g_d.dut.g_lane[gl].u.start;
    end endgenerate
    function [47:0] pat(input integer c, input integer inv);
        pat = 48'h9e3779b97f4a >> c ^ 48'hc3a5_0ff0_6996 << c; if (inv != 0) pat = ~pat;
    endfunction
    task start_scenario(input integer clocks);          // called just after a falling edge
        begin
            rst = 1; hold = hold_on;
            if (fill || preset) dirty(0);
            repeat (clocks) @(negedge clk);
            for (i = 0; i < LANES; i = i + 1) begin
                n_gen[i] = 0; d_obj[i] = 0; d_seg[i] = 0; d_left[i] = 0; n_look[i] = 0; n_pkt[i] = 0; p_off[i] = 0;
                n_acc[i] = 0; t_first[i] = 0; t_last[i] = 0;
                next_byte(i);
            end
            for (i = 0; i < 4*NB; i = i + 1) begin m_ref[i] = 0; m_fp[i] = 256'bx; end
            for (i = 0; i < 16*NB; i = i + 1) m_bl[i] = preset ? 14 : near ? 1 + i % 14 : 0;
            for (i = 0; i < 16; i = i + 1) recent[i] = $urandom(seed);
            s_chunk = 0; s_dup = 0; s_noidx = 0; s_neg = 0; s_false = 0; s_saved = 0; rel_open = 0;
            first_in = -1; last_in = -1; looked = 0; total = 0; rel_n = 0;
            for (i = 0; i < LANES; i = i + 1) total = total + n_chk[i];
            in_valid = 0; rel_valid = 0; rst = 0;
            if (fill) begin                                 // 2..4 slots of every bucket in use
                wait (g_d.dut.run); #1 check_clear;
                // default size: only the second bucket has a place for the first chunk of lane 0, a free place for
                // the longest chunk, which comes twice (lane 2), and none for the first chunk of lane 3
                if (DEFAULT) begin fa = fp_at(caddr[0]); fb = fp_at(caddr[2*4096]); fc = fp_at(caddr[3*4096]); end
                // and four chunks whose one bucket is the first or the last: its neighbours and the other bucket are full
                if (DEFAULT && !EXT) begin fe[0] = fp_at(caddr[3*4096+7]); fe[1] = fp_at(caddr[3*4096+11]); fe[2] = fp_at(caddr[3*4096+17]); end
                for (i = 0; i < NB; i = i + 1) begin
                    w = near ? 3 + i % 2 : 2 + $urandom(seed) % 3;
                    if (DEFAULT) begin
                        if (i == fa[BKT_AW-1:0]) w = 4;
                        if (i == fa[32 +: BKT_AW] || i == fb[BKT_AW-1:0]) w = 2;
                        if (i == fc[BKT_AW-1:0] || i == fc[32 +: BKT_AW]) w = 4;
                        if (!EXT) begin
                            if (i == fe[0][32 +: BKT_AW] || i == fe[1][BKT_AW-1:0] || i == fe[2][32 +: BKT_AW]) w = 4;
                            if ($countones(i) == 1 || $countones(i) == BKT_AW - 1) w = 4;
                            if (i == 0 || i == NB - 1) w = 2;
                        end
                    end
                    for (j = 0; j < w; j = j + 1) begin
                        mf = {$urandom(seed), $urandom(seed), $urandom(seed), $urandom(seed),
                              $urandom(seed), $urandom(seed), $urandom(seed), $urandom(seed)};
                        mf[BKT_AW-1:0] = i;
                        m_fp[4*i+j] = mf; m_ref[4*i+j] = 1 + $urandom(seed) % 3;
                    end
                end
                store_near;
                for (i = 0; i < 4*NB; i = i + 1) if (m_ref[i] != 0)
                    for (mk = 0; mk < 4; mk = mk + 1) begin
                        w = bix(m_fp[i], mk); if (m_bl[w] != 15) m_bl[w] = m_bl[w] + 1;
                    end
                for (i = 0; i < NB; i = i + 1) begin
                    `define DD_FILL(s) \
                        g_d.dut.u_index.g_slot[s].rmem[i] = m_ref[4*i+s]; \
                        if (m_ref[4*i+s] != 0) g_d.dut.u_index.g_slot[s].fmem[i] = m_fp[4*i+s]; \
                        g_d.dut.u_index.g_bloom[s].bmem[i] = bl_word(s, i);
                    `DD_FILL(0) `DD_FILL(1) `DD_FILL(2) `DD_FILL(3)
                end
            end
            if (preset) begin                               // after the clearing pass
                wait (g_d.dut.run); #1 check_clear;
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
            more = 1; w = 0; st_add = 0; lift = SMALL && n_scen % 2 == 0;
            while (more && w < 40*bytes + 4000*tot + 2*NB + 10000) begin
                @(negedge clk); w = w + 1; more = 0;
                if (lift && !quiet) begin                   // the carry goes through all 48 bits
                    lift = 0; st_add = 48'h7fff_ffff_fffc;
                    g_d.dut.n_chunk = g_d.dut.n_chunk + st_add; g_d.dut.n_dup   = g_d.dut.n_dup + st_add;
                    g_d.dut.n_noidx = g_d.dut.n_noidx + st_add; g_d.dut.n_neg   = g_d.dut.n_neg + st_add;
                    g_d.dut.n_false = g_d.dut.n_false + st_add; g_d.dut.n_bytes = g_d.dut.n_bytes + st_add;
                    g_d.dut.n_saved = g_d.dut.n_saved + st_add;
                end
                for (i = 0; i < LANES; i = i + 1) if (n_pkt[i] < n_chk[i]) more = 1;
                if (near && rel_n < 12*NB) more = 1;
            end
            for (i = 0; i < LANES; i = i + 1) check("chunks received", n_pkt[i], n_chk[i]);
            rel_rate = 0;
            repeat (60) @(negedge clk);
            check("nothing left", {out_valid, rel_valid, rel_open}, 0);
            for (i = 0; i < LANES; i = i + 1) check("all bytes taken", d_have[i], 0);
            stat_sel = 0; #1 check("stat chunks", stat, st_add + 48'(s_chunk));
            stat_sel = 1; #1 check("stat duplicates", stat, st_add + 48'(s_dup));
            stat_sel = 2; @(negedge clk) check("stat not indexed", stat, st_add + 48'(s_noidx));
            stat_sel = 3; #1 check("stat Bloom negatives", stat, st_add + 48'(s_neg));
            stat_sel = 4; #1 check("stat Bloom false positives", stat, st_add + 48'(s_false));
            stat_sel = 5; @(negedge clk) check("stat bytes", stat, st_add + 48'(bytes));
            stat_sel = 6; #1 check("stat bytes saved", stat, st_add + 48'(s_saved));
            stat_sel = 7; #1 check("stat 7", stat, 0);
            check_state;
            if (!SMALL && gap == 0 && !(EXT && hold_on))    // 65 clocks per 64 bytes and the padding of each chunk
                for (i = 0; i < LANES; i = i + 1) if (t_last[i] - t_first[i] > n_acc[i] + n_acc[i]/64 + 130*n_chk[i])
                    if (!(hold_on && (i == hl || n_chk[i] > 8))) fail("input rate: clocks", t_last[i] - t_first[i], n_acc[i] + n_acc[i]/64 + 130*n_chk[i]);
            check("held output released", hold, 0);
            -> look; #0.1 check("queues and buffers empty", {level, uneven}, 0);
            for (i = 0; i < 2; i = i + 1) begin             // before the next clock edge: each bit of the seven counters is read as 0 and as 1
                g_d.dut.n_chunk = pat(0, i); g_d.dut.n_dup   = pat(1, i); g_d.dut.n_noidx = pat(2, i); g_d.dut.n_neg = pat(3, i);
                g_d.dut.n_false = pat(4, i); g_d.dut.n_bytes = pat(5, i); g_d.dut.n_saved = pat(6, i);
                for (j = 0; j < 8; j = j + 1) begin stat_sel = j; #0.1 check("stat: a pattern", stat, j < 7 ? pat(j, i) : 48'd0); end
            end
            if (!SMALL && tot > 10) $display("  %0s scenario %0d: %0d chunks, %0d duplicates, %0d bytes in, %0d saved, input busy %0d clocks",
                                 FILE, n_scen, s_chunk, s_dup, bytes, s_saved, last_in - first_in + 1);
            $fflush;
            @(negedge clk);
        end
    endtask

    integer fd;
    initial begin
        done = 0; errors = 0; checks = 0;
        for (i = 0; i < 3; i = i + 1) begin cov_rst[i] = 0; cov_sha[i] = 0; end
        for (i = 0; i < 2; i = i + 1) begin cov_bit[i] = 0; cov_full[i] = 0; cov_hit[i] = 0; end
        for (i = 0; i < 4; i = i + 1) cov_bhit[i] = 0;
        for (i = 0; i < 65536; i = i + 1) prog[i] = 0;
        fd = $fopen(FILE, "r"); i = 0;
        if (fd != 0) while (i < 65535 && $fscanf(fd, "%h", prog[i]) == 1) i = i + 1;
        dirty(1);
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
                    hold_on = prog[pc+6][27]; hl = prog[pc+6][30:28]; near = prog[pc+6][31];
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
                        for (tot = 0; tot < (EXT ? 6 : 3); tot = tot + 1) begin
                            repeat (20 + $urandom(seed) % (EXT ? 4000 : 1500)) @(negedge clk);
                            start_scenario(1 + $urandom(seed) % 3);
                        end
                        for (tot = 0; tot < (EXT ? 12 : 6); tot = tot + 1) begin        // in an answering clock
                            repeat ($urandom(seed) % (EXT ? 2000 : 700)) @(negedge clk);
                            for (bytes = 0; bytes < 60000 && !answering(tot % 3); bytes = bytes + 1) @(negedge clk);
                            if (answering(tot % 3)) cov_rst[tot % 3] = cov_rst[tot % 3] + 1;
                            start_scenario(1);
                        end
                        for (tot = 0; tot < (EXT ? 18 : 9); tot = tot + 1) begin        // at the end of a SHA block
                            repeat ($urandom(seed) % 300) @(negedge clk);
                            for (bytes = 0; bytes < 60000 && sha_ev[tot % 3] === 0; bytes = bytes + 1) @(negedge clk);
                            sl = after(tot, sha_ev[tot % 3]);
                            start_scenario(1);
                            for (bytes = 0; bytes < 60000 && sl >= 0 && n_pkt[sl] == 0; bytes = bytes + 1) @(negedge clk);
                            if (sl >= 0 && n_pkt[sl] != 0) cov_sha[tot % 3] = cov_sha[tot % 3] + 1;
                        end
                        // many at random, every 8th while the memories are being cleared
                        if (gap == 0) for (tot = 0; tot < (EXT ? 160 : 80); tot = tot + 1) begin
                            repeat (1 + $urandom(seed) % (tot % 8 == 0 ? NB : EXT ? 600 : 350)) @(negedge clk);
                            start_scenario(1);
                        end
                    end
                    finish_scenario; pc = pc + 1;
                end
            endcase
        end
        check("scenarios", n_scen, SMALL ? 47 : DEFAULT ? 1 : 25);
        $display("%0s: %0d checks, %0d errors; not indexed %0d, Bloom false %0d, freed %0d, slot reused %0d, bad release %0d, second bucket %0d, sticky count %0d (released %0d), sticky Bloom %0d",
                 FILE, checks, errors, cov_noidx, cov_false, cov_freed, cov_reuse, cov_relbad, cov_second, cov_stick, cov_relstick, cov_bstick);
        $display("  hits in the second bucket %0d; more than one lane waiting for a lookup %0d, for the output %0d; release against lookup %0d; full buffer %0d",
                 cov_hit2, cov_two, cov_otwo, cov_turn, cov_hold);
        if (SMALL) $display("  resets while answering: hit %0d, new %0d, release %0d; at the end of a SHA block %0d, %0d, %0d; quiet after %0d resets",
                            cov_rst[0], cov_rst[1], cov_rst[2], cov_sha[0], cov_sha[1], cov_sha[2], cov_quiet);
        if (!SMALL) $display("  one-bit differences met: %0d in the first bucket, %0d in the second; counts %h %h full, %h %h hit, %h up, %h down; Bloom counters %h up, %h down, %h %h %h %h hit; one zero bit %h hit, %h release; release below and above 2^k %h %h",
                             $countones(cov_bit[0]), $countones(cov_bit[1]), cov_full[0], cov_full[1], cov_hit[0], cov_hit[1], cov_up, cov_down, cov_bup, cov_bdown,
                             cov_bhit[0], cov_bhit[1], cov_bhit[2], cov_bhit[3], cov_zhit, cov_zrel, cov_below, cov_above);
        if (!SMALL && !DEFAULT) begin
            check("one-bit differences, first bucket", cov_bit[0], {256{1'b1}});
            check("one-bit differences, second bucket", cov_bit[1], {256{1'b1}});
            check("counts in full buckets", {cov_full[0][15:0], cov_full[1][15:0]}, 32'hffffffff);
            check("counts at a hit", {cov_hit[0][15:0], cov_hit[1][15:0]}, 32'hffffffff);
            check("counts up and down", {cov_up[15:1], cov_down[15:0]}, 31'h7fffffff);
            check("Bloom counters up and down", {cov_bup[15:2], cov_bdown[14:2]}, 27'h7ffffff);
            for (i = 0; i < 4; i = i + 1) check("Bloom counters at a hit", {cov_bhit[i][8], cov_bhit[i][4], cov_bhit[i][2], cov_bhit[i][1]}, 4'hf);
            check("counts with one zero bit, hit and release", {cov_zhit[15:0], cov_zrel[15:0]}, 32'hffffffff);
            check("release next to a power of 2", {cov_below[16:1], cov_above[15:1]}, 31'h7fffffff);
        end
        if (DEFAULT) for (i = 0; i < 8; i = i + 1)
            if (cov_bit[0][32*i +: 32] == 0 || cov_bit[1][32*i +: 32] == 0) fail("one-bit differences at the default size", i, 8);
        if (SMALL && (cov_rst[0] != (EXT ? 8 : 4) || cov_rst[1] != (EXT ? 8 : 4) || cov_rst[2] != (EXT ? 8 : 4) || cov_quiet < (EXT ? 150 : 80))) fail("reset coverage", 0, 1);
        if (SMALL && (cov_sha[0] != (EXT ? 12 : 6) || cov_sha[1] != (EXT ? 12 : 6) || cov_sha[2] != (EXT ? 12 : 6))) fail("reset coverage", 1, 2);
        if (SMALL && (cov_noidx < 50 || cov_false < 50 || cov_freed < 50 || cov_reuse < 50 || cov_relbad < 50 || cov_second < 50
                      || cov_stick < 5 || cov_relstick < 5 || cov_bstick < 5)) fail("coverage", 0, 1);
        if (SMALL && (cov_hit2 < 20 || cov_two < 20 || cov_otwo < 20 || cov_turn < 20)) fail("order coverage", 0, 1);
        if (DEFAULT && !EXT) check("hits in the first and last bucket", cov_end, 4'hf);
        if (DEFAULT && (cov_noidx < 1 || cov_hit2 < 1 || cov_hold != 1 || s_saved < 65536)) fail("default size coverage", 0, 1);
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
    parameter int EXT = 0;
    generate if (EXT) begin : g
        dd_run #(.LANES(4), .BKT_AW(3),  .BUF_AW(8),  .SMALL(1),   .EXT(1), .FILE("ext_small.hex")) u0 (clk && d[0] !== 1'b1, 1'b1, d[0], e[0], n[0]);
        dd_run #(.LANES(2), .BKT_AW(8),  .BUF_AW(14), .EXT(1), .FILE("ext_wide.hex")) u1 (clk && d[1] !== 1'b1, 1'b1, d[1], e[1], n[1]);
        dd_run #(.LANES(4), .BKT_AW(16), .BUF_AW(15), .DEFAULT(1), .EXT(1), .FILE("ext_full.hex")) u2 (clk && d[2] !== 1'b1, 1'b1, d[2], e[2], n[2]);
    end else begin : g
        dd_run #(.LANES(4), .BKT_AW(3),  .BUF_AW(8),  .SMALL(1),   .EXT(0), .FILE("small.hex")) u0 (clk && d[0] !== 1'b1, 1'b1, d[0], e[0], n[0]);
        dd_run #(.LANES(2), .BKT_AW(8),  .BUF_AW(14), .EXT(0), .FILE("wide.hex")) u1 (clk && d[1] !== 1'b1, 1'b1, d[1], e[1], n[1]);
        dd_run #(.LANES(4), .BKT_AW(16), .BUF_AW(15), .DEFAULT(1), .EXT(0), .FILE("full.hex")) u2 (clk && d[2] !== 1'b1, 1'b1, d[2], e[2], n[2]);
    end endgenerate
    localparam int NMIN = EXT ? 50000 : 20000;
    initial begin
        wait (&d === 1'b1);
        if (e[0] + e[1] + e[2] == 0 && n[0] > NMIN && n[1] > NMIN && n[2] > NMIN) $display("PASS (%0d checks)", n[0] + n[1] + n[2]);
        else $display("FAIL: %0d errors", e[0] + e[1] + e[2]);
        $finish;
    end
    initial begin #2000000000; $display("FAIL: timeout"); $finish; end
endmodule
