// Self-checking TB for frame_sync4k (full 3840x2160 frames). Each input pixel encodes its frame
// id and position, so every output pixel identifies which input frame it came from.
// Phase A: input at full rate, output at 3/4 rate (frames must be dropped; first output frame
// is black). Phase B: an aborted (short) input frame, then input at 1/2 rate and output at full
// rate (frames must be repeated). A policy-level model (newest complete frame latched at each
// output frame start, short frames discarded) predicts every output pixel -- which also proves
// tear-free output -- and the dropped / repeated counters.
`timescale 1ns/1ps
module tb_frame_sync4k;
    localparam W = 3840, H = 2160, NPIX = W * H;
    reg clk = 0, rst = 1, in_valid = 0, in_sof = 0, out_req = 0; reg [29:0] in_pix = 0;
    wire out_valid, out_sof; wire [29:0] out_pix; wire [15:0] dropped, repeated;
    always #5 clk = ~clk;
    frame_sync4k dut(.clk(clk), .rst(rst), .in_valid(in_valid), .in_sof(in_sof), .in_pix(in_pix), .out_req(out_req),
                     .out_valid(out_valid), .out_sof(out_sof), .out_pix(out_pix), .dropped(dropped), .repeated(repeated));

    function [29:0] mk(input integer fid, input integer idx);
        mk = {fid[6:0], idx[22:0]} ^ 30'h15A5C3E7;
    endfunction

    integer gfid = 0, gidx = 0, cur_fid, phase, cyc, abort_at;
    integer latest = -1, have = 0, fresh = 0, wfid = -1, widx = 0, wact = 0;
    integer shown = -1, ridx = 0, mdrop = 0, mrep = 0, errors = 0, nchk = 0, nblack = 0;
    integer ev = 0, ep_valid = 0, ep_sof = 0; reg [29:0] ep_pix;
    integer rstart, rs_have, wdone, ofr = 0, ifr = 0;
    reg [7:0] shown_set [0:127];

    task step;
        begin
            @(posedge clk); #1;
            // model of this edge: reader (pre-update state), then writer
            rstart = out_req && ridx == 0; rs_have = rstart && have;
            if (rstart) begin
                if (have && !fresh) mrep = mrep + 1;
                shown = have ? latest : -1;
                if (shown >= 0) shown_set[shown] = 1;
                ofr = ofr + 1;
            end
            ep_valid = out_req; ep_sof = rstart;
            if (out_req) begin
                ep_pix = (shown < 0) ? 30'd0 : mk(shown, ridx);
                if (shown < 0) nblack = nblack + 1;
                ridx = (ridx == NPIX - 1) ? 0 : ridx + 1;
            end
            // check the output produced for this edge's request
            if (out_valid !== ep_valid[0] || (ep_valid && (out_pix !== ep_pix || out_sof !== ep_sof[0]))) begin
                errors = errors + 1;
                if (errors < 10) $display("cyc %0d: out v%b s%b %h exp v%0d s%0d %h", cyc, out_valid, out_sof, out_pix, ep_valid, ep_sof, ep_pix);
            end
            if (ep_valid) nchk = nchk + 1;
            wdone = 0;
            if (in_valid && in_sof) begin wfid = cur_fid; widx = 0; wact = 1; end
            if (in_valid && wact) begin
                widx = widx + 1;
                if (widx == NPIX) begin wdone = 1; wact = 0; end
            end
            if (wdone) begin
                if (fresh && !rs_have) mdrop = mdrop + 1;
                latest = wfid; have = 1; fresh = 1; ifr = ifr + 1;
            end else if (rs_have) fresh = 0;
        end
    endtask

    task drive(input integer iv, input integer oq);
        begin
            @(negedge clk);
            in_valid = iv; out_req = oq; in_sof = 0;
            if (iv) begin
                in_sof = (gidx == 0); in_pix = mk(gfid, gidx); cur_fid = gfid;
                gidx = gidx + 1;
                if (gidx == NPIX || gidx == abort_at) begin gidx = 0; gfid = gfid + 1; abort_at = -1; end
            end
            step;
        end
    endtask

    initial begin
        abort_at = -1;
        for (cyc = 0; cyc < 128; cyc = cyc + 1) shown_set[cyc] = 0;
        repeat (3) @(negedge clk); rst = 0;
        // phase A: in 1 px/cycle, out 3/4 px/cycle, 3 output frames
        for (cyc = 0; cyc < 3 * NPIX * 4 / 3; cyc = cyc + 1) drive(1, cyc % 4 != 3);
        $display("phase A: %0d output frames, %0d input frames done, dropped %0d (model %0d)", ofr, ifr, dropped, mdrop);
        // phase B: abort the current input frame after 5000 more pixels, then in 1/2, out full
        abort_at = gidx + 5000;
        for (cyc = 0; cyc < 4 * NPIX; cyc = cyc + 1) drive(cyc % 2 == 0, 1);
        @(negedge clk); in_valid = 0; out_req = 0; step; step;
        $display("phase B: %0d output frames, %0d input frames done, repeated %0d (model %0d), %0d black px", ofr, ifr, repeated, mrep, nblack);
        if (errors == 0 && dropped == mdrop && repeated == mrep && mdrop > 0 && mrep > 0 && nblack == NPIX && nchk > 0)
            $display("PASS (%0d pixels checked, %0d dropped, %0d repeated)", nchk, mdrop, mrep);
        else $display("FAIL %0d errors, dropped %0d/%0d repeated %0d/%0d", errors, dropped, mdrop, repeated, mrep);
        $finish;
    end
endmodule
