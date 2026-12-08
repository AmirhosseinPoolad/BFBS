// Triple-buffered video frame synchronizer / frame-rate converter for 4K UHD (3840x2160),
// 30-bit RGB (10 bits per component). The input stream writes whole frames into one of three
// frame buffers; the output stream reads, at its own pace, the newest *complete* frame that is
// latched at the start of every output frame -- tear-free, the writer never blocks (frames are
// dropped when the output is slower, repeated when it is faster). An input frame cut short by a
// new in_sof is discarded. Buffer roles (write / latest complete / read) rotate with the
// classic triple-buffer rule: next write buffer = the one that is neither latest nor being read.
// Before the first complete frame the output is black. Counters: dropped and repeated frames.
module frame_sync4k #(
    parameter W  = 3840,
    parameter H  = 2160,
    parameter PW = 30,
    parameter AW = 23
) (
    input  wire          clk,
    input  wire          rst,
    // input video
    input  wire          in_valid,
    input  wire          in_sof,          // with the first pixel of a frame
    input  wire [PW-1:0] in_pix,
    // output video (pixel requested by out_req appears on the next cycle)
    input  wire          out_req,
    output reg           out_valid,
    output reg           out_sof,
    output reg  [PW-1:0] out_pix,
    output reg  [15:0]   dropped,
    output reg  [15:0]   repeated
);
    localparam NPIX = W * H;
    reg [PW-1:0] fb0 [0:NPIX-1];
    reg [PW-1:0] fb1 [0:NPIX-1];
    reg [PW-1:0] fb2 [0:NPIX-1];

    reg [1:0]    wbuf, latest, rbuf;
    reg          have, fresh, rhave;
    reg [AW-1:0] wcnt, rcnt;
    reg          wactive;

    // write side
    wire [AW-1:0] waddr = in_sof ? {AW{1'b0}} : wcnt;
    wire          wen   = in_valid && (in_sof || wactive);
    wire          wdone = wen && waddr == NPIX - 1;
    always @(posedge clk) begin
        if (wen && wbuf == 2'd0) fb0[waddr] <= in_pix;
        if (wen && wbuf == 2'd1) fb1[waddr] <= in_pix;
        if (wen && wbuf == 2'd2) fb2[waddr] <= in_pix;
    end

    // read side
    wire rstart = out_req && rcnt == 0;
    reg [PW-1:0] q0, q1, q2;
    always @(posedge clk) if (out_req) begin
        q0 <= fb0[rcnt]; q1 <= fb1[rcnt]; q2 <= fb2[rcnt];
    end

    // buffer rotation
    wire [1:0] rbuf_n = (rstart && have) ? latest : rbuf;
    always @(posedge clk) begin
        if (rst) begin
            wbuf <= 2'd0; latest <= 2'd1; rbuf <= 2'd2; have <= 1'b0; fresh <= 1'b0; rhave <= 1'b0;
            wcnt <= 0; rcnt <= 0; wactive <= 1'b0; dropped <= 0; repeated <= 0;
        end else begin
            if (wen) begin
                wcnt    <= wdone ? {AW{1'b0}} : waddr + 1'b1;
                wactive <= !wdone;
            end
            if (wdone) begin
                latest <= wbuf;
                wbuf   <= 2'd3 - wbuf - rbuf_n;
                have   <= 1'b1;
                fresh  <= 1'b1;
                if (fresh && !(rstart && have)) dropped <= dropped + 1'b1;
            end else if (rstart && have) fresh <= 1'b0;
            if (rstart) begin
                rbuf  <= rbuf_n;
                rhave <= have;
                if (have && !fresh) repeated <= repeated + 1'b1;
            end
            if (out_req) rcnt <= (rcnt == NPIX - 1) ? {AW{1'b0}} : rcnt + 1'b1;
        end
    end

    // output (rbuf / rhave are those of the frame the requested pixel belongs to)
    reg [1:0] rsel; reg rh;
    always @(posedge clk) begin
        out_valid <= out_req && !rst;
        out_sof   <= rstart;
        rsel <= rbuf_n; rh <= rstart ? have : rhave;
    end
    always @(*) begin
        out_pix = !rh ? {PW{1'b0}} : (rsel == 2'd0) ? q0 : (rsel == 2'd1) ? q1 : q2;
    end
endmodule
