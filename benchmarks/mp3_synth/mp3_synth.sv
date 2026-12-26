// mp3_synth: synthesis back end of an MPEG-1 Layer III (MP3) decoder for many channels, time-shared.
//
// Takes the 576 spectral values of one granule of one channel, after requantisation, stereo processing and reordering, and
// returns 576 PCM samples: alias reduction, inverse MDCT with window switching and overlap-add, frequency inversion, and the
// 32-band polyphase synthesis filter bank (ISO/IEC 11172-3, 2.4.3.4). Bit stream, Huffman decoding, requantisation, stereo
// processing and reordering are not part of it.
//
// Interface (synchronous, active-high reset)
//   in_valid/in_ready   one spectral value per beat, 576 beats per granule, no marker: beats are counted from reset.
//     in_data           value k = 18 * subband + line, 24-bit signed with 22 fraction bits. In subbands with short blocks
//                       line = 3 * frequency + window.
//     with beat 0 of a granule, ignored in the others:
//     in_chan           channel, below CHANNELS; granules of different channels may come in any order
//     in_type           block type: 0 normal, 1 start, 2 three short blocks, 3 stop
//     in_mixed          mixed block: subbands 0 and 1 are transformed as type 0. With type 2 only the boundary between these two
//                       subbands gets alias reduction; type 2 without in_mixed gets none, all others get all 31.
//     in_restart        forget the past of the channel (overlap and filter bank) before this granule. The first granule of a
//                       channel after reset always does that.
//   out_valid/out_ready one sample per beat, granules in input order; the outputs hold while out_ready is low:
//     out_chan, out_data  24-bit signed with 23 fraction bits, limited (full scale of 16-bit PCM is the range -1 .. 1)
//     out_last          sample 575 of the granule
//   Beats offered while rst is high are lost.
//
// Timing: one granule every 5376 clocks (32 subbands of 168 clocks), so 128 channels at 48 kHz need 57 MHz. One sample every
// 8 clocks; the first one comes 5983 clocks after the last value of a granule was taken, when nothing is waiting.
// Up to six granules are inside: two input pages, three subbands under way that may belong to two granules, two pages between
// the transform and the filter bank.
//
// How it works: transform and filter bank are sums of products in the form in which the standard writes them, with
// the symmetries of the cosine used. No fast algorithm, so every memory is read in a plain order.
//   subband slot (168 clocks): fetch and alias reduction of subband s+1 | 18 sums of 18 products, two per clock, of subband s |
//                              window and overlap-add of subband s-1
//   filter bank slot (256 clocks): 32 cosine sums of time slot t+1, two products per clock after folding | 32 output samples of
//                              time slot t, 16 products each
//   The filter bank keeps the last 16 vectors of cosine sums of a channel. The new vector overwrites the oldest one while
//   that is still being read: entry n of it is needed last for sample 16 + n, and is computed in step 16 + n.
//
// Number formats (bits / fraction bits): after alias reduction 25/22; inverse MDCT 27/21 (its sum cannot reach the limits); stored
// overlap 26/20; subband samples 26/21, limited to -16 .. 16; cosine sums 24/19, limited to -16 .. 16. Coefficients have
// 18 bits; the synthesis window is the table of the standard, which has 16 fraction bits. Rounding is to nearest, ties up.
//
// Parameter: CHANNELS >= 2.

package mp3_pkg;
    // cos(pi * (2a+1) / 72), 17 fraction bits
    localparam logic [18*18-1:0] C72_T = {
        18'd130947, 18'd129951, 18'd127965, 18'd125006, 18'd121095, 18'd116262, 18'd110545, 18'd103986, 18'd96636,
        18'd88551, 18'd79792, 18'd70425, 18'd60522, 18'd50159, 18'd39414, 18'd28369, 18'd17108, 18'd5717};
    // cos(pi * a / 64), 17 fraction bits, 1 replaced by the largest number below
    localparam logic [33*18-1:0] C64_T = {
        18'd131071, 18'd130914, 18'd130441, 18'd129653, 18'd128553, 18'd127144, 18'd125428, 18'd123410, 18'd121095,
        18'd118488, 18'd115595, 18'd112424, 18'd108982, 18'd105278, 18'd101320, 18'd97118, 18'd92682, 18'd88023,
        18'd83151, 18'd78079, 18'd72820, 18'd67384, 18'd61787, 18'd56041, 18'd50159, 18'd44157, 18'd38048,
        18'd31848, 18'd25571, 18'd19232, 18'd12847, 18'd6431, 18'd0};
    // synthesis window D[0] .. D[256] of the standard, 16 fraction bits
    localparam logic [257*18-1:0] DW_T = {
        18'd0, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd2, -18'sd2, -18'sd2, -18'sd2, -18'sd3,
        -18'sd3, -18'sd4, -18'sd4, -18'sd5, -18'sd5, -18'sd6, -18'sd7, -18'sd7, -18'sd8, -18'sd9, -18'sd10, -18'sd11,
        -18'sd13, -18'sd14, -18'sd16, -18'sd17, -18'sd19, -18'sd21, -18'sd24, -18'sd26, -18'sd29, -18'sd31, -18'sd35, -18'sd38,
        -18'sd41, -18'sd45, -18'sd49, -18'sd53, -18'sd58, -18'sd63, -18'sd68, -18'sd73, -18'sd79, -18'sd85, -18'sd91, -18'sd97,
        -18'sd104, -18'sd111, -18'sd117, -18'sd125, -18'sd132, -18'sd139, -18'sd147, -18'sd154, -18'sd161, -18'sd169, -18'sd176, -18'sd183,
        -18'sd190, -18'sd196, -18'sd202, -18'sd208, 18'd213, 18'd218, 18'd222, 18'd225, 18'd227, 18'd228, 18'd228, 18'd227,
        18'd224, 18'd221, 18'd215, 18'd208, 18'd200, 18'd189, 18'd177, 18'd163, 18'd146, 18'd127, 18'd106, 18'd83,
        18'd57, 18'd29, -18'sd2, -18'sd36, -18'sd72, -18'sd111, -18'sd153, -18'sd197, -18'sd244, -18'sd294, -18'sd347, -18'sd401,
        -18'sd459, -18'sd519, -18'sd581, -18'sd645, -18'sd711, -18'sd779, -18'sd848, -18'sd919, -18'sd991, -18'sd1064, -18'sd1137, -18'sd1210,
        -18'sd1283, -18'sd1356, -18'sd1428, -18'sd1498, -18'sd1567, -18'sd1634, -18'sd1698, -18'sd1759, -18'sd1817, -18'sd1870, -18'sd1919, -18'sd1962,
        -18'sd2001, -18'sd2032, -18'sd2057, -18'sd2075, -18'sd2085, -18'sd2087, -18'sd2080, -18'sd2063, 18'd2037, 18'd2000, 18'd1952, 18'd1893,
        18'd1822, 18'd1739, 18'd1644, 18'd1535, 18'd1414, 18'd1280, 18'd1131, 18'd970, 18'd794, 18'd605, 18'd402, 18'd185,
        -18'sd45, -18'sd288, -18'sd545, -18'sd814, -18'sd1095, -18'sd1388, -18'sd1692, -18'sd2006, -18'sd2330, -18'sd2663, -18'sd3004, -18'sd3351,
        -18'sd3705, -18'sd4063, -18'sd4425, -18'sd4788, -18'sd5153, -18'sd5517, -18'sd5879, -18'sd6237, -18'sd6589, -18'sd6935, -18'sd7271, -18'sd7597,
        -18'sd7910, -18'sd8209, -18'sd8491, -18'sd8755, -18'sd8998, -18'sd9219, -18'sd9416, -18'sd9585, -18'sd9727, -18'sd9838, -18'sd9916, -18'sd9959,
        -18'sd9966, -18'sd9935, -18'sd9863, -18'sd9750, -18'sd9592, -18'sd9389, -18'sd9139, -18'sd8840, -18'sd8492, -18'sd8092, -18'sd7640, -18'sd7134,
        18'd6574, 18'd5959, 18'd5288, 18'd4561, 18'd3776, 18'd2935, 18'd2037, 18'd1082, 18'd70, -18'sd998, -18'sd2122, -18'sd3300,
        -18'sd4533, -18'sd5818, -18'sd7154, -18'sd8540, -18'sd9975, -18'sd11455, -18'sd12980, -18'sd14548, -18'sd16155, -18'sd17799, -18'sd19478, -18'sd21189,
        -18'sd22929, -18'sd24694, -18'sd26482, -18'sd28289, -18'sd30112, -18'sd31947, -18'sd33791, -18'sd35640, -18'sd37489, -18'sd39336, -18'sd41176, -18'sd43006,
        -18'sd44821, -18'sd46617, -18'sd48390, -18'sd50137, -18'sd51853, -18'sd53534, -18'sd55178, -18'sd56778, -18'sd58333, -18'sd59838, -18'sd61289, -18'sd62684,
        -18'sd64019, -18'sd65290, -18'sd66494, -18'sd67629, -18'sd68692, -18'sd69679, -18'sd70590, -18'sd71420, -18'sd72169, -18'sd72835, -18'sd73415, -18'sd73908,
        -18'sd74313, -18'sd74630, -18'sd74856, -18'sd74992, 18'd75038};
    // entry i, counted from the first one in the text
    function automatic logic [17:0] c72(input int i); c72 = C72_T[18*(17-i)  +: 18]; endfunction
    function automatic logic [17:0] c64(input int i); c64 = C64_T[18*(32-i)  +: 18]; endfunction
    function automatic logic [17:0] dw (input int i); dw  = DW_T [18*(256-i) +: 18]; endfunction
endpackage

// memory with one write and one clocked read port; reading an address in the clock it is written gives the old word
module mp3_ram #(parameter int D = 64, W = 16) (
    input  logic                 clk, we, re,
    input  logic [$clog2(D)-1:0] wa, ra,
    input  logic [W-1:0]         wd,
    output logic [W-1:0]         rd
);
    logic [W-1:0] mem [0:D-1];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) rd <= mem[ra];
    end
endmodule

// cos(pi * (2a+1) / 72) for a = 0 .. 71
module mp3_cos72 import mp3_pkg::*; (input logic clk, input logic [6:0] a, output logic signed [17:0] y);
    logic [17:0] rom [0:127];
    initial for (int i = 0; i < 128; i++)
        rom[i] = i < 18 ? c72(i) : i < 36 ? -c72(35-i) : i < 54 ? -c72(i-36) : i < 72 ? c72(71-i) : 18'd0;
    always_ff @(posedge clk) y <= rom[a];
endmodule

// cos(pi * a / 64) for a = 0 .. 127
module mp3_cos64 import mp3_pkg::*; (input logic clk, re, input logic [6:0] a, output logic signed [17:0] y);
    logic [17:0] rom [0:127];
    initial for (int i = 0; i < 128; i++)
        rom[i] = i <= 32 ? c64(i) : i <= 64 ? -c64(64-i) : i <= 96 ? -c64(i-64) : c64(128-i);
    always_ff @(posedge clk) if (re) y <= rom[a];
endmodule

// windows of the inverse MDCT, unsigned with 17 fraction bits: entry i of type t at {t, i}, 36 entries (type 2: 12)
module mp3_window import mp3_pkg::*; (input logic clk, input logic [7:0] a, output logic [17:0] y);
    logic [17:0] rom [0:255];
    function automatic logic [17:0] w36(input int i);       // sin(pi / 72 * (2i+1)), i below 36
        w36 = i < 18 ? c72(17-i) : c72(i-18);
    endfunction
    function automatic logic [17:0] w12(input int i);       // sin(pi / 24 * (2i+1)), i below 12
        w12 = w36(3 * i + 1);
    endfunction
    localparam logic [17:0] ONE = 18'h20000;
    initial for (int i = 0; i < 64; i++) begin
        rom[i]       = i < 36 ? w36(i) : 18'd0;
        rom[64 + i]  = i < 18 ? w36(i) : i < 24 ? ONE : i < 30 ? w12(i - 18) : 18'd0;
        rom[128 + i] = i < 12 ? w12(i) : 18'd0;
        rom[192 + i] = i < 6 ? 18'd0 : i < 12 ? w12(i - 6) : i < 18 ? ONE : i < 36 ? w36(i) : 18'd0;
    end
    always_ff @(posedge clk) y <= rom[a];
endmodule

// factors of the alias reduction, 17 fraction bits, at {on, up, partner, i}: cs = 1/sqrt(1+c^2) for the value itself, +-|c|*cs for
// its partner, positive when that is in the subband above; 1 and 0 when the reduction is off
module mp3_alias (input logic clk, input logic [5:0] a, output logic signed [18:0] y);
    logic [18:0] rom [0:63];
    initial begin
        for (int i = 0; i < 32; i++) rom[i] = i % 16 < 8 ? 19'h20000 : 19'd0;
        for (int i = 32; i < 64; i += 16) begin
            rom[i]     = 19'd112393; rom[i + 8]  = i == 32 ? -19'd67436 : 19'd67436;    // c = -0.6
            rom[i + 1] = 19'd115572; rom[i + 9]  = i == 32 ? -19'd61831 : 19'd61831;    //     -0.535
            rom[i + 2] = 19'd124470; rom[i + 10] = i == 32 ? -19'd41075 : 19'd41075;    //     -0.33
            rom[i + 3] = 19'd128885; rom[i + 11] = i == 32 ? -19'd23844 : 19'd23844;    //     -0.185
            rom[i + 4] = 19'd130485; rom[i + 12] = i == 32 ? -19'd12396 : 19'd12396;    //     -0.095
            rom[i + 5] = 19'd130962; rom[i + 13] = i == 32 ? -19'd5369  : 19'd5369;     //     -0.041
            rom[i + 6] = 19'd131059; rom[i + 14] = i == 32 ? -19'd1861  : 19'd1861;     //     -0.0142
            rom[i + 7] = 19'd131071; rom[i + 15] = i == 32 ? -19'd485   : 19'd485;      //     -0.0037
        end
    end
    always_ff @(posedge clk) y <= rom[a];
endmodule

// half of the synthesis window: D[64 * a[7:5] + 32 * H + a[4:0]]
module mp3_dwin import mp3_pkg::*; #(parameter int H = 0) (input logic clk, re, input logic [7:0] a, output logic signed [17:0] y);
    logic [17:0] rom [0:255];
    function automatic logic [17:0] d(input int i);         // D[512-i] = -D[i], but D[512-i] = D[i] where 64 divides i
        d = i <= 256 ? dw(i) : i % 64 == 0 ? dw(512-i) : -dw(512-i);
    endfunction
    initial for (int i = 0; i < 256; i++) rom[i] = d(64 * (i / 32) + 32 * H + i % 32);
    always_ff @(posedge clk) if (re) y <= rom[a];
endmodule

// ---------------------------------------------------------------------------------------------
module mp3_synth #(
    parameter int CHANNELS = 128
) (
    input  logic                        clk,
    input  logic                        rst,
    input  logic                        in_valid,
    output logic                        in_ready,
    input  logic [23:0]                 in_data,
    input  logic [$clog2(CHANNELS)-1:0] in_chan,
    input  logic [1:0]                  in_type,
    input  logic                        in_mixed,
    input  logic                        in_restart,
    output logic                        out_valid,
    input  logic                        out_ready,
    output logic [$clog2(CHANNELS)-1:0] out_chan,
    output logic [23:0]                 out_data,
    output logic                        out_last
);
    localparam int CW = $clog2(CHANNELS), OW = $clog2(CHANNELS * 576);
    localparam int SLOT = 168;                      // clocks per subband

    typedef struct packed {
        logic [CW-1:0] chan;
        logic [1:0]    btype;
        logic          mixed, restart;
    } info_t;

    // ------------------------------------------------------------------ input pages
    logic [1:0]          full;                      // page holds a complete granule
    logic                wpage, fpage;              // page being written, page being transformed
    logic [9:0]          wcnt;
    logic [CHANNELS-1:0] seen;                      // channel used since reset
    info_t [1:0]         pinfo;
    logic                fdone;                     // last read of the page in fpage is over
    assign in_ready = !full[wpage];
    wire  take = in_valid && in_ready;
    always_ff @(posedge clk) begin
        if (fdone) begin full[fpage] <= 1'b0; fpage <= !fpage; end
        if (take) begin
            wcnt <= wcnt + 1'b1;
            if (wcnt == '0) begin
                pinfo[wpage] <= {in_chan, in_type, in_mixed, in_restart || !seen[in_chan]};
                seen[in_chan] <= 1'b1;
            end
            if (wcnt == 10'd575) begin wcnt <= '0; full[wpage] <= 1'b1; wpage <= !wpage; end
        end
        if (rst) begin full <= '0; wpage <= 1'b0; fpage <= 1'b0; wcnt <= '0; seen <= '0; end
    end

    // ------------------------------------------------------------------ subband slots
    logic [7:0]  c;                                 // clock of the slot; waits at SLOT-1
    logic        fv, tv, wv;                        // a subband in fetch, transform, window
    logic [4:0]  fsb, tsb, wsb;
    info_t       fi, ti, wi;
    logic        lpage;                             // page of the small buffers written in this slot
    logic [1:0]  hfull;                             // pages between transform and filter bank
    logic        hwpage, hrpage, hdone;
    info_t [1:0] hinfo;
    wire  slot_end = (c == 8'(SLOT - 1));
    wire  blocked  = tv && tsb == '0 && hfull[hwpage];
    wire  more     = fv && fsb != 5'd31;
    wire  fnext    = more || full[fpage];
    wire  adv      = slot_end && !blocked;
    assign fdone   = fv && fsb == 5'd31 && c == 8'(SLOT - 2);
    always_ff @(posedge clk) begin
        if (!slot_end) c <= c + 1'b1;
        if (adv) begin
            if (fnext || fv || tv) c <= '0;
            fv <= fnext; tv <= fv; wv <= tv;
            fsb <= more ? fsb + 1'b1 : '0;
            if (!more) fi <= pinfo[fpage];
            tsb <= fsb; ti <= fi; wsb <= tsb; wi <= ti;
            lpage <= !lpage;
        end
        if (hdone) hfull[hrpage] <= 1'b0;
        if (wv && wsb == 5'd31 && c == 8'(SLOT - 2)) begin
            hfull[hwpage] <= 1'b1; hinfo[hwpage] <= wi; hwpage <= !hwpage;
        end
        if (rst) begin c <= 8'(SLOT - 1); fv <= 1'b0; tv <= 1'b0; wv <= 1'b0; hfull <= '0; hwpage <= 1'b0; lpage <= 1'b0; end
    end

    // ------------------------------------------------------------------ fetch and alias reduction, two clocks per value
    // value k of the subband is k * cs +- partner * |ca|; the partner mirrors k at the nearer end of the subband
    wire  [4:0]  k0   = c[5:1];
    wire         f0   = fv && c < 8'd36;
    wire         up0  = k0 > 5'd8;                              // partner in the subband above
    wire  [4:0]  i0   = up0 ? 5'd17 - k0 : k0;                  // distance from the end
    wire         al0  = i0 < 5'd8 && (up0 ? fsb != 5'd31 : fsb != '0) &&
                        (fi.btype != 2'd2 || (fi.mixed && fsb == (up0 ? 5'd0 : 5'd1)));
    wire  [9:0]  b0   = {1'b0, fsb, 4'd0} + {4'd0, fsb, 1'b0};  // 18 * subband
    wire  [9:0]  ia0  = !c[0] || !al0 ? b0 + 10'(k0) : up0 ? b0 + 10'd35 - 10'(k0) : b0 - 10'd1 - 10'(k0);
    logic [23:0]        x1;
    logic signed [18:0] ac1;
    logic signed [42:0] ap2, as3;
    logic signed [43:0] asum;
    logic [2:1]         fvd, fph;
    logic [2:1][4:0]    fk;
    logic               fw3;
    logic [4:0]         fk3;
    mp3_ram #(.D(2048), .W(24)) u_in (.clk, .we(take), .wa({wpage, wcnt}), .wd(in_data), .re(1'b1), .ra({fpage, ia0}), .rd(x1));
    mp3_alias u_al (.clk, .a({al0, up0, c[0], i0[2:0]}), .y(ac1));
    always_ff @(posedge clk) begin
        ap2 <= $signed(x1) * ac1;
        if (!fph[2]) as3 <= ap2;
        fvd <= {fvd[1], f0}; fph <= {fph[1], c[0]}; fk <= {fk[1], k0};
        if (rst) fvd <= '0;
    end
    assign asum = 44'(as3) + 44'(ap2) + 44'sd65536;
    logic [24:0] xa3;
    always_ff @(posedge clk) begin
        xa3 <= asum[41:17]; fk3 <= fk[2]; fw3 <= fvd[2] && fph[2] && !rst;
    end

    // ------------------------------------------------------------------ transform: u[m] = sum over k of x[k] * cos(pi / 4N * (2m+1) * (2k+1)),
    // N = 18, or three times N = 6. Lanes 0 and 1 take the even and the odd k. Even and odd lines are in separate buffers.
    wire         tsh  = ti.btype == 2'd2 && !(ti.mixed && tsb < 5'd2);
    logic        tact;
    logic [4:0]  tm;
    logic [3:0]  tj;
    logic [1:0]  tw;
    wire         tj_l = tj == (tsh ? 4'd2 : 4'd8);
    wire         tm_l = tm == (tsh ? 5'd5 : 5'd17);
    wire  [4:0]  l0   = tsh ? {1'b0, tj[1:0], 2'b00} + {2'b00, tj[1:0], 1'b0} + 5'(tw) : {tj, 1'b0};   // lines read by the two lanes
    wire  [4:0]  l1   = l0 + (tsh ? 5'd3 : 5'd1);
    // the angle (2a+1) * pi / 72, a modulo 72
    logic [1:0][6:0] ang, ang_q;
    logic [6:0]      stp;
    wire  [6:0]      m3 = 7'(tm) + {1'b0, tm, 1'b0} + 7'd1;
    function automatic logic [6:0] mod72(input logic [7:0] a);
        mod72 = a >= 8'd72 ? 7'(a - 8'd72) : a[6:0];
    endfunction
    always_comb begin
        // first values m and 3m+1, step 4m+2; in short blocks 3m+1, 9m+4 and 12m+6
        stp    = tsh ? {1'b0, tm[2:0], 3'd0} + {2'd0, tm[2:0], 2'd0} + 7'd6 : {tm, 2'b10};
        ang[0] = tj != '0 ? ang_q[0] : tsh ? m3 : 7'(tm);
        ang[1] = tj != '0 ? ang_q[1] : tsh ? {1'b0, tm[2:0], 3'd0} + 7'(tm) + 7'd4 : m3;
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 2; i++) ang_q[i] <= mod72({1'b0, ang[i]} + {1'b0, stp});
        if (tact) begin
            tj <= tj_l ? '0 : tj + 1'b1;
            if (tj_l) begin
                tm <= tm_l ? '0 : tm + 1'b1;
                if (tm_l) begin
                    tw <= tw + 1'b1;
                    if (!tsh || tw == 2'd2) tact <= 1'b0;
                end
            end
        end
        if (adv) begin tact <= fv; tj <= '0; tm <= '0; tw <= '0; end
        if (rst) tact <= 1'b0;
    end
    logic [1:0][24:0]          xq1;                             // even, odd line
    logic                      tsw1;
    logic signed [1:0][17:0]   cq1, cq2;
    logic signed [1:0][24:0]   xq2;
    logic signed [1:0][42:0]   tp3;
    logic signed [43:0]        ts4;
    logic signed [47:0]        ta5;
    logic [5:1]                tvd, tfd, tld;                   // valid, first and last products of a sum
    logic [5:1][4:0]           tad;
    for (genvar i = 0; i < 2; i++) begin : g_line
        mp3_ram #(.D(32), .W(25)) u_x (.clk, .we(fw3 && fk3[0] == 1'(i)), .wa({lpage, fk3[4:1]}), .wd(xa3),
                                       .re(1'b1), .ra({!lpage, l0[0] == 1'(i) ? l0[4:1] : l1[4:1]}), .rd(xq1[i]));
        mp3_cos72 u_cos (.clk, .a(ang[i]), .y(cq1[i]));
    end
    wire signed [47:0] tr5 = ta5 + 48'sd131072;
    always_ff @(posedge clk) begin
        tsw1 <= l0[0];
        xq2 <= tsw1 ? {xq1[0], xq1[1]} : xq1; cq2 <= cq1;
        for (int i = 0; i < 2; i++) tp3[i] <= $signed(xq2[i]) * $signed(cq2[i]);
        ts4 <= 44'($signed(tp3[0])) + 44'($signed(tp3[1]));
        ta5 <= (tfd[4] ? 48'sd0 : ta5) + 48'(ts4);
        tvd <= {tvd[4:1], tact}; tfd <= {tfd[4:1], tj == '0}; tld <= {tld[4:1], tj_l};
        tad <= {tad[4:1], tsh ? {1'b0, tw, 2'b00} + {2'b00, tw, 1'b0} + tm : tm};
        if (rst) tvd <= '0;
    end

    // ------------------------------------------------------------------ window and overlap-add, two clocks per value
    // The 2N outputs of the inverse MDCT are u[N/2 ..], -u[N-1 .. 0], -u[0 ..]. In short blocks the windows start at 6, 12
    // and 18: the first clock takes window 0 or 2, the second one window 1.
    wire  [5:0]  y0   = c[6:1];
    wire         w0   = wv && c < 8'd72;
    wire         wsh  = wi.btype == 2'd2 && !(wi.mixed && wsb < 5'd2);
    logic        wz0, wn0;                                      // no term; term is negative
    logic [5:0]  q0;                                            // place in the window
    logic [4:0]  ua0;
    always_comb begin
        wz0 = 1'b0; q0 = y0; ua0 = '0; wn0 = 1'b1;
        if (!wsh) begin
            wz0 = c[0];
            if (y0 < 6'd9)       begin ua0 = 5'(y0 + 6'd9); wn0 = 1'b0; end
            else if (y0 < 6'd27) ua0 = 5'(6'd26 - y0);
            else                 ua0 = 5'(y0 - 6'd27);
        end else begin
            if (c[0])            begin q0 = y0 - 6'd12; ua0 = 5'd6; end
            else if (y0 < 6'd18) begin q0 = y0 - 6'd6;  ua0 = 5'd0; end
            else                 begin q0 = y0 - 6'd18; ua0 = 5'd12; end
            wz0 = q0 > 6'd11;
            if (q0 < 6'd3)       begin ua0 = ua0 + 5'(q0 + 6'd3); wn0 = 1'b0; end
            else if (q0 < 6'd9)  ua0 = ua0 + 5'(6'd8 - q0);
            else                 ua0 = ua0 + 5'(q0 - 6'd9);
        end
    end
    logic [4:0]           ua1;
    logic [7:0]           wa1;
    logic [4:1]           wvd, wph, wzd, wnd;
    logic [4:1][5:0]      yd;
    logic signed [26:0]   u2;
    logic [17:0]          wq2;
    logic signed [45:0]   wp3, wp4;
    logic [OW-1:0]        obase, obase_t, ora, owa;
    logic [25:0]          oq;
    logic signed [47:0]   ws4;
    mp3_ram #(.D(64), .W(27)) u_u (.clk, .we(tvd[5] && tld[5]), .wa({lpage, tad[5]}), .wd(tr5[44:18]),
                                   .re(1'b1), .ra({!lpage, ua1}), .rd(u2));
    mp3_window u_win (.clk, .a(wa1), .y(wq2));
    // stored second halves: channel * 576 + subband * 18 + line
    always_ff @(posedge clk) begin
        obase_t <= OW'({ti.chan, 9'd0}) + OW'({ti.chan, 6'd0}) + OW'({tsb, 4'd0}) + OW'({tsb, 1'b0});
        if (adv) obase <= obase_t;
        ora <= obase + OW'(yd[1]);
        ua1 <= ua0; wa1 <= {wsh ? 2'd2 : (wi.mixed && wsb < 5'd2) ? 2'd0 : wi.btype, q0};
        wvd <= {wvd[3:1], w0}; wph <= {wph[3:1], c[0]}; wzd <= {wzd[3:1], wz0}; wnd <= {wnd[3:1], wn0}; yd <= {yd[3:1], y0};
        wp3 <= u2 * $signed({1'b0, wq2});
        if (!wph[3]) wp4 <= wzd[3] ? '0 : wnd[3] ? -wp3 : wp3;
        if (rst) wvd <= '0;
    end
    // second clock of a value: both terms, and for the first 18 the stored half; 38 fraction bits
    wire                 lo3 = yd[3] < 6'd18;
    logic signed [47:0]  wsum;
    assign wsum = 48'(wp4) + (wzd[3] ? 48'sd0 : wnd[3] ? -48'(wp3) : 48'(wp3)) +
                  ((lo3 && !wi.restart) ? 48'($signed({oq, 18'd0})) : 48'sd0) + (lo3 ? 48'sd65536 : 48'sd131072);
    always_ff @(posedge clk) ws4 <= wsum;
    wire                 we4 = wvd[4] && wph[4];
    wire                 lo4 = yd[4] < 6'd18;
    // limit to +-(16 - 2^-21), then the frequency inversion: odd time slots of odd subbands
    wire signed [30:0]   h4  = ws4[47:17];
    wire signed [25:0]   hl4 = (h4[30:25] == '0 || h4[30:25] == '1) ? (h4[25:0] == 26'h2000000 ? 26'h2000001 : h4[25:0]) :
                               h4[30] ? 26'h2000001 : 26'h1FFFFFF;
    logic signed [25:0]  h5;
    logic                hw5;
    logic [4:0]          ht5;
    always_ff @(posedge clk) begin
        h5 <= (yd[4][0] && wsb[0]) ? -hl4 : hl4;
        hw5 <= we4 && lo4 && !rst; ht5 <= yd[4][4:0];
    end
    assign owa = obase + OW'(yd[4]) - OW'(18);
    mp3_ram #(.D(CHANNELS * 576), .W(26)) u_ov (.clk, .we(we4 && !lo4), .wa(owa), .wd(ws4[43:18]), .re(1'b1), .ra(ora), .rd(oq));

    // ------------------------------------------------------------------ filter bank slots; everything here waits for the output
    logic [4:0]  s;                                 // step: one cosine sum and one output sample
    logic [2:0]  e;                                 // clock of the step
    logic        dv, pv;                            // a time slot in the cosine sums, in the window
    logic [4:0]  dt, pt;                            // time slot 0 .. 17
    info_t       di, pi;
    logic [2:0]  dbase, pbase, bq;                  // the vector of time slot t is kept in place 2 * base + t modulo 16
    wire  en       = !out_valid || out_ready;
    wire  p_end    = (s == 5'd31) && (e == 3'd7);
    wire  p_adv    = p_end && en;
    wire  dmore    = dv && dt != 5'd17;
    assign hdone   = p_adv && dv && dt == 5'd17;
    wire  npage    = hrpage ^ (dv && dt == 5'd17);
    wire  dnext    = dmore || hfull[npage];
    always_ff @(posedge clk) begin
        if (en && !p_end) {s, e} <= {s, e} + 1'b1;
        if (p_adv) begin
            if (dnext || dv) {s, e} <= '0;
            dv <= dnext; pv <= dv;
            dt <= dmore ? dt + 1'b1 : '0;
            if (!dmore) di <= hinfo[npage];
            pt <= dt; pi <= di; pbase <= dbase;
            hrpage <= npage;
        end
        if (en && dt == '0 && s == '0 && e == 3'd1) dbase <= di.restart ? '0 : bq;
        if (rst) begin {s, e} <= '1; dv <= 1'b0; pv <= 1'b0; hrpage <= 1'b0; end
    end
    // place of the next granule of the channel: 18 time slots further
    mp3_ram #(.D(CHANNELS), .W(3)) u_base (.clk, .we(en && dv && dt == '0 && s == '0 && e == 3'd2), .wa(di.chan), .wd(dbase + 1'b1),
                                           .re(en), .ra(di.chan), .rd(bq));

    // --- cosine sums: d[n] = sum over k of h[k] * cos(pi / 64 * n * (2k+1)); terms k and 31-k have the same cosine but for the
    // sign (-1)^n. Lane 0 takes k = 2e, lane 1 k = 2e+1. Four banks by k modulo 4.
    wire  [4:0]              n0 = s + 5'd16;
    logic [3:0][25:0]        hq1;
    logic [1:0][6:0]         dang, dang_q;
    logic signed [1:0][17:0] dc1, dc2;
    logic signed [1:0][26:0] dh2;
    logic signed [1:0][44:0] dp3;
    logic signed [45:0]      ds4;
    logic signed [48:0]      da5;
    logic [23:0]             d6;
    logic [6:1]              dvd, dld;
    logic [5:1]              dfd;
    logic [2:1]              dod;
    logic                    dsw1;
    logic [6:1][4:0]         dnd;
    logic [6:1][3:0]         dpl;                               // place of the vector
    logic [6:1][CW-1:0]      dch;
    for (genvar b = 0; b < 4; b++) begin : g_hyb
        // banks 0, 1 hold the lower lines in even clocks, banks 2, 3 in odd clocks
        wire [2:0] ha = (e[0] == 1'(b / 2)) ? {1'b0, e[2:1]} : 3'd7 - {1'b0, e[2:1]};
        mp3_ram #(.D(512), .W(26)) u_h (.clk, .we(hw5 && wsb[1:0] == 2'(b)), .wa({hwpage, ht5, wsb[4:2]}), .wd(h5),
                                        .re(en), .ra({hrpage, dt, ha}), .rd(hq1[b]));
    end
    for (genvar i = 0; i < 2; i++) begin : g_dcos
        assign dang[i] = e != '0 ? dang_q[i] : i == 0 ? 7'(n0) : 7'(n0) + {1'b0, n0, 1'b0};
        mp3_cos64 u_cos (.clk, .re(en), .a(dang[i]), .y(dc1[i]));
        // h[k] in lo, h[31-k] in hi
        wire signed [25:0] lo = dsw1 ? hq1[2+i] : hq1[i];
        wire signed [25:0] hi = dsw1 ? hq1[1-i] : hq1[3-i];
        always_ff @(posedge clk) if (en) begin
            dang_q[i] <= dang[i] + {n0, 2'b00};
            dh2[i] <= dod[1] ? 27'(lo) - 27'(hi) : 27'(lo) + 27'(hi);
        end
    end
    wire signed [48:0] dr5 = da5 + 49'sd262144;
    wire signed [29:0] dq5 = dr5[48:19];
    always_ff @(posedge clk) begin
        if (en) begin
            dsw1 <= e[0]; dod <= {dod[1], n0[0]}; dc2 <= dc1;
            for (int i = 0; i < 2; i++) dp3[i] <= $signed(dh2[i]) * $signed(dc2[i]);
            ds4 <= 46'($signed(dp3[0])) + 46'($signed(dp3[1]));
            da5 <= (dfd[4] ? 49'sd0 : da5) + 49'(ds4);
            d6 <= (dq5 > 30'sd8388607) ? 24'h7FFFFF : (dq5 < -30'sd8388607) ? 24'h800001 : dq5[23:0];
            dvd <= {dvd[5:1], dv}; dfd <= {dfd[4:1], e == '0}; dld <= {dld[5:1], e == 3'd7}; dnd <= {dnd[5:1], n0};
            dpl <= {dpl[5:1], {dbase, 1'b0} + dt[3:0]}; dch <= {dch[5:1], di.chan};
        end
        if (rst) dvd <= '0;
    end

    // --- output samples: out[j] = sum over i of v_i[j or 32+j] * D[32i+j], v_i = 64 values made of vector d of i time slots ago:
    //   i even: v[j]    =  d[16+j],  0 for j = 16,  -d[48-j] above
    //   i odd:  v[32+j] = -d[|16-j|]
    // Lane 0 takes the even i, lane 1 the odd ones. Vectors in even and odd places are in separate memories.
    wire  [3:0]              pl0 = {pbase, 1'b0} + pt[3:0] - {e, 1'b0};  // place of lane 0; lane 1 has the one before
    wire  [3:0]              pl1 = pl0 - 4'd1;
    wire  [4:0]              ix0 = s < 5'd16 ? s + 5'd16 : 5'd16 - s;    // 48 - j modulo 32
    wire  [4:0]              ix1 = s < 5'd16 ? 5'd16 - s : s - 5'd16;
    logic [1:0][23:0]        vq1;
    logic signed [1:0][17:0] pd1, pd2;
    logic signed [1:0][23:0] pv2;
    logic                    psw1, pneg1;
    logic [1:0]              pz1;
    logic signed [1:0][41:0] pp3;
    logic signed [42:0]      ps4;
    logic signed [45:0]      pa5;
    logic [5:1]              pvd, pfd, pld;
    logic [CW-1:0]           tag_chan;
    logic                    tag_last;
    for (genvar b = 0; b < 2; b++) begin : g_vec
        mp3_ram #(.D(CHANNELS * 256), .W(24)) u_v (
            .clk, .we(en && dvd[6] && dld[6] && dpl[6][0] == 1'(b)), .wa({dch[6], dpl[6][3:1], dnd[6]}), .wd(d6),
            .re(en), .ra(pl0[0] == 1'(b) ? {pi.chan, pl0[3:1], ix0} : {pi.chan, pl1[3:1], ix1}), .rd(vq1[b]));
        mp3_dwin #(.H(b)) u_d (.clk, .re(en), .a({e, s}), .y(pd1[b]));
    end
    wire signed [45:0] pr5 = pa5 + 46'sd2048;
    wire signed [33:0] po5 = pr5[45:12];
    always_ff @(posedge clk) begin
        if (en) begin
            psw1 <= pl0[0]; pneg1 <= s > 5'd16;
            // vectors from before a restart count as zero
            pz1[0] <= s == 5'd16 || (pi.restart && {1'b0, e, 1'b0} > pt);
            pz1[1] <= pi.restart && {1'b0, e, 1'b1} > pt;
            pv2[0] <= pz1[0] ? '0 : pneg1 ? -vq1[psw1] : vq1[psw1];
            pv2[1] <= pz1[1] ? '0 : vq1[!psw1];
            pd2 <= pd1;
            for (int i = 0; i < 2; i++) pp3[i] <= $signed(pv2[i]) * $signed(pd2[i]);
            ps4 <= 43'($signed(pp3[0])) - 43'($signed(pp3[1]));
            pa5 <= (pfd[4] ? 46'sd0 : pa5) + 46'(ps4);
            pvd <= {pvd[4:1], pv}; pfd <= {pfd[4:1], e == '0}; pld <= {pld[4:1], e == 3'd7};
            if (pv && e == 3'd7) begin tag_chan <= pi.chan; tag_last <= pt == 5'd17 && s == 5'd31; end
            out_valid <= pvd[5] && pld[5];
            if (pvd[5] && pld[5]) begin
                out_data <= (po5 > 34'sd8388607) ? 24'h7FFFFF : (po5 < -34'sd8388608) ? 24'h800000 : po5[23:0];
                out_chan <= tag_chan; out_last <= tag_last;
            end
        end
        if (rst) begin pvd <= '0; out_valid <= 1'b0; end
    end
endmodule
