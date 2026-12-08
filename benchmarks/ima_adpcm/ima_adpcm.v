// Multichannel IMA ADPCM (DVI4) audio encoder: 16-bit PCM -> 4-bit codes, NCH channels in a
// channel-interleaved stream (TDM). Per-channel predictor/step-index state lives in BRAM; the
// 89-entry step-size table is a synchronous ROM. Per sample: diff = pcm - predictor, sign, a
// 3-step successive-approximation quantizer against step, step/2, step/4 (compare/subtract chain),
// reconstructed vpdiff, clamped predictor update and clamped index update -- bit-exact with the
// IMA reference algorithm (decoder state tracking included).
// Pipeline: S0 read channel state, S1 read step ROM, S2 quantize + update + write back. A channel
// must not reappear within 3 cycles (round-robin TDM over >= 3 channels).
module ima_adpcm #(
    parameter NCH = 16,
    parameter CB  = 4
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          in_valid,
    input  wire [CB-1:0] in_ch,
    input  wire [15:0]   in_pcm,
    input  wire          clr,            // clear all channel states (NCH cycles)
    output reg           out_valid,
    output reg  [CB-1:0] out_ch,
    output reg  [3:0]    out_code
);
    reg [22:0] state [0:NCH-1];         // {index[6:0], predictor[15:0]}
    reg [14:0] step_rom [0:88];
    initial begin
        step_rom[0] = 15'd7;
        step_rom[1] = 15'd8;
        step_rom[2] = 15'd9;
        step_rom[3] = 15'd10;
        step_rom[4] = 15'd11;
        step_rom[5] = 15'd12;
        step_rom[6] = 15'd13;
        step_rom[7] = 15'd14;
        step_rom[8] = 15'd16;
        step_rom[9] = 15'd17;
        step_rom[10] = 15'd19;
        step_rom[11] = 15'd21;
        step_rom[12] = 15'd23;
        step_rom[13] = 15'd25;
        step_rom[14] = 15'd28;
        step_rom[15] = 15'd31;
        step_rom[16] = 15'd34;
        step_rom[17] = 15'd37;
        step_rom[18] = 15'd41;
        step_rom[19] = 15'd45;
        step_rom[20] = 15'd50;
        step_rom[21] = 15'd55;
        step_rom[22] = 15'd60;
        step_rom[23] = 15'd66;
        step_rom[24] = 15'd73;
        step_rom[25] = 15'd80;
        step_rom[26] = 15'd88;
        step_rom[27] = 15'd97;
        step_rom[28] = 15'd107;
        step_rom[29] = 15'd118;
        step_rom[30] = 15'd130;
        step_rom[31] = 15'd143;
        step_rom[32] = 15'd157;
        step_rom[33] = 15'd173;
        step_rom[34] = 15'd190;
        step_rom[35] = 15'd209;
        step_rom[36] = 15'd230;
        step_rom[37] = 15'd253;
        step_rom[38] = 15'd279;
        step_rom[39] = 15'd307;
        step_rom[40] = 15'd337;
        step_rom[41] = 15'd371;
        step_rom[42] = 15'd408;
        step_rom[43] = 15'd449;
        step_rom[44] = 15'd494;
        step_rom[45] = 15'd544;
        step_rom[46] = 15'd598;
        step_rom[47] = 15'd658;
        step_rom[48] = 15'd724;
        step_rom[49] = 15'd796;
        step_rom[50] = 15'd876;
        step_rom[51] = 15'd963;
        step_rom[52] = 15'd1060;
        step_rom[53] = 15'd1166;
        step_rom[54] = 15'd1282;
        step_rom[55] = 15'd1411;
        step_rom[56] = 15'd1552;
        step_rom[57] = 15'd1707;
        step_rom[58] = 15'd1878;
        step_rom[59] = 15'd2066;
        step_rom[60] = 15'd2272;
        step_rom[61] = 15'd2499;
        step_rom[62] = 15'd2749;
        step_rom[63] = 15'd3024;
        step_rom[64] = 15'd3327;
        step_rom[65] = 15'd3660;
        step_rom[66] = 15'd4026;
        step_rom[67] = 15'd4428;
        step_rom[68] = 15'd4871;
        step_rom[69] = 15'd5358;
        step_rom[70] = 15'd5894;
        step_rom[71] = 15'd6484;
        step_rom[72] = 15'd7132;
        step_rom[73] = 15'd7845;
        step_rom[74] = 15'd8630;
        step_rom[75] = 15'd9493;
        step_rom[76] = 15'd10442;
        step_rom[77] = 15'd11487;
        step_rom[78] = 15'd12635;
        step_rom[79] = 15'd13899;
        step_rom[80] = 15'd15289;
        step_rom[81] = 15'd16818;
        step_rom[82] = 15'd18500;
        step_rom[83] = 15'd20350;
        step_rom[84] = 15'd22385;
        step_rom[85] = 15'd24623;
        step_rom[86] = 15'd27086;
        step_rom[87] = 15'd29794;
        step_rom[88] = 15'd32767;
    end

    // clear sweep
    reg [CB:0] ccnt; reg clearing;
    always @(posedge clk) begin
        if (rst || clr) begin clearing <= 1'b1; ccnt <= 0; end
        else if (clearing) begin ccnt <= ccnt + 1'b1; if (ccnt == NCH - 1) clearing <= 1'b0; end
    end

    // S0 -> S1: state read
    reg          v1, v2; reg [CB-1:0] ch1, ch2; reg [15:0] pcm1, pcm2;
    reg [22:0]   st1;
    always @(posedge clk) begin
        v1 <= !rst && !clearing && in_valid; ch1 <= in_ch; pcm1 <= in_pcm;
        st1 <= state[in_ch];
    end
    // S1 -> S2: step ROM read
    reg [22:0] st2; reg [14:0] step2;
    always @(posedge clk) begin
        v2 <= !rst && v1; ch2 <= ch1; pcm2 <= pcm1; st2 <= st1;
        step2 <= step_rom[st1[22:16]];
    end

    // S2: quantize
    reg [3:0]  code; reg [16:0] diff, vp; reg [15:0] stp;
    reg signed [17:0] pred_n; reg signed [8:0] idx_n;
    reg [15:0] pred_c; reg [6:0] idx_c;
    always @(*) begin
        diff = {pcm2[15], pcm2} - {st2[15], st2[15:0]};          // 17-bit signed difference
        code = 4'd0;
        if (diff[16]) begin code[3] = 1'b1; diff = -diff; end
        stp = {1'b0, step2};
        vp  = {4'b0, step2[14:3]};
        if (diff >= {1'b0, stp}) begin code[2] = 1'b1; diff = diff - stp; vp = vp + stp; end
        stp = stp >> 1;
        if (diff >= {1'b0, stp}) begin code[1] = 1'b1; diff = diff - stp; vp = vp + stp; end
        stp = stp >> 1;
        if (diff >= {1'b0, stp}) begin code[0] = 1'b1; vp = vp + stp; end
        pred_n = code[3] ? $signed({{2{st2[15]}}, st2[15:0]}) - $signed({1'b0, vp})
                         : $signed({{2{st2[15]}}, st2[15:0]}) + $signed({1'b0, vp});
        if (pred_n > 18'sd32767) pred_c = 16'h7FFF;
        else if (pred_n < -18'sd32768) pred_c = 16'h8000;
        else pred_c = pred_n[15:0];
        case (code[2:0])
            3'd4: idx_n = $signed({2'b0, st2[22:16]}) + 9'sd2;
            3'd5: idx_n = $signed({2'b0, st2[22:16]}) + 9'sd4;
            3'd6: idx_n = $signed({2'b0, st2[22:16]}) + 9'sd6;
            3'd7: idx_n = $signed({2'b0, st2[22:16]}) + 9'sd8;
            default: idx_n = $signed({2'b0, st2[22:16]}) - 9'sd1;
        endcase
        idx_c = (idx_n < 0) ? 7'd0 : (idx_n > 88) ? 7'd88 : idx_n[6:0];
    end

    always @(posedge clk) begin
        if (clearing) state[ccnt[CB-1:0]] <= 23'd0;
        else if (v2) state[ch2] <= {idx_c, pred_c};
        out_valid <= v2 && !rst;
        out_ch    <= ch2;
        out_code  <= code;
    end
endmodule
