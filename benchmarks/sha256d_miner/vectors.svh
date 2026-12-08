localparam int NT = 3;
// assigns the TB variables mid, tail, mask, target, base, ncyc, ng, gl
task automatic get_test(input int i);
  case (i)
    0: begin
      mid[0] = 32'hbc909a33;
      mid[1] = 32'h6358bff0;
      mid[2] = 32'h90ccac7d;
      mid[3] = 32'h1e59caa8;
      mid[4] = 32'hc3c8d8e9;
      mid[5] = 32'h4f0103c8;
      mid[6] = 32'h96b18736;
      mid[7] = 32'h4719f91b;
      tail[0] = 32'h4b1e5e4a;
      tail[1] = 32'h29ab5f49;
      tail[2] = 32'hffff001d;
      mask = 32'hffffffff; target = 32'h00ffffff; base = 32'h7c2ba76f; ncyc = 600; ng = 1;
      gl[0] = 32'h7c2bac1d;
    end
    1: begin
      mid[0] = 32'hbc909a33;
      mid[1] = 32'h6358bff0;
      mid[2] = 32'h90ccac7d;
      mid[3] = 32'h1e59caa8;
      mid[4] = 32'hc3c8d8e9;
      mid[5] = 32'h4f0103c8;
      mid[6] = 32'h96b18736;
      mid[7] = 32'h4719f91b;
      tail[0] = 32'h4b1e5e4a;
      tail[1] = 32'h29ab5f49;
      tail[2] = 32'hffff001d;
      mask = 32'h000000ff; target = 32'hffffffff; base = 32'h7c2ba76f; ncyc = 600; ng = 12;
      gl[0] = 32'h7c2ba900;
      gl[1] = 32'h7c2ba9f1;
      gl[2] = 32'h7c2baa1b;
      gl[3] = 32'h7c2bab4b;
      gl[4] = 32'h7c2bac1d;
      gl[5] = 32'h7c2bac6a;
      gl[6] = 32'h7c2bad32;
      gl[7] = 32'h7c2bad74;
      gl[8] = 32'h7c2bad8d;
      gl[9] = 32'h7c2bae54;
      gl[10] = 32'h7c2baeb2;
      gl[11] = 32'h7c2baf07;
    end
    2: begin
      mid[0] = 32'hda82f9e9;
      mid[1] = 32'he96eceb6;
      mid[2] = 32'h2a7ec56e;
      mid[3] = 32'h88424cdc;
      mid[4] = 32'hcad07dc4;
      mid[5] = 32'h45a57c49;
      mid[6] = 32'h404bb849;
      mid[7] = 32'hdb00af7c;
      tail[0] = 32'h4a50f632;
      tail[1] = 32'h8ae0ada0;
      tail[2] = 32'h342ef0f7;
      mask = 32'h0000007f; target = 32'h7fffffff; base = 32'hfffffe00; ncyc = 400; ng = 5;
      gl[0] = 32'h0000006c;
      gl[1] = 32'h0000008c;
      gl[2] = 32'h000000ee;
      gl[3] = 32'h00000421;
      gl[4] = 32'hfffffff6;
    end
  endcase
endtask
