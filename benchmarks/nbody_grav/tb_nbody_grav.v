// Self-checking TB for nbody_grav: 8 pipelines (i-particles), 60 j-particles (random 24-bit
// positions, a tight cluster, i-particles that coincide with j-particles so self-interaction
// must vanish, random float masses), two runs with different softening. Each force component
// is checked against a double-precision direct sum: |hw - rf| <= 2e-5 * sum|terms| + 4 LSB.
`timescale 1ns/1ps
module tb_nbody_grav;
    localparam NI = 8, IW = 3, JAW = 6, NJ = 60;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;
    reg j_we = 0, i_we = 0, cfg_we = 0, start = 0;
    reg [JAW-1:0] j_addr = 0; reg [1:0] j_word = 0, i_axis = 0, cfg_sel = 0, rd_axis = 0;
    reg [31:0] j_data = 0, i_data = 0, cfg_data = 0;
    reg [IW-1:0] i_idx = 0, rd_idx = 0;
    wire busy; wire [63:0] rd_data;
    nbody_grav #(.NI(NI), .IW(IW), .JAW(JAW)) dut(.clk(clk), .rst(rst), .j_we(j_we), .j_addr(j_addr),
        .j_word(j_word), .j_data(j_data), .i_we(i_we), .i_idx(i_idx), .i_axis(i_axis), .i_data(i_data),
        .cfg_we(cfg_we), .cfg_sel(cfg_sel), .cfg_data(cfg_data), .start(start), .busy(busy),
        .rd_idx(rd_idx), .rd_axis(rd_axis), .rd_data(rd_data));

    integer pj [0:3*NJ-1];
    integer pi [0:3*NI-1];
    integer mm [0:NJ-1], me [0:NJ-1];
    real    rf [0:3*NI-1];
    real    sabs [0:3*NI-1];
    integer seed, i, j, a, errors, run, ash, epsm, epse;
    real    dx, dy, dz, r2, m, f, eps2, mx, hw, err, worst;

    function real p2(input integer e);
        begin p2 = 1.0; if (e >= 0) repeat (e) p2 = p2 * 2.0; else repeat (-e) p2 = p2 / 2.0; end
    endfunction

    task hw_write(input integer kind, input integer addr, input integer word, input integer data);
        begin
            @(negedge clk);
            if (kind == 0) begin j_we = 1; j_addr = addr; j_word = word; j_data = data; end
            else if (kind == 1) begin i_we = 1; i_idx = addr; i_axis = word; i_data = data; end
            else begin cfg_we = 1; cfg_sel = word; cfg_data = data; end
            @(negedge clk); j_we = 0; i_we = 0; cfg_we = 0;
        end
    endtask

    initial begin
        seed = 11; errors = 0; worst = 0;
        for (j = 0; j < NJ; j = j + 1) begin
            for (a = 0; a < 3; a = a + 1)
                pj[3*j+a] = (j < 10) ? 5000000 + $random(seed) % 20000 : $random(seed) % (1 << 24);
            mm[j] = (1 << 23) + {$random(seed)} % (1 << 23);
            me[j] = 10 + {$random(seed)} % 20;
        end
        for (i = 0; i < NI; i = i + 1)
            for (a = 0; a < 3; a = a + 1)
                pi[3*i+a] = (i < 4) ? pj[3*(2*i+5)+a] : $random(seed) % (1 << 24);
        repeat (3) @(negedge clk); rst = 0;
        for (j = 0; j < NJ; j = j + 1) begin
            for (a = 0; a < 3; a = a + 1) hw_write(0, j, a, pj[3*j+a]);
            hw_write(0, j, 3, ((me[j] & 255) << 24) | mm[j]);
        end
        for (i = 0; i < NI; i = i + 1)
            for (a = 0; a < 3; a = a + 1) hw_write(1, i, a, pi[3*i+a]);
        hw_write(2, 0, 2, NJ);
        for (run = 0; run < 2; run = run + 1) begin
            epsm = (1 << 23) + 12345 * run; epse = run ? 6 : -4;    // eps^2 = epsm * 2^epse
            eps2 = epsm * p2(epse);
            mx = 0;
            for (i = 0; i < NI; i = i + 1) begin
                for (a = 0; a < 3; a = a + 1) begin rf[3*i+a] = 0; sabs[3*i+a] = 0; end
                for (j = 0; j < NJ; j = j + 1) begin
                    dx = pj[3*j] - pi[3*i]; dy = pj[3*j+1] - pi[3*i+1]; dz = pj[3*j+2] - pi[3*i+2];
                    r2 = dx*dx + dy*dy + dz*dz + eps2;
                    m  = mm[j] * p2(me[j]);
                    f  = m / (r2 * $sqrt(r2));
                    rf[3*i] = rf[3*i] + f*dx; rf[3*i+1] = rf[3*i+1] + f*dy; rf[3*i+2] = rf[3*i+2] + f*dz;
                    sabs[3*i] = sabs[3*i] + $abs(f*dx); sabs[3*i+1] = sabs[3*i+1] + $abs(f*dy); sabs[3*i+2] = sabs[3*i+2] + $abs(f*dz);
                end
                for (a = 0; a < 3; a = a + 1) if (sabs[3*i+a] > mx) mx = sabs[3*i+a];
            end
            ash = $floor($ln(mx) / $ln(2.0)) - 40;
            hw_write(2, 0, 0, ((epse & 255) << 24) | epsm);
            hw_write(2, 0, 1, ash & 1023);
            @(negedge clk); start = 1; @(negedge clk); start = 0;
            @(negedge clk); while (busy) @(negedge clk);
            for (i = 0; i < NI; i = i + 1)
                for (a = 0; a < 3; a = a + 1) begin
                    rd_idx = i; rd_axis = a; @(negedge clk); @(negedge clk);
                    hw = $signed(rd_data) * p2(ash);
                    err = $abs(hw - rf[3*i+a]) / sabs[3*i+a];
                    if (err > worst) worst = err;
                    if ($abs(hw - rf[3*i+a]) > 2e-5 * sabs[3*i+a] + 4 * p2(ash)) begin
                        errors = errors + 1;
                        $display("FAIL run %0d i %0d axis %0d: hw %e rf %e (sum|t| %e)", run, i, a, hw, rf[3*i+a], sabs[3*i+a]);
                    end
                end
            $display("run %0d: ash %0d, worst relative error %e", run, ash, worst);
        end
        if (errors == 0) $display("PASS (%0d i x %0d j, 2 softening values, worst rel err %e)", NI, NJ, worst);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
