`timescale 1ns/1ps

module tb_pet_lor_recon;
    localparam N_LOR     = 4;
    localparam VOX_DEPTH = 16;
    localparam ADDR_W    = 4;
    localparam LOR_W     = 2;

    reg               clk;
    reg               rst;
    reg               ker_we;
    reg               ker_bin;
    reg  [1:0]        ker_tap;
    reg  [9:0]        ker_data;
    reg               vox_we;
    reg  [LOR_W-1:0]  vox_lor;
    reg  [ADDR_W-1:0] vox_addr;
    reg  [1:0]        vox_word;
    reg  [23:0]       vox_data;
    reg               start;
    reg  [ADDR_W:0]   n_vox;
    wire              busy;
    wire              done;
    reg  [LOR_W-1:0]  rd_lor;
    reg  [ADDR_W-1:0] rd_addr;
    reg  [1:0]        rd_sel;
    wire [11:0]       rd_act;

    pet_lor_recon #(
        .N_LOR     (N_LOR),
        .VOX_DEPTH (VOX_DEPTH),
        .ADDR_W    (ADDR_W),
        .LOR_W     (LOR_W)
    ) dut (
        .clk      (clk),
        .rst      (rst),
        .ker_we   (ker_we),
        .ker_bin  (ker_bin),
        .ker_tap  (ker_tap),
        .ker_data (ker_data),
        .vox_we   (vox_we),
        .vox_lor  (vox_lor),
        .vox_addr (vox_addr),
        .vox_word (vox_word),
        .vox_data (vox_data),
        .start    (start),
        .n_vox    (n_vox),
        .busy     (busy),
        .done     (done),
        .rd_lor   (rd_lor),
        .rd_addr  (rd_addr),
        .rd_sel   (rd_sel),
        .rd_act   (rd_act)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model storage
    reg [9:0]  gA [0:3];
    reg [9:0]  gB [0:3];
    reg [11:0] exp_out [0:N_LOR-1][0:VOX_DEPTH-1][0:3];

    integer err_cnt;
    integer seed;

    task set_kernel;
        input        bin;
        input [1:0]  tap;
        input [9:0]  val;
        begin
            @(negedge clk);
            ker_we   = 1'b1;
            ker_bin  = bin;
            ker_tap  = tap;
            ker_data = val;
            if (bin == 1'b0) gA[tap] = val;
            else             gB[tap] = val;
            @(posedge clk);
            @(negedge clk);
            ker_we   = 1'b0;
        end
    endtask

    task compute_golden;
        input integer lor;
        input integer addr;
        input [11:0] x0, x1, x2, x3;
        input [15:0] measA, measB, sens;
        reg [31:0] sumA, sumB;
        reg [15:0] projA, projB, denA, denB;
        reg [31:0] numA, numB, qA, qB;
        reg [13:0] ratA, ratB;
        reg [11:0] xv [0:3];
        reg [31:0] bA, bB, bsum, ps, sb, pu;
        integer k;
        begin
            xv[0] = x0; xv[1] = x1; xv[2] = x2; xv[3] = x3;

            sumA = gA[0]*x0 + gA[1]*x1 + gA[2]*x2 + gA[3]*x3;
            sumB = gB[0]*x0 + gB[1]*x1 + gB[2]*x2 + gB[3]*x3;
            projA = sumA[23:8];
            projB = sumB[23:8];

            denA = (projA == 16'd0) ? 16'd1 : projA;
            denB = (projB == 16'd0) ? 16'd1 : projB;

            numA = {6'd0, measA, 10'd0};
            numB = {6'd0, measB, 10'd0};
            qA   = numA / denA;
            qB   = numB / denB;
            ratA = (qA > 32'd16383) ? 14'd16383 : qA[13:0];
            ratB = (qB > 32'd16383) ? 14'd16383 : qB[13:0];

            for (k = 0; k < 4; k = k + 1) begin
                bA   = (gA[k] * ratA) >> 10;
                bB   = (gB[k] * ratB) >> 10;
                bsum = bA + bB;
                ps   = (bsum * sens) >> 10;
                sb   = (ps > 32'd65535) ? 32'd65535 : ps;
                pu   = (xv[k] * sb) >> 8;
                exp_out[lor][addr][k] = (pu > 32'd4095) ? 12'd4095 : pu[11:0];
            end
        end
    endtask

    task load_entry;
        input [LOR_W-1:0]  lor;
        input [ADDR_W-1:0] addr;
        input [11:0]       x0, x1, x2, x3;
        input [15:0]       measA, measB, sens;
        begin
            compute_golden(lor, addr, x0, x1, x2, x3, measA, measB, sens);

            // word 0: {x1, x0}
            @(negedge clk);
            vox_we   = 1'b1;
            vox_lor  = lor;
            vox_addr = addr;
            vox_word = 2'd0;
            vox_data = {x1, x0};
            @(posedge clk);

            // word 1: {x3, x2} -> commit act_mem
            @(negedge clk);
            vox_word = 2'd1;
            vox_data = {x3, x2};
            @(posedge clk);

            // word 2: {measA[7:0], sens[15:0]}
            @(negedge clk);
            vox_word = 2'd2;
            vox_data = {measA[7:0], sens};
            @(posedge clk);

            // word 3: {measB[15:0], measA[15:8]} -> commit meas_mem
            @(negedge clk);
            vox_word = 2'd3;
            vox_data = {measB, measA[15:8]};
            @(posedge clk);

            @(negedge clk);
            vox_we   = 1'b0;
        end
    endtask

    task run_recon;
        input [ADDR_W:0] count;
        integer timeout;
        begin
            @(negedge clk);
            n_vox = count;
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            timeout = 0;
            while (!done && timeout < 200) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            if (!done) begin
                $display("FAIL timeout waiting for done (count=%0d)", count);
                err_cnt = err_cnt + 1;
            end
            if (busy) begin
                $display("FAIL busy still asserted when done=1");
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task check_entries;
        input integer count;
        input [127:0] tag;
        integer l, a, k;
        begin
            for (l = 0; l < N_LOR; l = l + 1) begin
                for (a = 0; a < count; a = a + 1) begin
                    for (k = 0; k < 4; k = k + 1) begin
                        @(negedge clk);
                        rd_lor  = l[LOR_W-1:0];
                        rd_addr = a[ADDR_W-1:0];
                        rd_sel  = k[1:0];
                        @(posedge clk);
                        #1;
                        if (rd_act !== exp_out[l][a][k]) begin
                            $display("FAIL [%0s] lor=%0d addr=%0d vox=%0d got=%0d exp=%0d",
                                     tag, l, a, k, rd_act, exp_out[l][a][k]);
                            err_cnt = err_cnt + 1;
                        end
                    end
                end
            end
        end
    endtask

    integer l, a;
    reg [11:0] rx0, rx1, rx2, rx3;
    reg [15:0] rmA, rmB, rs;

    initial begin
        err_cnt  = 0;
        seed     = 32'h13579BDF;
        rst      = 1'b1;
        ker_we   = 1'b0;
        ker_bin  = 1'b0;
        ker_tap  = 2'd0;
        ker_data = 10'd0;
        vox_we   = 1'b0;
        vox_lor  = {LOR_W{1'b0}};
        vox_addr = {ADDR_W{1'b0}};
        vox_word = 2'd0;
        vox_data = 24'd0;
        start    = 1'b0;
        n_vox    = {(ADDR_W+1){1'b0}};
        rd_lor   = {LOR_W{1'b0}};
        rd_addr  = {ADDR_W{1'b0}};
        rd_sel   = 2'd0;

        repeat (4) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: Directed edge cases with symmetric complementary TOF kernels
        //         gA = {256, 192, 64, 0}, gB = {0, 64, 192, 256}
        //         (gA[k] + gB[k] = 256 = 1.0 for every voxel k)
        // ---------------------------------------------------------------------
        set_kernel(1'b0, 2'd0, 10'd256);
        set_kernel(1'b0, 2'd1, 10'd192);
        set_kernel(1'b0, 2'd2, 10'd64);
        set_kernel(1'b0, 2'd3, 10'd0);
        set_kernel(1'b1, 2'd0, 10'd0);
        set_kernel(1'b1, 2'd1, 10'd64);
        set_kernel(1'b1, 2'd2, 10'd192);
        set_kernel(1'b1, 2'd3, 10'd256);

        // Entry 0: Zero-activity / zero-projection guard (all x=0, nonzero meas)
        for (l = 0; l < N_LOR; l = l + 1)
            load_entry(l[LOR_W-1:0], 4'd0, 12'd0, 12'd0, 12'd0, 12'd0,
                       16'd5000, 16'd7500, 16'd1024);

        // Entry 1: Exact fixed-point equilibrium (x=1000, projA=projB=2000, meas=2000, sens=1024)
        for (l = 0; l < N_LOR; l = l + 1)
            load_entry(l[LOR_W-1:0], 4'd1, 12'd1000, 12'd1000, 12'd1000, 12'd1000,
                       16'd2000, 16'd2000, 16'd1024);

        // Entry 2: Zero-projection with tiny nonzero activity (projA=0, measA>0 -> den=1 guard)
        for (l = 0; l < N_LOR; l = l + 1)
            load_entry(l[LOR_W-1:0], 4'd2, 12'd1, 12'd0, 12'd0, 12'd1,
                       16'd100, 16'd0, 16'd1024);

        // Entry 3: Saturation clipping (large meas & sens -> clamp to 4095)
        for (l = 0; l < N_LOR; l = l + 1)
            load_entry(l[LOR_W-1:0], 4'd3, 12'd2500, 12'd3000, 12'd3500, 12'd4000,
                       16'd60000, 16'd60000, 16'd4096);

        // Entry 4: Asymmetric early/late TOF weighting (high measA, low measB)
        for (l = 0; l < N_LOR; l = l + 1)
            load_entry(l[LOR_W-1:0], 4'd4, 12'd800, 12'd800, 12'd800, 12'd800,
                       16'd3200, 16'd400, 16'd1024);

        run_recon(5'd5);
        check_entries(5, "DIRECTED");

        // Verify equilibrium explicitly on LOR 0 entry 1
        for (a = 0; a < 4; a = a + 1) begin
            if (exp_out[0][1][a] !== 12'd1000) begin
                $display("FAIL equilibrium golden mismatch vox=%0d got=%0d", a, exp_out[0][1][a]);
                err_cnt = err_cnt + 1;
            end
        end
        // Verify saturation clipping explicitly on LOR 0 entry 3
        if (exp_out[0][3][0] !== 12'd4095 || exp_out[0][3][3] !== 12'd4095) begin
            $display("FAIL saturation test did not clip to 4095");
            err_cnt = err_cnt + 1;
        end
        // Verify asymmetric TOF weighting shifts activity toward early voxels (x0 > x3)
        if (!(exp_out[0][4][0] > exp_out[0][4][3])) begin
            $display("FAIL asymmetric TOF weighting expected x0 > x3 (%0d vs %0d)",
                     exp_out[0][4][0], exp_out[0][4][3]);
            err_cnt = err_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // Test 2: Asymmetric custom Gaussian kernels + 15 random voxel/meas sets
        //         across all 4 LORs
        // ---------------------------------------------------------------------
        set_kernel(1'b0, 2'd0, 10'd310);
        set_kernel(1'b0, 2'd1, 10'd220);
        set_kernel(1'b0, 2'd2, 10'd95);
        set_kernel(1'b0, 2'd3, 10'd18);
        set_kernel(1'b1, 2'd0, 10'd25);
        set_kernel(1'b1, 2'd1, 10'd110);
        set_kernel(1'b1, 2'd2, 10'd240);
        set_kernel(1'b1, 2'd3, 10'd340);

        for (l = 0; l < N_LOR; l = l + 1) begin
            for (a = 0; a < 15; a = a + 1) begin
                rx0 = $random(seed) & 12'hFFF;
                rx1 = $random(seed) & 12'hFFF;
                rx2 = $random(seed) & 12'hFFF;
                rx3 = $random(seed) & 12'hFFF;
                rmA = $random(seed) & 16'hFFFF;
                rmB = $random(seed) & 16'hFFFF;
                rs  = ($random(seed) & 16'h0FFF) + 16'd64;
                load_entry(l[LOR_W-1:0], a[ADDR_W-1:0], rx0, rx1, rx2, rx3, rmA, rmB, rs);
            end
        end

        run_recon(5'd15);
        check_entries(15, "RANDOM15");

        // ---------------------------------------------------------------------
        // Test 3: Zero-length run (n_vox = 0)
        // ---------------------------------------------------------------------
        run_recon(5'd0);

        if (err_cnt == 0)
            $display("PASS");
        else
            $display("FAIL (%0d errors)", err_cnt);
        $finish;
    end
endmodule
