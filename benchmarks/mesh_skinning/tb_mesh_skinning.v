`timescale 1ns/1ps

module tb_mesh_skinning;

    localparam N_LANES = 4;
    localparam V_DEPTH = 16;

    reg         clk;
    reg         rst;
    reg         bone_we;
    reg  [5:0]  bone_sel;
    reg  [11:0] bone_data;
    reg         vtx_we;
    reg  [4:0]  vtx_lane;
    reg  [10:0] vtx_addr;
    reg  [1:0]  vtx_word;
    reg  [31:0] vtx_data;
    reg         start;
    reg  [10:0] n_verts;
    wire        busy;
    reg  [4:0]  rd_lane;
    reg  [10:0] rd_addr;
    wire [11:0] rd_x;
    wire [11:0] rd_y;
    wire [11:0] rd_z;

    mesh_skinning #(
        .N_LANES (N_LANES),
        .V_DEPTH (V_DEPTH)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .bone_we   (bone_we),
        .bone_sel  (bone_sel),
        .bone_data (bone_data),
        .vtx_we    (vtx_we),
        .vtx_lane  (vtx_lane),
        .vtx_addr  (vtx_addr),
        .vtx_word  (vtx_word),
        .vtx_data  (vtx_data),
        .start     (start),
        .n_verts   (n_verts),
        .busy      (busy),
        .rd_lane   (rd_lane),
        .rd_addr   (rd_addr),
        .rd_x      (rd_x),
        .rd_y      (rd_y),
        .rd_z      (rd_z)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Golden model storage
    integer bone_m [0:3][0:2][0:2];
    integer bone_t [0:3][0:2];
    integer vx_arr [0:N_LANES-1][0:V_DEPTH-1];
    integer vy_arr [0:N_LANES-1][0:V_DEPTH-1];
    integer vz_arr [0:N_LANES-1][0:V_DEPTH-1];
    integer w_arr  [0:N_LANES-1][0:V_DEPTH-1][0:3];

    // Arithmetic right shift helper for signed Verilog integer
    function integer ashr;
        input integer val;
        input integer sh;
        integer res;
        begin
            if (sh == 0)
                ashr = val;
            else if (val >= 0)
                ashr = val >> sh;
            else begin
                // Floor division by 2^sh (matches two's-complement >>>)
                res = -(((-val) + (1 << sh) - 1) >> sh);
                ashr = res;
            end
        end
    endfunction

    function integer sat12;
        input integer val;
        begin
            if (val > 2047)
                sat12 = 2047;
            else if (val < -2048)
                sat12 = -2048;
            else
                sat12 = val;
        end
    endfunction

    task load_bone_entry;
        input [1:0]         bid;
        input [3:0]         midx;
        input signed [11:0] val;
        begin
            @(negedge clk);
            bone_we   = 1'b1;
            bone_sel  = {bid, midx};
            bone_data = val;
            @(posedge clk);
            @(negedge clk);
            bone_we   = 1'b0;
            if (midx < 9)
                bone_m[bid][midx / 3][midx % 3] = val;
            else
                bone_t[bid][midx - 9] = val;
        end
    endtask

    task load_bone_matrix;
        input [1:0]         bid;
        input signed [11:0] m00, m01, m02;
        input signed [11:0] m10, m11, m12;
        input signed [11:0] m20, m21, m22;
        input signed [11:0] tx,  ty,  tz;
        begin
            load_bone_entry(bid, 4'd0,  m00);
            load_bone_entry(bid, 4'd1,  m01);
            load_bone_entry(bid, 4'd2,  m02);
            load_bone_entry(bid, 4'd3,  m10);
            load_bone_entry(bid, 4'd4,  m11);
            load_bone_entry(bid, 4'd5,  m12);
            load_bone_entry(bid, 4'd6,  m20);
            load_bone_entry(bid, 4'd7,  m21);
            load_bone_entry(bid, 4'd8,  m22);
            load_bone_entry(bid, 4'd9,  tx);
            load_bone_entry(bid, 4'd10, ty);
            load_bone_entry(bid, 4'd11, tz);
        end
    endtask

    task load_vertex;
        input [4:0]         lane;
        input [10:0]        addr;
        input signed [11:0] vx;
        input signed [11:0] vy;
        input signed [11:0] vz;
        input [7:0]         w0, w1, w2, w3;
        begin
            // Word 0: weights
            @(negedge clk);
            vtx_we   = 1'b1;
            vtx_lane = lane;
            vtx_addr = addr;
            vtx_word = 2'd0;
            vtx_data = {w0, w1, w2, w3};
            @(posedge clk);

            // Word 1: vx, vy
            @(negedge clk);
            vtx_word = 2'd1;
            vtx_data = {8'd0, vx, vy};
            @(posedge clk);

            // Word 2: vz + commit
            @(negedge clk);
            vtx_word = 2'd2;
            vtx_data = {20'd0, vz};
            @(posedge clk);

            @(negedge clk);
            vtx_we   = 1'b0;

            vx_arr[lane][addr]   = vx;
            vy_arr[lane][addr]   = vy;
            vz_arr[lane][addr]   = vz;
            w_arr[lane][addr][0] = w0;
            w_arr[lane][addr][1] = w1;
            w_arr[lane][addr][2] = w2;
            w_arr[lane][addr][3] = w3;
        end
    endtask

    task compute_golden;
        input  integer lane;
        input  integer addr;
        output integer gx;
        output integer gy;
        output integer gz;
        integer b, r;
        integer p0, p1, p2, raw;
        integer P [0:3][0:2];
        integer wsum, k, u, rinv;
        integer bsum, bsq0, nprod, nval;
        integer out_c [0:2];
        begin
            for (b = 0; b < 4; b = b + 1) begin
                for (r = 0; r < 3; r = r + 1) begin
                    p0  = ashr(bone_m[b][r][0] * vx_arr[lane][addr], 8);
                    p1  = ashr(bone_m[b][r][1] * vy_arr[lane][addr], 8);
                    p2  = ashr(bone_m[b][r][2] * vz_arr[lane][addr], 8);
                    raw = p0 + p1 + p2 + bone_t[b][r];
                    P[b][r] = sat12(raw);
                end
            end

            wsum = w_arr[lane][addr][0] + w_arr[lane][addr][1] +
                   w_arr[lane][addr][2] + w_arr[lane][addr][3];

            if (wsum == 0) begin
                out_c[0] = P[0][0];
                out_c[1] = P[0][1];
                out_c[2] = P[0][2];
            end else begin
                k = 0;
                for (b = 0; b < 10; b = b + 1) begin
                    if ((wsum >> b) & 1)
                        k = b;
                end
                u = wsum << (9 - k);
                if (u == 512)
                    rinv = 256;
                else
                    rinv = 131072 / u;

                for (r = 0; r < 3; r = r + 1) begin
                    bsum  = P[0][r] * w_arr[lane][addr][0] +
                            P[1][r] * w_arr[lane][addr][1] +
                            P[2][r] * w_arr[lane][addr][2] +
                            P[3][r] * w_arr[lane][addr][3];
                    bsq0  = ashr(bsum, k);
                    nprod = bsq0 * rinv + 128;
                    nval  = ashr(nprod, 8);
                    out_c[r] = sat12(nval);
                end
            end

            gx = out_c[0];
            gy = out_c[1];
            gz = out_c[2];
        end
    endtask

    task run_and_check;
        input integer count;
        integer ln, ad;
        integer exp_x, exp_y, exp_z;
        integer got_x, got_y, got_z;
        integer errs;
        integer timeout_cnt;
        begin
            errs = 0;
            @(negedge clk);
            n_verts = count[10:0];
            start   = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start   = 1'b0;

            // Wait for busy to assert then deassert
            timeout_cnt = 0;
            while (busy && timeout_cnt < 1000) begin
                @(posedge clk);
                timeout_cnt = timeout_cnt + 1;
            end
            if (busy) begin
                $display("FAIL: timeout waiting for !busy");
                $finish;
            end

            // Read back all vertices across all lanes and verify against exact model
            for (ln = 0; ln < N_LANES; ln = ln + 1) begin
                for (ad = 0; ad < count; ad = ad + 1) begin
                    @(negedge clk);
                    rd_lane = ln[4:0];
                    rd_addr = ad[10:0];
                    @(posedge clk);
                    #1;
                    got_x = $signed(rd_x);
                    got_y = $signed(rd_y);
                    got_z = $signed(rd_z);
                    compute_golden(ln, ad, exp_x, exp_y, exp_z);
                    if (got_x !== exp_x || got_y !== exp_y || got_z !== exp_z) begin
                        $display("FAIL lane=%0d addr=%0d got=(%0d,%0d,%0d) exp=(%0d,%0d,%0d)",
                                 ln, ad, got_x, got_y, got_z, exp_x, exp_y, exp_z);
                        errs = errs + 1;
                    end
                end
            end

            if (errs != 0) begin
                $display("FAIL: %0d mismatches", errs);
                $finish;
            end
        end
    endtask

    integer l, a, seed;
    integer rvx, rvy, rvz;
    integer rw0, rw1, rw2, rw3;

    initial begin
        rst       = 1'b1;
        bone_we   = 1'b0;
        bone_sel  = 6'd0;
        bone_data = 12'd0;
        vtx_we    = 1'b0;
        vtx_lane  = 5'd0;
        vtx_addr  = 11'd0;
        vtx_word  = 2'd0;
        vtx_data  = 32'd0;
        start     = 1'b0;
        n_verts   = 11'd0;
        rd_lane   = 5'd0;
        rd_addr   = 11'd0;
        seed      = 32'h1357_2468;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;

        // ---------------------------------------------------------------------
        // Pass 1: Structured affine bones + corner cases & random vertices
        //   Bone 0: Identity
        //   Bone 1: +90 deg rotation about Z + translation (+100, -50, +25)
        //   Bone 2: 1.5x X, 0.5x Y, -1.0x Z scale + translation (-200, +300, -150)
        //   Bone 3: Shear + 90 deg rotation about X + translation (+500, +500, -400)
        // ---------------------------------------------------------------------
        load_bone_matrix(2'd0,
             12'sd256,   12'sd0,    12'sd0,
             12'sd0,     12'sd256,  12'sd0,
             12'sd0,     12'sd0,    12'sd256,
             12'sd0,     12'sd0,    12'sd0);

        load_bone_matrix(2'd1,
             12'sd0,    -12'sd256,  12'sd0,
             12'sd256,   12'sd0,    12'sd0,
             12'sd0,     12'sd0,    12'sd256,
             12'sd100,  -12'sd50,   12'sd25);

        load_bone_matrix(2'd2,
             12'sd384,   12'sd0,    12'sd0,
             12'sd0,     12'sd128,  12'sd0,
             12'sd0,     12'sd0,   -12'sd256,
            -12'sd200,   12'sd300, -12'sd150);

        load_bone_matrix(2'd3,
             12'sd256,   12'sd64,   12'sd0,
             12'sd0,     12'sd0,   -12'sd256,
             12'sd0,     12'sd256,  12'sd0,
             12'sd500,   12'sd500, -12'sd400);

        // Directed edge cases in addr 0..4 of every lane
        for (l = 0; l < N_LANES; l = l + 1) begin
            // addr 0: pure identity (bone 0, w_sum = 256 via 128+128? single bone 255)
            load_vertex(l[4:0], 11'd0,  12'sd120, -12'sd80,  12'sd40,  8'd255, 8'd0,   8'd0,   8'd0);
            // addr 1: exact 50/50 blend (w_sum = 256 exact power of 2)
            load_vertex(l[4:0], 11'd1,  12'sd400,  12'sd200, -12'sd300, 8'd128, 8'd128, 8'd0,   8'd0);
            // addr 2: zero weights -> bone-0 rigid fallback
            load_vertex(l[4:0], 11'd2, -12'sd512,  12'sd777, -12'sd123, 8'd0,   8'd0,   8'd0,   8'd0);
            // addr 3: saturation stress test (large coordinates & max weights w_sum = 1020)
            load_vertex(l[4:0], 11'd3,  12'sd2047, -12'sd2048, 12'sd2000, 8'd255, 8'd255, 8'd255, 8'd255);
            // addr 4: unnormalized 3-bone weights (w_sum = 300)
            load_vertex(l[4:0], 11'd4, -12'sd300, -12'sd400,  12'sd500, 8'd100, 8'd100, 8'd100, 8'd0);

            // addr 5..V_DEPTH-1: pseudorandom vertices and weights
            for (a = 5; a < V_DEPTH; a = a + 1) begin
                rvx = ($random(seed) % 2048);
                rvy = ($random(seed) % 2048);
                rvz = ($random(seed) % 2048);
                rw0 = $random(seed) & 8'hFF;
                rw1 = $random(seed) & 8'hFF;
                rw2 = $random(seed) & 8'hFF;
                rw3 = $random(seed) & 8'hFF;
                load_vertex(l[4:0], a[10:0], rvx[11:0], rvy[11:0], rvz[11:0],
                            rw0[7:0], rw1[7:0], rw2[7:0], rw3[7:0]);
            end
        end

        run_and_check(V_DEPTH);

        // ---------------------------------------------------------------------
        // Pass 2: Reload random bone matrices and re-skin a partial batch
        // ---------------------------------------------------------------------
        for (l = 0; l < 4; l = l + 1) begin
            load_bone_matrix(l[1:0],
                $random(seed) % 512, $random(seed) % 512, $random(seed) % 512,
                $random(seed) % 512, $random(seed) % 512, $random(seed) % 512,
                $random(seed) % 512, $random(seed) % 512, $random(seed) % 512,
                $random(seed) % 1024, $random(seed) % 1024, $random(seed) % 1024);
        end

        run_and_check(V_DEPTH);

        $display("PASS");
        $finish;
    end

endmodule
