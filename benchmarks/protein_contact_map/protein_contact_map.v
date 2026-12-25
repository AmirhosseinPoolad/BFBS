// protein_contact_map.v
// Protein C-alpha 3D residue-residue contact map and TM-score rational
// similarity matrix accelerator.
//
// Computes pairwise squared Euclidean distances d^2 = dx^2 + dy^2 + dz^2
// between a broadcast N_Q-residue query block and N_LANES parallel target
// protein-chain databases stored in private on-chip BRAMs. For each target
// residue, classifies contacts (d^2 <= r2_cut), writes the N_Q-bit contact
// map row into per-lane contact BRAM, tracks the longest contiguous contact
// run (secondary-structure diagonal motif), and accumulates the piecewise
// rational TM-score weight 255 / (1 + d^2 / d0^2) with d0^2 = 4 * 2^d0_shift.
//
// Pure Verilog-2005.

module protein_tm_weight (
    input  wire [21:0] d2,
    input  wire [3:0]  d0_shift,
    output reg  [7:0]  weight
);
    wire [21:0] u_shifted = d2 >> d0_shift;
    wire [7:0]  u         = u_shifted[7:0];
    wire        u_ge_256  = |u_shifted[21:8];
    wire        u_ge_512  = |u_shifted[21:9];

    always @* begin
        if (u_ge_512) begin
            weight = 8'd0;
        end else if (u_ge_256) begin
            weight = 8'd2;
        end else if (u[7]) begin
            // x = d^2 / d0^2 in [32, 64)
            weight = u[6] ? 8'd5 : 8'd7;
        end else if (u[6]) begin
            // x in [16, 32)
            case (u[5:4])
                2'd0:    weight = 8'd14;
                2'd1:    weight = 8'd12;
                2'd2:    weight = 8'd10;
                default: weight = 8'd9;
            endcase
        end else if (u[5]) begin
            // x in [8, 16)
            case (u[4:2])
                3'd0:    weight = 8'd27;
                3'd1:    weight = 8'd25;
                3'd2:    weight = 8'd23;
                3'd3:    weight = 8'd21;
                3'd4:    weight = 8'd19;
                3'd5:    weight = 8'd18;
                3'd6:    weight = 8'd17;
                default: weight = 8'd16;
            endcase
        end else if (u[4]) begin
            // x in [4, 8)
            case (u[3:1])
                3'd0:    weight = 8'd50;
                3'd1:    weight = 8'd45;
                3'd2:    weight = 8'd42;
                3'd3:    weight = 8'd38;
                3'd4:    weight = 8'd36;
                3'd5:    weight = 8'd33;
                3'd6:    weight = 8'd31;
                default: weight = 8'd29;
            endcase
        end else if (u[3]) begin
            // x in [2, 4)
            case (u[2:0])
                3'd0:    weight = 8'd85;
                3'd1:    weight = 8'd78;
                3'd2:    weight = 8'd73;
                3'd3:    weight = 8'd68;
                3'd4:    weight = 8'd64;
                3'd5:    weight = 8'd60;
                3'd6:    weight = 8'd57;
                default: weight = 8'd54;
            endcase
        end else if (u[2]) begin
            // x in [1, 2)
            case (u[1:0])
                2'd0:    weight = 8'd128;
                2'd1:    weight = 8'd113;
                2'd2:    weight = 8'd102;
                default: weight = 8'd93;
            endcase
        end else begin
            // x in [0, 1)
            case (u[1:0])
                2'd0:    weight = 8'd255;
                2'd1:    weight = 8'd204;
                2'd2:    weight = 8'd170;
                default: weight = 8'd146;
            endcase
        end
    end
endmodule


module protein_lane #(
    parameter N_Q       = 16,
    parameter RES_DEPTH = 16384,
    parameter Q_W       = 4,
    parameter ADDR_W    = 14
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  coord_we,
    input  wire [ADDR_W-1:0]     coord_waddr,
    input  wire [29:0]           coord_wdata,
    input  wire [ADDR_W-1:0]     scan_raddr,
    input  wire                  valid_s1,
    input  wire                  valid_s2,
    input  wire [ADDR_W-1:0]     addr_s2,
    input  wire                  clear_acc,
    input  wire [N_Q*10-1:0]     qx_flat,
    input  wire [N_Q*10-1:0]     qy_flat,
    input  wire [N_Q*10-1:0]     qz_flat,
    input  wire [20:0]           r2_cut,
    input  wire [3:0]            d0_shift,
    input  wire [ADDR_W-1:0]     rd_addr,
    output wire [N_Q-1:0]        rd_contact,
    output reg  [23:0]           tm_acc_out,
    output reg  [Q_W:0]          max_run_out
);
    // Target C-alpha coordinate BRAM: {tx[9:0], ty[9:0], tz[9:0]}
    reg [29:0] coord_mem [0:RES_DEPTH-1];
    reg [29:0] coord_rdata;

    always @(posedge clk) begin
        if (coord_we)
            coord_mem[coord_waddr] <= coord_wdata;
        coord_rdata <= coord_mem[scan_raddr];
    end

    wire signed [9:0] tx = coord_rdata[29:20];
    wire signed [9:0] ty = coord_rdata[19:10];
    wire signed [9:0] tz = coord_rdata[9:0];

    // Stage 1: pairwise squared Euclidean distances (registered into d2_reg)
    // Stage 2: contact mask + piecewise rational TM-score weight
    wire [N_Q-1:0]   contact_comb;
    wire [N_Q*8-1:0] w_flat;

    genvar q;
    generate
        for (q = 0; q < N_Q; q = q + 1) begin : gen_q
            wire signed [9:0]  qx_q = qx_flat[q*10 +: 10];
            wire signed [9:0]  qy_q = qy_flat[q*10 +: 10];
            wire signed [9:0]  qz_q = qz_flat[q*10 +: 10];

            wire signed [10:0] dx_q = $signed({tx[9], tx}) - $signed({qx_q[9], qx_q});
            wire signed [10:0] dy_q = $signed({ty[9], ty}) - $signed({qy_q[9], qy_q});
            wire signed [10:0] dz_q = $signed({tz[9], tz}) - $signed({qz_q[9], qz_q});

            wire signed [21:0] dx2_q = dx_q * dx_q;
            wire signed [21:0] dy2_q = dy_q * dy_q;
            wire signed [21:0] dz2_q = dz_q * dz_q;

            wire [21:0] d2_xy_q = {1'b0, dx2_q[20:0]} + {1'b0, dy2_q[20:0]};
            wire [21:0] d2_q    = d2_xy_q + {1'b0, dz2_q[20:0]};

            reg [21:0] d2_reg;
            always @(posedge clk) begin
                if (valid_s1)
                    d2_reg <= d2_q;
            end

            assign contact_comb[q] = (d2_reg <= {1'b0, r2_cut});

            protein_tm_weight u_tmw (
                .d2       (d2_reg),
                .d0_shift (d0_shift),
                .weight   (w_flat[q*8 +: 8])
            );
        end
    endgenerate

    // Balanced binary adder tree over N_Q 8-bit TM-score weights
    wire [8+Q_W-1:0] sum_tree [0:2*N_Q-2];
    genvar t;
    generate
        for (t = 0; t < N_Q; t = t + 1) begin : gen_sum_leaf
            assign sum_tree[N_Q - 1 + t] = {{Q_W{1'b0}}, w_flat[t*8 +: 8]};
        end
        for (t = 0; t < N_Q - 1; t = t + 1) begin : gen_sum_node
            assign sum_tree[t] = sum_tree[2*t + 1] + sum_tree[2*t + 2];
        end
    endgenerate
    wire [8+Q_W-1:0] w_sum = sum_tree[0];

    // Longest contiguous contact run across the N_Q query window
    wire [Q_W:0] run_len  [0:N_Q-1];
    wire [Q_W:0] rmax_len [0:N_Q-1];
    assign run_len[0]  = {{Q_W{1'b0}}, contact_comb[0]};
    assign rmax_len[0] = run_len[0];

    genvar r;
    generate
        for (r = 1; r < N_Q; r = r + 1) begin : gen_run
            assign run_len[r]  = contact_comb[r] ? (run_len[r-1] + {{Q_W{1'b0}}, 1'b1}) : {(Q_W+1){1'b0}};
            assign rmax_len[r] = (run_len[r] > rmax_len[r-1]) ? run_len[r] : rmax_len[r-1];
        end
    endgenerate
    wire [Q_W:0] row_max_run = rmax_len[N_Q-1];

    // Output contact-map BRAM: N_Q-bit contact bitmask per target residue
    reg [N_Q-1:0] contact_mem [0:RES_DEPTH-1];
    reg [N_Q-1:0] contact_rdata;

    always @(posedge clk) begin
        if (valid_s2)
            contact_mem[addr_s2] <= contact_comb;
        contact_rdata <= contact_mem[rd_addr];
    end
    assign rd_contact = contact_rdata;

    // Running TM-score accumulator and max contiguous contact run
    always @(posedge clk) begin
        if (!rst_n) begin
            tm_acc_out  <= 24'd0;
            max_run_out <= {(Q_W+1){1'b0}};
        end else if (clear_acc) begin
            tm_acc_out  <= 24'd0;
            max_run_out <= {(Q_W+1){1'b0}};
        end else if (valid_s2) begin
            tm_acc_out <= tm_acc_out + {{(24-(8+Q_W)){1'b0}}, w_sum};
            if (row_max_run > max_run_out)
                max_run_out <= row_max_run;
        end
    end
endmodule


module protein_contact_map #(
    parameter N_LANES   = 128,
    parameter N_Q       = 16,
    parameter RES_DEPTH = 16384,
    parameter LANE_W    = (N_LANES   <= 2) ? 1 : $clog2(N_LANES),
    parameter Q_W       = (N_Q       <= 2) ? 1 : $clog2(N_Q),
    parameter ADDR_W    = (RES_DEPTH <= 2) ? 1 : $clog2(RES_DEPTH)
)(
    input  wire              clk,
    input  wire              rst_n,
    // Write/config interface (active when !busy):
    //   wr_mode == 2'b01: write query residue lane_sel[Q_W-1:0], wr_data = {qx,qy,qz}
    //   wr_mode == 2'b10: write target residue (lane_sel, res_addr), wr_data = {tx,ty,tz}
    //   wr_mode == 2'b11: write config r2_cut = wr_data[20:0], d0_shift = wr_data[24:21],
    //                     n_res_m1 = res_addr
    input  wire [1:0]        wr_mode,
    input  wire [LANE_W-1:0] lane_sel,
    input  wire [ADDR_W-1:0] res_addr,
    input  wire [29:0]       wr_data,
    // Scan control
    input  wire              start,
    output reg               busy,
    output reg               done,
    // Readout (2-cycle registered latency from lane_sel/res_addr)
    output reg  [N_Q-1:0]    rd_contact_mask,
    output reg  [23:0]       rd_tm_score,
    output reg  [Q_W:0]      rd_max_run
);
    // Broadcast query block coordinates
    reg [N_Q*10-1:0] qx_flat;
    reg [N_Q*10-1:0] qy_flat;
    reg [N_Q*10-1:0] qz_flat;

    genvar gq;
    generate
        for (gq = 0; gq < N_Q; gq = gq + 1) begin : gen_qreg
            always @(posedge clk) begin
                if (!rst_n) begin
                    qx_flat[gq*10 +: 10] <= 10'd0;
                    qy_flat[gq*10 +: 10] <= 10'd0;
                    qz_flat[gq*10 +: 10] <= 10'd0;
                end else if ((wr_mode == 2'b01) && !busy && (lane_sel[Q_W-1:0] == gq)) begin
                    qx_flat[gq*10 +: 10] <= wr_data[29:20];
                    qy_flat[gq*10 +: 10] <= wr_data[19:10];
                    qz_flat[gq*10 +: 10] <= wr_data[9:0];
                end
            end
        end
    endgenerate

    // Scoring configuration registers
    reg [20:0]       r2_cut;
    reg [3:0]        d0_shift;
    reg [ADDR_W-1:0] n_res_m1;

    always @(posedge clk) begin
        if (!rst_n) begin
            r2_cut   <= 21'd1024; // default 8.0 A cutoff (32^2 in 0.25 A units)
            d0_shift <= 4'd6;     // default d0^2 = 4 * 2^6 = 256 (d0 = 4.0 A)
            n_res_m1 <= {ADDR_W{1'b0}};
        end else if ((wr_mode == 2'b11) && !busy) begin
            r2_cut   <= wr_data[20:0];
            d0_shift <= wr_data[24:21];
            n_res_m1 <= res_addr;
        end
    end

    // Lockstep scan FSM and pipeline tracking
    reg              scan_active;
    reg [ADDR_W-1:0] scan_addr;
    reg              valid_s1;
    reg [ADDR_W-1:0] addr_s1;
    reg              valid_s2;
    reg [ADDR_W-1:0] addr_s2;

    wire clear_acc = start && !busy;

    always @(posedge clk) begin
        if (!rst_n) begin
            busy        <= 1'b0;
            done        <= 1'b0;
            scan_active <= 1'b0;
            scan_addr   <= {ADDR_W{1'b0}};
            valid_s1    <= 1'b0;
            addr_s1     <= {ADDR_W{1'b0}};
            valid_s2    <= 1'b0;
            addr_s2     <= {ADDR_W{1'b0}};
        end else begin
            valid_s1 <= scan_active;
            addr_s1  <= scan_addr;
            valid_s2 <= valid_s1;
            addr_s2  <= addr_s1;

            if (start && !busy) begin
                busy        <= 1'b1;
                done        <= 1'b0;
                scan_active <= 1'b1;
                scan_addr   <= {ADDR_W{1'b0}};
            end else if (busy) begin
                if (scan_active) begin
                    if (scan_addr == n_res_m1) begin
                        scan_active <= 1'b0;
                    end else begin
                        scan_addr <= scan_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                    end
                end
                if (valid_s2 && !valid_s1 && !scan_active) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

    // Parallel target-chain lanes
    wire [N_LANES*N_Q-1:0]     lane_contact_all;
    wire [N_LANES*24-1:0]      lane_tm_all;
    wire [N_LANES*(Q_W+1)-1:0] lane_run_all;

    genvar gl;
    generate
        for (gl = 0; gl < N_LANES; gl = gl + 1) begin : gen_lane
            wire coord_we_l = (wr_mode == 2'b10) && !busy && (lane_sel == gl);

            protein_lane #(
                .N_Q       (N_Q),
                .RES_DEPTH (RES_DEPTH),
                .Q_W       (Q_W),
                .ADDR_W    (ADDR_W)
            ) u_lane (
                .clk         (clk),
                .rst_n       (rst_n),
                .coord_we    (coord_we_l),
                .coord_waddr (res_addr),
                .coord_wdata (wr_data),
                .scan_raddr  (scan_addr),
                .valid_s1    (valid_s1),
                .valid_s2    (valid_s2),
                .addr_s2     (addr_s2),
                .clear_acc   (clear_acc),
                .qx_flat     (qx_flat),
                .qy_flat     (qy_flat),
                .qz_flat     (qz_flat),
                .r2_cut      (r2_cut),
                .d0_shift    (d0_shift),
                .rd_addr     (res_addr),
                .rd_contact  (lane_contact_all[gl*N_Q +: N_Q]),
                .tm_acc_out  (lane_tm_all[gl*24 +: 24]),
                .max_run_out (lane_run_all[gl*(Q_W+1) +: (Q_W+1)])
            );
        end
    endgenerate

    // Registered lane readout mux (matches 1-cycle BRAM read latency)
    reg [LANE_W-1:0] lane_sel_d1;
    reg [N_Q-1:0]    mux_contact;
    reg [23:0]       mux_tm;
    reg [Q_W:0]      mux_run;

    integer ml;
    always @* begin
        mux_contact = {N_Q{1'b0}};
        mux_tm      = 24'd0;
        mux_run     = {(Q_W+1){1'b0}};
        for (ml = 0; ml < N_LANES; ml = ml + 1) begin
            if (lane_sel_d1 == ml) begin
                mux_contact = lane_contact_all[ml*N_Q +: N_Q];
                mux_tm      = lane_tm_all[ml*24 +: 24];
                mux_run     = lane_run_all[ml*(Q_W+1) +: (Q_W+1)];
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            lane_sel_d1     <= {LANE_W{1'b0}};
            rd_contact_mask <= {N_Q{1'b0}};
            rd_tm_score     <= 24'd0;
            rd_max_run      <= {(Q_W+1){1'b0}};
        end else begin
            lane_sel_d1     <= lane_sel;
            rd_contact_mask <= mux_contact;
            rd_tm_score     <= mux_tm;
            rd_max_run      <= mux_run;
        end
    end
endmodule
