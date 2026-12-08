// 2D-mesh network-on-chip: MX x MY wormhole routers with dimension-ordered (XY) routing.
//
// Router: 5 ports (0 local, 1 north (y-1), 2 east (x+1), 3 south (y+1), 4 west (x-1)), a DEPTH-flit
// input FIFO per port, XY route computation on head flits, per-output round-robin allocation
// held for the whole packet (wormhole, released by the tail flit), 5x5 crossbar. Links use
// valid/ready; ready = downstream FIFO not full, so link handshakes stay registered-state based.
// XY routing on a mesh is deadlock free and keeps per source/destination packet order.
//
// Flit: {head, tail, payload[31:0]}; a head flit carries the destination node in payload[7:0]
// (node = y * MX + x). Single-flit packets set head and tail.
// Host access (one network interface per node behind a narrow port):
//   inj_valid/inj_node/inj_flit/inj_ready : write a flit into node inj_node's local input
//   ej_node/ej_valid/ej_flit/ej_ready     : read node ej_node's local output
//   ej_pending                            : per-node "local output has a flit"
module noc_mesh #(
    parameter int MX    = 4,
    parameter int MY    = 4,
    parameter int DEPTH = 4
) (
    input  logic                       clk,
    input  logic                       rst,
    input  logic                       inj_valid,
    input  logic [$clog2(MX*MY)-1:0]   inj_node,
    input  logic [33:0]                inj_flit,
    output logic                       inj_ready,
    input  logic [$clog2(MX*MY)-1:0]   ej_node,
    output logic                       ej_valid,
    output logic [33:0]                ej_flit,
    input  logic                       ej_ready,
    output logic [MX*MY-1:0]           ej_pending
);
    localparam int NN = MX * MY;
    localparam int NW = $clog2(NN);

    // link wires: per node, per port, router inputs and outputs
    // link wires, flattened: index n*5 + port
    logic [NN*5-1:0]        in_v, in_r, out_v, out_r;
    logic [NN*5-1:0][33:0]  in_f, out_f;
    logic [NN-1:0]          loc_in_r, loc_out_v;     // local ports, gathered for the host muxes
    logic [NN-1:0][33:0]    loc_out_f;

    for (genvar n = 0; n < NN; n++) begin : g_node
        localparam int X = n % MX, Y = n / MX;
        // local port <-> host
        assign in_v[(n)*5+0] = inj_valid && inj_node == NW'(n);
        assign in_f[(n)*5+0] = inj_flit;
        assign out_r[(n)*5+0] = ej_ready && ej_node == NW'(n);
        assign ej_pending[n] = out_v[(n)*5+0];
        // mesh links (edge ports tied off)
        if (Y > 0) begin : g_n
            assign in_v[(n)*5+1] = out_v[(n-MX)*5+3]; assign in_f[(n)*5+1] = out_f[(n-MX)*5+3]; assign out_r[(n)*5+1] = in_r[(n-MX)*5+3];
        end else begin : g_n0
            assign in_v[(n)*5+1] = 1'b0; assign in_f[(n)*5+1] = '0; assign out_r[(n)*5+1] = 1'b0;
        end
        if (X < MX - 1) begin : g_e
            assign in_v[(n)*5+2] = out_v[(n+1)*5+4]; assign in_f[(n)*5+2] = out_f[(n+1)*5+4]; assign out_r[(n)*5+2] = in_r[(n+1)*5+4];
        end else begin : g_e0
            assign in_v[(n)*5+2] = 1'b0; assign in_f[(n)*5+2] = '0; assign out_r[(n)*5+2] = 1'b0;
        end
        if (Y < MY - 1) begin : g_s
            assign in_v[(n)*5+3] = out_v[(n+MX)*5+1]; assign in_f[(n)*5+3] = out_f[(n+MX)*5+1]; assign out_r[(n)*5+3] = in_r[(n+MX)*5+1];
        end else begin : g_s0
            assign in_v[(n)*5+3] = 1'b0; assign in_f[(n)*5+3] = '0; assign out_r[(n)*5+3] = 1'b0;
        end
        if (X > 0) begin : g_w
            assign in_v[(n)*5+4] = out_v[(n-1)*5+2]; assign in_f[(n)*5+4] = out_f[(n-1)*5+2]; assign out_r[(n)*5+4] = in_r[(n-1)*5+2];
        end else begin : g_w0
            assign in_v[(n)*5+4] = 1'b0; assign in_f[(n)*5+4] = '0; assign out_r[(n)*5+4] = 1'b0;
        end

        logic [4:0][33:0] rif, rof;
        for (genvar p = 0; p < 5; p++) begin : g_p
            assign rif[p]          = in_f[n*5 + p];
            assign out_f[n*5 + p]  = rof[p];
        end
        assign loc_in_r[n]  = in_r[n*5];
        assign loc_out_v[n] = out_v[n*5];
        assign loc_out_f[n] = rof[0];
        noc_router #(.MX(MX), .MY(MY), .X(X), .Y(Y), .DEPTH(DEPTH)) u_r (
            .clk(clk), .rst(rst),
            .in_v(in_v[n*5 +: 5]), .in_f(rif), .in_r(in_r[n*5 +: 5]),
            .out_v(out_v[n*5 +: 5]), .out_f(rof), .out_r(out_r[n*5 +: 5]));
    end

    assign inj_ready = loc_in_r[inj_node];
    assign ej_valid  = loc_out_v[ej_node];
    assign ej_flit   = loc_out_f[ej_node];
endmodule

module noc_router #(
    parameter int MX = 4, MY = 4, X = 0, Y = 0, DEPTH = 4
) (
    input  logic             clk,
    input  logic             rst,
    input  logic [4:0]       in_v,
    input  logic [4:0][33:0] in_f,
    output logic [4:0]       in_r,
    output logic [4:0]       out_v,
    output logic [4:0][33:0] out_f,
    input  logic [4:0]       out_r
);
    localparam int PW = $clog2(DEPTH);

    // ------------------------------------------------------------ input FIFOs + route compute
    logic [4:0]        hv;          // FIFO non-empty
    logic [4:0][33:0]  hf;          // FIFO head flit
    logic [4:0]        hhead, htail;// its head / tail bits
    logic [4:0]        pop;
    logic [4:0][2:0]   want;        // requested output for the head flit (valid when it is a head)
    for (genvar i = 0; i < 5; i++) begin : g_in
        logic [DEPTH-1:0][33:0] q;
        logic [PW-1:0]          wp, rp;
        logic [PW:0]            cnt;
        wire push = in_v[i] && in_r[i];
        assign in_r[i] = cnt != (PW+1)'(DEPTH);
        assign hv[i]   = cnt != 0;
        assign hf[i]   = q[rp];
        assign hhead[i] = hf[i][33];
        assign htail[i] = hf[i][32];
        always_ff @(posedge clk) begin
            if (rst) begin wp <= '0; rp <= '0; cnt <= '0; end
            else begin
                if (push) wp <= wp + 1'b1;
                if (pop[i]) rp <= rp + 1'b1;
                cnt <= cnt + (push ? 1'b1 : 1'b0) - (pop[i] ? 1'b1 : 1'b0);
            end
            for (int k = 0; k < DEPTH; k++) if (push && wp == PW'(k)) q[k] <= in_f[i];
        end
        // XY routing on the destination in the head flit
        wire [7:0] dst = hf[i][7:0];
        wire [7:0] dx = dst % 8'(MX), dy = dst / 8'(MX);
        assign want[i] = (dx > 8'(X)) ? 3'd2 : (dx < 8'(X)) ? 3'd4 :
                         (dy > 8'(Y)) ? 3'd3 : (dy < 8'(Y)) ? 3'd1 : 3'd0;
    end

    // ------------------------------------------------------------ output allocation (wormhole)
    logic [4:0]       obusy;        // output held by a packet
    logic [4:0][2:0]  owner;        // input holding the output
    logic [4:0]       ibusy;        // input holds an output
    logic [4:0][2:0]  rr;           // round-robin pointer per output
    always_ff @(posedge clk) begin
        if (rst) begin
            obusy <= '0; ibusy <= '0; rr <= '0;
        end else begin
            logic [4:0] ib;
            ib = ibusy;
            for (int o = 0; o < 5; o++) begin
                if (obusy[o]) begin
                    // release after the tail flit leaves
                    if (out_v[o] && out_r[o] && htail[owner[o]]) begin
                        obusy[o] <= 1'b0; ib[owner[o]] = 1'b0;
                    end
                end else begin
                    // grant the first requesting input after the round-robin pointer
                    logic found; logic [2:0] g;
                    found = 1'b0; g = '0;
                    for (int k = 1; k <= 5; k++) begin
                        int i; i = (int'(rr[o]) + k) % 5;
                        if (!found && hv[i] && hhead[i] && !ib[i] && want[i] == 3'(o)) begin
                            found = 1'b1; g = 3'(i);
                        end
                    end
                    if (found) begin
                        obusy[o] <= 1'b1; owner[o] <= g; rr[o] <= g; ib[g] = 1'b1;
                    end
                end
            end
            ibusy <= ib;
        end
    end

    // ------------------------------------------------------------ crossbar
    always_comb begin
        pop = '0;
        for (int o = 0; o < 5; o++) begin
            out_v[o] = obusy[o] && hv[owner[o]];
            out_f[o] = hf[owner[o]];
            if (out_v[o] && out_r[o]) pop[owner[o]] = 1'b1;
        end
    end
endmodule
