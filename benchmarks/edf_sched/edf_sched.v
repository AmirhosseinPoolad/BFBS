// Hardware real-time scheduler: preemptive EDF (earliest deadline first) for NT periodic tasks
// with implicit deadlines (RTOS co-processor).
// Per task: period and first-release offset (host programmed), enable, next release time,
// absolute deadline of the pending job, pending flag. On every time tick, tasks whose release
// time equals the current time release a job (deadline = now + period); if the previous job is
// still pending, a deadline miss is counted. The CPU signals completion of the running job (done).
// Every cycle the scheduler selects, among pending jobs, the earliest absolute deadline
// (wrap-safe signed comparison; ties -> lowest task index) by a linear scan, and reports
// run_task / run_valid. Per-task completed-job and missed-deadline counters live in BRAM
// (read-modify-write on events; host read port).
module edf_sched #(
    parameter NT = 16,
    parameter TB = 4,
    parameter W  = 24
) (
    input  wire          clk,
    input  wire          rst,
    // host programming
    input  wire          cfg_we,
    input  wire [TB-1:0] cfg_task,
    input  wire [W-1:0]  cfg_period,
    input  wire [W-1:0]  cfg_offset,
    input  wire          cfg_enable,
    // time and CPU interface
    input  wire          tick,
    input  wire          done,           // running job (run_task) completed
    output reg           run_valid,
    output reg  [TB-1:0] run_task,
    output reg  [W-1:0]  now,
    // statistics
    input  wire [TB-1:0] st_task,
    output reg  [15:0]   st_done,
    output reg  [15:0]   st_miss
);
    reg [NT*W-1:0] period, rel, dl;
    reg [NT-1:0]   en, pend;
    integer i;

    // selection: linear EDF scan over pending jobs
    reg [TB-1:0] best; reg found; reg [W-1:0] bdl; reg [W-1:0] diff;
    always @(*) begin
        found = 1'b0; best = 0; bdl = 0;
        for (i = 0; i < NT; i = i + 1) begin
            diff = dl[i*W +: W] - bdl;
            if (pend[i] && (!found || diff[W-1])) begin found = 1'b1; best = i; bdl = dl[i*W +: W]; end
        end
    end

    wire [NT-1:0] release_now;
    genvar g;
    generate for (g = 0; g < NT; g = g + 1) begin : rl
        assign release_now[g] = tick && en[g] && rel[g*W +: W] == now;
    end endgenerate
    wire done_ok = done && run_valid && pend[run_task];

    always @(posedge clk) begin
        if (rst) begin
            now <= 0; en <= 0; pend <= 0; run_valid <= 1'b0; run_task <= 0;
        end else begin
            if (tick) now <= now + 1'b1;
            for (i = 0; i < NT; i = i + 1) begin
                if (cfg_we && cfg_task == i) begin
                    period[i*W +: W] <= cfg_period; en[i] <= cfg_enable; pend[i] <= 1'b0;
                    rel[i*W +: W] <= now + cfg_offset;
                end else begin
                    if (done_ok && run_task == i) pend[i] <= 1'b0;
                    if (release_now[i]) begin
                        pend[i] <= 1'b1;
                        dl[i*W +: W]  <= now + period[i*W +: W];
                        rel[i*W +: W] <= now + period[i*W +: W];
                    end
                end
            end
            run_valid <= found;
            run_task  <= best;
        end
    end

    // statistics: completed-job counters in BRAM (read-modify-write with forwarding),
    // missed-deadline counters in registers (several tasks can miss on the same tick)
    reg [15:0] sdone [0:NT-1];
    reg [NT*16-1:0] smiss;
    wire [NT-1:0] missv = release_now & pend & ~(done_ok ? ({{(NT-1){1'b0}}, 1'b1} << run_task) : {NT{1'b0}});
    reg d1; reg [TB-1:0] dt1; reg [15:0] dv1;
    reg clearing; reg [TB-1:0] ccnt;                // post-reset clear sweep of the counter RAM
    always @(posedge clk) begin
        if (rst) begin clearing <= 1'b1; ccnt <= 0; end
        else if (clearing) begin ccnt <= ccnt + 1'b1; if (ccnt == NT - 1) clearing <= 1'b0; end
    end
    always @(posedge clk) begin
        d1  <= done_ok && !rst; dt1 <= run_task;
        dv1 <= (d1 && dt1 == run_task) ? dv1 + 1'b1 : sdone[run_task];
        if (clearing) sdone[ccnt] <= 16'd0;
        else if (d1) sdone[dt1] <= dv1 + 1'b1;
        st_done <= sdone[st_task];
        for (i = 0; i < NT; i = i + 1)
            if (rst) smiss[i*16 +: 16] <= 0;
            else if (missv[i]) smiss[i*16 +: 16] <= smiss[i*16 +: 16] + 1'b1;
        st_miss <= smiss[st_task*16 +: 16];
    end
endmodule
