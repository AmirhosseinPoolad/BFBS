// Testbench of qstate_sim. Each qs_test drives one instance through its ports and follows the state with an integer model:
//   - random commands (all operations, targets, controls, polarities, unitary and arbitrary matrices, extreme amplitudes),
//     every amplitude read back and compared bit by bit after each of them (256 banks: a probability, which is an exact
//     sum over all amplitudes, and four amplitudes after each command, all amplitudes every 100 commands)
//   - circuits with a known result: quantum Fourier transform of basis states, Grover search, GHZ state and its collapse
//   - response stalls, command inputs changed after acceptance, clocks per gate, reset at every phase of each operation
`timescale 1ns/1ps
module qs_test #(
  parameter int N = 6,
  parameter int LP = 2,
  parameter int NCMD = 100,
  parameter bit SHORT = 0,                      // fewer directed cases in modes 1 to 3
  parameter int MODE = 0                        // 0: full program, 1: wide data path, 2: default size, 3: many qubits
) (
  input  logic clk,
  output logic done,
  output int   errs,
  output int   checks
);
  localparam int S = 1 << N;
  localparam int W = 1 << (N - LP);
  localparam real PI = 3.14159265358979323846;

  logic         rst = 1'b1;
  logic         cmd_valid = 1'b0, cmd_ready, rsp_valid, rsp_ready = 1'b0, rsp_bit, rsp_err;
  logic [2:0]   cmd_op = '0;
  logic [4:0]   cmd_target = '0;
  logic [N-1:0] cmd_ctrl = '0, cmd_index = '0;
  logic [143:0] cmd_mat = '0;
  logic [23:0]  cmd_rand = '0;
  logic [25:0]  rsp_p0, rsp_p1;
  logic [49:0]  rsp_amp;

  // The clock of a finished instance stops, so that it costs no simulation time while the others run.
  logic ck;
  assign ck = clk && !done;
  qstate_sim #(.N(N), .LP(LP)) dut (.clk(ck), .*);

  task automatic note(input string what);
    $display("N=%0d LP=%0d t=%0t %s", N, LP, $time, what);
    $fflush;
  endtask

  // ---------------------------------------------------------------- model
  logic signed [24:0] mr [S];
  logic signed [24:0] mi [S];
  logic               x_bit, x_err;
  logic [25:0]        x_p0, x_p1;
  logic [49:0]        x_amp;
  int                 x_exp;
  int n_op [8];
  int n_sat = 0, n_err = 0, n_out0 = 0, n_out1 = 0, n_skip = 0, n_hi = 0, n_lo = 0, n_stall = 0;
  int n_expo [16];

  function automatic logic signed [24:0] rs(input longint v, input int sh);
    longint q;
    q = (v + (longint'(1) << (sh - 1))) >>> sh;
    if (q > 64'sd16777215)  begin q = 64'sd16777215;  n_sat++; end
    if (q < -64'sd16777216) begin q = -64'sd16777216; n_sat++; end
    return q[24:0];
  endfunction

  task automatic m_gate(input int t, input logic [N-1:0] ctrl, input logic [N-1:0] idx, input logic [143:0] m, input int sh);
    longint u [8];
    longint ar, ai, br, bi;
    int k;
    for (int i = 0; i < 8; i++) u[i] = longint'($signed(m[18*i +: 18]));
    for (int i = 0; i < S; i++) begin
      if (((i >> t) & 1) == 0) begin
        k = i + (1 << t);
        if (((N'(i) ^ idx) & ctrl) != '0) n_skip++;
        else if (mr[i] != 0 || mi[i] != 0 || mr[k] != 0 || mi[k] != 0) begin
          ar = longint'(mr[i]); ai = longint'(mi[i]); br = longint'(mr[k]); bi = longint'(mi[k]);
          mr[i] = rs(u[0]*ar - u[1]*ai + u[2]*br - u[3]*bi, sh);
          mi[i] = rs(u[0]*ai + u[1]*ar + u[2]*bi + u[3]*br, sh);
          mr[k] = rs(u[4]*ar - u[5]*ai + u[6]*br - u[7]*bi, sh);
          mi[k] = rs(u[4]*ai + u[5]*ar + u[6]*bi + u[7]*br, sh);
        end
      end
    end
  endtask

  task automatic m_prob(input int t, input logic meas, input logic [23:0] rnd);
    logic [95:0] a [2];
    logic [95:0] p, tot;
    longint r;
    int e;
    logic [143:0] m;
    a[0] = '0; a[1] = '0;
    for (int i = 0; i < S; i++)
      if (mr[i] != 0 || mi[i] != 0)
        a[(i >> t) & 1] += 96'(longint'(mr[i]) * longint'(mr[i]) + longint'(mi[i]) * longint'(mi[i]));
    x_p0 = a[0][47:22];
    x_p1 = a[1][47:22];
    x_err = (a[0] >> 47) != 0 || (a[1] >> 47) != 0 || (x_p0 == 0 && x_p1 == 0);
    if (x_err) n_err++;
    else if (meas) begin
      tot   = 96'(x_p0) + 96'(x_p1);
      x_bit = ((tot * 96'(rnd)) >> 24) < 96'(x_p1);
      if (x_bit) n_out1++; else n_out0++;
      p = x_bit ? a[1] : a[0];
      e = 0;
      while (p < (96'd1 << 46)) begin p = p << 2; e++; end
      n_expo[e]++;
      x_exp = e;
      p = p >> 24;
      r = longint'(65536.0 / $sqrt(real'(p) / 4194304.0)) + 2;
      while (96'(r) * 96'(r) * p > (96'd1 << 54)) r--;
      m = '0;
      if (x_bit) m[108 +: 18] = r[17:0]; else m[0 +: 18] = r[17:0];
      m_gate(t, '0, '0, m, (e > 0) ? 15 : 16);
      m = '0;
      m[108 +: 18] = 18'h10000;
      m[0 +: 18]   = 18'h10000;
      for (int i = 1; i < e; i++) m_gate(t, '0, '0, m, 15);
    end
  endtask

  // ---------------------------------------------------------------- driver
  function automatic logic [143:0] rnd144();
    return {$urandom, $urandom, $urandom, $urandom, $urandom};
  endfunction
  task automatic bad(input string what);
    errs++;
    if (errs < 20) $display("ERROR N=%0d LP=%0d %s (op %0d target %0d) t=%0t", N, LP, what, n_last, t_last, $time);
  endtask
  int n_last = 0, t_last = 0;

  // One command with its response. Signals change on the falling edge.
  task automatic run(input int op, input int t, input logic [N-1:0] ctrl, input logic [N-1:0] idx,
                     input logic [143:0] m, input logic [23:0] rnd);
    int clocks, want, stall;
    logic [103:0] held;
    n_last = op; t_last = t; n_op[op]++;
    x_bit = 0; x_err = 0; x_p0 = '0; x_p1 = '0; x_amp = '0; x_exp = 0;
    case (op)
      0: begin
        for (int i = 0; i < S; i++) begin mr[i] = '0; mi[i] = '0; end
        mr[idx] = 25'sd8388608;
      end
      1: begin m_gate(t, ctrl, idx, m, 16); if (t >= LP) n_hi++; else n_lo++; end
      2: m_prob(t, 1'b0, rnd);
      3: m_prob(t, 1'b1, rnd);
      4: x_amp = {mi[idx], mr[idx]};
      5: {mi[idx], mr[idx]} = m[49:0];
      default: x_err = 1'b1;
    endcase
    if ($urandom_range(3) == 0) repeat ($urandom_range(3)) @(negedge clk);
    if (!cmd_ready) bad("not ready between commands");
    cmd_valid = 1'b1; cmd_op = 3'(op); cmd_target = 5'(t); cmd_ctrl = ctrl; cmd_index = idx; cmd_mat = m; cmd_rand = rnd;
    @(negedge clk);
    cmd_valid = $urandom_range(1);              // a waiting command must not disturb the running one
    cmd_op = 3'($urandom); cmd_target = 5'($urandom); cmd_ctrl = N'($urandom); cmd_index = N'($urandom);
    cmd_mat = rnd144(); cmd_rand = 24'($urandom);
    clocks = 1;
    while (!rsp_valid) begin
      if (cmd_ready) bad("ready while busy");
      if (clocks > 40 * W + 500) begin bad("no response"); $display("FAIL"); $finish; end
      @(negedge clk);
      clocks++;
    end
    checks++;
    want = (op == 1) ? W + 12 : clocks;
    if (clocks != want) bad($sformatf("gate took %0d clocks", clocks));
    if ({rsp_bit, rsp_err, rsp_p0, rsp_p1, rsp_amp} !== {x_bit, x_err, x_p0, x_p1, x_amp})
      bad($sformatf("response %b %b %h %h %h expected %b %b %h %h %h", rsp_bit, rsp_err, rsp_p0, rsp_p1, rsp_amp,
                    x_bit, x_err, x_p0, x_p1, x_amp));
    held  = {rsp_bit, rsp_err, rsp_p0, rsp_p1, rsp_amp};
    stall = ($urandom_range(4) == 0) ? $urandom_range(5) : 0;
    repeat (stall) begin
      n_stall++;
      @(negedge clk);
      if (!rsp_valid || cmd_ready || held !== {rsp_bit, rsp_err, rsp_p0, rsp_p1, rsp_amp}) bad("response not held");
    end
    cmd_valid = 1'b0;
    rsp_ready = 1'b1;
    @(negedge clk);
    rsp_ready = 1'b0;
    if (rsp_valid) bad("response repeated");
  endtask

  task automatic read_all();
    for (int i = 0; i < S; i++) run(4, 0, '0, N'(i), '0, '0);
  endtask

  // Two of the four words of a 10 / 256 state, every lane twice; the exact sums of the probabilities cover the rest.
  task automatic read_half();
    for (int i = 0; i < S; i++) if ((((i >> LP) ^ i) & 1) == 0) run(4, 0, '0, N'(i), '0, '0);
  endtask

  // Check of the state after a random command.
  task automatic verify(input int c);
    if (MODE == 0) read_all();
    else begin
      run(2, $urandom_range(N - 1), '0, '0, '0, '0);
      repeat (4) run(4, 0, '0, N'($urandom), '0, '0);
      if (c % 100 == 33) read_all();            // before the arbitrary matrices of a group of 40
    end
  endtask

  // ---------------------------------------------------------------- matrices
  function automatic logic [17:0] cf(input real v);
    return 18'($rtoi(v * 65536.0 + (v < 0 ? -0.5 : 0.5)));
  endfunction
  // cos(a), -e^(il) sin(a), e^(ip) sin(a), e^(i(p+l)) cos(a)
  function automatic logic [143:0] umat(input real a, input real p, input real l);
    return {cf($sin(p+l)*$cos(a)), cf($cos(p+l)*$cos(a)), cf($sin(p)*$sin(a)), cf($cos(p)*$sin(a)),
            cf(-$sin(l)*$sin(a)), cf(-$cos(l)*$sin(a)), cf(0.0), cf($cos(a))};
  endfunction
  function automatic logic [143:0] hmat();
    return umat(PI/4, 0.0, PI);
  endfunction
  function automatic logic [143:0] xmat();
    return umat(PI/2, 0.0, PI);
  endfunction
  function automatic logic [143:0] phase(input real l);
    return umat(0.0, 0.0, l);
  endfunction
  function automatic real urand();
    return real'($urandom_range(1000000)) / 1000000.0;
  endfunction
  function automatic logic [143:0] anymat(input int kind);
    logic [143:0] m;
    case (kind)
      0, 1, 2, 3: return umat(urand()*PI, urand()*2*PI, urand()*2*PI);
      4: return hmat();
      5: return xmat();
      6: return phase(PI/4);
      7: begin                                  // extreme elements
        for (int i = 0; i < 8; i++)
          case ($urandom_range(3))
            0: m[18*i +: 18] = 18'h20000;
            1: m[18*i +: 18] = 18'h1ffff;
            2: m[18*i +: 18] = 18'h3ffff;
            default: m[18*i +: 18] = 18'($urandom);
          endcase
        return m;
      end
      default: return rnd144();
    endcase
  endfunction
  function automatic logic [24:0] amp25();
    case ($urandom_range(5))
      0: return 25'h1000000;
      1: return 25'h0ffffff;
      2: return 25'h1ffffff;
      default: return 25'($urandom);
    endcase
  endfunction

  // Largest distance of the state read from the DUT (equal to the model at this point) to a reference.
  real worst;
  task automatic near(input int i, input real er, input real ei);
    real dr, di;
    dr = real'(mr[i]) / 8388608.0 - er;
    di = real'(mi[i]) / 8388608.0 - ei;
    if (dr < 0) dr = -dr;
    if (di < 0) di = -di;
    if (dr > worst) worst = dr;
    if (di > worst) worst = di;
  endtask
  task automatic judge(input string what, input real tol);
    checks++;
    if (worst > tol) bad($sformatf("%s: distance %g", what, worst));
    else note($sformatf("%s: largest distance to theory %.2e", what, worst));
  endtask

  // ---------------------------------------------------------------- programs
  function automatic int brev(input int v);
    int q;
    q = 0;
    for (int i = 0; i < N; i++) if ((v >> i) & 1) q |= 1 << (N - 1 - i);
    return q;
  endfunction

  task automatic qft(input int k);
    real a;
    run(0, 0, '0, N'(k), '0, '0);
    for (int t = N - 1; t >= 0; t--) begin
      run(1, t, '0, '0, hmat(), '0);
      for (int c = t - 1; c >= 0; c--)
        run(1, t, N'(1) << c, N'(1) << c, phase(PI / real'(1 << (t - c))), '0);
    end
    read_all();
    worst = 0;
    for (int j = 0; j < S; j++) begin
      a = 2.0 * PI * real'((longint'(j) * longint'(k)) % S) / real'(S);
      near(brev(j), $cos(a) / $sqrt(real'(S)), $sin(a) / $sqrt(real'(S)));
    end
    judge("Fourier transform", 1.0e-4);
  endtask

  task automatic grover(input int mark, input int rounds);
    real th, am, ao;
    run(0, 0, '0, '0, '0, '0);
    for (int t = 0; t < N; t++) run(1, t, '0, '0, hmat(), '0);
    for (int g = 0; g < rounds; g++) begin
      int t;
      t = g % N;                                // sign of the marked state, target anywhere
      run(1, t, ~(N'(1) << t), N'(mark), ((mark >> t) & 1) ? phase(PI) : {18'h0, 18'h10000, 90'h0, 18'h30000}, '0);
      for (int q = 0; q < N; q++) run(1, q, '0, '0, hmat(), '0);
      run(1, 0, ~N'(1), '0, {18'h0, 18'h10000, 90'h0, 18'h30000}, '0);
      for (int q = 0; q < N; q++) run(1, q, '0, '0, hmat(), '0);
    end
    read_all();
    th = $asin(1.0 / $sqrt(real'(S)));
    am = $sin(real'(2*rounds+1) * th);
    ao = $cos(real'(2*rounds+1) * th) / $sqrt(real'(S - 1));
    if (rounds % 2) begin am = -am; ao = -ao; end
    worst = 0;
    for (int j = 0; j < S; j++) near(j, (j == mark) ? am : ao, 0.0);
    judge("Grover search", 5.0e-3);
  endtask

  task automatic ghz();
    logic b;
    run(0, 0, '0, '0, '0, '0);
    run(1, N - 1, '0, '0, hmat(), '0);
    for (int t = N - 2; t >= 0; t--) run(1, t, N'(1) << (t + 1), '1, xmat(), '0);
    run(3, $urandom_range(N - 1), '0, '0, '0, 24'($urandom));
    b = x_bit;
    for (int t = 0; t < N; t++) begin
      run(3, t, '0, '0, '0, 24'($urandom));
      checks++;
      if (rsp_bit !== b) bad("GHZ outcomes differ");
    end
    read_all();
    worst = 0;
    for (int j = 0; j < S; j++) near(j, (j == (b ? S - 1 : 0)) ? 1.0 : 0.0, 0.0);
    judge("GHZ collapse", 1.0e-4);
  endtask

  // Amplitude of 1 on qubit t as small as wanted, then the unlikely outcome.
  task automatic unlikely(input int t, input real a, input logic want);
    run(0, 0, '0, N'($urandom), '0, '0);
    for (int q = 0; q < N; q++) if (q != t) run(1, q, '0, '0, umat(urand()*PI, urand()*PI, urand()*PI), '0);
    run(3, t, '0, '0, '0, 24'h0);
    // the qubit is now known; rotate it to a small amplitude of `want`
    run(1, t, '0, '0, (x_bit == want) ? umat(PI/2 - a, 0.3, 0.7) : umat(a, 0.3, 0.7), '0);
    run(3, t, '0, '0, '0, want ? 24'h0 : 24'hffffff);
    if (a > 1.0 / 3000.0) begin                 // a^2 = 2^-24 is one step of the probabilities and may be cut to 0
      checks++;
      if (rsp_err || rsp_bit !== want) bad("unlikely outcome not taken");
    end
    if (MODE == 0) read_all();
    else begin
      run(2, (t + 1) % N, '0, '0, '0, '0);
      repeat (8) run(4, 0, '0, N'($urandom), '0, '0);
    end
  endtask

  task automatic random_cmds(input int cnt);
    int op, t;
    logic [N-1:0] ctrl, idx;
    run(0, 0, '0, N'($urandom), '0, '0);
    for (int c = 0; c < cnt; c++) begin
      if (c % 50 == 0) note($sformatf("random command %0d of %0d", c, cnt));
      op = $urandom_range(19);
      t  = $urandom_range(N - 1);
      idx = N'($urandom);
      case ($urandom_range(3))
        0: ctrl = '0;
        1: ctrl = N'(1) << $urandom_range(N - 1);
        2: ctrl = N'($urandom) & N'($urandom);
        default: ctrl = N'($urandom);
      endcase
      ctrl[t] = 1'b0;
      if (op < 11)      run(1, t, ctrl, idx, anymat((c % 40 > 34) ? $urandom_range(9) : $urandom_range(6)), 24'($urandom));
      else if (op < 13) run(2, t, N'($urandom), idx, rnd144(), 24'($urandom));
      else if (op < 16) run(3, t, N'($urandom), idx, rnd144(), 24'($urandom));
      else if (op < 18) run(5, t, ctrl, idx, {94'(rnd144()), amp25(), amp25()}, 24'($urandom));
      else if (op == 18) run($urandom_range(7, 6), t, ctrl, idx, rnd144(), 24'($urandom));
      verify(c);
      if (c % 40 == 39) begin
        run(0, t, ctrl, idx, rnd144(), 24'($urandom));
        if (MODE == 1) for (int q = 0; q < N; q++) run(1, q, '0, '0, umat(urand()*PI, urand()*2*PI, urand()*2*PI), '0);
      end
    end
  endtask

  // Zero state and states with norm around the limits of the error flag.
  task automatic norms();
    for (int k = 0; k < 6; k++) begin
      run(0, 0, '0, '0, '0, '0);
      run(5, 0, '0, '0, 144'h0, '0);
      if (k > 0) run(5, 0, '0, N'(S - 1), {94'h0, 25'h0, (k == 1) ? 25'd1 : (k == 2) ? 25'd2047 : (k == 3) ? 25'd2048 : 25'h0ffffff}, '0);
      if (k > 4) run(5, 0, '0, '0, {94'h0, 25'h1000000, 25'h0ffffff}, '0);
      run(2, 0, '0, '0, '0, '0);
      run(3, N - 1, '0, '0, '0, 24'($urandom));
      read_all();
    end
    // probability just below and exactly 2, of 0 and of 1: real and imaginary part 1
    for (int k = 0; k < 4; k++) begin
      run(0, 0, '0, '0, '0, '0);
      run(5, 0, '0, '0, '0, '0);
      run(5, 0, '0, k[1] ? '1 : '0, {94'h0, 25'd8388608, 25'(8388607 + k % 2)}, '0);
      run(3, 1, '0, '0, '0, '0);
      read_all();
    end
    // both probabilities 1.44, then both just below 2: a total of 2 to 4 is valid and decides the outcome
    for (int k = 0; k < 4; k++) begin
      run(0, 0, '0, '0, '0, '0);
      for (int i = 0; i < 2; i++)
        run(5, 0, '0, i ? '1 : '0, k[1] ? {94'h0, 25'd8388608, 25'd8388607} : {94'h0, 25'h0, 25'd10066330}, '0);
      run(3, N - 1, '0, '0, '0, k[0] ? 24'hc00000 : 24'h400000);
      checks++;
      if (rsp_err || rsp_bit !== !k[0]) bad("outcome with a total above 2");
      read_all();
    end
  endtask

  // Largest sums of products of both signs in all four outputs of a unit.
  task automatic extremes();
    logic [N-1:0] a;
    logic [17:0]  re, im;
    logic [24:0]  ar, ai;
    for (int k = 0; k < 16; k += SHORT ? 5 : 1) begin
      int t;
      t  = (k * 3 + 1) % N;
      a  = N'($urandom);
      re = k[0] ? 18'h20000 : 18'h1ffff;
      im = k[1] ? 18'h20000 : 18'h1ffff;
      ar = k[2] ? 25'h1000000 : 25'h0ffffff;
      ai = k[3] ? 25'h1000000 : 25'h0ffffff;
      run(0, 0, '0, '0, '0, '0);
      run(5, 0, '0, a, {94'h0, ai, ar}, '0);
      run(5, 0, '0, a ^ (N'(1) << t), {94'h0, ai, ar}, '0);
      run(2, t, '0, '0, '0, '0);
      run(1, t, ~(N'(1) << t), a, {4{im, re}}, '0);
      run(4, 0, '0, a, '0, '0);
      run(4, 0, '0, a ^ (N'(1) << t), '0, '0);
      run(2, t, '0, '0, '0, '0);
    end
    // One word at full scale and a small amplitude elsewhere: every node of the adder trees at its largest value.
    run(0, 0, '0, '0, '0, '0);
    for (int i = 0; i < (1 << LP); i++) run(5, 0, '0, N'(i), {94'h0, 25'h1000000, 25'h1000000}, '0);
    run(5, 0, '0, N'(S - 1), {94'h0, 25'h0, 25'd4194304}, '0);
    for (int t = 0; t < N; t++) run(2, t, '0, '0, '0, '0);
    run(3, 0, '0, '0, '0, 24'h800000);
    run(4, 0, '0, N'(S - 1), '0, '0);
  endtask

  // A control on the highest lane qubit for every other target, with both polarities.
  task automatic top_lane_control();
    run(0, 0, '0, '0, '0, '0);
    for (int q = 0; q < N; q++) run(1, q, '0, '0, umat(0.4 + 0.05 * q, 0.3 * q, 0.2), '0);
    for (int t = 0; t < N; t++) if (t != LP - 1) begin
      run(1, t, N'(1) << (LP - 1), N'(t % 2) << (LP - 1), umat(0.7, 0.5, 0.9), '0);
      run(2, t, '0, '0, '0, '0);
      repeat (4) run(4, 0, '0, N'($urandom), '0, '0);
    end
  endtask

  // Reset for one clock while a command runs. PROB and READ: the next PROB follows at once and the state has to be intact.
  task automatic resets_keep();
    run(0, 0, '0, '0, '0, '0);
    for (int q = 0; q < N; q++) run(1, q, '0, '0, umat(0.3 + 0.1 * q, 0.4, 0.5), '0);
    for (int k = 0; k < 2 * (W + LP + 24); k++) begin
      cmd_valid = 1'b1; cmd_op = k[0] ? 3'd4 : 3'd2; cmd_target = 5'((k / 2) % N); cmd_index = N'($urandom);
      @(negedge clk);
      cmd_valid = 1'b0;
      repeat (k / 2) @(negedge clk);
      rst = 1'b1;
      @(negedge clk);
      rst = 1'b0;
      checks++;
      if (rsp_valid || !cmd_ready) bad("reset does not stop the command");
      run(2, (k / 2 + 1) % N, '0, '0, '0, '0);
      if (k % 8 == 7) read_all();
    end
    // INIT and WRITE
    for (int k = 0; k < 2 * (W + 6); k++) begin
      cmd_valid = 1'b1; cmd_op = k[0] ? 3'd5 : 3'd0; cmd_index = N'($urandom); cmd_mat = rnd144();
      @(negedge clk);
      cmd_valid = 1'b0;
      repeat (k / 2) @(negedge clk);
      rst = 1'b1;
      @(negedge clk);
      rst = 1'b0;
      run(0, 0, '0, N'(k), '0, '0);
      run(1, k % N, '0, '0, hmat(), '0);
      read_all();
    end
  endtask

  // GATE and MEASURE, both at every offset. The unlikely outcome adds passes to the measurement.
  task automatic resets();
    for (int k = 0; k < 2 * (4 * W + 110); k++) begin
      run(0, 0, '0, '0, '0, '0);
      run(1, (k / 2) % N, '0, '0, umat(PI/2 - 0.2, 0.1, 0.2), '0);
      cmd_valid = 1'b1; cmd_op = k[0] ? 3'd3 : 3'd1; cmd_target = 5'((k / 2) % N); cmd_ctrl = '0; cmd_mat = hmat(); cmd_rand = 24'hffffff;
      @(negedge clk);
      cmd_valid = 1'b0;
      repeat (k / 2) @(negedge clk);
      rst = 1'b1;
      cmd_valid = 1'b1; cmd_op = 3'd0; cmd_index = N'(k);
      @(negedge clk);
      rst = 1'b0;
      cmd_valid = 1'b0;
      checks++;
      if (rsp_valid || !cmd_ready) bad("reset does not stop the command");
      run(0, 0, '0, N'(k), '0, '0);
      run(3, (k + 1) % N, '0, '0, '0, 24'($urandom));
      run(1, k % N, '0, '0, hmat(), '0);
      read_all();
    end
  endtask

  // The two highest qubits as targets and controls, with controls on lane and address bits. Only the qubits in USED leave
  // their basis state; the others stay at 1.
  task automatic many();
    localparam logic [N-1:0] USED = (N'(3) << (N - 2)) | N'(15);
    logic [N-1:0] c;
    int t;
    run(0, 0, '0, ~USED, '0, '0);
    for (int q = 0; q < N; q++) if (USED[q]) run(1, q, '0, '0, umat(0.4 + 0.05 * q, 0.3 * q, 0.2), '0);
    for (int k = 0; k < 16; k += SHORT ? 5 : 1) begin
      t = (k % 4 == 3) ? $urandom_range(3) : N - 1 - k % 2;
      c = (k < 8) ? N'(1) << ((k / 2) % 4) : N'($urandom) & USED;
      if (k >= 8) c[N - 2 + k % 2] = 1'b1;
      c[t] = 1'b0;
      run(1, t, c, N'($urandom), umat(urand()*PI, urand()*2*PI, urand()*2*PI), '0);
      run(2, t, '0, '0, '0, '0);
      repeat (8) run(4, 0, '0, N'($urandom) | ~USED, '0, '0);
    end
    for (int k = 0; k < 2; k++) run(3, N - 1 - k, '0, '0, '0, 24'($urandom));
    repeat (16) run(4, 0, '0, N'($urandom) | ~USED, '0, '0);
  endtask

  // Default size without a pass over the state: amplitudes whose numbers differ in one bit, all written before the first is read.
  // No INIT comes first: WRITE and READ touch one word each, and only words written here are read.
  task automatic addresses();
    for (int i = 0; i <= N; i++) run(5, 0, '0, (i == N) ? '0 : N'(1) << i, rnd144(), '0);
    for (int i = 0; i < N; i++) run(5, 0, '0, ~(N'(1) << i), rnd144(), '0);
    for (int i = 0; i <= N; i++) run(4, 0, '0, (i == N) ? '0 : N'(1) << i, '0, '0);
    for (int i = 0; i < N; i++) run(4, 0, '0, ~(N'(1) << i), '0, '0);
  endtask

  // Default size: few passes, address bits at both ends, lanes at both ends.
  task automatic big();
    logic [N-1:0] base;
    base = N'($urandom);
    base[(N-1)%16] = 1'b1;                      // lane bit with the number of the highest qubit modulo 16
    run(0, 0, '0, base, '0, '0);
    note("INIT done");
    run(1, LP, '0, '0, umat(1.0, 0.4, 0.8), '0);
    note("gate on the lowest address qubit done");
    run(1, 3, '0, '0, umat(0.6, 0.2, 0.5), '0);
    note("gate on qubit 3 done");
    run(1, N - 1, (N'(1) << 3) | (N'(1) << LP) | (N'(1) << ((N-1)%16)), '1, umat(0.7, 1.2, 0.1), '0);
    note("controlled gate on the highest qubit done");
    run(3, N - 1, '0, '0, '0, 24'($urandom));
    note("measurement done");
    for (int i = 0; i < 64; i++) begin
      logic [N-1:0] a;
      a = base;
      a[N-1] = i[0]; a[3] = i[1]; a[LP] = i[2]; a[LP-1] = i[3];
      if (i[4]) a[$urandom_range(N-1)] ^= 1'b1;
      run(4, 0, '0, a, '0, '0);
    end
  endtask

  initial begin
    done = 0; errs = 0; checks = 0;
    for (int i = 0; i < 8; i++) n_op[i] = 0;
    for (int i = 0; i < 16; i++) n_expo[i] = 0;
    repeat (3) @(negedge clk);
    rst = 1'b0;
    @(negedge clk);
    if (MODE == 0) begin
      qft(1);
      qft($urandom_range(S - 1));
      grover($urandom_range(S - 1), 3);
      ghz();
      ghz();
      norms();
      note("norm limits done");
      extremes();
      for (int k = 0; k < 26; k++) unlikely((k * 5) % N, 1.0 / real'(1 << (k / 2)), k[0]);
      note("small probabilities done");
      resets();
      resets_keep();
      note("resets done");
      random_cmds(NCMD);
    end else if (MODE == 1) begin
      if (!SHORT) qft($urandom_range(S - 1));
      extremes();
      note("full-scale sums done");
      top_lane_control();
      // both outcomes on every qubit: each lane permutation and each address bit collapses the state
      for (int k = 0; k < 2 * N; k += SHORT ? 3 : 1) begin
        unlikely(k % N, 1.0 / real'(1 << (k % 7)), k >= N);
        if (k % N == N / 2) begin
          if (SHORT) read_half(); else read_all();
        end
      end
      note("measurements done");
      random_cmds(NCMD);
    end else if (MODE == 2 && SHORT) addresses();
    else if (MODE == 2) big();
    else many();
    $display("N=%0d LP=%0d: %0d checks, %0d errors; ops %0d %0d %0d %0d %0d %0d other %0d; gates low %0d high %0d, pairs skipped %0d, saturations %0d",
             N, LP, checks, errs, n_op[0], n_op[1], n_op[2], n_op[3], n_op[4], n_op[5], n_op[6] + n_op[7], n_lo, n_hi, n_skip, n_sat);
    $display("N=%0d LP=%0d: outcomes 0/1 %0d/%0d, error flags %0d, stalls %0d, scale steps e=0..12: %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d",
             N, LP, n_out0, n_out1, n_err, n_stall, n_expo[0], n_expo[1], n_expo[2], n_expo[3], n_expo[4], n_expo[5], n_expo[6],
             n_expo[7], n_expo[8], n_expo[9], n_expo[10], n_expo[11], n_expo[12]);
    if (MODE < 2 && (n_sat == 0 || n_err == 0 || n_out0 == 0 || n_out1 == 0 || n_lo == 0 || n_hi == 0)) bad("case never reached");
    done = 1;
  end
endmodule

// Default run: 4 and 6 qubits with every reset offset, 256 banks at 10 and 17 qubits, 14 address bits as at the default size
// with 4 banks (16 qubits), reads and writes at the default size.
// EXTENDED = 1: long random programs on six sizes, and gates and a measurement at the default size.
module tb_qstate_sim #(parameter bit EXTENDED = 0);
  logic clk = 1'b0;
  always #5 clk = ~clk;
  localparam int T = EXTENDED ? 7 : 6;
  logic [T-1:0] done;
  int errs [T];
  int checks [T];
  if (EXTENDED) begin : g_ext
    qs_test #(.N(6),  .LP(2), .NCMD(1500)) t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    qs_test #(.N(7),  .LP(3), .NCMD(500))  t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    qs_test #(.N(10), .LP(8), .NCMD(150), .MODE(1))   t2 (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    qs_test #(.N(22), .LP(8), .MODE(2))    t3 (.clk(clk), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    // smallest address width: the pipeline is longer than a pass
    qs_test #(.N(4),  .LP(3), .NCMD(1000)) t4 (.clk(clk), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    // target numbers above 15 and targets at address bits 15 and 16, which no other instance has
    qs_test #(.N(19), .LP(2), .MODE(3))    t5 (.clk(clk), .done(done[5]), .errs(errs[5]), .checks(checks[5]));
    qs_test #(.N(6),  .LP(4), .NCMD(300))  t6 (.clk(clk), .done(done[6]), .errs(errs[6]), .checks(checks[6]));
  end else begin : g_short
    qs_test #(.N(6),  .LP(2), .NCMD(100))  t0 (.clk(clk), .done(done[0]), .errs(errs[0]), .checks(checks[0]));
    qs_test #(.N(4),  .LP(3), .NCMD(100))  t1 (.clk(clk), .done(done[1]), .errs(errs[1]), .checks(checks[1]));
    qs_test #(.N(10), .LP(8), .NCMD(10), .MODE(1), .SHORT(1)) t2 (.clk(clk), .done(done[2]), .errs(errs[2]), .checks(checks[2]));
    qs_test #(.N(17), .LP(8), .MODE(3), .SHORT(1)) t3 (.clk(clk), .done(done[3]), .errs(errs[3]), .checks(checks[3]));
    qs_test #(.N(22), .LP(8), .MODE(2), .SHORT(1)) t4 (.clk(clk), .done(done[4]), .errs(errs[4]), .checks(checks[4]));
    qs_test #(.N(16), .LP(2), .MODE(3), .SHORT(1)) t5 (.clk(clk), .done(done[5]), .errs(errs[5]), .checks(checks[5]));
  end
  initial begin
    int e, c;
    wait (&done);
    e = 0; c = 0;
    for (int i = 0; i < T; i++) begin e += errs[i]; c += checks[i]; end
    if (e == 0) $display("PASS: %0d checks", c);
    else $display("FAIL: %0d errors", e);
    $finish;
  end
endmodule
