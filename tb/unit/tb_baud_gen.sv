`timescale 1ns/1ps
//=============================================================================
// tb_baud_gen.sv -- baud_gen unit TB
//
// Spec requirements (p7 "Baud Generator Simulation"):
//   1. instantiate two baud_gen in one TB: OVERSAMPLE=1 and OVERSAMPLE=16,
//      verifying both configs in one run
//   2. sweep all 4 baud_select values, several periods each, check frequency
//   3. check the output is a SINGLE-CYCLE pulse
//
// Testplan mapping (docs/testplan.md):
//   TC_BG_01  8 divisors (4 baud x 2 OSR), 10 consecutive intervals must all match
//   TC_BG_02  single-cycle pulse                  -> SVA a_pulse1_*
//   TC_BG_03  clear alignment, incl. clear on the tick cycle (full phase sweep)
//   TC_BG_04  reset: no pulse during reset; first pulse exactly DIV after release
//   TC_BG_05  baud_select change while running: 16 transitions, no double pulse, correct rate after
//
// Sampling rule (avoids TB/DUT races on the same edge):
//   all TB drives and samples happen 1 ns after the rising edge (see step()),
//   so the TB always reads post-NBA values and its drives are sampled at the next edge.
//
// Expected values: uart_tb_pkg::expected_div() computes them from 125 MHz and
//             the baud rate per spec, not from RTL parameters -- never copy the DUT.
//
// Usage:
//   make SIM=questa TB=tb_baud_gen run            # batch, check errors = 0
//   make SIM=questa TB=tb_baud_gen rung           # GUI, for the spec waveforms
//   vsim ... +vcd                                 # also dump tb_baud_gen.vcd
//=============================================================================
`include "uart_defs.vh"

module tb_baud_gen;

  import uart_tb_pkg::*;

  //---------------------------------------------------------------------------
  // clock / reset -- 125 MHz -> 8 ns period
  //---------------------------------------------------------------------------
  localparam real CLK_PERIOD = 8.0;

  logic clk = 1'b0;
  logic reset_n = 1'b0;

  always #(CLK_PERIOD/2.0) clk = ~clk;

  //---------------------------------------------------------------------------
  // DUT interface
  //---------------------------------------------------------------------------
  logic [1:0] baud_select = `UART_BAUD_9600;
  logic       clear = 1'b0;
  logic       tick_1x;    // OVERSAMPLE = 1  (TX)
  logic       tick_16x;   // OVERSAMPLE = 16 (RX)

  baud_gen #(.OVERSAMPLE(1))  u_gen_1x  (
    .clk(clk), .reset_n(reset_n), .baud_select(baud_select),
    .clear(clear), .baud_output(tick_1x)
  );

  baud_gen #(.OVERSAMPLE(16)) u_gen_16x (
    .clk(clk), .reset_n(reset_n), .baud_select(baud_select),
    .clear(clear), .baud_output(tick_16x)
  );

  //---------------------------------------------------------------------------
  // statistics
  //---------------------------------------------------------------------------
  int unsigned err_cnt = 0;

  task automatic check(bit cond, string msg);
    if (!cond) begin
      err_cnt++;
      $error("[%0t] CHECK FAILED: %s", $time, msg);
    end
  endtask


  //=========================================================================
  // basic helpers
  //=========================================================================

  // advance n edges, stop 1 ns after the edge (see the sampling rule)
  task automatic step(int unsigned n = 1);
    repeat (n) begin
      @(posedge clk);
      #1;
    end
  endtask

  // select the DUT output for osr
  function automatic logic tick_of(int unsigned osr);
    return (osr == 16) ? tick_16x : tick_1x;
  endfunction

  function automatic string baud_name(logic [1:0] b);
    baud_e e = baud_e'(b);
    return e.name();
  endfunction


  //=========================================================================
  // reset task
  //   synchronous reset: reset_n changes 1 ns after an edge, sampled at the next one.
  //   Held low for `cycles` clocks; after release the TB stops before the first edge,
  //   so the caller's edge count is "nth edge after reset release".
  //=========================================================================
  task automatic do_reset(int unsigned cycles = 5);
    reset_n = 1'b0;
    step(cycles);
    reset_n = 1'b1;
  endtask


  //=========================================================================
  // wait for the next pulse, return the number of edges
  //   counts edges from now and returns the count when tick is first 1.
  //   max_cycles is a watchdog: on timeout return 0 and report an error.
  //=========================================================================
  task automatic wait_tick(input int unsigned osr, input int unsigned max_cycles,
                           output int unsigned n);
    n = 0;
    do begin
      step();
      n++;
      if (n > max_cycles) begin
        check(0, $sformatf("no tick (OSR=%0d) within %0d cycles", osr, max_cycles));
        n = 0;
        return;
      end
    end while (!tick_of(osr));
  endtask


  //=========================================================================
  // TC_BG_01: measure tick intervals
  //   align to a pulse, then measure n_meas consecutive intervals.
  //   EVERY interval must match (no averaging -- it would hide jitter).
  //=========================================================================
  task automatic measure_div(input int unsigned osr, input int unsigned n_meas = 10);
    int unsigned exp, n;
    exp = expected_div(baud_e'(baud_select), osr);
    wait_tick(osr, 2 * exp, n);                       // align to a pulse
    for (int i = 0; i < n_meas; i++) begin
      wait_tick(osr, 2 * exp, n);
      check(n == exp, $sformatf("%s OSR=%0d interval #%0d = %0d, expected %0d",
                                baud_name(baud_select), osr, i, n, exp));
      cg_div_sample(osr);
    end
    $display("  %-12s OSR=%-2d  DIV=%5d  measured %0d intervals",
             baud_name(baud_select), osr, exp, n_meas);
  endtask


  //=========================================================================
  // TC_BG_03: clear alignment
  //
  //   Rule (decision D1): the edge that samples clear zeroes the counter; the
  //   first pulse comes exactly DIV edges later, with no pulse in between.
  //
  //   Phase p: raise clear p cycles after the previous pulse.
  //     p = DIV-1 puts clear on the same cycle as cnt == DIV-1 --
  //     the corner `&& !clear` in the RTL handles. Without it an extra
  //     pulse appears right after the edge that samples clear.
  //=========================================================================
  task automatic clear_at_phase(input int unsigned osr, input int unsigned p);
    int unsigned exp, n;
    exp = expected_div(baud_e'(baud_select), osr);
    wait_tick(osr, 2 * exp, n);       // align to a pulse
    step(p);
    clear = 1'b1;
    step();                           // this edge samples clear
    clear = 1'b0;
    check(!tick_of(osr), $sformatf("%s OSR=%0d phase %0d: tick right after clear",
                                   baud_name(baud_select), osr, p));
    // step() stops after the clear edge and wait_tick counts from the next edge,
    // so n = "pulse on the nth edge after the clear edge".
    //   cnt = 0 after the clear edge, cnt = k after edge k,
    //   cnt = DIV-1 after edge DIV-1 (comb tick = 1), registered on edge DIV.
    wait_tick(osr, 2 * exp, n);
    check(n == exp, $sformatf("%s OSR=%0d phase %0d: clear->tick = %0d, expected %0d",
                              baud_name(baud_select), osr, p, n, exp));
    cg_clear_sample(osr, p, exp);
  endtask

  // full phase sweep: p = 0 .. DIV-1, so the corner (p = DIV-1) is always hit
  task automatic clear_sweep(input int unsigned osr);
    int unsigned exp;
    int unsigned e0;
    exp = expected_div(baud_e'(baud_select), osr);
    e0  = err_cnt;
    for (int unsigned p = 0; p < exp; p++) clear_at_phase(osr, p);
    $display("  %-12s OSR=%-2d  clear sweep %0d phases, failures %0d",
             baud_name(baud_select), osr, exp, err_cnt - e0);
  endtask


  //=========================================================================
  // TC_BG_04: reset
  //   after release the counter starts at 0; first pulse after DIV edges.
  //   (An RTL that pulses on cnt == 0 would pulse on the first edge after
  //    release with no full period -- this check catches that.)
  //   no pulse during reset is checked throughout by SVA a_rst_*.
  //=========================================================================
  task automatic reset_first_tick(input int unsigned osr);
    int unsigned exp, n;
    exp = expected_div(baud_e'(baud_select), osr);
    do_reset();
    wait_tick(osr, 2 * exp, n);
    check(n == exp, $sformatf("%s OSR=%0d: reset release -> first tick = %0d, expected %0d",
                              baud_name(baud_select), osr, n, exp));
  endtask


  //=========================================================================
  // TC_BG_05: baud_select change while running
  //   all 4 dividers count independently; switching only changes the mux. So:
  //     - the first interval after the switch is anything in 1..DIV_new (random phase, unchecked)
  //     - never two consecutive pulse cycles (SVA throughout)
  //     - from the second pulse on, the interval must be DIV_new
  //   The spec changes TX/RX config only when idle, so "no glitch + quick recovery" is enough.
  //=========================================================================
  task automatic switch_baud(input logic [1:0] from, input logic [1:0] to);
    int unsigned n, exp1, exp16;
    baud_select = from;
    step($urandom_range(1, 3000));            // switch at a random phase of the old rate
    baud_select = to;
    cg_switch_sample(from, to);
    exp1  = expected_div(baud_e'(to), 1);
    exp16 = expected_div(baud_e'(to), 16);
    // 16x: first interval unchecked, the second must be correct
    wait_tick(16, 2 * exp16, n);
    wait_tick(16, 2 * exp16, n);
    check(n == exp16, $sformatf("switch %s->%s OSR=16: interval after switch = %0d, expected %0d",
                                baud_name(from), baud_name(to), n, exp16));
    // 1x: same
    wait_tick(1, 2 * exp1, n);
    wait_tick(1, 2 * exp1, n);
    check(n == exp1, $sformatf("switch %s->%s OSR=1: interval after switch = %0d, expected %0d",
                               baud_name(from), baud_name(to), n, exp1));
  endtask


  //=========================================================================
  // SVA (always on)
  //=========================================================================
  // TC_BG_02 / AST_BG_PULSE1: strictly single-cycle pulse
  a_pulse1_1x  : assert property (@(posedge clk) disable iff (!reset_n) tick_1x  |=> !tick_1x)
                 else err_cnt++;
  a_pulse1_16x : assert property (@(posedge clk) disable iff (!reset_n) tick_16x |=> !tick_16x)
                 else err_cnt++;
  // AST_BG_RST: output must be 0 during reset (and after the reset edge)
  a_rst_1x     : assert property (@(posedge clk) !reset_n |=> !tick_1x)  else err_cnt++;
  a_rst_16x    : assert property (@(posedge clk) !reset_n |=> !tick_16x) else err_cnt++;
  // output must be 0 after the edge that samples clear (clear-on-tick corner)
  a_clear_1x   : assert property (@(posedge clk) disable iff (!reset_n) clear |=> !tick_1x)
                 else err_cnt++;
  a_clear_16x  : assert property (@(posedge clk) disable iff (!reset_n) clear |=> !tick_16x)
                 else err_cnt++;


  //=========================================================================
  // functional coverage (testplan section 4)
  //=========================================================================
  // COV_BG_BAUD x COV_BG_OSR: sampled on each correct interval
  covergroup cg_div with function sample(logic [1:0] b, int unsigned osr);
    cp_baud : coverpoint b;
    cp_osr  : coverpoint osr { bins x1 = {1}; bins x16 = {16}; }
    x_baud_osr : cross cp_baud, cp_osr;
  endgroup

  // COV_BG_CLEAR: clear phase, must hit the clear-on-tick corner
  covergroup cg_clear with function sample(int unsigned osr, bit at_tick, bit first_cycle);
    cp_osr   : coverpoint osr { bins x1 = {1}; bins x16 = {16}; }
    cp_tick  : coverpoint at_tick     { bins coincident = {1}; bins other = {0}; }
    cp_first : coverpoint first_cycle { bins right_after_tick = {1}; }
    x_osr_tick : cross cp_osr, cp_tick;
  endgroup

  // COV_BG_SWITCH: 4 x 4 = 16 transitions (incl. self)
  covergroup cg_switch with function sample(logic [1:0] from, logic [1:0] to);
    cp_from : coverpoint from;
    cp_to   : coverpoint to;
    x_trans : cross cp_from, cp_to;
  endgroup

  cg_div    cov_div    = new();
  cg_clear  cov_clear  = new();
  cg_switch cov_switch = new();

  function automatic void cg_div_sample(int unsigned osr);
    cov_div.sample(baud_select, osr);
  endfunction
  function automatic void cg_clear_sample(int unsigned osr, int unsigned p, int unsigned div);
    cov_clear.sample(osr, p == div - 1, p == 0);
  endfunction
  function automatic void cg_switch_sample(logic [1:0] from, logic [1:0] to);
    cov_switch.sample(from, to);
  endfunction


  //=========================================================================
  // main flow
  //
  //   expected divisors (for reference, from expected_div()):
  //     baud      1x       16x
  //     9600      13021    814
  //     19200      6510    407
  //     57600      2170    136
  //     115200     1085     68
  //=========================================================================
  initial begin
    $display("=== tb_baud_gen start ===");

    // ---- TC_BG_04 (part 1) + initial reset
    $display("--- TC_BG_04: reset -> first tick ---");
    for (int b = 0; b < 4; b++) begin
      baud_select = b[1:0];
      reset_first_tick(1);
      reset_first_tick(16);
    end

    // ---- TC_BG_01 / TC_BG_02: 8 divisors, single-cycle checked by SVA
    $display("--- TC_BG_01: divider ratios (10 intervals each) ---");
    do_reset();
    for (int b = 0; b < 4; b++) begin
      baud_select = b[1:0];
      measure_div(1);
      measure_div(16);
    end

    // ---- TC_BG_03: clear alignment
    //   115200 gets a full phase sweep (1x: 1085 phases, 16x: 68), incl. the corner;
    //   other rates sample a few phases, plus the corner (p = DIV-1) for each.
    $display("--- TC_BG_03: clear alignment ---");
    baud_select = `UART_BAUD_115200;
    clear_sweep(16);
    clear_sweep(1);
    for (int b = 0; b < 3; b++) begin
      int unsigned d1, d16;
      baud_select = b[1:0];
      d1  = expected_div(baud_e'(b[1:0]), 1);
      d16 = expected_div(baud_e'(b[1:0]), 16);
      clear_at_phase(16, 0);  clear_at_phase(16, d16 / 2);  clear_at_phase(16, d16 - 1);
      clear_at_phase(1,  0);  clear_at_phase(1,  d1 / 2);   clear_at_phase(1,  d1 - 1);
    end

    // ---- TC_BG_05: 16 baud transitions
    $display("--- TC_BG_05: baud_select switching (16 transitions) ---");
    for (int f = 0; f < 4; f++)
      for (int t = 0; t < 4; t++)
        switch_baud(f[1:0], t[1:0]);

    // ---- TC_BG_04 (part 2): reset while running
    $display("--- TC_BG_04: reset while running ---");
    baud_select = `UART_BAUD_115200;
    step(500);
    reset_first_tick(16);
    reset_first_tick(1);

    // ---- coverage summary
    $display("--- coverage ---");
    $display("  COV_BG_BAUD x OSR : %5.1f %%", cov_div.get_inst_coverage());
    $display("  COV_BG_CLEAR      : %5.1f %%", cov_clear.get_inst_coverage());
    $display("  COV_BG_SWITCH     : %5.1f %%", cov_switch.get_inst_coverage());

    $display("=== tb_baud_gen done, errors = %0d ===", err_cnt);
    $finish;
  end

  // watchdog: a normal run takes about 30 ms of sim time
  initial begin
    #200ms;
    $error("TIMEOUT");
    $display("=== tb_baud_gen done, errors = %0d (TIMEOUT) ===", err_cnt + 1);
    $finish;
  end

  //---------------------------------------------------------------------------
  // waveforms (VCD is large: only with +vcd, top-level signals only)
  // for the spec waveforms use the GUI: make SIM=questa TB=tb_baud_gen rung
  //---------------------------------------------------------------------------
  initial begin
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_baud_gen.vcd");
      $dumpvars(1, tb_baud_gen);
    end
  end

endmodule
